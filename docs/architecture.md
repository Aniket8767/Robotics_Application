# Architecture

## 1. Processes inside the container

| Process | Started by | Role |
|---|---|---|
| `tini` (PID 1) | Docker | reaps zombies, forwards signals to the entrypoint |
| `entrypoint.sh` | tini | starts the broker, dashboard and launch; forwards Ctrl+C |
| `mosquitto` | entrypoint | MQTT broker (1883) + WebSockets (9001) |
| `python3 -m http.server` | entrypoint | serves `web/index.html` on 8080 (bonus) |
| `ros2 launch` | entrypoint | starts everything below |
| `robot_state_publisher` | launch | UR5e URDF → `/robot_description`, `/tf_static`, `/tf` |
| `ros2_control_node` | launch | mock UR5e hardware + controller manager |
| `spawner` ×2 | launch | activates `joint_state_broadcaster`, `joint_trajectory_controller` |
| `gripper_iodd_node` | launch | IODD parser + MQTT bridge + simulated gripper |
| `vision_publisher_node` | launch | simulated camera + static camera TF |
| `pick_place_node` | launch | orchestrator; its exit triggers launch shutdown |

## 2. Layers inside our package

```
 ROS 2 node files (thin)          pure Python (unit tested, no ROS import)
 ─────────────────────────        ─────────────────────────────────────────
 vision_publisher_node.py  ─────► vision_scene.py
 gripper_iodd_node.py      ─────► iodd_parser.py, gripper_model.py, gripper_bridge.py, mqtt_client.py
 pick_place_node.py        ─────► detection.py, pick_place_logic.py, gripper_client.py, ur5e_kinematics.py
   └─ ur5e_arm.py (ROS action client)
```

The node files only connect ROS/MQTT to the logic. All decisions (filtering, state machine, gripper behaviour,
IODD mapping) sit in modules that can be tested without ROS. That is how 74 tests run in about 2 seconds on Windows.

## 3. Frames (TF tree)

```
world ──(fixed, URDF)──► base_link ──► base_link_inertia ──► shoulder_link ──► … ──► wrist_3_link ──► flange ──► tool0
  └───(static, vision node)──► camera_link      (x=0.45, y=0, z=1.0, roll=180°: looking down)
```

A detection at `(xc, yc, zc)` in `camera_link` becomes `(0.45 + xc, −yc, 1.0 − zc)` in `world` = `base_link`.
`pick_place_node` asks TF for `base_link ← camera_link` and applies it (`detection.transform_point`), so moving the
camera only needs a config change.

## 4. Motion pipeline

```
target (x,y,z) in base_link
   → tool0 target = object + tcp_offset (0.15 m) [+ approach / lift height], tool pointing down
   → ur5e_kinematics.closest_solution()   analytic IK, ≤ 8 solutions, elbow-up, nearest to current joints
   → FollowJointTrajectory goal (1 point, duration = max joint move / 1 rad/s, ≥ 1 s)
   → joint_trajectory_controller → mock hardware → /joint_states → robot_state_publisher → TF
```

The IK uses the UR5e DH parameters. `tests/test_kinematics.py` checks the DH forward kinematics against the URDF
joint chain from `ur_description` 4.4.1 on 200 random joint sets, so the TF tree and our maths agree.

## 5. Pick-and-place state machine

```
             ┌──────────────────────── retry (attempt < max_attempts) ─────────────────────┐
             ▼                                                                             │
 HOME → PRE_GRASP → GRASP → CLOSE → VERIFY_GRIP ──GRIPPED──► LIFT → PLACE → OPEN → RETREAT → HOME → DONE
                                      │                       │       │
                                      │ MISSED                │ part lost (PartGripped→0): cancel goal
                                      ▼                       ▼       ▼
                                   RECOVER (open gripper, move up/clear) ──────────────────┘
                                      │ last attempt failed / timeout / IK failure / shutdown
                                      ▼
                                   ABORTED: open (only if empty) → HOME
```

* VERIFY_GRIP blocks LIFT unless `PartGripped=1`.
* While carrying, `Ur5eArm` checks `abort_if()` every 20 ms and cancels the action goal. The controller then
  holds its position.
* Retries re-read the object position from the latest detection (`get_target()`).

## 6. Gripper protocol timing

```
orchestrator                 MQTT                     gripper_iodd_node
   │ pd/out {CmdClose:1, seq:17} ─────────────────────►│ apply_command → CLOSING
   │◄──────────────── pd/in {state:CLOSING, moving:true, bits all 0, cmd_seq:17}
   │                          … travel 0.65–1.2 s …     │ tick() every 20 ms
   │◄──────────────── pd/in {state:GRIPPING|CLOSED, moving:false, cmd_seq:17}
   │◄──────────────── event {type: part_gripped | missed_grasp}
```

The orchestrator only accepts a status with **its own `cmd_seq`** and `moving=false`. An old retained status can
never be mistaken for the answer to a new command.

## 7. Threading

* `gripper_iodd_node`: paho network thread (incoming MQTT) + ROS timer thread (`tick`). `GripperBridge` uses an `RLock`.
* `pick_place_node`: the main thread spins a `MultiThreadedExecutor` (TF, joint states, action responses). The
  sequence runs in a worker thread because it blocks while waiting for motions and the gripper. Every wait checks a
  shared `stop_event`, so Ctrl+C ends the worker within about 0.1 s.

## 8. Shutdown paths

| Trigger | What happens |
|---|---|
| Demo finished | `pick_place_node` exits(0) → launch `OnProcessExit` → `Shutdown` → all nodes get SIGINT → launch exits → entrypoint stops the dashboard and Mosquitto → container exits 0 |
| Ctrl+C in `docker compose up` | Compose sends `SIGINT` (`stop_signal`) → tini → entrypoint trap → `kill -INT` launch → nodes clean up (gripper publishes `bridge/online=false`) → broker stopped → exit 130 |
| `docker stop` | same as above; Docker kills after 20 s (`stop_grace_period`) if something hangs |
