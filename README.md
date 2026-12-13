# UR5e Pick-and-Place with an IODD/MQTT Gripper — ROS 2 Lyrical

A containerised **ROS 2 Lyrical Luth (Python)** application. A **simulated Universal Robots UR5e** picks
objects reported by a **simulated camera** and uses a **TwoGrip TG-200 gripper** driven over **MQTT** (Mosquitto).
The gripper's bit layout and parameters are read **dynamically from the IODD XML file** at startup.

> **Everything is simulated.** No real UR5e, camera or IO-Link gripper is connected. Simulated parts are labelled
> `SIMULATED` in the code and logs, and the points where real hardware would plug in are noted in each node.

---

## 1. Objective

The assessment asked for three things:

* clean system design (three ROS 2 nodes, one broker, one container)
* careful reading of the IODD specification (no hardcoded bit offsets or indexes)
* handling of realistic edge cases: low-confidence or unreachable detections, conflicting gripper commands,
  actuator travel time, missed grasps with retry and safe abort, read-only parameters, clean Ctrl+C

## 2. Technologies

| Technology | Used for |
|---|---|
| **ROS 2 Lyrical Luth** (Ubuntu 26.04) | nodes, topics, TF, actions, launch |
| Python 3 / `rclpy` | all application code |
| **UR5e** — official `ur_description` 4.4.1 (`ur_mocked.urdf.xacro`) | robot model + mock hardware |
| `ros2_control` — `mock_components/GenericSystem`, `joint_trajectory_controller` | simulated joint motion |
| Analytic UR5e inverse kinematics (`ur5e_kinematics.py`) | Cartesian target → joint angles |
| `tf2_ros` | camera frame → robot base frame |
| **MQTT** — **Mosquitto** 2 broker, `paho-mqtt` 2 client | gripper communication |
| `xml.etree.ElementTree` | IODD parsing |
| **Docker** (multi-stage) + **Docker Compose** | one-command run |
| pytest | 88 automated tests + Docker end-to-end checks |
| HTML + mqtt.js + three.js (bonus) | live dashboard with a 3D view of the robot |

**Why there's no MoveIt 2 or Gazebo:** MoveIt 2 (`ros-lyrical-moveit`) and `ur_simulation_gz` **are available for
Lyrical**; we checked the apt index. They weren't used for two reasons:

1. The cell has no obstacles, and every motion is a straight move to a tool-down pose. The UR5e has a closed-form
   IK, so a sampling planner adds nothing here.
2. The brief gives extra credit for the smallest built image. MoveIt and Gazebo bring in RViz, Qt, OGRE and
   physics engines, which add several GB.

The arm still runs through the real ROS 2 control stack: the `FollowJointTrajectory` action of
`joint_trajectory_controller`. That is the same interface MoveIt or `ur_robot_driver` would use on the real robot.

## 3. Architecture

```
 ┌────────────────────────── Docker container (ros:lyrical-ros-core) ───────────────────────────┐
 │                                                                                               │
 │  vision_publisher_node ──/vision/detections (JSON, camera_link)──► pick_place_node            │
 │        │  static TF world→camera_link                                │    ▲                    │
 │        ▼                                                             │    │ /joint_states      │
 │      /tf_static ◄── robot_state_publisher (UR5e URDF: world→base_link→…→tool0)                 │
 │                                                                      │    │                    │
 │                         FollowJointTrajectory action                 ▼    │                    │
 │                 joint_trajectory_controller ◄── ros2_control_node (mock UR5e hardware)        │
 │                                                                      │                         │
 │                       MQTT  tg200/pd/out, tg200/param/…/set          │                         │
 │  gripper_iodd_node ◄──────────── Mosquitto :1883 ◄───────────────────┘                         │
 │  (IODD parser +      ────────────►  tg200/pd/in, tg200/event, tg200/param/…                    │
 │   simulated TG-200)                    │ WebSockets :9001                                      │
 │                                        ▼                                                       │
 │                               web dashboard :8080 (bonus)                                      │
 └───────────────────────────────────────────────────────────────────────────────────────────────┘
```

More detail: [docs/architecture.md](docs/architecture.md).

## 4. The three nodes

### `vision_publisher_node` (simulated camera)
* Publishes `/vision/detections` (`std_msgs/String`, JSON) at 2 Hz. Each entry has an id, a **position in
  `camera_link`**, a `confidence` and a `valid` flag. It also publishes `/vision/candidate_poses` (`PoseArray`) for RViz.
* Publishes the static TF `world → camera_link`. The camera is 1 m above the table, looking down.
* Publishes good and bad detections on purpose (`config/settings.yaml`):

| id | what it tests | expected |
|---|---|---|
| `box_1` | normal object | picked first try |
| `low_conf_box` | confidence 0.35 | rejected (low confidence) |
| `ghost` | NaN depth → camera sets `valid=false` | rejected (invalid) |
| `far_box` | 1.39 m away | rejected (out of reach) |
| `box_2` | gripper misses once | picked on the retry |
| `box_3` | gripper misses twice | safe abort |

*Why JSON in `std_msgs/String`?* A custom `.msg` needs a CMake/rosidl build and compilers in the image. JSON keeps
the image small and shows readably in `ros2 topic echo`. The trade-off is that the message is not type-checked;
it is validated in `detection.parse_detections()`.

### `gripper_iodd_node` (IODD parser + MQTT bridge + simulated gripper)
* Parses `TwoGrip-TG200-IODD1.1.xml` at startup and logs the layout it found.
* Exposes cyclic process data and acyclic parameters over MQTT (section 5).
* The simulated gripper models:
  * **Travel time:** open 0.8 s, close 1.2 s. Status bits are only set when travel ends; while moving, all bits are 0.
  * **Grip result:** with a part, the fingers stop on it (`PartGripped=1`). Without one, they close fully
    (`GripperClosed=1`, `PartGripped=0`), which is a **missed grasp**.
  * **Conflicts:** `CmdClose=1` and `CmdOpen=1` together are **rejected**. The gripper holds its position, so a
    held part is never dropped, and a `command_rejected` event is published.
  * **Access rights:** `CycleCounter` (ro) cannot be written. `GrippingForce` (rw) is range-checked from its
    8-bit `UIntegerT` type.
  * **SystemCommand 130:** restores factory settings (the allowed value is read from the XML).
* Whether a part is "really" there comes from `grasp_script` in the config (simulation input).

### `pick_place_node` (orchestrator)
1. For each new detection it checks, in order:
   * `valid` flag
   * finite position
   * confidence ≥ 0.7
   * **TF transform** to `base_link`
   * table height
   * not too close to the base (r ≥ 0.20 m)
   * reach from the shoulder ≤ 0.80 m (spec 0.85 m)
   * an **IK solution** exists for the pre-grasp and grasp poses
2. Runs **HOME → PRE_GRASP → GRASP → CLOSE → VERIFY_GRIP → LIFT → PLACE → OPEN → RETREAT → HOME**.
3. **Missed grasp** (`GripperClosed=1`, `PartGripped=0`):
   * It does **not** lift or go to the drop location.
   * It reopens, logs `MISSED GRASP`, moves back up and **retries** (`max_attempts: 2`).
   * If the retry also fails, it **aborts safely**: gripper open, arm back to HOME.
4. **Part lost at any later point:** during LIFT and PLACE every move watches `PartGripped`. If it drops, the
   trajectory goal is cancelled at once and the same recovery runs. This covers "any point, any location".
5. If an abort happens while a part is still held, the gripper stays closed. It never drops a part mid-air.
6. At startup it writes `GrippingForce=60` and tries to write `CycleCounter`, to show live that the write is rejected.
7. At the end it prints a summary and exits. The launch file then shuts everything down.

## 5. MQTT topics (prefix `tg200`)

| Direction | Topic | Payload example |
|---|---|---|
| → gripper | `tg200/pd/out` | `{"CmdClose": 1, "CmdOpen": 0, "seq": 17}` or `{"raw": 1, "seq": 17}` |
| ← gripper | `tg200/pd/in` (retained) | `{"raw": 1, "bits": {"PartGripped": 1, "GripperOpen": 0, "GripperClosed": 0}, "state": "GRIPPING", "moving": false, "position": 0.35, "cmd_seq": 17, "CycleCounter": 3, "GrippingForce": 60, "stamp": 1765600000.2}` |
| → gripper | `tg200/param/<Name or Index>/set` | `{"value": 70, "request_id": "abc"}` |
| → gripper | `tg200/param/<Name or Index>/get` | `{"request_id": "abc"}` |
| ← gripper | `tg200/param/response` | `{"request_id": "abc", "op": "set", "name": "CycleCounter", "index": 65, "access": "ro", "ok": false, "error": "Parameter 'CycleCounter' (index 65) is read-only (accessRights='ro')"}` |
| ← gripper | `tg200/param/<Name>` (retained) | `{"name": "GrippingForce", "index": 64, "access": "rw", "value": 60}` |
| → gripper | `tg200/system_command` | `{"value": 130}` |
| ← gripper | `tg200/event` | `{"type": "missed_grasp", "message": "...", "cmd_seq": 18}` |
| ← gripper | `tg200/device/info` (retained) | identity + full bit/parameter layout parsed from the IODD |
| ← gripper | `tg200/bridge/online` (retained, last-will) | `true` / `false` |
| → gripper (SIM only) | `tg200/sim/grasp_outcomes`, `tg200/sim/drop_part` | `[false, true]`, `{}` |
| ← orchestrator | `robot/pick_place/state` (retained) | `{"phase": "VERIFY_GRIP", "object": "box_2", "attempt": 1, ...}` |

Event types: `part_gripped`, `missed_grasp`, `part_lost`, `command_rejected`, `bad_payload`, `factory_reset`,
`bridge_error`. The full specification is in [docs/mqtt_topics.md](docs/mqtt_topics.md).

## 6. IODD parsing

`robotics_app/iodd_parser.py` reads the XML with the IODD namespace `http://www.io-link.com/IODD/2010/10`:

| XML | Becomes |
|---|---|
| `ProcessDataOut/Datatype/RecordItem` (`subindex`, `bitOffset`, `Name@textId`) | `CmdClose` = bit 0, `CmdOpen` = bit 1 |
| `ProcessDataIn/…/RecordItem` | `PartGripped` = bit 0, `GripperOpen` = bit 1, `GripperClosed` = bit 2 |
| `Variable@index/accessRights/defaultValue` + `Datatype@bitLength` | `GrippingForce` 64 rw 50 (8 bit), `CycleCounter` 65 ro (32 bit) |
| `StdVariableRef id="V_SystemCommand"/StdSingleValueRef` | allowed system command 130 |
| `ExternalTextCollection` | human labels ("Gripper Fully Closed") |

Signal names come from the `textId` (`TI_CmdClose` → `CmdClose`). The application refers to signals **by name
only**, and the parser supplies their bit positions. A test edits a copy of the XML (moves `CmdClose` to bit 5 and
`GrippingForce` to index 70) and checks that the parser follows the file. At startup the node checks that all
required signals exist, and stops with a clear error if they don't.

## 7. Installation and running (Windows 11 + Docker Desktop + WSL2)

1. Install **Docker Desktop**, keep the default "Use WSL 2 based engine", and restart Windows if asked.
   Start Docker Desktop and wait until it says *Engine running*.
2. Open **PowerShell** in the project folder (the one containing `docker-compose.yml`):

   ```powershell
   docker compose up --build
   ```
   The first build downloads the ROS 2 Lyrical base images (ros-base + ros-core, about 0.55 GB compressed) and runs the 88 unit tests
   inside the image. **The build fails if any test fails.** The finished image is **1.38 GB**.
3. Optional: open **http://localhost:8080** for the live dashboard, which shows a 3D view of the arm, the gripper and
   the boxes, driven by the real joint states. After the demo, its **Manual control** panel lets you move each joint
   with a slider (let go and the arm moves), send the arm home, open/close the gripper and restart the demo. The robot checks every command
   (joint limits, no pose into the table) and refuses them while the demo runs. To keep the container running after the demo so
   you can watch or experiment:

   ```powershell
   $env:EXIT_WHEN_DONE="false"; docker compose up --build
   ```
4. Stop at any time with **Ctrl+C**. To remove the container afterwards: `docker compose down`.

Other useful commands:

```powershell
docker compose build                              # build only
docker build --target test -t robotics-app-test . # run only the test stage
docker image ls robotics-app                      # check the image size
```

## 8. Real output (abridged)

Excerpt from an actual run, captured by `scripts/e2e_check.py demo` (full log: [docs/evidence/e2e-demo-1.log](docs/evidence/e2e-demo-1.log)):
The detected positions vary by a few millimetres from run to run, because the simulated camera adds noise.

```
[entrypoint] Mosquitto running (MQTT :1883, WebSockets :9001)
[gripper_iodd_node-5] [INFO] [gripper_iodd_node]: Loaded IODD TwoGrip-TG200-IODD1.1.xml: TwoGrip TG-200 (vendor 999, device 5001)
[gripper_iodd_node-5] [INFO] [gripper_iodd_node]:   ProcessDataOut (8 bit): CmdClose=bit0, CmdOpen=bit1
[gripper_iodd_node-5] [INFO] [gripper_iodd_node]:   ProcessDataIn (8 bit): PartGripped=bit0, GripperOpen=bit1, GripperClosed=bit2
[gripper_iodd_node-5] [INFO] [gripper_iodd_node]:   Parameter GrippingForce: index 64, rw, UIntegerT/8 bit, default 50
[gripper_iodd_node-5] [INFO] [gripper_iodd_node]:   Parameter CycleCounter: index 65, ro, UIntegerT/32 bit, default 0
[pick_place_node-7] [INFO] [pick_place_node]: Set GrippingForce (index 64) -> OK value=60
[pick_place_node-7] [INFO] [pick_place_node]: Write to CycleCounter correctly rejected: Parameter 'CycleCounter' (index 65) is read-only (accessRights='ro')
[pick_place_node-7] [INFO] [pick_place_node]: Detection 'box_1' accepted (confidence 0.96) at base_link (0.399, 0.198, 0.030)
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> PRE_GRASP
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> GRASP
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> CLOSE
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> VERIFY_GRIP
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> LIFT
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> PLACE
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> OPEN
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> RETREAT
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> HOME
[pick_place_node-7] [INFO] [pick_place_node]: [box_1 | attempt 1] -> DONE
[pick_place_node-7] [INFO] [pick_place_node]: object box_1 placed successfully (attempt 1)
[pick_place_node-7] [WARN] [pick_place_node]: Detection 'low_conf_box' rejected: confidence 0.35 below threshold 0.70
[pick_place_node-7] [WARN] [pick_place_node]: Detection 'ghost' rejected: camera marked detection as invalid
[pick_place_node-7] [WARN] [pick_place_node]: Detection 'far_box' rejected: out of reach: grasp point is 1.390 m from the shoulder (max 0.8 m)
[pick_place_node-7] [INFO] [pick_place_node]: Detection 'box_2' accepted (confidence 0.91) at base_link (0.501, -0.150, 0.030)
[pick_place_node-7] [ERROR] [pick_place_node]: MISSED GRASP on box_2: GripperClosed=1 but PartGripped=0 - lift cancelled
[pick_place_node-7] [WARN] [pick_place_node]: attempt 1 failed (missed grasp); retrying
[pick_place_node-7] [INFO] [pick_place_node]: object box_2 placed successfully (attempt 2)
[pick_place_node-7] [INFO] [pick_place_node]: Detection 'box_3' accepted (confidence 0.89) at base_link (0.352, -0.298, 0.029)
[pick_place_node-7] [ERROR] [pick_place_node]: MISSED GRASP on box_3: GripperClosed=1 but PartGripped=0 - lift cancelled
[pick_place_node-7] [WARN] [pick_place_node]: attempt 1 failed (missed grasp); retrying
[pick_place_node-7] [ERROR] [pick_place_node]: MISSED GRASP on box_3: GripperClosed=1 but PartGripped=0 - lift cancelled
[pick_place_node-7] [ERROR] [pick_place_node]: ABORT box_3: missed grasp - giving up after 2 attempts
[pick_place_node-7]  PICK-AND-PLACE DEMO SUMMARY
[pick_place_node-7]  box_1          PLACED (attempts: 1)
[pick_place_node-7]  low_conf_box   REJECTED - confidence 0.35 below threshold 0.70
[pick_place_node-7]  ghost          REJECTED - camera marked detection as invalid
[pick_place_node-7]  far_box        REJECTED - out of reach: grasp point is 1.394 m from the shoulder (max 0.8 m)
[pick_place_node-7]  box_2          PLACED (attempts: 2)
[pick_place_node-7]  box_3          ABORTED - missed grasp - giving up after 2 attempts
[pick_place_node-7]  Gripper CycleCounter: 5   GrippingForce: 60
[entrypoint] finished (exit code 0)
```

## 9. Testing

### 9.1 Automated (no ROS needed, works on Windows)

```powershell
python -m venv .venv
.\.venv\Scripts\pip install -r requirements.txt
.\.venv\Scripts\python scripts\run_tests.py
```

This prints PASS or FAIL for the 15 required scenarios and runs all 88 tests:

| Test file | Covers |
|---|---|
| `test_iodd_parser.py` | layout from the XML, the edited-XML check, ro/rw rules, bad files |
| `test_gripper.py` | travel delays, missed grasp, conflict, parameters, slip, MQTT round trip via an in-memory broker |
| `test_kinematics.py` | DH forward kinematics = official URDF chain (200 random poses), IK round trip |
| `test_vision.py` | confidence, invalid, NaN, reach, too close, below table, TF maths |
| `test_pick_place.py` | phase order, retry, abort, part lost during LIFT or PLACE, timeout, abort while holding, shutdown |
| `test_system.py` | the real demo scenario from `settings.yaml` end to end; shutdown interrupts waits |

### 9.2 Edge cases by hand (container running with `EXIT_WHEN_DONE=false`)

Open a second PowerShell and run:

```powershell
docker exec -it robotics_app bash
mosquitto_sub -t 'tg200/#' -v &                                   # watch everything
mosquitto_pub -t tg200/pd/out -m '{"CmdClose":1,"CmdOpen":1,"seq":900}'      # conflict -> command_rejected
mosquitto_pub -t tg200/param/CycleCounter/set -m '{"value":0,"request_id":"t1"}'   # -> ok:false, read-only
mosquitto_pub -t tg200/param/64/set -m '{"value":80,"request_id":"t2"}'      # GrippingForce by index -> ok:true
mosquitto_pub -t tg200/param/GrippingForce/set -m '{"value":300,"request_id":"t3"}' # out of 8-bit range -> ok:false
mosquitto_pub -t tg200/system_command -m '{"value":130}'                     # factory reset -> GrippingForce 50
mosquitto_pub -t tg200/sim/grasp_outcomes -m '[false]'                       # next close will miss
mosquitto_pub -t tg200/pd/out -m '{"CmdClose":1,"CmdOpen":0,"seq":901}'      # watch: GripperClosed=1, missed_grasp
```

ROS side (inside the container):

```bash
source /opt/ros/lyrical/setup.bash && source /app/install/setup.bash
ros2 topic echo /pick_place/state
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 control list_controllers
```

### 9.3 Automated Docker checks (needs Docker Desktop running)

```powershell
python scripts/e2e_check.py demo        # one-command run: exit 0 + expected summary, no crashed nodes
python scripts/e2e_check.py shutdown    # Ctrl+C (SIGINT) mid-run: stops < 20 s, exit 130, all 5 nodes exit cleanly
python scripts/e2e_check.py shutdown --early   # Ctrl+C while still starting up
python scripts/e2e_check.py edge        # 6 live MQTT edge cases inside the container
```
Each prints `PASS`/`FAIL` and writes its log to `docs/evidence/`. Results of the recorded runs: [docs/VERIFICATION.md](docs/VERIFICATION.md).

### 9.4 Verifying a successful run
* The summary shows `box_1 PLACED (attempts: 1)`, `box_2 PLACED (attempts: 2)`, `box_3 ABORTED`, and three `REJECTED`.
* `Gripper CycleCounter: 5` (five close cycles: 1 + 2 + 2).
* The container exits by itself with code 0 (`docker compose ps -a`), or Ctrl+C prints
  `[entrypoint] clean shutdown complete` within a few seconds.

## 10. Project structure

```
robotics_application/
├── Dockerfile                 multi-stage: build → test (gate) → runtime
├── docker-compose.yml         one-command run
├── package.xml / setup.py / setup.cfg / resource/   ROS 2 ament_python package "robotics_app"
├── requirements.txt           only for running the tests outside Docker
├── config/
│   ├── settings.yaml          all tunables + demo scenario
│   ├── controllers.yaml       ros2_control controllers for the UR5e
│   └── mosquitto.conf         broker (MQTT 1883 + WebSockets 9001)
├── iodd/TwoGrip-TG200-IODD1.1.xml   the provided file, unchanged
├── launch/robotics.launch.py
├── robotics_app/
│   ├── vision_publisher_node.py  gripper_iodd_node.py  pick_place_node.py   ← the 3 nodes
│   ├── iodd_parser.py         XML → layout objects
│   ├── gripper_model.py       SIMULATED gripper physics
│   ├── gripper_bridge.py      MQTT topics ↔ gripper
│   ├── gripper_client.py      orchestrator side of the gripper protocol
│   ├── mqtt_client.py         paho wrapper (+ in-memory broker for tests)
│   ├── pick_place_logic.py    the state machine (no ROS)
│   ├── detection.py           detection format, TF maths, filters
│   ├── vision_scene.py        SIMULATED camera frames
│   ├── ur5e_kinematics.py     UR5e FK/IK
│   ├── ur5e_arm.py            FollowJointTrajectory client
│   ├── settings.py  ros_helpers.py
├── scripts/entrypoint.sh      broker + dashboard + launch, signal forwarding
├── scripts/run_tests.py       PASS/FAIL table
├── scripts/e2e_check.py       automated Docker checks (demo / shutdown / edge)
├── tests/                     88 pytest tests
├── web/                       bonus dashboard: index.html, robot3d.js (3D view), control.js (manual control)
└── docs/                      architecture, MQTT topics, code walkthrough, interview prep, Git guide
```

### Declared additional files (beyond the provided IODD)

| File | Why it is needed |
|---|---|
| `config/controllers.yaml` | ros2_control needs controller definitions to move the simulated UR5e |
| `config/mosquitto.conf` | Mosquitto 2 rejects remote clients without a listener config; adds WebSockets for the dashboard |
| `config/settings.yaml` | keeps tunables and the demo scenario out of the code |
| UR5e files from `ur_description` (copied in the Docker build, not stored in the repo) | official robot model; only `urdf/` and `config/ur5e` are kept, and meshes/RViz are dropped to save space |
| `web/index.html` | optional bonus dashboard |
| `scripts/web_server.py` | serves the dashboard like `python3 -m http.server`, plus `Cache-Control: no-store` so the browser never runs an old cached page after an update |
| `web/control.js`, `robotics_app/manual_control.py` | manual control panel (bonus): commands on `robot/control/...`, checked by the node before the arm moves |
| `web/robot3d.js`, `robotics_app/sim_view.py` | 3D robot view in the dashboard (bonus): the node publishes link frames computed from `/joint_states` on `robot/sim/scene`, the browser draws them with three.js |
| `requirements.txt`, `.venv` (not committed) | run the unit tests on a laptop without ROS |
| `scripts/e2e_check.py` | automated end-to-end verification of the Docker run (demo, Ctrl+C, live MQTT edge cases) |
| `docs/evidence/` | captured logs of those runs, as proof of what was executed |
| `mosquitto-clients` (Ubuntu package in the image) | provides `mosquitto_pub` / `mosquitto_sub` for the manual edge-case tests |

## 11. Troubleshooting

| Symptom | Fix |
|---|---|
| `docker: command not found` / `error during connect` | Start Docker Desktop and wait for *Engine running* |
| `bash\r: No such file or directory` | Line endings: `.gitattributes` forces LF and the Dockerfile also strips `\r`; re-clone if you edited with CRLF |
| `port is already allocated` (1883/8080/9001) | Another broker/server is running: stop it or change the left-hand port in `docker-compose.yml` |
| Build fails in the `test` stage | A unit test failed; the log shows which one (`python scripts/run_tests.py` locally) |
| `UR5e trajectory controller / joint states not available` | Controller spawn failed; look for `controller_manager` errors earlier in the log |
| `No gripper status on MQTT` | `gripper_iodd_node` crashed (e.g. IODD file missing): see its FATAL line |
| Dashboard shows "disconnected" | Container not running, or port 9001 blocked |
| Slow first build | Base images are downloaded once; later builds use the cache |

## 12. Known limitations

* **Simulation only.** The UR5e is `mock_components/GenericSystem`: it follows commands perfectly, with no dynamics,
  collisions or physics. The gripper is a software model whose grasp outcomes come from a script.
* **No collision-aware planning.** Motions are joint-space interpolations to IK solutions in an empty cell. A cell
  with fixtures would need MoveIt 2 (available for Lyrical) or explicit via-points.
* **The 3D view is simple shapes, not the UR meshes.** It is drawn in the browser (three.js) from the real joint states,
  so the image stays small. RViz and the meshes are left out. To add RViz, install `ros-lyrical-rviz2` and keep the
  `meshes/` folder in the Dockerfile.
* **Detection message is JSON in `std_msgs/String`**, not a typed message (see section 4).
* **MQTT has no authentication or TLS.** Ports are bound to `127.0.0.1` only. A production setup needs users,
  ACLs and TLS in `mosquitto.conf`.
* **Simplified IODD parser.** It supports what this IODD uses (`RecordT` of `BooleanT`, `UIntegerT`/`IntegerT`
  variables, `StdVariableRef` system commands). It does not handle `StringT`, `ArrayT`, value ranges (`ValueRange`)
  or multi-language text.
* Only one object is handled at a time. Detections are processed in the order they first appear.

## 13. Verification status

See [docs/VERIFICATION.md](docs/VERIFICATION.md) for exactly what was executed, where, and what was not.

## 14. Git / GitHub

See [docs/GIT_GUIDE.md](docs/GIT_GUIDE.md) for setup and push steps and [GIT_PUSH_HISTORY.txt](GIT_PUSH_HISTORY.txt)
for the commit history file the brief asks for.
