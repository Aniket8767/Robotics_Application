# Code walkthrough — every Python file in simple words

Suggested reading order: 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8, then the nodes (9–11), then the rest.

---

## 1. `robotics_app/iodd_parser.py` — reads the gripper's "data sheet"

**What it is for:** the IODD XML describes the gripper. This file turns it into Python objects.

* `load_iodd(path)` opens the XML, checks it is really an IODD 1.1 file, and returns an `IODDDevice`.
* `_read_process_data()` walks over each `<RecordItem>` and stores its `bitOffset` and `subindex`. The name comes from
  `textId`: `"TI_CmdClose"` → `"CmdClose"`.
* `ProcessDataLayout.encode({"CmdClose": 1})` → `1`. `decode(4)` → `{"GripperClosed": 1, ...}`. This is bit
  shifting: `1 << bit_offset`.
* `Parameter.validate_write(value)` refuses writes when `access` has no `w` (`AccessDeniedError`), and refuses values
  outside the range of the data type (8-bit unsigned → 0..255).
* `require_signals()` stops the program at startup if the XML lacks a signal we need. Failing early is better than
  doing the wrong thing later.

**Key idea for the interview:** *"Nothing is hardcoded. If the vendor moves a bit, I swap the XML file. A unit test
proves this."*

## 2. `robotics_app/gripper_model.py` — the pretend gripper (SIMULATION)

* `position` runs from 1.0 (open) to 0.0 (closed). `update()` moves it a little each time, based on how much time
  has passed. This gives a realistic delay instead of an instant change.
* `apply_command(raw)` decodes the byte with the IODD layout. If both bits are 1, it returns `accepted=False` and
  stops moving.
* When closing starts, it takes the next value from `grasp_script`. True means a part is between the fingers, so
  the fingers stop at 0.35 (`GRIPPING`). False means they close to 0.0 (`CLOSED`): a missed grasp.
* `status_bits()` turns the state into the three ProcessDataIn bits.
* `write_param()` / `read_param()` use the IODD rules. `CycleCounter` goes up by one each time a close finishes.
* `drop_part()` simulates the part slipping out.
* `clock` can be replaced in tests by a fake clock, so a "1.2 second" test runs instantly.

## 3. `robotics_app/gripper_bridge.py` — MQTT messages ⇄ gripper

* `subscriptions()` lists the topics to listen to.
* `handle_message(topic, payload)` is called for each MQTT message. It parses JSON and sends the message to
  `_on_command`, `_on_param`, `_on_system_command` or the sim handlers. **It never crashes.** Errors become `event`
  messages.
* `tick()` is called 50 times per second. It advances the simulation and publishes the status when something changes.
  It also detects the end of a close and publishes `missed_grasp` or `part_gripped`.
* `start()` publishes the device info (bit layout from the XML) and all parameter values as *retained* messages, so
  late subscribers still get them.
* An `RLock` stops MQTT callbacks and `tick()` from changing the gripper at the same time.

## 4. `robotics_app/mqtt_client.py` — talking to Mosquitto

* `MqttClient` wraps the `paho-mqtt` library. `connect()` retries until the broker is up. `_on_connect`
  re-subscribes after a reconnect. `publish()` turns dicts into JSON. Handlers are matched with MQTT wildcards
  (`+`, `#`).
* A *last will* message (`tg200/bridge/online = false`) is sent by the broker if the node dies.
* `InMemoryBroker` has the same `subscribe` / `publish` methods but works in memory. The tests use it, so no real
  broker is needed.

## 5. `robotics_app/gripper_client.py` — the robot program's view of the gripper

* `close()` sends `{"CmdClose":1,"CmdOpen":0,"seq":N}`. It then waits until a status arrives with
  `cmd_seq == N` and `moving == false`, and returns `GRIPPED`, `MISSED`, `REJECTED` or `TIMEOUT`.
* `open()` works the same way and waits for `GripperOpen = 1`.
* `set_parameter()` sends a set request with a unique `request_id` and waits for the matching response.
* `threading.Condition` lets the MQTT thread wake up the waiting thread. `_wait_for` checks `stop_event` every
  0.1 s so Ctrl+C is never blocked.

## 6. `robotics_app/ur5e_kinematics.py` — maths for the arm

* `forward(q)`: six joint angles → 4×4 matrix (position + orientation of `tool0`). It chains six
  Denavit-Hartenberg transforms.
* `inverse(T)`: wanted pose → up to 8 joint solutions (the standard UR closed-form method). Each solution is
  double-checked with `forward()`.
* `closest_solution()` picks the solution that needs the least joint motion, with the elbow up. This avoids wild
  swings and hitting the table.
* `tool_down_rotation()` gives a gripper pointing straight down.
* The base frame trick: ROS `base_link` is turned 180° from UR's own "base" frame, so we multiply by `_RZ_PI`.

## 7. `robotics_app/detection.py` — is this detection safe to pick?

* `parse_detections(json)` → a list of `Detection` objects. Broken entries are skipped.
* `transform_point()` applies a TF transform (rotate with a quaternion, then translate).
* `precheck()` checks the valid flag, a finite position and confidence ≥ threshold.
* `check_reach()` checks height on the table, not too close to the base, the distance from the shoulder, and that
  an IK solution exists for both the pre-grasp and grasp poses.

## 8. `robotics_app/pick_place_logic.py` — the brain (state machine)

* `Phase` lists every state. `run(obj_id, get_target)` does one object:
  `HOME` → open gripper → for each attempt: `_attempt_once()`.
* `_attempt_once()` = PRE_GRASP, GRASP, CLOSE, VERIFY_GRIP, LIFT, PLACE, OPEN, RETREAT, HOME.
* On `MISSED` it calls `_recover()` (open + move up) and raises `_Retry`. The loop then tries again with a fresh
  target.
* `_carry()` is used for every move while holding the part. It passes `abort_if = "part no longer gripped"` to the
  arm, so a slip stops the robot right away, wherever it is.
* Any serious problem raises `_Abort`, and `_safe_abort()` runs: open only if empty, then go HOME.
* It only knows the `Arm` and `Gripper` *interfaces*. That's why the tests can use fakes.

## 9. `robotics_app/vision_publisher_node.py` — ROS node #1

* `__init__`: reads settings, publishes the static TF `world → camera_link`, creates publishers and a 2 Hz timer.
* `_publish()`: `build_frame()` makes the JSON, which is published on `/vision/detections`. The valid positions also
  go out as a `PoseArray`.

## 10. `robotics_app/gripper_iodd_node.py` — ROS node #2

* Loads the IODD and logs the layout it found (good to show in an interview).
* Builds `SimulatedGripper` → `MqttClient` → `GripperBridge`, connects, and calls `bridge.start()`.
* Two timers: `tick` at 50 Hz and a 1 s heartbeat.
* `destroy_node()` publishes `online=false` and disconnects cleanly.

## 11. `robotics_app/pick_place_node.py` — ROS node #3

* `__init__`: settings → filter and sequence config → TF listener → detection subscriber → MQTT + gripper client →
  `Ur5eArm` → `PickPlaceSequencer` → starts the worker thread.
* `_on_detections`: stores the newest detection of each object, and remembers the order in which objects appeared.
* `_worker`: waits until everything is ready → writes the parameters (and shows the ro rejection) → takes the next
  unhandled object → `_handle()` → … → prints a summary and exits when everything is handled.
* `_evaluate`: precheck → TF lookup → `transform_point` → `check_reach`.
* `main()`: a custom spin loop that ends when the worker finishes or on Ctrl+C. `shutdown()` sets `stop_event` and
  joins the worker.

## 11b. `robotics_app/sim_view.py` — data for the 3D view in the dashboard

* `arm_frames(q)` takes the 6 joint angles and returns where each joint of the arm is in space, using the same
  maths as `ur5e_kinematics.py`. The last frame is the robot's flange (`tool0`).
* `SceneTracker.update()` builds one message for the browser: the arm frames, the grasp point and every box with
  its state (waiting, being picked, held, placed, rejected or aborted).
* While the gripper holds a box, the box is drawn at the grasp point, so it moves with the arm. When the gripper
  lets go, the box stays where it was put down. (The pretend camera would still report the old spot.)
* `pick_place_node` calls it 15 times a second and publishes the result on `robot/sim/scene`. `web/robot3d.js`
  in the browser only draws what it receives.

## 11c. `robotics_app/manual_control.py` — checks the dashboard's manual commands

* `parse_command()` turns a message from the dashboard (`joints`, `home` or `restart_demo`) into a command.
* `check_joints()` refuses anything unsafe **before** the arm moves: not exactly 6 numbers, a joint outside its
  limits, or a pose that would push any part of the arm below the table. The reason goes back to the dashboard.
* `pick_place_node` adds one more rule: no manual commands while the demo is running. The checked command is handed
  to the node's worker thread, the same thread that runs the demo, so two motions can never be sent at once.

## 12. `robotics_app/ur5e_arm.py` — sends motions to the simulated UR5e

* Subscribes to `/joint_states` to know the current joints.
* `move_tool_to(xyz)` → IK → `_move_joints(q)`.
* `_move_joints` builds a one-point `JointTrajectory`. Its duration is the biggest joint change divided by the
  speed, with a minimum of 1 s. It sends the action goal and polls every 20 ms. It cancels on `abort_if()`, on
  shutdown or on timeout.

## 13. Small helpers

* `vision_scene.py`: builds simulated camera frames, converts roll/pitch/yaw to a quaternion, and marks NaN depth
  as invalid.
* `settings.py`: loads `settings.yaml` and applies environment overrides (`MQTT_HOST`, `EXIT_WHEN_DONE`, ...).
* `ros_helpers.py`: `RosLogHandler` sends normal Python `logging` to the ROS logger, and `run_node()` is a standard
  `main()` with clean Ctrl+C handling.

## 14. `launch/robotics.launch.py`

Builds the UR5e URDF with `xacro` and starts `robot_state_publisher`, `ros2_control_node`, two spawners and our three
nodes. `OnProcessExit(pick_place)` → `Shutdown` stops everything when the demo ends.

## 15. Tests and scripts

* `tests/*.py`: see README section 9. `conftest.py` provides the parsed IODD and a `FakeClock`.
* `scripts/run_tests.py`: runs pytest and prints a PASS/FAIL table for the 15 required scenarios.
* `scripts/web_server.py`: serves the dashboard files. It is the standard Python file server with one extra header,
  `Cache-Control: no-store`, so the browser always loads the newest page instead of an old copy.
* `scripts/entrypoint.sh`: Mosquitto → dashboard → `ros2 launch`. `trap` forwards Ctrl+C to the launch process.
