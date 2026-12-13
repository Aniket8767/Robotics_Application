# Interview preparation

Answers are short and in simple English. Say them in your own words.

---

## Part A — Key concepts explained

**ROS 2.** ROS 2 (Robot Operating System 2) is a set of libraries and tools for building robot software. It is not an
operating system. A robot program is split into small programs called **nodes**, and they exchange data. ROS 2 uses
DDS for networking. **Lyrical Luth** is the ROS 2 release from May 2026. It runs on Ubuntu 26.04 and is the version
the assessment requires.

**Node.** One process (or part of one) with a single job. Here: the vision, gripper and pick-place nodes, plus
`robot_state_publisher` and `ros2_control_node`.

**Topic, publisher, subscriber.** A topic is a named channel, for example `/vision/detections`. A **publisher**
sends messages to it and a **subscriber** receives them. They don't know about each other; this is called loose
coupling. It is one-to-many and asynchronous.

**Service and action.** A service is request → reply. An **action** is for long tasks: goal → feedback → result,
and it can be **cancelled**. We use the `FollowJointTrajectory` action to move the arm, and we cancel it when the part
is lost.

**TF.** A library that keeps track of every coordinate frame (`world`, `base_link`, `camera_link`, `tool0`) and how
they relate. Ask "where is X in frame Y?" and TF chains the transforms for you.

**MQTT and Mosquitto.** MQTT is a lightweight publish/subscribe protocol, common in IoT and industry. Clients connect
to a **broker**; **Mosquitto** is the broker we use. It has QoS levels (0, 1, 2), **retained** messages (the last
value is kept for new subscribers) and **last will** messages (sent by the broker if a client disappears).

**XML and IODD.** XML is a text format of nested tags with attributes. An **IODD** (IO Device Description) is the
XML "driver file" of an **IO-Link** device. It lists the process data bits, the parameters (index, access rights,
type, default) and text labels.

**IO-Link.** A point-to-point protocol for sensors and actuators (IEC 61131-9). **Process data** is exchanged every
cycle (our command and status bytes). **Parameters** are read or written on demand by **index** (acyclic, ISDU).

**Docker.** Docker packs an application and everything it needs into an **image**. A running image is a
**container**. **Docker Compose** starts containers from a YAML file with one command. **Multi-stage** builds compile
in one stage and copy only the results into a small final image.

**UR5e.** A 6-axis collaborative robot arm from Universal Robots: 5 kg payload, 850 mm reach, ±360° on most joints.
Its joints are shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2 and wrist_3.

**ros2_control.** A framework that connects controllers (such as the trajectory controller) to hardware drivers.
We use the `mock_components/GenericSystem` hardware, which simply follows the commands, so the robot is simulated
without physics.

### Project workflow in 8 steps
1. Docker starts tini → entrypoint → Mosquitto, the dashboard, then `ros2 launch`.
2. The launch file starts the UR5e simulation (URDF + ros2_control + controllers) and our three nodes.
3. The gripper node parses the IODD and publishes the device info, parameters and status on MQTT.
4. The vision node publishes the camera TF and detections twice per second.
5. The pick-place node waits for the controller, joint states, gripper status and TF, then writes GrippingForce and
   shows that a write to CycleCounter is rejected.
6. For each object it filters (valid, confidence, TF to base, reach + IK), then runs the sequence.
7. The gripper is commanded over MQTT, and VERIFY_GRIP decides between continuing and recovering.
8. When all objects are handled it prints a summary and exits → launch shutdown → the container stops.

### All edge cases and how they are handled
| Edge case | Handling | Where |
|---|---|---|
| Low confidence | rejected, < 0.7 | `detection.precheck` |
| Invalid / NaN / missing position | rejected | `precheck`, `vision_scene` |
| Out of reach / too close / not on the table / no IK | rejected | `detection.check_reach` |
| TF not available | wait at startup; reject with a reason | `pick_place_node` |
| CmdClose = CmdOpen = 1 | rejected, hold position, event | `gripper_model.apply_command` |
| Command while already moving | reverse or stop smoothly | `gripper_model` |
| Travel delay | bits set only when travel ends | `gripper_model.update` |
| Missed grasp | no lift, reopen, log, retry | `pick_place_logic` |
| Part lost while carrying | cancel motion at once, reopen, retry | `_carry` + `Ur5eArm.abort_if` |
| Retry also fails | safe abort: open if empty, go HOME | `_safe_abort` |
| Abort while holding a part | keep the gripper closed, go HOME | `_safe_abort` |
| Gripper not answering | TIMEOUT → abort | `gripper_client` |
| Write to ro CycleCounter | `ok:false` read-only | `Parameter.validate_write` |
| GrippingForce out of range | `ok:false` 0..255 | `validate_write` |
| Bad JSON / unknown signal | `bad_payload` event, no crash | `gripper_bridge` |
| Broker not up yet | connect retries | `mqtt_client.connect` |
| Gripper node dies | last will `online=false` | `mqtt_client` |
| Ctrl+C | signal chain, every wait checks `stop_event` | entrypoint, nodes |
| Broken IODD file | clear error at startup, node exits | `iodd_parser` |

---

## Part B — 30 basic questions

1. **What does your project do?** A simulated UR5e picks boxes seen by a simulated camera and places them. The gripper
   is controlled over MQTT, and its interface is read from an IODD file. It all runs in one Docker container.
2. **Which ROS 2 version and why?** Lyrical Luth. The assessment requires it, and I checked that every package I need
   is released for it.
3. **What is a ROS 2 node?** A program with one job that talks to other nodes through topics, services or actions.
4. **Name your three nodes.** `vision_publisher_node`, `gripper_iodd_node`, `pick_place_node`.
5. **What is a topic?** A named channel that publishers send to and subscribers read from.
6. **Which topics does your project use?** `/vision/detections`, `/vision/candidate_poses`, `/pick_place/state`,
   `/joint_states`, `/tf` and `/tf_static`, plus the trajectory action.
7. **Publisher vs subscriber?** A publisher sends, a subscriber receives. Neither knows about the other.
8. **What is MQTT?** A light publish/subscribe protocol that runs through a broker.
9. **What is Mosquitto?** An open-source MQTT broker from the Eclipse project.
10. **Why MQTT for the gripper and not a ROS topic?** The assessment asks for it, and it reflects reality: IO-Link
    gateways and PLC/IIoT systems often speak MQTT. Any non-ROS tool can also use it (the dashboard does).
11. **What is QoS 1?** "At least once" delivery: the message is repeated until it is acknowledged.
12. **What is a retained message?** The broker keeps the last one and gives it to new subscribers straight away.
    We use it for status and parameters.
13. **What is an IODD?** The XML description of an IO-Link device: bits, parameters and texts.
14. **What is IO-Link?** A digital point-to-point link between a master and a sensor or actuator, with cyclic
    process data and acyclic parameters.
15. **What is ProcessDataOut?** Command bits from the controller to the device: CmdClose (bit 0) and CmdOpen (bit 1).
16. **What is ProcessDataIn?** Status bits from the device: PartGripped (0), GripperOpen (1), GripperClosed (2).
17. **What do "rw" and "ro" mean?** Read-write and read-only.
18. **What is GrippingForce?** Parameter index 64, rw, 8-bit, default 50 (%).
19. **What is CycleCounter?** Parameter index 65, ro, 32-bit; it counts grip cycles.
20. **What is Docker?** A tool that runs applications in isolated containers built from images.
21. **Image vs container?** The image is the template; the container is a running copy of it.
22. **What does docker-compose.yml do?** It describes how to build and run the container: ports, environment and
    stop signal. Then one command, `docker compose up --build`, does everything.
23. **What is the UR5e?** A 6-joint collaborative arm from Universal Robots with 850 mm reach and 5 kg payload.
24. **Is a real robot connected?** No. Everything is simulated, and the code says so in its logs.
25. **What is TF?** The ROS library that converts positions between coordinate frames.
26. **What is a launch file?** A Python file that starts and configures many nodes together.
27. **What is URDF?** An XML description of a robot's links and joints. Xacro is a macro language that generates it.
28. **What is a missed grasp?** The gripper closed fully but no part was detected: GripperClosed = 1, PartGripped = 0.
29. **How do you run the tests?** `python scripts/run_tests.py` locally. They also run automatically during the
    Docker build.
30. **How do you stop the application?** Ctrl+C, or it stops by itself when the demo is finished.

## Part C — 20 technical questions

1. **How do you avoid hardcoding the IODD mapping?** The parser reads `bitOffset`, `subindex`, `index`,
   `accessRights`, `defaultValue` and `bitLength` from the XML. The code only uses signal names. A test changes the
   offsets in a copy of the XML and the parser follows.
2. **How do you get names like "CmdClose" from the XML?** From the `Name textId` (`TI_CmdClose` minus the `TI_`
   prefix). The human label comes from the `ExternalTextCollection`.
3. **How do you encode a command byte?** For each signal set to 1: `raw |= 1 << bit_offset`. Decoding:
   `(raw >> offset) & 1`.
4. **How do you model the actuator delay?** The finger position moves at `1 / travel_time` per second, based on
   elapsed time. The status bits only change when the target position is reached.
5. **How does the orchestrator know a status belongs to its command?** Each command has a `seq`. The gripper echoes
   it as `cmd_seq`, and the client waits for `cmd_seq == seq` and `moving == false`.
6. **How do you enforce read-only?** `Parameter.validate_write` raises `AccessDeniedError` when `accessRights` has
   no "w". The bridge returns `ok:false` with the reason.
7. **How do you transform a detection to the base frame?** `tf_buffer.lookup_transform("base_link", "camera_link")`,
   then rotate the point by the quaternion and add the translation.
8. **How do you decide if an object is reachable?** Height on the table, a minimum radius from the base, a maximum
   distance from the shoulder (0.80 m, below the 0.85 m spec), and an IK solution for both the grasp and pre-grasp
   poses.
9. **How does your IK work?** The closed-form UR solution from DH parameters: θ1 from the wrist centre, then θ5,
   θ6, then θ3 with the law of cosines, then θ2 and θ4. That gives up to 8 solutions, and I pick the elbow-up one
   closest to the current joints.
10. **How did you verify the IK?** The forward kinematics was compared with the URDF joint chain from ur_description
    on 200 random poses, and IK round trips were checked.
11. **Why ros2_control mock hardware instead of Gazebo?** The task needs kinematic motion, not physics. Mock
    hardware uses the official UR description and the real trajectory controller, and it keeps the image small.
12. **Why no MoveIt?** It is available for Lyrical, but the cell has no obstacles and the UR has an analytic IK. MoveIt
    would add GBs for no benefit. With fixtures in the cell I would add MoveIt.
13. **How is a trajectory sent?** As a `FollowJointTrajectory` action goal with one point. The duration is the
    largest joint move divided by 1 rad/s, with a minimum of 1 s.
14. **How do you stop the arm when the part slips?** The arm polls `abort_if()` every 20 ms during carrying moves.
    If PartGripped is 0, it calls `cancel_goal_async()` and the controller holds position.
15. **Why a worker thread in pick_place_node?** The sequence blocks while waiting. If it ran in a callback it would
    block the executor, and TF, joint states and action results would never arrive. So the executor spins in the
    main thread and the sequence runs in a worker.
16. **How is thread safety handled?** Locks on shared data (detections, joint states, bridge), a Condition for
    gripper status, and an Event for stop.
17. **How does clean shutdown work?** Compose sends SIGINT. tini forwards it to the entrypoint, which forwards it to
    `ros2 launch`. The nodes get SIGINT, rclpy raises ExternalShutdownException, `finally` blocks clean up, and the
    gripper publishes `online=false`. The worker exits within about 0.1 s because every wait checks `stop_event`.
    Then the broker stops.
18. **How is the image kept small?** Runtime on `ros-core` (not desktop). Only the needed ROS packages, with
    `--no-install-recommends`. `ur_description` is unpacked without its rviz/GUI dependencies, keeping only `urdf/`
    and `config/ur5e`. Apt lists are removed and multi-stage builds are used.
19. **What does the test stage in the Dockerfile do?** It runs all unit tests inside the Lyrical image. The runtime
    stage copies the test report from it, so the image cannot be built if a test fails.
20. **Why is the logic separated from the ROS nodes?** It's testable without ROS (65 tests in about 2 s), the nodes
    stay simple, and the same logic could run with real hardware drivers.

## Part D — 10 scenario questions

1. **The gripper closes but PartGripped stays 0. What happens?** VERIFY_GRIP sees MISSED. There is no lift and no
   move to the drop point. The gripper reopens, `MISSED GRASP` is logged, the robot moves up and retries with the
   latest object position. If the retry fails too, it aborts: gripper open, robot HOME, and the next object is handled.
2. **The part slips during the move to the drop location?** PartGripped goes to 0. The trajectory is cancelled
   immediately, the gripper reopens on the spot, the robot moves up, and it retries the pick. It never continues to
   the drop location empty.
3. **Someone sends CmdClose = 1 and CmdOpen = 1?** The gripper rejects it, stays where it is (a held part stays held)
   and publishes `command_rejected` with the seq number.
4. **Someone tries to reset CycleCounter over MQTT?** The response is `ok:false`, "read-only (accessRights='ro')",
   and the value is unchanged.
5. **The camera reports an object 1.4 m away?** After the TF transform, the reach check fails (more than 0.8 m from
   the shoulder). It is logged as REJECTED and never sent to the robot.
6. **The vendor releases a new IODD where CmdClose moves to bit 3?** Replace the XML file. The parser reads the new
   offset. No code change is needed, and the startup log shows the new layout.
7. **The MQTT broker starts after the nodes?** `MqttClient.connect` retries for 30 s, and paho reconnects
   automatically and re-subscribes after a drop.
8. **The gripper node crashes during a cycle?** The broker publishes its last will (`online=false`). The client's
   waits time out → TIMEOUT → abort. A part still held is kept (not opened mid-air) and the robot goes HOME.
9. **How would you move to a real UR5e and a real TG-200?** Robot: replace the mock hardware with `ur_robot_driver`,
   which has the same trajectory action, so `Ur5eArm` stays the same. Gripper: replace `SimulatedGripper` with a
   class that reads and writes the IO-Link master's process data (many masters offer MQTT or REST), keeping the same
   MQTT interface. Then calibrate the camera TF and add authentication and TLS to Mosquitto.
10. **Ctrl+C is pressed while the robot is moving?** The stop event is set and the trajectory goal is cancelled. No
    new motion is started, and the abort path does not move the arm during shutdown. All nodes, the dashboard and
    the broker stop, and the container exits.
