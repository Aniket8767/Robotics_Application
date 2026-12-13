# Verification record

Development machine: Windows 11, Python 3.14. **Docker was not installed** on this machine, and there is no ROS 2
installation on Windows. This file separates what was executed from what was only checked statically.

## ✅ Executed and passing

| Check | How | Result |
|---|---|---|
| 59 unit and system tests | `python scripts/run_tests.py` (pytest 9.2, paho-mqtt 2.2, numpy 2.5) | **59/59 passed**, all 15 required scenarios PASS |
| IODD parsing of the provided file | `tests/test_iodd_parser.py` | all offsets, indexes, access rights and defaults read from the XML |
| UR5e kinematics vs official URDF | FK compared with the joint chain from `ur_description` 4.4.1 (Lyrical .deb) on 200 random poses; IK round trip on 200 poses | max error < 1e-6 |
| Full demo scenario (no ROS) | `tests/test_system.py::test_complete_demo_run` | box_1 placed (1 try), box_2 placed (2 tries), box_3 aborted safely, 3 rejected, CycleCounter = 5 |
| Gripper protocol over a **real TCP MQTT broker** with the **real paho client** | one-off script against a local `amqtt` broker (stand-in for Mosquitto) | grip, open, missed grasp, GrippingForce write, CycleCounter write rejected, conflict rejected |
| Lint | `ruff check --select F,E9,B` on all Python files incl. the ROS nodes and the launch file | no errors |
| Packaging | built a wheel from `setup.py` | 3 console scripts; launch, config, IODD and web files installed under `share/robotics_app` |
| Shell / YAML / XML syntax | `bash -n entrypoint.sh`; YAML and `package.xml` parsed | OK, LF line endings |

## ✅ Checked against the real ROS 2 Lyrical package repository (packages.ros.org, Dec 2026)

* Docker Hub has `ros:lyrical-ros-core` (190 MB compressed, amd64) and `ros:lyrical-ros-base` (341 MB).
* These all exist for Lyrical/Resolute: `ur-description` 4.4.1, `controller-manager` 6.14.0,
  `joint-trajectory-controller` 6.11.0, `joint-state-broadcaster`, `hardware-interface` (contains
  `libmock_components.so`), `robot-state-publisher`, `xacro`, `tf2-ros`; also `moveit`, `ur-moveit-config`,
  `ur-simulation-gz`, `ur-robot-driver`.
* The `ur_description` .deb was downloaded and inspected: `urdf/ur_mocked.urdf.xacro` wires the UR5e to
  `mock_components/GenericSystem`, and the joint command interfaces include `position`.
* `ur_description` depends on `rviz2` and `joint_state_publisher_gui`, which is why the Dockerfile unpacks it without
  dependencies.
* The transitive dependencies of the runtime ROS packages contain no RViz, Qt or Gazebo GUI packages.

## ⚠️ NOT executed here (needs Docker)

* `docker compose up --build` has **not been run**: the image build, the ROS 2 nodes in Lyrical, the launch file,
  controller spawning, real Mosquitto, the dashboard and Ctrl+C behaviour in the container.
* Points to watch on the first run:
  1. `ros2_control_node` must pick up `robot_description` from the topic (remapping included).
  2. Spawner flags `--controller-manager-timeout`.
  3. `FollowJointTrajectory` result fields (`error_code`, `error_string`).
  4. Mosquitto starting as root inside the container.
* The final image size is unknown until it is built.

The section above will be replaced with real logs once the container has been run.
