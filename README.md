# UR5e Pick and Place Robot

This project is a complete **robot simulation** built with ROS 2. It shows how a camera, a robot arm and a gripper can work together to find objects and place them on a table.

Everything is simulated. No real robot or gripper is needed.

## What this project does

1. A simulated camera finds objects.
2. The application checks whether each object is valid and reachable.
3. The UR5e robot arm moves to the object.
4. A TwoGrip TG-200 gripper closes and lifts it.
5. The arm moves to the place position and opens the gripper.
6. If the gripper misses an object, it retries once.

## Main technologies

- ROS 2 Lyrical
- Python and `rclpy`
- UR5e robot model
- ROS 2 control and mock hardware
- MQTT and Mosquitto
- IODD XML
- Docker and Docker Compose
- pytest
- HTML, JavaScript and three.js

## How the system works

```text
Camera node
    |
    | object position and confidence
    v
Pick and place node ----> UR5e arm
    |
    | MQTT commands
    v
Gripper node <----> Mosquitto MQTT broker
    |
    v
Web dashboard
```

The project has three main ROS 2 nodes:

### 1. Vision node

The vision node creates simulated camera detections. It publishes object positions, confidence values and valid or invalid flags.

It publishes a camera position in ROS using TF. It also adds some test objects:

| Object | Test |
|---|---|
| `box_1` | Normal successful pick |
| `low_conf_box` | Low confidence and rejected |
| `ghost` | Invalid camera value and rejected |
| `far_box` | Too far away and rejected |
| `box_2` | Missed first try, successful on retry |
| `box_3` | Missed twice, then safely aborted |

### 2. Gripper node

The gripper node reads the TwoGrip TG-200 IODD XML file at startup. It reads signal positions and parameter details from the XML instead of hardcoding them.

It controls a simulated gripper over MQTT. It handles:

- Opening and closing the gripper
- Gripper travel time
- Successful grip and missed grip
- Conflicting open and close commands
- Read-only and read-write parameters
- Factory reset command

### 3. Pick and place node

This node controls the complete process. It checks the object, moves the arm, closes the gripper, checks the grip and places the object.

Before moving, it checks:

- Is the detection valid?
- Is the object position correct?
- Is the confidence high enough?
- Can TF find the object in the robot frame?
- Is the object on the table?
- Is the object close enough to reach?

The normal sequence is:

```text
HOME -> PRE-GRASP -> GRASP -> CLOSE -> CHECK GRIP ->
LIFT -> PLACE -> OPEN -> RETREAT -> HOME
```

If a grip is missed, the system opens the gripper and tries once again. If the second try fails, the arm returns home safely.

## IODD XML

The file `iodd/TwoGrip-TG200-IODD1.1.xml` contains the gripper information.

Examples:

- `CmdClose` is read from the XML process data
- `CmdOpen` is read from the XML process data
- `PartGripped`, `GripperOpen` and `GripperClosed` are process data inputs
- `GrippingForce` is an editable 8-bit parameter
- `CycleCounter` is a read-only 32-bit parameter

The application does not assume fixed positions. If the bit positions or parameter indexes in a test XML file are changed, the parser should find the new values.

## MQTT topics

The main MQTT prefix is `tg200`.

| Topic | Use |
|---|---|
| `tg200/pd/out` | Send open and close commands |
| `tg200/pd/in` | Read gripper status |
| `tg200/param/<name>/set` | Change a parameter |
| `tg200/param/<name>/get` | Read a parameter |
| `tg200/param/response` | Read the result of a parameter request |
| `tg200/system_command` | Send a system command |
| `tg200/event` | Read gripper events |
| `tg200/device/info` | Read gripper and IODD information |

Full MQTT details are in [docs/mqtt_topics.md](docs/mqtt_topics.md).

## Run with Docker

You need Docker Desktop with WSL 2 on Windows.

Open PowerShell in this project folder and run:

```powershell
docker compose up --build
```

Docker builds the image, runs the tests and starts the demo.

Open the dashboard here:

```text
http://localhost:8080
```

Stop the demo with `Ctrl+C`.

Remove the container with:

```powershell
docker compose down
```

## Useful commands

```powershell
# Build the Docker image only
docker compose build

# Run only the test stage
docker build --target test -t robotics-app-test .

# Keep the system running after the demo
$env:EXIT_WHEN_DONE="false"; docker compose up --build
```

## Tests

The project has unit tests and Docker end-to-end checks.

They check:

- IODD parsing
- Robot kinematics
- Gripper states
- MQTT behaviour
- Pick and place logic
- Web server
- Complete demo flow

Run all project tests inside Docker:

```powershell
docker build --target test -t robotics-app-test .
```

## Project structure

```text
robotics_app/    Main Python application
iodd/            TwoGrip TG-200 IODD file
config/          Robot, controller and MQTT settings
launch/          ROS 2 launch file
tests/           Automated tests
docs/            Architecture and project documentation
web/             Dashboard files
scripts/         Test and startup scripts
Dockerfile       Docker build instructions
docker-compose.yml
```

## Important files

- [robotics_app/pick_place_node.py](robotics_app/pick_place_node.py) - main pick and place controller
- [robotics_app/gripper_iodd_node.py](robotics_app/gripper_iodd_node.py) - gripper, IODD and MQTT logic
- [robotics_app/vision_publisher_node.py](robotics_app/vision_publisher_node.py) - simulated camera
- [robotics_app/iodd_parser.py](robotics_app/iodd_parser.py) - IODD XML parser
- [robotics_app/ur5e_kinematics.py](robotics_app/ur5e_kinematics.py) - UR5e inverse kinematics
- [docs/architecture.md](docs/architecture.md) - system design
- [docs/code_walkthrough.md](docs/code_walkthrough.md) - code explanation
- [docs/interview_questions.md](docs/interview_questions.md) - interview preparation
