"""Start the whole application (the MQTT broker is started by scripts/entrypoint.sh).

  1. robot_state_publisher  - publishes the UR5e URDF and its TF tree
  2. ros2_control_node      - SIMULATED UR5e (mock hardware) + controllers
  3. controller spawners    - joint_state_broadcaster, joint_trajectory_controller
  4. gripper_iodd_node      - IODD parsing + MQTT bridge (simulated gripper)
  5. vision_publisher_node  - simulated camera
  6. pick_place_node        - orchestrator; when it exits, everything shuts down

Usage:  ros2 launch robotics_app robotics.launch.py [config_file:=/path/settings.yaml]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PICK_PLACE_EXIT_FILE = "/tmp/pick_place_exit_code"


def generate_launch_description():
    share = get_package_share_directory("robotics_app")
    ur_share = get_package_share_directory("ur_description")
    config_file = LaunchConfiguration("config_file")
    controllers_file = os.path.join(share, "config", "controllers.yaml")

    # Official UR5e description wired to mock_components/GenericSystem hardware.
    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(ur_share, "urdf", "ur_mocked.urdf.xacro"),
                 " ur_type:=ur5e name:=ur5e"]),
        value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}], output="screen")

    control_node = Node(
        package="controller_manager", executable="ros2_control_node",
        parameters=[controllers_file],
        remappings=[("~/robot_description", "/robot_description")],
        output="screen")

    spawners = [
        Node(package="controller_manager", executable="spawner",
             # ros2_control 6.x does not forward controller params from the
             # controller_manager file, so each spawner loads them explicitly.
             arguments=[name, "--controller-manager", "/controller_manager",
                        "--param-file", controllers_file,
                        "--controller-manager-timeout", "60"],
             output="screen")
        for name in ("joint_state_broadcaster", "joint_trajectory_controller")
    ]

    app_params = [{"config_file": config_file}]
    gripper = Node(package="robotics_app", executable="gripper_iodd_node",
                   parameters=app_params, output="screen", emulate_tty=True)
    vision = Node(package="robotics_app", executable="vision_publisher_node",
                  parameters=app_params, output="screen", emulate_tty=True)
    pick_place = Node(package="robotics_app", executable="pick_place_node",
                      parameters=app_params, output="screen", emulate_tty=True)

    # When the demo is finished (pick_place_node exits) stop all other processes.
    # Its exit code is saved so entrypoint.sh can return it: a failed demo fails the container.
    def on_pick_place_exit(event, context):
        with open(PICK_PLACE_EXIT_FILE, "w") as f:
            f.write(str(event.returncode))
        return [EmitEvent(event=Shutdown(reason=f"pick-and-place finished (exit code {event.returncode})"))]

    stop_all_when_done = RegisterEventHandler(OnProcessExit(target_action=pick_place,
                                                            on_exit=on_pick_place_exit))

    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=os.path.join(share, "config", "settings.yaml"),
                              description="Path to settings.yaml"),
        robot_state_publisher, control_node, *spawners,
        gripper, vision, pick_place, stop_all_when_done,
    ])
