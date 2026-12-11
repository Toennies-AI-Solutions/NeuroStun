"""MoveIt 2 for the FANUC LR Mate 200iD in WALL MOUNTING with the
3D camera (IDS Nion, centred in front of the flange) on the flange.

Wraps this package's copy of fanuc_moveit_config's template launch with
this robot's settings.

  # real robot, ROS streams motion
  ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \
      lrmate200id_camera_wall_moveit.launch.py
  # monitor only
  ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \
      lrmate200id_camera_wall_moveit.launch.py motion_control:=0
  # simulation
  ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \
      lrmate200id_camera_wall_moveit.launch.py use_mock:=true

The robot sits on the wall bracket under the cross beam of the portal frame
(fanuc_lrmate200id_camera_wall_description), with the table (block, surface
0.680 m above the floor) below it and the camera holder + camera (hinge
90 deg, camera_optical calibrated) on the flange; all are
collision objects for MoveIt. box_present has no effect in this cell.
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

PASS_THROUGH = ["robot_ip", "use_mock", "motion_control", "gpio_config_package", "gpio_config_path", "encoding",
                "box_present"]


def cell_config():
    """Settings of the cell from config.yaml of the repository (environment
    variable NEUROSTUN_CONFIG, default ~/NeuroStun/config.yaml).

    """
    path = os.environ.get("NEUROSTUN_CONFIG") or os.path.expanduser("~/NeuroStun/config.yaml")
    with open(path) as f:
        return yaml.safe_load(f)


def include_moveit(context):
    """Include moveit_template.launch.py with the camera cell URDF/SRDF
    (lrmate200id_wall_camera) and the passed-through arguments.

    """
    pkg = FindPackageShare("fanuc_lrmate200id_camera_wall_moveit_config").perform(context)
    description_file = f"{pkg}/config/lrmate200id_wall_camera.urdf.xacro"
    srdf_file = "config/lrmate200id_wall_camera.srdf"
    template = f"{pkg}/launch/moveit_template.launch.py"
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(template),
            launch_arguments={
                "robot_model": "lrmate200id",
                "robot_series": "lrmate",
                "moveit_config": "fanuc_lrmate200id_camera_wall_moveit_config",
                "description_file": description_file,
                "srdf_file": srdf_file,
                "ros2_control_config": f"{pkg}/config/ros2_controllers.yaml",
                **{name: LaunchConfiguration(name) for name in PASS_THROUGH},
            }.items(),
        )
    ]


def generate_launch_description():
    """Declare the robot/cell launch arguments and defer the include to
    ``include_moveit``.

    """
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value=str(cell_config()["robot"]["ip"]),
                                  description="IP address of the LR Mate 200iD controller (default: robot.ip of config.yaml)."),
            DeclareLaunchArgument("use_mock", default_value="false", description="Simulate the robot instead of connecting to it."),
            DeclareLaunchArgument("gpio_config_package", default_value="fanuc_hardware_interface"),
            DeclareLaunchArgument("gpio_config_path", default_value="config/example_gpio_config_small.yaml"),
            DeclareLaunchArgument(
                "motion_control",
                default_value="1",
                description="0 = monitor only (ROS reads the robot, never moves it); 1 = ROS streams motion (starts STREAM_MOTN on the controller).",
                choices=["0", "1"],
            ),
            DeclareLaunchArgument("encoding", default_value="UTF-8", description="Use SHIFT-JIS for an R-30iB Plus set to Japanese."),
            DeclareLaunchArgument(
                "box_present",
                default_value="false",
                choices=["true", "false"],
                description="true: cell model with the box on the table (collision object for MoveIt). Default: no box.",
            ),
            OpaqueFunction(function=include_moveit),
        ]
    )
