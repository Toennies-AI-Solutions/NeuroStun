# Modified from FANUC fanuc_driver v2.4.0,
# fanuc_moveit_config/launch/fanuc_moveit_template.launch.py (Apache-2.0);
# changed by Tönnies AI Solutions GmbH, 2026
# Changes:
# - "description_file" / "srdf_file" arguments select the URDF/xacro and SRDF (e.g. the
#   LR Mate on the portal frame); the control launches are this package's copies that
#   accept description_file. Empty = FANUC defaults.
# - RViz only receives robot_description, the SRDF and the kinematics
# solver name, and uses this package's rviz/view_robot.rviz. Passing the full joint_limits /
# kinematics / planning-pipeline parameters makes MoveIt 2.12.4's RViz panel fail with
# "Wrong parameter type ... setting it to {string}" and the robot is not shown.
# - new "box_present" argument, passed to the control launches; kinematics are
#   loaded from this package's config/kinematics.yaml (KDL)
# - docstrings added
# SPDX-FileCopyrightText: 2025-2026, FANUC America Corporation
# SPDX-FileCopyrightText: 2025-2026, FANUC CORPORATION
#
# SPDX-License-Identifier: Apache-2.0

"""Generic FANUC MoveIt launch: robot control (mock or physical),
move_group and RViz.

Includes fanuc_mock_control.launch.py (``use_mock:=true``) or
fanuc_physical_control.launch.py from the ``moveit_config`` package,
then starts move_group (OMPL, KDL) and RViz. Normally
included by lrmate200id_camera_wall_moveit.launch.py with the LR Mate +
camera settings.

  ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \\
      moveit_template.launch.py \\
      robot_model:=lrmate200id robot_series:=lrmate \\
      moveit_config:=fanuc_lrmate200id_camera_wall_moveit_config \\
      use_mock:=true
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    """Return the control include (mock or physical), move_group and
    RViz.
    URDF: ``description_file`` or FANUC's 6dof_robot.urdf.xacro; SRDF:
    ``srdf_file`` or config/<robot_model>.srdf; kinematics from
    config/kinematics.yaml.

    """
    robot_model = LaunchConfiguration("robot_model")
    robot_series = LaunchConfiguration("robot_series")
    moveit_config_name = LaunchConfiguration("moveit_config")
    robot_ip = LaunchConfiguration("robot_ip")
    ros2_control_config = LaunchConfiguration("ros2_control_config")
    gpio_config_package = LaunchConfiguration("gpio_config_package")
    gpio_config_path = LaunchConfiguration("gpio_config_path")
    use_mock = LaunchConfiguration("use_mock")
    motion_control = LaunchConfiguration("motion_control")
    initial_controller = LaunchConfiguration("initial_controller")
    encoding = LaunchConfiguration("encoding")
    description_file = LaunchConfiguration("description_file")
    srdf_file = LaunchConfiguration("srdf_file")
    # IK solver of move_group (config/kinematics.yaml); RViz only gets its name
    kinematics_file = "config/kinematics.yaml"
    kinematics_solver = "kdl_kinematics_plugin/KDLKinematicsPlugin"

    nodes_to_launch = []

    # Conditionally include the appropriate control launch file
    include_fanuc_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare(moveit_config_name),
                    "launch",
                    "fanuc_physical_control.launch.py",
                ]
            ),
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_series": robot_series,
            "robot_ip": robot_ip,
            "gpio_config_package": gpio_config_package,
            "gpio_config_path": gpio_config_path,
            "ros2_control_config": ros2_control_config,
            "launch_rviz": "false",
            "use_mock": use_mock,
            "motion_control": motion_control,
            "inital_contoller": initial_controller,
            "encoding": encoding,
            "description_file": description_file,
            "box_present": LaunchConfiguration("box_present"),
        }.items(),
        condition=UnlessCondition(use_mock),
    )
    nodes_to_launch.append(include_fanuc_control)

    include_fanuc_mock_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare(moveit_config_name),
                    "launch",
                    "fanuc_mock_control.launch.py",
                ]
            ),
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_series": robot_series,
            "gpio_config_package": gpio_config_package,
            "gpio_config_path": gpio_config_path,
            "ros2_control_config": ros2_control_config,
            "launch_rviz": "false",
            "description_file": description_file,
            "box_present": LaunchConfiguration("box_present"),
        }.items(),
        condition=IfCondition(use_mock),
    )
    nodes_to_launch.append(include_fanuc_mock_control)

    description_arguments = {
        "box_present": LaunchConfiguration("box_present").perform(context),
        "robot_ip": robot_ip.perform(context),
        "robot_model": robot_model.perform(context),
        "robot_series": robot_series.perform(context),
        "use_mock": use_mock.perform(context),
        "gpio_configuration": PathJoinSubstitution(
            [FindPackageShare(gpio_config_package), gpio_config_path]
        ),
        "motion_control": motion_control.perform(context),
        "encoding": encoding.perform(context),
    }

    urdf_full_path = description_file.perform(context) or os.path.join(
        get_package_share_directory("fanuc_hardware_interface"),
        "robot",
        "6dof_robot.urdf.xacro",
    )
    srdf_path = srdf_file.perform(context) or f"config/{robot_model.perform(context)}.srdf"

    moveit_config = (
        MoveItConfigsBuilder(
            robot_model.perform(context),
            package_name=moveit_config_name.perform(context),
        )
        .robot_description(file_path=urdf_full_path, mappings=description_arguments)
        .robot_description_semantic(
            file_path=srdf_path
        )
        .robot_description_kinematics(file_path=kinematics_file)
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Start the actual move_group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="log",
        parameters=[moveit_config.to_dict()],
    )
    nodes_to_launch.append(move_group_node)

    rviz_file = PathJoinSubstitution(
        [FindPackageShare(moveit_config_name), "rviz", "view_robot.rviz"]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            {"robot_description_kinematics.manipulator.kinematics_solver": kinematics_solver},
        ],
        arguments=["--display-config", rviz_file],
    )
    nodes_to_launch.append(rviz_node)

    return nodes_to_launch


def generate_launch_description():
    """Declare the launch arguments and defer the setup to
    ``launch_setup``.

    """
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_model",
            description="The robot model (required).",
        ),
        DeclareLaunchArgument(
            "robot_series",
            description="The robot model (required).",
        ),
        DeclareLaunchArgument(
            "moveit_config",
            description="The package name for moveit config (required).",
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="192.168.1.100",
            description="The robot's IP address.",
        ),
        DeclareLaunchArgument(
            "ros2_control_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fanuc_hardware_interface"),
                    "config",
                    "example_ros2_controllers.yaml",
                ]
            ),
            description="ROS 2 control configuration file the controllers.",
        ),
        DeclareLaunchArgument(
            "gpio_config_package",
            default_value="fanuc_hardware_interface",
            description="The package name where gpio_configuration file exists",
        ),
        DeclareLaunchArgument(
            "gpio_config_path",
            default_value="config/example_gpio_config_small.yaml",
            description="The gpio_configuration file path in gpio_config_package",
        ),
        DeclareLaunchArgument(
            "use_mock",
            default_value="false",
            description="Whether to use a mock hardware interface.",
        ),
        DeclareLaunchArgument(
            "motion_control",
            default_value="1",
            description="Initial motion control state.",
        ),
        DeclareLaunchArgument(
            "initial_controller",
            description="The controller to activate initially",
            default_value="joint_trajectory_controller",
            choices=[
                "joint_trajectory_controller",
                "fanuc_rmi_controller",
                "none",
            ],
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="",
            description="Robot URDF/xacro (absolute path). Empty = fanuc_hardware_interface/robot/6dof_robot.urdf.xacro.",
        ),
        DeclareLaunchArgument(
            "srdf_file",
            default_value="",
            description="SRDF (absolute path or relative to the moveit_config package). Empty = config/<robot_model>.srdf.",
        ),
        DeclareLaunchArgument(
            "box_present",
            default_value="false",
            choices=["true", "false"],
            description="true: cell model with the box on the table.",
        ),
        DeclareLaunchArgument(
            "encoding",
            default_value="UTF-8",
            description="The robot controller's encoding. When the controller is R-30iB plus series and the language is Japanese, set this to SHIFT-JIS.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
