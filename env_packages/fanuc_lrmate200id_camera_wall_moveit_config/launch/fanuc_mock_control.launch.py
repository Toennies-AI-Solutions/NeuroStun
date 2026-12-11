# Modified from FANUC fanuc_driver v2.4.0,
# fanuc_hardware_interface/launch/fanuc_mock_control.launch.py (Apache-2.0);
# changed by Tönnies AI Solutions GmbH, 2026
# Changes:
# - the robot URDF/xacro is selectable via the "description_file"
#   argument (used for the LR Mate 200iD on the portal frame). Empty = FANUC default.
# - new "box_present" argument, passed to the xacro
# - with the cell description lrmate200id_wall_camera only joint_state_broadcaster
#   and joint_trajectory_controller are spawned
# - docstrings added
# SPDX-FileCopyrightText: 2025, FANUC America Corporation
# SPDX-FileCopyrightText: 2025, FANUC CORPORATION
#
# SPDX-License-Identifier: Apache-2.0

"""Start the FANUC mock hardware: ros2_control_node,
robot_state_publisher, slider GUI, optional RViz.

The robot description is expanded from ``description_file`` with
``use_mock:=true``; the controllers joint_state_broadcaster and
joint_trajectory_controller are spawned (plus the GPIO and force-sensor
controllers unless the cell description lrmate200id_wall_camera is
used).
Normally included by moveit_template.launch.py with ``use_mock:=true``.

  ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \\
      fanuc_mock_control.launch.py \\
      robot_model:=lrmate200id robot_series:=lrmate \\
      description_file:=<abs. path>/config/\\
lrmate200id_wall_camera.urdf.xacro
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    ExecuteProcess,
)
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    """Build the mock robot description and return the nodes and
    controller spawner processes.

    """
    robot_model = LaunchConfiguration("robot_model")
    robot_series = LaunchConfiguration("robot_series")
    ros2_control_config = LaunchConfiguration("ros2_control_config")
    launch_rviz = LaunchConfiguration("launch_rviz")
    namespace = LaunchConfiguration("namespace")
    prefix = LaunchConfiguration("prefix")
    child_link = LaunchConfiguration("child_link")
    origin_x = LaunchConfiguration("origin_x")
    origin_y = LaunchConfiguration("origin_y")
    origin_z = LaunchConfiguration("origin_z")
    origin_rr = LaunchConfiguration("origin_rr")
    origin_rp = LaunchConfiguration("origin_rp")
    origin_ry = LaunchConfiguration("origin_ry")

    description_file = LaunchConfiguration("description_file")
    robot_model_str = robot_model.perform(context)
    robot_series_str = robot_series.perform(context)
    namespace_str = namespace.perform(context)

    if description_file.perform(context) == "":
        if robot_series_str == "crx":
            urdf_xacro_file = robot_model_str + ".urdf.xacro"
        else:
            urdf_xacro_file = "6dof_robot.urdf.xacro"
        description_file = PathJoinSubstitution(
            [FindPackageShare("fanuc_hardware_interface"), "robot", urdf_xacro_file]
        )

    robot_description = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file,
            " ",
            "robot_ip:=1.1.1.1",
            " ",
            "use_mock:=true",
            " ",
            "robot_series:=",
            robot_series,
            " ",
            "robot_model:=",
            robot_model,
            " ",
            "prefix:=",
            prefix,
            " ",
            "child_link:=",
            child_link,
            " ",
            "origin_xyz:='",
            origin_x,
            " ",
            origin_y,
            " ",
            origin_z,
            "' ",
            "origin_rpy:='",
            origin_rr,
            " ",
            origin_rp,
            " ",
            origin_ry,
            "' ",
            "box_present:=",
            LaunchConfiguration("box_present"),
            " ",
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(value=robot_description, value_type=str)
    }

    ros_parameters = [
        robot_description,
        ParameterFile(ros2_control_config, allow_substs=True),
    ]
    nodes_to_launch = []
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=ros_parameters,
        namespace=namespace,
        output="both",
    )
    nodes_to_launch.append(control_node)

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        output="both",
        parameters=[robot_description],
    )
    nodes_to_launch.append(robot_state_pub_node)

    rviz_file = PathJoinSubstitution(
        [
            FindPackageShare(
                PythonExpression(['"fanuc_" + "', robot_series, '" + "_description"'])
            ),
            "rviz",
            PythonExpression(['"view_" + "', robot_series, '" + ".rviz"']),
        ]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        name="rviz2",
        output="both",
        arguments=["--display-config", rviz_file],
        condition=IfCondition(launch_rviz),
    )
    nodes_to_launch.append(rviz_node)

    slider_test_node = Node(
        package="slider_publisher",
        executable="slider_gui_node",
        name="slider_gui_node",
        namespace=namespace,
        output="both",
    )
    nodes_to_launch.append(slider_test_node)

    if namespace_str == "":
        controller_manager_name_argument = ""
    else:
        controller_manager_name_argument = (
            " -c /" + namespace_str + "/controller_manager"
        )

    controller_spawner_processes = [
        ExecuteProcess(
            cmd=[
                "ros2 run controller_manager spawner --controller-manager-timeout 180 joint_state_broadcaster",
                controller_manager_name_argument,
            ],
            shell=True,
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "ros2 run controller_manager spawner --controller-manager-timeout 180 joint_trajectory_controller",
                controller_manager_name_argument,
            ],
            shell=True,
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "ros2 run controller_manager spawner --controller-manager-timeout 180 fanuc_gpio_controller",
                controller_manager_name_argument,
            ],
            shell=True,
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "ros2 run controller_manager spawner --controller-manager-timeout 180 fanuc_force_sensor_broadcaster",
                controller_manager_name_argument,
            ],
            shell=True,
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "ros2 run controller_manager spawner --controller-manager-timeout 180 force_torque_sensor_broadcaster",
                controller_manager_name_argument,
            ],
            shell=True,
            output="screen",
        ),
    ]

    # Our cell mock (tracking_mock_ros2_control_macro.xacro) only has the six
    # joints plus Status/collaborative_speed_scaling + motion_possible. The GPIO
    # and force-sensor controllers need FANUC hardware interfaces it does not
    # provide; spawning them only produces "Failed to activate" errors. FANUC's
    # own mock (other description files) still gets all controllers.
    if "lrmate200id_wall_camera" in LaunchConfiguration("description_file").perform(context):
        controller_spawner_processes = controller_spawner_processes[:2]

    return nodes_to_launch + controller_spawner_processes


def generate_launch_description():
    """Declare the launch arguments and defer the setup to
    ``launch_setup``.

    """
    declared_arguments = [
        DeclareLaunchArgument(
            "box_present",
            default_value="false",
            choices=["true", "false"],
            description="true: cell model with the box on the table.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="",
            description="URDF/xacro of the robot. Empty = fanuc_hardware_interface's default.",
        ),
        DeclareLaunchArgument(
            "robot_model",
            description="The robot model (required).",
        ),
        DeclareLaunchArgument(
            "robot_series",
            default_value="crx",
            description='The robot series such as "crx" (required).',
        ),
        DeclareLaunchArgument(
            "ros2_control_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("fanuc_hardware_interface"),
                    "config",
                    "ros2_controllers.yaml",
                ]
            ),
            description="ROS 2 control configuration file the controllers.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Specify whether or not to open RVIZ.",
        ),
        DeclareLaunchArgument(
            "parent_link",
            default_value="world",
            description="Parent link name of the urdf",
        ),
        DeclareLaunchArgument(
            "child_link",
            default_value="end_effector",
            description="Child link name of the urdf",
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description="Namespace of the ROS 2 nodes",
        ),
        DeclareLaunchArgument(
            "prefix",
            default_value="",
            description="Name prefix of the robot",
        ),
        DeclareLaunchArgument(
            "origin_x",
            default_value="0",
            description="X transition from parent_link to base_link",
        ),
        DeclareLaunchArgument(
            "origin_y",
            default_value="0",
            description="Y transition from parent_link to base_link",
        ),
        DeclareLaunchArgument(
            "origin_z",
            default_value="0",
            description="Z transition from parent_link to base_link",
        ),
        DeclareLaunchArgument(
            "origin_rr",
            default_value="0",
            description="Roll rotation from parent_link to base_link",
        ),
        DeclareLaunchArgument(
            "origin_rp",
            default_value="0",
            description="Pitch rotation from parent_link to base_link",
        ),
        DeclareLaunchArgument(
            "origin_ry",
            default_value="0",
            description="Yaw rotation from parent_link to base_link",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
