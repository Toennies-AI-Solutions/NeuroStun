"""Show the cell (wall-mounted robot) with the camera holder and the 3D camera on the flange in RViz.

  ros2 launch fanuc_lrmate200id_camera_wall_description view_lrmate200id_wall_camera.launch.py
  ros2 launch fanuc_lrmate200id_camera_wall_description view_lrmate200id_wall_camera.launch.py frame_z:=-0.009
  ros2 launch fanuc_lrmate200id_camera_wall_description view_lrmate200id_wall_camera.launch.py lower_ceiling:=true
  ros2 launch fanuc_lrmate200id_camera_wall_description view_lrmate200id_wall_camera.launch.py camera:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PACKAGE = "fanuc_lrmate200id_camera_wall_description"


def generate_launch_description():
    """Expand the wall cell xacro (frame_z, mount_roll, table_x/y) and start joint_state_publisher_gui,
    robot_state_publisher and RViz.
    """
    robot_description = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                PathJoinSubstitution([FindPackageShare(PACKAGE), "urdf", "lrmate200id_wall_camera.urdf.xacro"]),
                " frame_z:=",
                LaunchConfiguration("frame_z"),
                " mount_roll:=",
                LaunchConfiguration("mount_roll"),
                " table_x:=",
                LaunchConfiguration("table_x"),
                " table_y:=",
                LaunchConfiguration("table_y"),
                " lower_ceiling:=",
                LaunchConfiguration("lower_ceiling"),
                " camera:=",
                LaunchConfiguration("camera"),
            ]
        ),
        value_type=str,
    )

    # RViz view of the cell, TF shows world, wbase, fanuc_flange, camera_tool, camera_optical (calibrated)
    rviz_config = PathJoinSubstitution([FindPackageShare(PACKAGE), "rviz", "view_lrmate200id_wall_camera.rviz"])

    return LaunchDescription(
        [
            DeclareLaunchArgument("frame_z", default_value="0.0",
                                  description="Shift of frame + robot in Z [m] (0 = CAD)."),
            DeclareLaunchArgument("mount_roll", default_value="0.0",
                                  description="Rotation of the robot about the axis of the mounting plate [rad] (0 = CAD)."),
            DeclareLaunchArgument("table_x", default_value="0.0", description="X position of the table centre [m]."),
            DeclareLaunchArgument("table_y", default_value="0.0", description="Y position of the table centre [m]."),
            DeclareLaunchArgument("lower_ceiling", default_value="false", choices=["true", "false"],
                                  description="true: with the lower ceiling (lower_ceiling; upper_ceiling is always there)."),
            DeclareLaunchArgument("camera", default_value="true", choices=["true", "false"],
                                  description="true: with the camera holder and the 3D camera on the flange."),
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="both",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(package="rviz2", executable="rviz2", name="rviz2", output="both", arguments=["--display-config", rviz_config]),
        ]
    )
