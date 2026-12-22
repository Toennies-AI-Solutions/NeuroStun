# fanuc_lrmate200id_camera_wall_moveit_config

MoveIt 2 configuration for our cell: the LR Mate 200iD in **wall mounting** on the bracket under the cross beam of
the portal frame, the table below it, and the 3D camera (IDS Nion) on the flange (**centred in front of the flange**,
looking along its axis, optical centre about 185 mm out). Controllers, joint limits, kinematics, mock and real-robot
launches build on FANUC's `fanuc_moveit_config` (see the change notices in the files); the cell model, the SRDF and
the start poses are ours.

The cell model and its meshes are our own simplified models of our lab cell, provided without warranty or liability:
see [Meshes (STL)](../fanuc_lrmate200id_camera_wall_description/README.md#meshes-stl). Check them against your
own cell before the robot moves.

**The robot itself comes from FANUC.** The LR Mate 200iD model (URDF macro and meshes) is not in this repository:
it is FANUC's package `fanuc_lrmate_description` from
[fanuc_description](https://github.com/FANUC-CORPORATION/fanuc_description) (Apache-2.0, Copyright FANUC America
Corporation and FANUC CORPORATION). Clone it into your ROS workspace and build it with the cell packages (tested
with v2.3.0; all steps in [Getting started, step 3](../../docs/GETTING_STARTED.md#3-build-the-ros-workspace)):

```bash
cd ~/ws_fanuc/src && git clone -b v2.3.0 https://github.com/FANUC-CORPORATION/fanuc_description.git
```

| File | |
|---|---|
| `config/lrmate200id_wall_camera.urdf.xacro` | cell from `fanuc_lrmate200id_camera_wall_description` (wall mount, table, camera 90 deg via `camera_90_macro.xacro`) + ros2_control |
| `config/lrmate200id_wall_camera.srdf` | group `manipulator`, start poses, collision pairs (see below) |
| `config/tracking_mock_ros2_control_macro.xacro` | simulation starts in `tracking_start_camera` |
| `launch/lrmate200id_camera_wall_moveit.launch.py` | entry point |

## Copy and build

Once, and again after every change in `env_packages/`:

```bash
cd ~/ws_fanuc/src && rm -rf fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config
cp -r ~/NeuroStun/env_packages/* ~/ws_fanuc/src/
cd ~/ws_fanuc && source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config
```

## Start

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py use_mock:=true      # simulation
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py motion_control:=0   # real robot, watch only
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py                     # real robot, ROS moves it
```

Real robot: controller in AUTO, all alarms reset, teach pendant OFF, payload set (camera + holder!); nobody in the
cell, someone at the e-stop. In the simulation `fanuc_force_sensor_broadcaster` and `force_torque_sensor_broadcaster`
fail to activate (no force sensor); `joint_state_broadcaster` and `joint_trajectory_controller` must be `active`
(`ros2 control list_controllers`).

## Start poses (SRDF)

| Name | Pose | Joint limit margin |
|---|---|---|
| `home` | all joints 0 | – |
| `tracking_start` | flange straight down, 1.24 m above the floor (560 mm above the table), world x 0, y 0.45 | 31 deg |
| `tracking_start_camera` | camera straight down, 300 mm above neck height (table + 180 mm), world x 0, y 0.60; **simulation starts here** | 20 deg |

Calculated with the wall IK (`kinematics/inverse_kinematics_wall.py`); all three checked
collision-free with MoveIt.

## Collision pairs

Measured with `ros2 run moveit_setup_assistant collisions_updater`, but only what can never collide is switched off:
fixed cell parts among each other, the robot base on the bracket, J1 (turns in place at the wall) against the cell, the two static 2D cameras
(`rgb_camera_1`, `rgb_camera_2`, lens 2.00 m high) and their bars (`camera_bar_1`, `camera_bar_2`) against the cell, the base and J1,
the upper arm against the table, robot-internal pairs as in FANUC's `lrmate200id.srdf`, and the camera parts that are rigid on J6.
The sampling result "never" for the arm against the cell is **not** used (random joint angles rarely point down; it
called J4..J6 and the camera against the table "never"). Checked: J2 against the portal frame and bracket, J2..J6 and the 3D camera against the 2D cameras and their bars, J3..J6 and the
camera against the portal frame, bracket, table (and ceiling), the camera against J1..J5.

## Not done yet / to check

- **Cable keep-out:** 50 mm on the 90 deg holder (it ends 10 mm in front of the flange face).
  With 100 mm it reached back to the wrist and MoveIt reported `J4_link-camera` for many image rotations. Check on the
  robot that the real cable is routed so it does not touch the wrist.
- **Portal frame position** not measured yet (`frame_z`, `mount_roll` = CAD values).
- `box_present` has no effect here; the upper ceiling (`upper_ceiling`, underside z 2.073 m, measured) is always in; the lower block `lower_ceiling` only with `lower_ceiling:=true`.
