# fanuc_lrmate200id_camera_wall_description

Robot model of our cell: the LR Mate 200iD in **wall mounting** on the bracket (`wall_bracket`) under the cross beam
of the portal frame, the table below it, and the camera holder with the 3D camera on the flange. URDF:
`urdf/lrmate200id_wall_camera.urdf.xacro`.

The values come from our CAD model of the cell, unless a part says otherwise:

| Part | From |
|---|---|
| Portal frame (`portal_frame`), wall bracket, mounting plate, ceiling (`lower_ceiling`, `upper_ceiling`) | `urdf/wall_mount_macro.xacro`; bracket mesh in `meshes/visual/`. Upper ceiling `upper_ceiling` always in, underside z 2.073 m (24 cm above the top edge of the robot base, measured); the lower block `lower_ceiling` only with `lower_ceiling:=true` |
| robot | `fanuc_lrmate_description` (`lrmate200id`), on `robot_mount` |
| table | `table_plane` (`urdf/table_macro.xacro`), a block from the floor to 0.640 m, 2.3 x 2.0 m (`table.height`, `table.size` in `config.yaml`); frame `table` = centre of the table surface |
| 2D cameras `rgb_camera_1`, `rgb_camera_2` | `floor_box` (`urdf/box_macro.xacro`): 8 x 8 x 10 cm keep-out boxes looking straight down, lens 2.00 m above the floor at x -0.35 / +0.35, y 0.40 (one over each half of the working area; together they see about 70 % of it, all of it only from about 2.40 m) |
| camera bars `camera_bar_1`, `camera_bar_2` | `floor_box` (`urdf/box_macro.xacro`): one bar per 2D camera, along y, 2 m long (y -1.0 .. 1.0), real 4 x 4 cm, modelled 5 x 5 cm; each camera hangs beside its bar (towards x = 0); bar 1 measured with the robot (centre x 0.345, underside 1.863 m above the floor), bar 2 mirrored; collision |
| camera holder + 3D camera | `urdf/camera_90_macro.xacro`: the camera hangs below the hinge, centred in front of the flange, looking along the flange axis (optical centre 185 mm in front of the flange), so turning the image is almost only J6. `camera_optical` from the hand-eye calibration ([`camera_calibration/`](../../camera_calibration/)). Upper U of the holder (mesh, `drehung` -59.21 deg = +30.79 - 90, assumed); camera housing hung on `camera_optical`; plate, cable boot and camera as one collision box (from the hinge sleeve to the camera front; the green cable loop is not modelled). **On** (`camera:=false` without it) |
| gripper | `urdf/camera_90_macro.xacro`, link `gripper` under `camera`: gripper v6 with the XL430 servo on the camera side opposite the laser, CAD `meshes/visual/gripper_v6_xl430.stl` (our CAD without the camera) as visual, three boxes as collision; placed by the camera in the same CAD, so it follows the calibration. Frame `gripper` = grasp point, the centre between the two jaw pads |
| laser | `urdf/camera_90_macro.xacro`, link `laser` under `camera`: small M12 laser in a printed block on the camera underside, beam along the viewing direction; boxes and cylinders, sizes **estimated** from photos (`laser_xyz`). Frame `laser` = laser front |

Robot, portal frame and bracket have the poses of our CAD model of the cell; the ceiling height is measured. The camera
is placed from the calibration.

## Meshes (STL)

The meshes in `meshes/visual/` are our own models. Tönnies AI Solutions GmbH created them from its own CAD models of
its lab cell:

| File | Part |
|---|---|
| `portal_frame_small_robot.stl` | portal frame the robot hangs on |
| `wall_bracket_small_robot.stl` | wall bracket of the robot under the cross beam |
| `camera_holder_top.stl` | upper part of the camera holder, with the hinge |
| `camera_3d.stl` | simplified housing of the 3D camera |
| `gripper_v6_xl430.stl` | gripper v6 with the XL430 servo (camera removed) |

They are simplified models for display and collision checking in **our** cell. They are not manufacturing drawings,
they are not exact, and they were not checked for any other cell, robot or purpose.

**No warranty, no liability.** Like the rest of this repository, our meshes are provided under the Apache License 2.0
"AS IS", without warranties or conditions of any kind (sections 7 and 8 of the license). To the extent permitted by
applicable law, Tönnies AI Solutions GmbH accepts no responsibility for damage to robots, equipment or persons, or for
any other loss, that results from using them, including collisions caused by a model that does not match your cell.
Check every part against your own cell before the robot moves ([Getting started, step
6.2](../../docs/GETTING_STARTED.md#62-the-cell-model-for-the-collision-check-by-hand)).

**The robot itself comes from FANUC.** The LR Mate 200iD model (URDF macro and meshes) is not in this repository:
it is FANUC's package `fanuc_lrmate_description` from
[fanuc_description](https://github.com/FANUC-CORPORATION/fanuc_description) (Apache-2.0, Copyright FANUC America
Corporation and FANUC CORPORATION). Clone it into your ROS workspace and build it with the cell packages (tested
with v2.3.0; all steps in [Getting started, step 3](../../docs/GETTING_STARTED.md#3-build-the-ros-workspace)):

```bash
cd ~/ws_fanuc/src && git clone -b v2.3.0 https://github.com/FANUC-CORPORATION/fanuc_description.git
```

## Copy and build

Once, and again after every change in `env_packages/`. The package needs no other package of this repo:

```bash
cd ~/ws_fanuc/src && rm -rf fanuc_lrmate200id_camera_wall_description
cp -r ~/NeuroStun/env_packages/* ~/ws_fanuc/src/
cd ~/ws_fanuc && source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select fanuc_lrmate200id_camera_wall_description
```

## Show in RViz

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
ros2 launch fanuc_lrmate200id_camera_wall_description view_lrmate200id_wall_camera.launch.py
```

Move the joints with the `joint_state_publisher_gui` sliders. The robot mounting (`robot.mount_xyz`,
`robot.mount_rpy_deg`), the table (`table.height`, `table.size`, `table.safety_margin`) and the 2D ceiling cameras
(`cameras.ceiling_2d.positions`) come from `config.yaml` in the repository root (other file: environment variable
`NEUROSTUN_CONFIG`). Arguments:

| Argument | Default | |
|---|---|---|
| `frame_z` | 0.0 | m, shifts the portal frame + robot in z (e.g. after measuring the robot height by touching the table) |
| `mount_roll` | 0.0 | rad, robot turned about the mounting plate axis |
| `table_x`, `table_y` | 0.0 | m, centre of the table |
| `table_margin` | `table.safety_margin` | m, collision layer on the table (0 = off) |
| `lower_ceiling` | false | `true`: also the lower ceiling block `lower_ceiling` (`upper_ceiling` is always in) |
| `camera` | false | `true`: with the camera holder and the 3D camera on the flange (`camera_tool`, `camera_optical`) |

## Frames

- `world`: floor centre of the portal frame, z up
- `robot_mount` / `base_link`: robot mounting face on the wall bracket; **base_link z points horizontally (+y of
  world)**, not up as with a robot standing on the floor
- `wbase` (FANUC WORLD of the controller): 330 mm along base_link z, i.e. also horizontal, at x 0, y 0.454, z 1.688 m
  in world
- `table`: centre of the table surface, z up (0.640 m above the floor)
- `rgb_camera_1`, `rgb_camera_2`, ...: centre of the underside (lens) of the 2D cameras, z up (one per entry of
  `cameras.ceiling_2d.positions`)
- `camera_bar_1`, `camera_bar_2`, ...: centre of the underside of the bar of each 2D camera, z up
- `fanuc_flange`: flange of the robot; `camera_tool`, `camera_optical` (not with `camera:=false`)

MoveIt config for this cell: `fanuc_lrmate200id_camera_wall_moveit_config` (camera always mounted there).
