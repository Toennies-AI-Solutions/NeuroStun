# Getting started

Back to the [project overview](../README.md).

This guide takes you from a fresh PC to a robot following a target, step by step. Steps 1–5 need no robot and no
camera: at the end of step 5 the follower runs in simulation and follows a test target. Steps 6–9 bring in your
cell, the cameras and the real robot.

Two things in this repository are made for **our** cell and must be adapted to yours before the real robot moves:

| | How | Step |
|---|---|---|
| **The cell model** (robot mounting, table, frame, ceiling, camera holder): MoveIt checks every move of the follower against it for collisions | **by hand**: measure your cell and change the values; there is no script for this | [6](#6-set-up-your-cell) |
| **The camera calibration** (where the 3D camera sits on the flange, depth offset, 2D cameras) | with the calibration scripts of this repository; the YAML files in `camera_calibration/` are shipped as templates (2D: placeholders) and example values (3D: those of the shipped cell model) | [8](#8-cameras-and-calibration) |

## What you need

| | Needed for | |
|---|---|---|
| PC with **Ubuntu 24.04** | everything | ROS 2 Jazzy and the system Python 3.12 |
| NVIDIA GPU + driver | the camera publishers (recommended) | without it the models run on the CPU (`--device cpu`), more slowly |
| FANUC **LR Mate 200iD** | the real robot | the inverse kinematics is made for this robot |
| FANUC controller options **J519 + R912**, or **S636** | the real robot | paid options from FANUC, see [Third-party software](../README.md#third-party-software) |
| **IDS Nion** 3D camera on the flange | 3D following | with camera holder; the cell model has one (`env_packages/`) |
| **IDS GV-51FxCP-C** 2D cameras on the ceiling (optional) | finding the target anywhere in the cell | |
| `ids_shm` (Tönnies AI, in development, not yet public) | all cameras: shared-memory access to their images | both publishers, the 2D calibration and the 3D tools read the images through it |

### Not available yet

Two parts are not public yet:

| Missing | Needed for | Status |
|---|---|---|
| **`ids_shm`** | `uv sync` (step 4) and everything that reads camera images | will be published as open source; until then `uv sync` needs its wheel in `/opt/ids_shm/` |
| **Trained models** (`ids_publishers/models/*.onnx`) | both camera publishers | not published; train your own (step 7) |

## 1. ROS 2 Jazzy and tools

Install ROS 2 Jazzy (desktop) as described in the
[ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:

```bash
sudo apt install ros-jazzy-desktop ros-dev-tools git
curl -LsSf https://astral.sh/uv/install.sh | sh        # uv, the Python environment manager
```

## 2. Clone NeuroStun

The commands in all guides assume the repository in `~/NeuroStun`:

```bash
git clone <repository-url> ~/NeuroStun
```

## 3. Build the ROS workspace

The FANUC ROS 2 driver, the robot description and the cell packages of this repository (`env_packages/`: cell
model, MoveIt configuration, `custom_msgs`) are built into one colcon workspace, `~/ws_fanuc`. Tested with
`fanuc_driver` v2.4.0 and `fanuc_description` v2.3.0:

```bash
mkdir -p ~/ws_fanuc/src && cd ~/ws_fanuc/src
git clone --recurse-submodules -b v2.4.0 https://github.com/FANUC-CORPORATION/fanuc_driver.git
git clone -b v2.3.0 https://github.com/FANUC-CORPORATION/fanuc_description.git
cp -r ~/NeuroStun/env_packages/* .

cd ~/ws_fanuc
sudo rosdep init       
rosdep update
rosdep install --from-paths src --ignore-src -y
source /opt/ros/jazzy/setup.bash
colcon build
```

After every change in `~/NeuroStun/env_packages/`, copy the packages again and rebuild them (commands in
[env_packages/fanuc_lrmate200id_camera_wall_moveit_config/README.md](../env_packages/fanuc_lrmate200id_camera_wall_moveit_config/README.md)).

If your workspace is somewhere else, set `paths.ros_workspace` in `config.yaml`.

## 4. Python environment

All scripts share one uv environment in the repository root (`pyproject.toml`, `uv.lock`). `rclpy` and the ROS
messages come from the sourced ROS installation, not from uv.

```bash
cd ~/NeuroStun
uv sync
```

This also installs CUDA and cuDNN for ONNX Runtime and, as dependencies of `ids_shm`, the IDS peak Python packages
(all from PyPI). Please read the
license terms of these proprietary packages first: [Third-party software](../README.md#third-party-software).

## 5. First run: simulation with a test target

No robot, no camera, no models. Two terminals; in **each** first:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
```

Terminal 1, the simulated robot with MoveIt and RViz:

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py use_mock:=true
```

Terminal 2, the follower with a test target that moves on a circle (300 mm radius, 10 s per turn):

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target.py --test-circle 300 --speed 0.5
```

In RViz the simulated robot follows the circle with the camera. Stop with Ctrl+C in terminal 2.

The offline tests (inverse kinematics, follower, Kalman filter) also need no robot (ROS sourced as above):

```bash
cd ~/NeuroStun
uv run --project ~/NeuroStun python -m unittest discover -s tests -v
```

## 6. Set up your cell

### 6.1 `config.yaml`

All settings of the cell are in [`config.yaml`](../config.yaml) in the repository root. The scripts, `follow.sh`,
the MoveIt launch file and the robot model read them. Enter the values of your cell:

| Section | What to enter |
|---|---|
| `paths` | your ROS workspace (if not `~/ws_fanuc`) |
| `robot` | IP address of the robot controller; pose of the robot base in the cell (`mount_xyz`, `mount_rpy_deg`) |
| `table` | height and size of the table the target moves on |
| `cameras.register` | camera list of `ids_shm` |
| `cameras.flange_3d` | serial number of your 3D camera (shown in IDS peak Cockpit) |
| `cameras.ceiling_2d` | height of the floor marker, positions of the 2D cameras |
| `detection` | your model files, keypoint names, height of the target keypoint above the table |

Restart MoveIt after a change of `robot`, `table` or the 2D camera positions: the robot model is built when it
starts. To keep your settings in another file, set the environment variable `NEUROSTUN_CONFIG` to its path.

### 6.2 The cell model for the collision check (by hand)

Before the follower sends a trajectory, it checks it for collisions with MoveIt (`/check_state_validity`); a point
whose path would collide is skipped. MoveIt knows the cell only from the robot model in `env_packages/` (URDF and
SRDF). **That model describes our cell. Measure your own cell and change the values yourself: no script does this
for you.** A part that is missing from the model, or modelled too small or in the wrong place, is not protected.

Check every line of this table against your cell (values in m unless noted; "world" = floor centre of the portal
frame, z up):

| What | Where | Our cell |
|---|---|---|
| Robot base (mounting plate) | `config.yaml`: `robot.mount_xyz`, `robot.mount_rpy_deg` | `[0, 0.124, 1.688]`, `[90, 90, 180]` deg: robot on a wall bracket under the cross beam |
| Table | `config.yaml`: `table.height`, `table.size`, `table.safety_margin` | surface 0.640 above the floor, 2.3 x 2.0, centred at world x 0, y 0; collision layer 0.02 on top |
| 2D ceiling cameras | `config.yaml`: `cameras.ceiling_2d.positions` | one 8 x 8 x 10 cm collision box per camera at its lens position |
| Portal frame: feet, posts, cross beam, struts | [`wall_mount_macro.xacro`](../env_packages/fanuc_lrmate200id_camera_wall_description/urdf/wall_mount_macro.xacro): collision boxes of link `portal_frame` | posts 0.200 x 0.308 x 1.684, cross beam 2.300 x 0.254 x 0.104 |
| Wall bracket of the robot | `wall_mount_macro.xacro`: link `wall_bracket` | box 0.308 x 0.244 x 0.160 |
| Ceiling | `wall_mount_macro.xacro`: link `upper_ceiling` (always on); `lower_ceiling` (only with `lower_ceiling:=true`) | underside of the upper ceiling at z 2.073 |
| Whole frame shifted in z, robot turned on its plate | arguments `frame_z`, `mount_roll` in [`config/lrmate200id_wall_camera.urdf.xacro`](../env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/lrmate200id_wall_camera.urdf.xacro) | both 0 (as in the CAD) |
| Camera holder, 3D camera, gripper and laser on the flange | [`camera_90_macro.xacro`](../env_packages/fanuc_lrmate200id_camera_wall_description/urdf/camera_90_macro.xacro): `rotation`, `holder_xyz` / `holder_size` (one collision box around holder, cable and camera), `housing_*`, `gripper_*`, `laser_xyz` and the meshes in `meshes/visual/` | our holder; replace it with a model of yours |
| Where the camera sits on the flange | `camera_90_macro.xacro`: `optical_xyz`, `optical_rpy` | from the hand-eye calibration (step 8.1) |
| Collision pairs that are switched off | [`config/lrmate200id_wall_camera.srdf`](../env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/lrmate200id_wall_camera.srdf) (`disable_collisions`) | only pairs that can never touch in our cell; if you add, move or rename parts, check that no pair that can touch in your cell is switched off |
| Joint limits | [`config/joint_limits.yaml`](../env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/joint_limits.yaml) | read from our controller; compare with yours |

The inverse kinematics (`kinematics/inverse_kinematics_wall.py`) reads the robot base and the table height from
`config.yaml` as well. The code is tested with the robot hanging on a wall bracket like ours.

After a change:

1. Copy the packages to the workspace and rebuild them (step 3), then restart MoveIt.
2. Look at the model in RViz (MoveIt launch, `use_mock:=true`): in the `MotionPlanning` display, under
   `Scene Robot`, switch on `Show Robot Collision`, and compare every collision body with the real cell.
3. In the simulation, move the robot towards the table, the frame and the ceiling: MoveIt must report a collision
   before the model touches them.
4. When the follower starts, it compares the model with `hand_eye_result.yaml` and `config.yaml` and refuses to
   run if they disagree (camera position, robot base, table height): then one of them was not updated.

## 7. Detection models

Each publisher runs two ONNX models on every image, with its own pair per camera type (2D: RGB ceiling cameras,
3D: IR intensity image of the flange camera):

- a **detector** (RTMDet-s) that finds the animal's head (class `piglet_head`); the 3D detector also finds `hand` and
  `gripper`. Only boxes of `detection.target_class` are followed;
- a **keypoint model** (RTMPose-l) with 4 keypoints: `right_ear`, `left_ear`, `nose`, `neck`. The robot follows the
  neck; the nose gives the orientation.

Put the `.onnx` files into `ids_publishers/models/` and enter their paths in `config.yaml` (`detection`:
`detector_2d`, `keypoints_2d`, `detector_3d`, `keypoints_3d`). Each model
needs a `.json` file with the same name next to it: input size, layout, colour order, normalisation (`mean`, `std`),
class names (RTMDet) or keypoint names (RTMPose). The keys that are read are in
`ids_publishers/lib/onnx_rtmdet_model.py` and `onnx_rtmpose_model.py`.

**Your models, your responsibility.** NeuroStun contains no model weights and no code for labelling images or training models. Train both models
yourself, with labelled images from your own cell (your cameras, lighting, background and animals or targets), for
example with [MMDetection (RTMDet)](https://github.com/open-mmlab/mmdetection/tree/main/configs/rtmdet) and
[MMPose (RTMPose)](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose), and export them to ONNX;
NeuroStun only runs them. The robot moves to wherever the models say the target is: a wrong detection or keypoint
moves the robot to a wrong position. Check the predictions of your models in your cell (`--gui --debug`) before the
robot follows them. To the extent permitted by applicable law, Tönnies AI Solutions GmbH accepts no responsibility
for wrong model predictions or for anything that results from them (Apache License 2.0, sections 7 and 8).

Details of the publishers: [ids_publishers/README.md](../ids_publishers/README.md).

## 8. Cameras and calibration

Install the [IDS peak SDK](https://en.ids-imaging.com/download-peak.html) (the camera runtime that `ids_shm` uses)
and check in IDS peak Cockpit that the cameras are found. Both calibrations use a printed ArUco marker (`DICT_6X6_250`, id 23); measure its black square
edge to edge. The 3D scripts (`hand_eye_calib.py`, `depth_offset_check.py`) take it in mm, the 2D scripts
(`calib_2d_marker_pose.py`, `calib_2d_robot_base.py`) in m (default 0.268). The calibration files are in `camera_calibration/` (folder
`paths.calibration` in `config.yaml`); all details and options in
[camera_calibration/README.md](../camera_calibration/README.md).

### 8.1 3D camera on the flange

The 3D camera measures depth itself. It needs to know where it sits on the flange, so its points can be turned into
robot coordinates.

The intrinsics need no step: `ids_shm` reads the factory calibration from the camera.

The shipped `flange_3d/hand_eye_result.yaml` and `depth_offset.yaml` hold example values of the reference cell,
consistent with the shipped cell model, so the simulation (step 5) and the tests run without a calibration. They
are not the values of your camera: do both steps before the real robot follows the 3D points.

1. **Hand-eye calibration** (where the camera sits on the flange): fix the marker in the cell. From 10 or more
   clearly different robot poses, save an image of the marker
   ([`tools/capture_3d_frames.py`](../tools/capture_3d_frames.py) `--out camera_calibration/scripts/images`, which
   also writes the camera matrix there as `intrinsics.yaml`) and the robot pose (teach pendant or
   [`tools/actual_position.py`](../tools/actual_position.py)). Then run
   [`scripts/hand_eye_calib.py`](../camera_calibration/scripts/hand_eye_calib.py), which writes
   `flange_3d/hand_eye_result.yaml` (the inverse kinematics reads it from there). It needs OpenCV 4 (OpenCV 5 of the repo environment has no
   `cv2.calibrateHandEye`), so it runs in its own environment, made once with
   `uv venv ~/venvs/handeye && uv pip install -p ~/venvs/handeye "opencv-contrib-python<5" scipy pyyaml numpy`
   and started with `~/venvs/handeye/bin/python`. **Copy the result by hand into
   the cell model** (`xyz_m` / `rpy_rad` into `optical_xyz` / `optical_rpy` of `camera_90_macro.xacro`, step 6.2)
   and rebuild it: the collision check and the follower use the model, and the follower refuses to start if the
   two differ.
   Steps and file names: [Calibrate](../camera_calibration/README.md#calibrate).
2. **Depth offset:** the camera's depth is off by a constant amount. Put the marker on the table, hold the camera
   above it at several heights and run [`tools/depth_offset_check.py`](../tools/depth_offset_check.py); enter the
   suggested value in `flange_3d/depth_offset.yaml`.
   Steps: [Depth offset](../camera_calibration/README.md#depth-offset).

### 8.2 2D cameras on the ceiling

The 2D cameras have no depth: a pixel becomes a viewing ray, which is cut with a plane at the target height above a
marker on the floor, and then turned into robot coordinates. All three files are keyed by camera serial number.
The shipped `ceiling_2d/*.yaml` are templates with placeholder entries (all values 0): each script writes the entry
of the calibrated camera and keeps the others; delete the placeholder entries afterwards. The 2D publisher stops at
the start while a camera of the register has no entry or a placeholder entry.

1. **Intrinsics** (`ceiling_2d/cam_intrinsics.yaml`): print a checkerboard and run
   [`scripts/calib_2d_intrinsics.py`](../camera_calibration/scripts/calib_2d_intrinsics.py)
   `--cam-idx 0 --board 9 6` (inner corners, here for 10 x 7 squares). Hold the board in front of the camera and
   press space for 15 or more views (all parts of the image, near and far, tilted), then c to calibrate. Repeat
   for every camera.
2. **Marker in each camera** (`ceiling_2d/marker_poses.yaml`): lay the marker flat in the view of the camera and run
   [`scripts/calib_2d_marker_pose.py`](../camera_calibration/scripts/calib_2d_marker_pose.py) `--cam-idx 0 --gui`;
   it averages the marker pose over 5 s. Repeat for every camera.
3. **Marker for the robot** (`ceiling_2d/robo_base_transformations.yaml`): leave the marker where it is, put a
   pointed tool on the flange and run
   [`scripts/calib_2d_robot_base.py`](../camera_calibration/scripts/calib_2d_robot_base.py)
   `--serial <serial> --tool-length <mm>`. Touch the 4 marker corners with the tip, pressing Enter at each; the
   script fits the marker -> robot transform and warns if a corner is more than 3 mm off.

Steps and corner order: [Calibrate the 2D cameras](../camera_calibration/README.md#calibrate-the-2d-cameras).

### 8.3 Check

Start the publishers with the robot standing still (MoveIt with `motion_control:=0`, the robot is only watched) and
hold the target under the cameras: the `--gui` windows show the detections, and the published points
(`ros2 topic echo /target_point_3d`, `/target_point_2d`) must match where the target is. The commands are in
[docs/RUNNING.md](RUNNING.md), terminals 2 and 3.

Without 2D cameras the follower follows the 3D points only; the target must then start in view of the 3D camera.

## 9. The real robot

1. Set up the controller as described in the
   [FANUC quick start](https://fanuc-corporation.github.io/fanuc_driver_doc/main/docs/quick_start/quick_start.html)
   (controller options, network, IP address = `robot.ip` in `config.yaml`).
2. Check the connection without motion: MoveIt with `motion_control:=0`, the robot in RViz must match the real one.
3. Make sure the cell model matches your cell (step 6.2) and the cameras are calibrated (step 8). The collision
   check only protects what is in the model.
4. Run as described in [docs/RUNNING.md](RUNNING.md): all parts at once with `~/NeuroStun/follow.sh start` (set
   `run.real: true` in `config.yaml`), stop with `~/NeuroStun/follow.sh stop`. Start slow (`--speed 0.1`).

**The robot moves on its own, without asking.** Before every start: controller in AUTO, alarms reset, teach pendant
off, payload set, nobody in the cell, someone at the e-stop.
