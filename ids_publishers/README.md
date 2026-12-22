# ids_publishers

| Script | Camera(s) | Topic |
|---|---|---|
| `ids_2d_target_pub.py` | stationary IDS RGB cameras (shared memory, `ids_shm`) | `/target_point_2d` |
| `ids_3d_target_pub.py` | IDS Nion 3D camera on the flange | `/target_point_3d` |

`lib/` holds the RTMDet / RTMPose ONNX
wrappers and the image / projection helpers both scripts use (see `lib/__init__.py`). Code and calibration (`../camera_calibration/`) are in this repo (the models and their `.json` configs in `models/`
stay local), and the
Python environment is the uv project of the repo root (`../pyproject.toml`, `../uv.lock`, one `.venv/` for all
scripts of the repo): nothing outside `NeuroStun` is
used except ROS 2 (`rclpy`, `custom_msgs`) and the system installs (IDS peak SDK, `/opt/ids_shm` wheel, CUDA driver).

Once after cloning (creates `.venv/`, git-ignored):

```bash
cd ~/NeuroStun && uv sync
```

## ids_2d_target_pub.py

RTMDet + RTMPose on every RGB camera, the camera with the most centred neck keypoint is used, the pixel is
projected onto the plane `--plane-height` above the ArUco marker and transformed to `wbase`. The default comes
from `config.yaml`: table height + target height - marker height (`table.height` + `detection.target_height` -
`cameras.ceiling_2d.marker_height`, 0.640 + 0.22 - 0.955 = -0.095 m), i.e. the plane lies at the neck of the pig. The
marker frame of the calibration does not move with the table.
The calibration (intrinsics, marker poses, marker -> `wbase`) is read from `ceiling_2d/` of the calibration folder
(`paths.calibration`, default `../camera_calibration/`).
Start:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_fanuc/install/setup.bash
uv run --project ~/NeuroStun python ~/NeuroStun/ids_publishers/ids_2d_target_pub.py --device cuda --debug --gui --gui-rotate -90 90
```

The models in `models/` are the default. `--gui` shows the inference of every camera (box, keypoints, selected camera framed red, published point at the
bottom); `q` or `Esc` in the window stops the script. `--gui-rotate -90 90` turns the images in the window (and in
`--record-gui`) of cam 0 by -90 deg and of cam 1 by 90 deg (positive = counter-clockwise; default
`cameras.ceiling_2d.gui_rotate_deg` of `config.yaml`); only the
display, inference and transformation use the original images.
`--record-raw [DIR]` saves every frame of every camera clean, exactly as the models get it, with the predictions, as
the 3D publisher does: one folder per camera, `DIR/raw_2d_cam<idx>_<date>_<time>/` with `images/`,
`predictions.jsonl` (all detections, keypoints of the best one, whether this camera's point was published or why
not: no detection, keypoint below `--conf-thr`, another camera more centred) and `predictions_coco.json` (pre-labels);
default DIR `~/NeuroStun/debug/logs`.

Details, dependencies and troubleshooting: docstring at the top of `ids_2d_target_pub.py`.

## ids_3d_target_pub.py

`ids_3d_target_pub.py` publishes the piglet's neck point from the **3D camera on the flange** (IDS Nion,
serial number in `config.yaml`, `cameras.flange_3d.serial`) to `/target_point_3d`. It replaces the fixed `--plane-height` of the RGB pipeline with the measured depth.

Per frame:

1. intensity + depth of the camera from shared memory (`ids_shm`; its producer service owns the camera), both
   undistorted with the camera's factory calibration (also from `ids_shm`), so pixel (u, v) is the same point in both
2. RTMDet + RTMPose (the same ONNX models as for the RGB cameras) on the intensity image -> neck keypoint (u, v)
3. depth = **mean of the valid depth pixels within 3 px** (`--radius`) around (u, v); invalid pixels and values
   outside 50–750 mm are left out, fewer than 5 valid (`--min-pixels`) -> frame skipped
4. (u, v) + depth -> 3D point in `camera_optical` (pinhole, camera matrix of the factory calibration)
5. -> `wbase` with TF (`wbase <- camera_optical` at the frame time = robot pose + hand-eye calibration) and published
   as `custom_msgs/TargetPoints` (`neck` / `neck_valid`, plus `nose` / `nose_valid` of the same detection; the 3D publisher also `left_ear` / `right_ear` with `*_valid` and `hand_detected` / `gripper_detected`; m, frame `wbase`)
   -> `ruckig/follow_target.py`

## Models: your own, your responsibility

NeuroStun contains no model weights and no code for labelling images or training models. Train both models
yourself, with labelled images from your own cell (your cameras, lighting, background and animals or targets), for
example with [MMDetection (RTMDet)](https://github.com/open-mmlab/mmdetection/tree/main/configs/rtmdet) and
[MMPose (RTMPose)](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose), and export them to ONNX;
NeuroStun only runs them. The robot moves to wherever the models say the target is: a wrong detection or keypoint
moves the robot to a wrong position. Check the predictions of your models in your cell (`--gui --debug`) before the
robot follows them. To the extent permitted by applicable law, Tönnies AI Solutions GmbH accepts no responsibility
for wrong model predictions or for anything that results from them (Apache License 2.0, sections 7 and 8).

What the runners in `lib/` expect from the exported ONNX files (no PyTorch or MMDeploy at run time):

- **Detector (RTMDet):** outputs `boxes` `[1, N, 4]` (x1, y1, x2, y2 in input pixels) and `scores` `[1, N, C]`
  (sigmoid), **no NMS in the graph** (the runner does it).
- **Pose model (RTMPose):** the raw SimCC outputs `simcc_x` `[1, K, W·r]` and `simcc_y` `[1, K, H·r]`, not decoded
  coordinates.
- Next to each model a JSON with the same name (or `--det-config` / `--pose-config`), all keys optional:
  `input_size_wh`, `mean`, `std`, `input_color`; detector: `classes`, `recommended_score_threshold`,
  `nms_iou_threshold`; pose model: `simcc_split_ratio` (r, default 2.0), `bbox_padding`, `keypoint_names`,
  `num_keypoints`, `skeleton`. The keypoint names select `--keypoint` (e.g. `neck`, `nose`).

## Setup

On the PC with the cameras and the models (it runs both publishers):

- the `ids_shm` producer service of the 3D camera running (`systemctl status ids_shm_cam<idx>`, idx = its line in
  `/etc/ids-shm/cameras.csv`); it sets user set, exposure and confidence threshold
- `uv sync` in `~/NeuroStun` done once (Python 3.12 system interpreter, `/opt/ids_shm/ids_shm-1.0.12-py3-none-any.whl` present)
- **the same `ids_shm` version in NeuroStun as in the producer services**: the services run the one in
  `/opt/ids_shm/venv` (`ls /opt/ids_shm/venv/lib/python3.12/site-packages/ | grep ids_shm`), NeuroStun the one in
  `pyproject.toml`. With different versions the publishers start but receive no frame: black window, empty
  `raw_*` folders, nothing published (17.12.2026: the services on 1.0.12, NeuroStun on 1.0.11). After an update of
  the services: set the same wheel in `pyproject.toml`, then `uv lock && uv sync`
- ROS 2 Jazzy + the workspace with `custom_msgs` sourced
- copy this folder (and `camera_calibration/`) there, e.g. the whole `NeuroStun` repo to `~/NeuroStun`

Copy and build `env_packages` (once, and again after every change in `env_packages/`):

```bash
cd ~/ws_fanuc/src && rm -rf fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config custom_msgs
cp -r ~/NeuroStun/env_packages/* ~/ws_fanuc/src/
cd ~/ws_fanuc && source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config custom_msgs
```

Both scripts run with the uv environment of the repo root (`rclpy` and `custom_msgs` come from the sourced ROS
environment):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash     # custom_msgs
uv run --project ~/NeuroStun \
  python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --help
```

`rclpy` from ROS Jazzy needs **Python 3.12**, so the uv environment uses the system Python 3.12.

## Run

Terminal 1 – robot with the camera MoveIt config (gives TF `wbase -> camera_optical`):

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py motion_control:=0   # watch only
```

Terminal 2 – the publisher (stop other programs reading the 3D camera first, e.g. `tools/capture_3d_frames.py`):

```bash
uv run --project ~/NeuroStun \
  python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --device cuda --debug --gui
```

Without the robot / TF: add `--frame camera_optical`, the point is then published in the camera frame (z = distance
along the optical axis).

`--gui` window: the intensity image with the head box (green, `piglet_head` + score), the hand and gripper boxes (thin, hand cyan, gripper light grey, with score: detected but never followed), all keypoints with name and score (filled =
above `--conf-thr`, hollow = below), the target keypoint (red cross + ring) and the published point or why the frame
was skipped. `q` closes it and stops the script. Needs a display (not over plain SSH).

Terminal 3 – check:

```bash
ros2 topic echo /target_point_3d --field point
```

Piglet neck 22 cm above the table: `x ≈ 0.828` (wbase x points down, table at x 1.048).

Then e.g. `uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py` in another terminal (see `ruckig/README.md`).

## Which points the robot follows

This script publishes on `/target_point_3d`, the RGB pipeline (`ids_2d_target_pub.py`) on `/target_point_2d`.
`follow_target.py` always listens to both topics: it follows the 2D points, fresh 3D points take priority, and after
`--three-d-timeout` s without a 3D point it goes back to 2D.

| What you want | this script | `follow_target.py` |
|---|---|---|
| robot follows the **3D** camera (2D when the piglet leaves its image) | default (`/target_point_3d`) | default |
| robot follows only the **RGB** cameras, 3D only watched | `--topic` with another topic, e.g. `/target_point_3d_watch` | default |
| only watch, robot does not move | any | not started |

To only watch the 3D inference, without a follower:

```bash
uv run --project ~/NeuroStun \
  python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --gui --debug
```

`follow_target.py` only moves when it gets points; if it is not started, nothing moves.

## Follow the piglet with the 3D camera (real robot)

Only on the real robot: in the simulation the camera image is real but the robot is not, TF would put the camera
where it physically is not. First run this script alone with the robot in `motion_control:=0` and check the points
(`ros2 topic echo /target_point_3d --field point`, neck 18 cm above the table: `x ≈ 0.828`). Then:

```bash
# terminal 1 – robot + camera MoveIt config (TF wbase -> camera_optical)
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py

# terminal 2 – 3D inference with window
uv run --project ~/NeuroStun \
  python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --device cuda --gui --debug

# terminal 3 – follow, slow first (optional --offset 0 -100 for the side view)
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1
```

The piglet must be in the image at the start: the robot only moves when a point arrives, and stops at the last point
when the piglet leaves the image. Ctrl+C in terminal 3 brakes the robot. Camera PC and robot PC different: same
`ROS_DOMAIN_ID` on both.

## Options

| Option | Default | |
|---|---|---|
| `-r`, `--radius` | 3 | px, depth averaged within this radius around the keypoint |
| `--min-pixels` | 5 | min valid depth pixels within the radius, else skip |
| `--depth-min` / `--depth-max` | 50 / 750 | mm, valid depth range (50 so the neck is still measured with the camera 10 cm above it) |
| `--depth-offset` | from `../camera_calibration/flange_3d/depth_offset.yaml` | mm, added to every depth value (see below) |
| `--frame` | wbase | `wbase` (TF) or `camera_optical` (raw camera point, no TF) |
| `-k`, `--keypoint` | neck | keypoint name or index |
| `--det-thr` | 0.5 (`detection.min_scores_3d`) | min detector score (piglet models: the head scores ~0.94; 0.4, then 0.7 and 0.6 before) |
| `--conf-thr` | 0.5 (`detection.min_scores_3d`) | min keypoint score of the neck (and of the nose for `TargetPoints.nose`); piglet models: neck median 0.85 (0.4, then 0.7 and 0.6 before; 0.7 lost the neck too often near the image edge while following fast) |
| `-d`, `--device` | cuda | `auto`, `cuda`, `tensorrt`, `cpu` |
| `--serial` | `cameras.flange_3d.serial` in `config.yaml` | camera, looked up in the `ids_shm` camera register |
| `--gui` | off | window: intensity image + inference (box, all keypoints, depth circle), fps, published point |
| `--debug` | off | detection, keypoint score, inference time per frame |
| `--record-raw [DIR]` | off | save every frame clean, exactly as the models get it (JPEG), with the predictions (`predictions.jsonl`: all detections, keypoints of the best one, what was published; `predictions_coco.json`: COCO keypoints, category `piglet_head`, keypoints right_ear, left_ear, nose, neck) into `DIR/raw_3d_<date>_<time>/` (default DIR `~/NeuroStun/debug/logs`). ~100 KB per frame (30 fps), ~1.8 GB per 10 min. Unlike `--record-gui`, the images are clean (no boxes or texts drawn in) |

## To check on the real camera

- **Depth = range, not Z (checked 22.12.2026):** the camera gives the distance along each pixel's ray (component
  "Range", `Scan3dOutputMode` UncalibratedC, the only mode it offers); `ShmCamera` converts it to Z. Taken as Z
  before, the neck read up to ~70 mm too low at the image edge (piglet and ArUco marker measurements). With the
  conversion the depth offset is 0 (`depth_offset.yaml`); a residual of about ±5 mm between the left and right of
  the image remains (ArUco marker), still to check.
- **Models on the IR intensity image:** they were trained on RGB images; check with `--gui --debug` that the box
  and the neck are found.
