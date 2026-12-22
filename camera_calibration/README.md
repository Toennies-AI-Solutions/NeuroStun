# camera_calibration

Calibration files of all cameras in the cell: the IDS 3D camera on the robot flange and the IDS 2D RGB cameras on the
ceiling, and the calibration scripts in `scripts/` (3D hand-eye: `hand_eye_calib.py`, 2D: `calib_2d_*.py`).

```
camera_calibration/
├── scripts/       calibration scripts (hand_eye_calib.py, calib_2d_intrinsics.py, calib_2d_marker_pose.py, calib_2d_robot_base.py)
│   └── images/    hand-eye images + poses + intrinsics.yaml (created when calibrating, not tracked)
├── flange_3d/     IDS Nion 3D camera on the flange
│   ├── hand_eye_result.yaml
│   └── depth_offset.yaml
└── ceiling_2d/    IDS GV-51FxCP-C RGB cameras on the ceiling
    ├── cam_intrinsics.yaml
    ├── marker_poses.yaml
    └── robo_base_transformations.yaml
```

## The files as shipped

The YAML files in this repository are **not a calibration of your cell**:

| Folder | As shipped | Produce your own with |
|---|---|---|
| `flange_3d/` | example values of the reference cell: `hand_eye_result.yaml` equals `optical_xyz` / `optical_rpy` of the shipped cell model (`camera_90_macro.xacro`), `depth_offset.yaml` its depth offset. The simulation and the tests need these values and run as shipped; the real 3D camera needs yours | `scripts/hand_eye_calib.py` ([Calibrate](#calibrate)), `../tools/depth_offset_check.py` ([Depth offset](#depth-offset)) |
| `ceiling_2d/` | templates: placeholder entries (serials `4110000001` / `4110000002`, all values 0). Each script writes the entry of the calibrated camera and keeps the others; delete the placeholder entries afterwards. `../ids_publishers/ids_2d_target_pub.py` stops at the start while a camera of the register has no entry or a placeholder entry | `scripts/calib_2d_intrinsics.py`, `calib_2d_marker_pose.py`, `calib_2d_robot_base.py` ([Calibrate the 2D cameras](#calibrate-the-2d-cameras)) |

## What is needed for which camera

| | 3D camera on the flange | 2D cameras on the ceiling |
|---|---|---|
| Result | `camera_optical` = where the camera sits on the flange (`T_flange <- camera`), depth offset | per camera: where the floor marker is in the image (`T_cam_marker`) and where that marker is for the robot (`T_wbase_marker`) |
| Marker | ArUco `DICT_6X6_250` id 23, black square 268 mm (`--marker-size 268`, mm), fixed in the cell | ArUco `DICT_6X6_250` id 23, black square 268 mm, lying flat on the table/floor under each camera |
| Measure by hand | the black square of the marker (mm, edge to edge) | the black square (m for the 2D scripts, `--marker-size`, default 0.268), and the 4 corners of the marker **in robot coordinates** (touched with the robot) |
| Robot | 10+ different flange poses, pose read in FANUC WORLD with UTOOL 0 (pendant or `../tools/actual_position.py`) | a pointed tool on the flange to touch the 4 marker corners; the pose is read automatically (ROS or RMI) |
| Intrinsics | factory calibration of the camera, read by `ids_shm`; `../tools/capture_3d_frames.py` writes it next to the hand-eye images | per camera (`ceiling_2d/cam_intrinsics.yaml`), calibrated with a checkerboard (`scripts/calib_2d_intrinsics.py`) |
| Script | `scripts/hand_eye_calib.py` | `scripts/calib_2d_marker_pose.py`, `scripts/calib_2d_robot_base.py` |

How the 2D cameras turn a pixel into a robot point (`../ids_publishers/ids_2d_target_pub.py`):
pixel → viewing ray (`cam_intrinsics.yaml`) → hits the plane `--plane-height` above the marker (`marker_poses.yaml`,
`T_cam_marker`) → robot frame `wbase` (`robo_base_transformations.yaml`, `T_wbase_marker`).
The 3D camera measures the depth itself and gets to the robot frame through TF (robot pose + `camera_optical`).

## flange_3d: 3D camera on the flange

| File | Content | Used by |
|---|---|---|
| `depth_offset.yaml` | depth offset in mm (`depth_offset_mm`), added to every depth value | `../ids_publishers/ids_3d_target_pub.py` (default of `--depth-offset`, read at startup), `../tools/depth_offset_check.py` (`--depth-offset`) |
| `hand_eye_result.yaml` | hand-eye result `T_flange <- camera_optical` (`xyz_m`, `rpy_rad`, `quat_xyzw`); `hand_eye_calib.py` also writes the marker position in `wbase`, the RMS reprojection error and the number of images | `../kinematics/inverse_kinematics_wall.py` (`xyz_m` / `rpy_rad`, read at start); `xyz_m` / `rpy_rad` copied by hand into `../env_packages/fanuc_lrmate200id_camera_wall_description/urdf/camera_90_macro.xacro` (`optical_xyz` / `optical_rpy`, frame `camera_optical`); `../ruckig/follow_target.py` stops if the file and the model differ |

### Calibrate

1. Fix the ArUco marker in the cell and create the folder for the images and poses:

   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
   uv run --project ~/NeuroStun python ~/NeuroStun/tools/capture_3d_frames.py \
       --out ~/NeuroStun/camera_calibration/scripts/images
   ```

   Take 10 or more intensity images from clearly different flange poses (space saves one), and save each robot pose
   next to its image with the same name and the ending `.pose` (line
   `controller: X .. Y .. Z .. mm W .. P .. R .. deg`, FANUC WORLD, UTOOL 0 = flange). With the first image the tool
   also writes `intrinsics.yaml` into the folder: the camera matrix from the factory calibration that `ids_shm` reads
   from the camera, with `dist` 0, because the saved images are already undistorted.
2. Run:

   ```bash
   cd ~/NeuroStun/camera_calibration/flange_3d
   ~/venvs/handeye/bin/python ../scripts/hand_eye_calib.py ../scripts/images --marker-size 268
   ```

   It reads `../scripts/images/intrinsics.yaml` and stops if the image size does not match (other file:
   `--intrinsics FILE`). Needs OpenCV 4: OpenCV 5.0 has no `cv2.calibrateHandEye`, so it runs in its own
   environment, made once with `uv venv ~/venvs/handeye && uv pip install -p ~/venvs/handeye
   "opencv-contrib-python<5" scipy pyyaml numpy`. Output: `hand_eye_result.yaml` (change with `--out`).
   `--self-calib` estimates rough intrinsics as a check only.
3. Copy `xyz_m` / `rpy_rad` into `optical_xyz` / `optical_rpy` of `camera_90_macro.xacro` of `fanuc_lrmate200id_camera_wall_description` (both copies:
   `env_packages/` and `~/ws_fanuc/src/`; the camera housing in the model follows), then
   rebuild `fanuc_lrmate200id_camera_wall_description`. The inverse kinematics reads `hand_eye_result.yaml` itself.

### Depth offset

The camera runs with `Scan3dOutputMode = UncalibratedC` (the only mode it offers; `CalibratedC` and
`CalibratedABC_Grid` are "not available") and gives the depth component "Range": the distance along each pixel's
viewing ray, not Z. `ShmCamera` of `ids_3d_target_pub.py` converts it to Z along the optical axis
(Z = range / sqrt(1 + x² + y²), x, y the normalised pixel coordinates). A remaining constant difference is
corrected with `--depth-offset` (mm, added to every depth value). The shipped `depth_offset.yaml` holds the example value of the
reference cell (0.0 mm); measure yours.

Check it over the whole image, not only in the centre: `depth_offset_check.py` stores the marker's pixel position
(`u_px`, `v_px`) and the exposure (`exposure_us`, `+` / `-` keys) per measurement.

Measure it (and again after a change of camera or mounting):

1. Stop `ids_3d_target_pub.py` (only one program can read the camera through `ids_shm`). Put an ArUco marker flat on the table and
   position the camera above it with the robot, looking roughly straight down.
2. Run with offset 0 and press `m` at several distances (e.g. 200, 300, 400, 500, 600 mm), `q` to finish:

   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
   uv run --project ~/NeuroStun python ~/NeuroStun/tools/depth_offset_check.py --marker-mm <black square in mm> --depth-offset 0
   ```

   It prints the offset per distance, the mean, a linear fit and the suggested `--depth-offset`, and writes a CSV to
   `debug/logs/`.
3. Check: run again with `--depth-offset <suggested>`; the offsets should now be about 0.
4. Put the new value into `depth_offset.yaml`; `ids_3d_target_pub.py` reads it at startup (`--depth-offset` still
   overrides it for one run).

The 3D camera needs no intrinsics file in the repository: the 3D publisher and the 3D tools take the factory
calibration from the camera through `ids_shm`, and the hand-eye calibration uses the `intrinsics.yaml` that
`capture_3d_frames.py` writes next to its images.

## ceiling_2d: 2D RGB cameras on the ceiling

All files are keyed by camera serial. The cameras in use come from the register of `ids_shm`
(`cameras.register` in `config.yaml`, index -> serial).

| File | Content | Used by |
|---|---|---|
| `cam_intrinsics.yaml` | per serial: `CameraMatrix` (3x3), `distortion` `[k1, k2, p1, p2, k3]`, `reproj_err` | `../ids_publishers/ids_2d_target_pub.py` (pixel -> ray) |
| `marker_poses.yaml` | per serial: pose of the floor ArUco marker in the camera frame (`T_cam_marker`, ArUco `6X6_250` id 23, averaged over many samples) | `ids_2d_target_pub.py` (ray -> plane `z = --plane-height` in the marker frame) |
| `robo_base_transformations.yaml` | per serial: 4x4 transform marker frame -> robot `wbase` (m) | `ids_2d_target_pub.py` (point -> `wbase`) |

Every camera needs an entry with its serial in all three files (serials quoted, e.g. `'4110000001':`); the scripts
below write them. As shipped, the files hold only placeholder entries (all values 0), which the publisher refuses.

### Calibrate the 2D cameras

The scripts in `scripts/` read the cameras like
`../ids_publishers/ids_2d_target_pub.py` (shared memory `ids_shm`, register `/etc/ids-shm/cameras.csv`) and write the
YAML files here directly. Both use the same marker frame: origin = centre of the black square, z out of the marker,
corners top left (-s/2, s/2), top right (s/2, s/2), bottom right (s/2, -s/2), bottom left (-s/2, -s/2).

1. **Intrinsics** (`cam_intrinsics.yaml`): once per camera. Print a checkerboard and run

   ```bash
   uv run --project ~/NeuroStun python ~/NeuroStun/camera_calibration/scripts/calib_2d_intrinsics.py --cam-idx 0 --board 9 6
   ```

   `--board` = inner corners along x and y (9 6 for 10 x 7 squares). Space takes a view when the board is found,
   15 or more views (all parts of the image, near and far, tilted), c calibrates (`cv2.calibrateCamera`) and saves
   the entry of that camera serial (the other cameras stay), q quits. Check: RMS well below 1 px.
2. **Marker in each camera** (`marker_poses.yaml`, `T_cam_marker`): lay the marker (`DICT_6X6_250` id 23, black square
   0.268 m) flat in the view of the camera, then on the robot PC:

   ```bash
   uv run --project ~/NeuroStun python ~/NeuroStun/camera_calibration/scripts/calib_2d_marker_pose.py --cam-idx 0 --gui
   ```

   It reads the camera for 5 s (`--duration`), solves the marker pose in every frame (`cv2.solvePnP`,
   `SOLVEPNP_IPPE_SQUARE`) and averages them (rotation: quaternion eigen-average, translation: mean). The entry of
   that camera serial is replaced, the other cameras stay (`--reset` starts empty). `--gui` shows the detection;
   `q` stops early. Check: `tvec std` well below 1 mm. Repeat with `--cam-idx 1`, ... for every camera.
3. **Marker for the robot** (`robo_base_transformations.yaml`, `T_wbase_marker`): leave the marker exactly where it
   was in step 2, put a pointed tool on the flange, start the MoveIt launch (or nothing: then the controller is read
   over RMI), and:

   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
   uv run --project ~/NeuroStun python ~/NeuroStun/camera_calibration/scripts/calib_2d_robot_base.py --serial <serial or its last digits> --tool-length <pointer length in mm>
   ```

   Move the robot with the pendant until the tip touches a corner, press Enter; 4 times, in ArUco order top left,
   top right, bottom right, bottom left **of the marker pattern held upright** (not of the camera image: if the
   marker lies turned, the order turns with it). `r` redoes the last corner, `q` quits. The flange pose is read in
   FANUC WORLD (= `wbase`, UFRAME 0) with the readers of `../tools/actual_position.py`; `--tool-length` adds the
   pointer along the tool axis (with RMI and the pointer as active UTOOL use 0). The marker -> `wbase` transform is
   fitted with the Kabsch algorithm (rotation + translation to the 4 point pairs). It prints the error per corner and
   the measured edge lengths, and asks before saving if anything is more than 3 mm off (wrong order, tool length,
   marker size). The touched corners are kept in `marker_corners_wbase.yaml`. `--serial` takes the full serial or
   its last digits.
4. Delete the placeholder entries (`'4110000001'`, `'4110000002'`) from the three files, then restart
   `ids_2d_target_pub.py`, it reads the files at startup.

**Robot frame:** with the wall-mounted robot, `wbase` (FANUC WORLD) is turned with the robot base (its z is
horizontal). That is fine: the followers in `../ruckig/` convert every point into the `table` frame (TF) first.
