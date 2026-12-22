# Running NeuroStun on the real robot

Back to the [project overview](../README.md).

## Run on the real robot (5 terminals)

**All at once:** `~/NeuroStun/follow.sh start` opens the 5 terminals below as tabs (MoveIt, 2D and 3D publisher, rosbag,
orientation follower; switch with Ctrl+PageUp / Ctrl+PageDown): started from a terminal window, in THAT window (6 tabs),
else (e.g. from VS Code) in one new window. Tabs 2-5 wait until MoveIt is ready, the follower starts last (as soon as
both publishers have loaded their models, at most 15 s after them; without asking: `run.ask_before_follower: true`
waits for Enter). Its settings are in the section
`run` of `config.yaml`: `real` (`false` = simulation, the default; `true` = real robot), `speed`, `follower`
(`servo` / `kalman`), `follower_args`, `publisher_2d_args`, `publisher_3d_args`, `record_bag`,
`ask_before_follower`.

**Settings of the cell:** `config.yaml` in the repository root: folders (ROS workspace, calibration, logs), robot
(IP, mounting, speed limit on the real robot), table (height, size, safety margin), cameras (3D camera serial, user
set and depth range; 2D camera list, floor marker height, camera positions, GUI rotation), detection (models,
device, keypoints, target height, score thresholds), follow distance and deadband, and `run` for `follow.sh`. The
scripts, `follow.sh`, the MoveIt launch file and the robot model read it; command-line options override it; another
file can be chosen with the environment variable `NEUROSTUN_CONFIG`. After a change of `robot`, `table` or the 2D
camera positions, restart MoveIt (the robot model is built at its start).

**Stop:** `~/NeuroStun/follow.sh stop` (in the 6th tab or any terminal): Ctrl+C in the safe order (follower first, it
brakes the robot; publishers, so the GUI videos are complete; rosbag; MoveIt last), the 5 tabs then close. Do not
just close the window while they run: that kills everything at once (no braking command, the controller stops the
robot abruptly, bag and videos may be incomplete). Emergency: the e-stop.

Before you start: controller in **AUTO**, all alarms reset, teach pendant **OFF**, payload set, nobody in the cell,
someone at the e-stop. **The robot moves without asking.**

In **every** terminal first:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
```

**Terminal 1 – robot + MoveIt with the camera**

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py
```

Add `motion_control:=0` to only watch the robot (RViz, TF, joint states; ROS does not move it), e.g. to check the
publishers or the calibration. The 3D camera (centred in front of the flange, from the hand-eye calibration) is in the model;
`camera:=false` without it.

**Terminal 2 – 2D publisher** (ceiling cameras → `/target_point_2d`)

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ids_publishers/ids_2d_target_pub.py --device cuda --debug --gui --gui-rotate -90 90 --record-gui
```

**Terminal 3 – 3D publisher** (flange camera → `/target_point_3d`, unfiltered)

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --device cuda --debug --gui --record-gui
```

Add `--record-raw` to also save the clean frames with the model's predictions (~1.8 GB per 10 min, see `ids_publishers/README.md`).

**2D only** (without the 3D camera): leave terminal 3 out; the follower then follows the 2D points.

**Terminal 4 – recording** (rosbag, for the analysis afterwards)

```bash
ros2 bag record -o ~/NeuroStun/debug/logs/bag_$(date +%Y%m%d_%H%M%S) /target_point_2d /target_point_3d /joint_states /joint_trajectory_controller/joint_trajectory /tf /tf_static /fanuc_gpio_controller/robot_status
```

**Terminal 5 – the follower, start it LAST** (moves the robot; the terminal output is saved too). One of:

**A – following only**

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1 2>&1 | tee ~/NeuroStun/debug/logs/follow_$(date +%H%M%S).log
```

The camera follows 300 mm above the neck (`--distance`); the camera is what follows (`--mode camera`, the only mode). The wrist is
never flipped
(J5 > 0) and the tool is tilted a little behind the wrist singularity (x 0, y about 0.8 m; ~15 deg at y 0.95 m, up to
~35 deg at the far edge of the reach) so that J4 never swings round, the image / tool rotation is chosen for the least joint motion, a 2D point more than 300 mm away (a jump to
the other camera) is reached on a straight path at constant height (no dip), and at the edge of the reach (e.g. right
below wbase) the robot stays at the edge instead of spinning J6. Details: `ruckig/README.md`.

**B – following + orientation** (the camera also turns with the piglet: nose at the top of the 3D image)

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_head_orientation.py --real --speed 0.1 2>&1 | tee ~/NeuroStun/debug/logs/orient_$(date +%H%M%S).log
```

- Needs `custom_msgs` built in `~/ws_fanuc` (see `env_packages/`): the publishers send the neck and the nose of the
  same frame in one `TargetPoints` message; they need no extra option.
- All options of A work; B's own option: `--yaw-deadband DEG` (orientation
  deadband, default 3; 0 = off). The constants are at the top of the file: neck and nose at least 20 mm apart, 10 deg
  margin to every joint limit (J3 5 deg).
- Status line of B: `[piglet +137 deg, camera +126 deg (diff -11), nose 30/30]` – orientations in the table frame
  (0 = +x, 90 = +y); `nose` = messages with a usable nose / all messages.
- Not every orientation is reachable: turning the image about the vertical drives J4..J6 (mostly J6) towards their
  limits, depending on where the piglet is. Outside the reachable range the camera keeps the nearest reachable
  orientation and only the position follows (details in the docstring of `follow_target_head_orientation.py`).
- No full turns of the camera at the wrist singularity (x 0, y about 0.8 m): the follower tilts the camera a
  little behind it (see `ruckig/README.md`, "Wrist singularity").

**Safety: hand in the 3D image.** All followers brake as soon as the 3D publisher reports a hand (`TargetPoints.hand_detected`, also sent when the hand hides the neck) and follow again only 0.5 s after the last hand (0.5 s, `HAND_HOLD` in `ruckig/follow_target.py`); both lasers are off meanwhile. The status line starts with `HAND: stopped`. It only sees what the 3D camera sees: the e-stop stays the safety device.

**C – following + orientation + head pose** (B, plus the camera tilted with the head)

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_head_pose.py --real --speed 0.1 2>&1 | tee ~/NeuroStun/debug/logs/headpose_$(date +%H%M%S).log
```

- The camera stays aimed at the neck from 300 mm (image centre = neck), tilted by the head's pitch (line neck -> nose
  below the horizontal) minus 42 deg, the pitch of the piglet standing normally: standing = straight down as B, head
  lower = the camera moves towards the face and looks back at the neck, head lifted = tilted over the back. The pitch
  comes from the 3D neck and nose; 2D keeps the last tilt.
- Own option: `--tilt-max DEG` (default 30). Within 5 deg of standing the tilt is 0 (straight down); outside, a tilt
  change below 3 deg does not move the robot. `--offset` is refused (the tilt sets it). Out of reach: 2/3, 1/3 of the
  tilt, then straight down. Details in the docstring.
- Status line: `[head pitch +58 deg, tilt wanted +12, used +12 deg]` before B's (standing: pitch about +42, tilt 0).

**Following closer: `--target-velocity`** (works with A, B and C; **on by default**, `--no-target-velocity` switches
it off). Without it, every 3D point is a move to rest at the
point and the camera lags ~240 ms; with it, while the piglet moves, the robot gets a velocity command (piglet velocity
+ correction of the remaining gap) and moves along with it: lag 120–140 ms, ~10–30 mm past the piglet when it stops
abruptly (`--speed 0.3`). Use `--speed 0.5`: at 0.3 fast hand movements (~450 mm/s) ran into the
joint speed limit (39 % of the commands) and the lag rose to 170 ms; at 0.5 none did: lag 110 ms, errors while moving
about halved, path 1.13x (Kalman version). Defaults `--servo-gain 4`, `--servo-ff 0.8`; details in
`ruckig/README.md`, section "`--target-velocity`".

A – following only:

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target.py --real --speed 0.5 2>&1 | tee ~/NeuroStun/debug/logs/follow_$(date +%H%M%S).log
```

B – following + orientation:

```bash
uv run --project ~/NeuroStun python -u ~/NeuroStun/ruckig/follow_target_head_orientation.py --real --speed 0.5 2>&1 | tee ~/NeuroStun/debug/logs/orient_$(date +%H%M%S).log
```

`python -u`: the output reaches the log at once (without `-u` it is buffered and can be lost at Ctrl+C).

## Afterwards: plots and video

```bash
ls ~/NeuroStun/debug/logs/                      # the new bag_<date>_<time> and follow_ / orient_<time>.log
uv run --project ~/NeuroStun python ~/NeuroStun/debug/analyze_bag.py ~/NeuroStun/debug/logs/bag_<date>_<time> ~/NeuroStun/debug/logs/follow_<time>.log
uv run --project ~/NeuroStun python ~/NeuroStun/debug/make_video.py ~/NeuroStun/debug/logs/bag_<date>_<time>
```

Plots, `summary.txt` and `replay_x1_gui.mp4` (x-y top view, speed / acceleration / jerk, both camera GUIs underneath,
synchronised) are written into the bag folder.

## More

- Options of the follower (deadband, 2D/3D switching, speed, camera distance, …): `ruckig/README.md` and
  `uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --help`
- Python environment: the uv project of the repo root (`pyproject.toml`, `uv.lock`), one `.venv/` for all scripts
  (publishers, followers, analysis); once after cloning: `cd ~/NeuroStun && uv sync`, then
  `uv run --project ~/NeuroStun python <script>` from any directory (ROS sourced). Publishers and models:
  `ids_publishers/README.md`
- Building the cell packages into `~/ws_fanuc`: `ruckig/README.md`, section 1
- Calibration: `camera_calibration/README.md` (the shipped YAML files are templates and example values of the
  reference cell: calibrate your own cameras before the real robot follows them)
