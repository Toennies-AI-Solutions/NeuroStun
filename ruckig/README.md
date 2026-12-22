# ruckig

`follow_target.py` makes the LR Mate follow points from `/target_point_2d`, with fresh points from
`/target_point_3d` taking priority. If no 3D point arrives for the configurable timeout, it switches back to 2D.
Both topics carry `custom_msgs/TargetPoints` (as sent by `ids_publishers/ids_2d_target_pub.py` and
`ids_3d_target_pub.py`), with inverse kinematics + Ruckig: the 3D camera on the flange looks straight down at the
point from 300 mm (`--distance`, for 2D and 3D points), using the camera frame `camera_optical` (section 3; hand-eye
calibration, camera centred in front of the flange). A 2D point more than 300 mm away (e.g. a jump to the other camera)
is reached on a straight camera path at constant height; shorter moves are joint moves (a small dip). With
`--offset X Y` the camera sits that far to the side (table axes) and looks at the point at an angle. The camera is what
follows (`--mode camera`, the only mode). At the start the follower compares the camera and the robot base / table height
in TF with `hand_eye_result.yaml` and `inverse_kinematics_wall.py` and stops if they disagree (`check_cell()`)

**Frames.** The publishers send their points in `wbase` (FANUC WORLD). With the wall mounting, wbase is turned with the
robot: its x points down, y is world -x and z is world +y, so its x-y is **not** the table plane. The follower therefore
converts every point first (fixed transforms from TF, read once at the start) into the `table` frame: centre of the
table surface, z up, axes as world. Everything else works there: "x-y" is the table plane, "height" is z above the table
(`--min-height-3d`, `--deadband`, `--agree-mm`, `--offset`). Accepted point frames: `wbase` (also an empty
frame_id), `table`, `world`, `base_link`.

**3D filter.** Every kept 3D point is smoothed in the table frame by a One-Euro filter (`OneEuro`, constants
`FILTER_*` in `follow_target.py`): strong while the piglet stands still (its neck keypoint flips about 2 mm between
neighbouring positions), almost none while it moves. On the bags of 15.12.2026 it cut the frames where a still point
jumps by more than 1 mm from 3.9 % to 0.3 %, at 0.4 mm more lag while moving. The following and the laser
use the filtered point; the "agreeing points" count and the velocity fit of `--target-velocity` use the raw ones. The
Kalman variant (`ruckig_kalman/`) has its own filter and leaves this one off.

Always run it in the simulation first, then on the real robot.

## Track the piglet: all commands (real robot)

Before you start: controller in **AUTO**, all alarms reset, teach pendant **OFF**, nobody in the cell, someone at the
e-stop. The robot moves without asking.

Terminal 1 – robot + MoveIt with the camera:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py
```

Terminal 2 – 2D publisher (ceiling cameras -> `/target_point_2d`):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
uv run --project ~/NeuroStun python ~/NeuroStun/ids_publishers/ids_2d_target_pub.py --device cuda --debug --gui --gui-rotate 90 -90 --record-gui
```

Terminal 3 – 3D publisher (flange camera -> `/target_point_3d`, unfiltered):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
uv run --project ~/NeuroStun python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --device cuda --debug --gui --record-gui
```

Terminal 4 – recording (optional, to analyse the run afterwards):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
ros2 bag record -o ~/NeuroStun/debug/logs/bag_$(date +%Y%m%d_%H%M%S) /target_point_2d /target_point_3d /joint_states /joint_trajectory_controller/joint_trajectory /tf /tf_static /fanuc_gpio_controller/robot_status
```

Terminal 5 – the follower, **start it last** (camera 300 mm straight above the point; the log is saved too):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1 2>&1 | tee ~/NeuroStun/debug/logs/follow_$(date +%H%M%S).log
```

Stop: Ctrl+C in terminal 5 first (brakes the robot smoothly), then the recording and the rest. Emergency: e-stop.

Afterwards, plots and a replay video (x-y top view with speed, acceleration and jerk) of the recording:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
uv run --project ~/NeuroStun python ~/NeuroStun/debug/analyze_bag.py ~/NeuroStun/debug/logs/bag_<date>_<time> ~/NeuroStun/debug/logs/follow_<time>.log
uv run --project ~/NeuroStun python ~/NeuroStun/debug/make_video.py ~/NeuroStun/debug/logs/bag_<date>_<time>
```

Plots, `summary.txt` and the video are written into the bag folder. `--record-gui` (terminals 2 and 3) saves the GUI
of both publishers as `debug/logs/gui_2d_*.mp4` / `gui_3d_*.mp4`; `make_video.py` finds them by their time and shows them
under the replay (`replay_x1_gui.mp4`, synchronised frame by frame).

## 1. Before the first run

Copy and build `env_packages` (once, and again after every change in `env_packages/`):

```bash
cd ~/ws_fanuc/src && rm -rf fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config custom_msgs
cp -r ~/NeuroStun/env_packages/* ~/ws_fanuc/src/
cd ~/ws_fanuc && source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select fanuc_lrmate200id_camera_wall_description fanuc_lrmate200id_camera_wall_moveit_config custom_msgs
```

Ruckig for Python comes with the uv environment (`pyproject.toml`, [Getting started](../docs/GETTING_STARTED.md)).

## 2. Run in the simulation

In every terminal first:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
```

Terminal 1 – simulated robot + MoveIt (keep it running):

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py use_mock:=true
```

Terminal 2 – follow the 2D topic, with automatic 3D takeover:

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py
```

Terminal 3 – test points by hand (m, `table` frame: x y on the table from its centre, z above it), if the camera is
not running:

```bash
ros2 topic pub -r 20 /target_point_2d custom_msgs/msg/TargetPoints "{header: {frame_id: table}, neck_valid: true, neck: {x: 0.15, y: 0.6, z: 0.18}}"
```

The same point as the publishers would send it, in wbase:
`"{header: {frame_id: wbase}, neck_valid: true, neck: {x: 0.828, y: -0.15, z: 0.146}}"`.

Or without terminal 3: `uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --test-circle 300` (moving test target: circle
on the table around the point below wbase, table x 0, y 0.454 m).

Ctrl+C in terminal 2 stops the robot smoothly.

Collision check (MoveIt `/check_state_validity`): portal frame, wall bracket, table, camera holder and camera. There
is no box in the model.

## 3. With the 3D camera on the flange

The wall MoveIt config always has the camera on the flange, so the same launch as in section 2; the
collision check includes camera holder and camera. Built together with the rest (copy and build above).

Terminal 1:

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py use_mock:=true   # simulation
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py                  # real robot
```

Terminal 2:

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py                       # camera follows 2D, 3D overrides
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --test-circle 300     # moving test target on the table
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --distance 250        # closer (default 300)
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --offset 0 -100       # from the side: 100 mm to -y
```

`--offset X Y` (mm, table axes, default `0 0`): the camera stays `--distance` above the point, but X / Y to the side,
tilted so it still looks at the point (`0 -100` at 200 mm: 26.6 deg tilt, at 150 mm: 33.7 deg). The offset is fixed in
the table axes.

Only the wrist not flipped (J5 > 0), the tool tilted behind the wrist singularity (see below); the image rotation about the
vertical is free, every point takes the least joint motion among the rotations that keep 10 deg from every joint
limit (J3 5 deg, `JOINT_MARGIN`: right below wbase with the piglet ~200 mm high J3 needs -61..-63 deg, limit -70; with
10 deg the robot would stand still there). If none keeps it (edge of the reach), the point is skipped and the robot
stays at the edge (otherwise J6 would spin and the camera circle round the flange axis). If the camera is too high
above the table, no rotation keeps the margin on a strip down the middle of the table, below the J1 axis (J5 / J3 near
their limits), and the robot stops there. With the default of 300 mm there is no such strip for a neck up to ~0.864 m
above the floor (IK; table 0.640 m + neck 220 mm = 0.860 m; a higher neck: lower `--distance` accordingly). A 2D point that cannot be reached on a straight path is reached with a joint move instead.

Wrist singularity: with the camera looking straight down, J5 goes to 0 at one point of the table (x 0, y about
0.8 m). J4 follows the direction of the target seen from that point, so it
turns once round it and is at +-180 on the line from that point to the far end of the table. No IK can avoid that
while the tool points exactly straight down (one full J4 turn per circle round the point, J4 has +-190): when the
piglet crosses that line, J4 swings about 260-350 deg (J5 > 0 only) or the wrist flips (J4 and J6 180 deg each, both
wrist solutions). The follower therefore tilts the tool a little, only where needed
(`tool_pose()`): about a horizontal axis along the J3 axis, round the target point (the camera keeps its distance and
stays aimed at the point, the image turn about the vertical stays within 1-2 deg), just enough that J5 x cos(J4) >= 10
deg (`WRIST_MIN`, the tilt starts smoothly over `WRIST_BAND`). Then J5 >= 10 deg and |J4| < 90 deg on the whole table,
J4 changes smoothly and the wrist never flips. In front of the singularity (y below about 0.75 m) the tool points
straight down; behind it the tilt grows to about 15 deg at y ~0.95 m. Beyond that (y ~1.05-1.2 m, mostly points
~200 mm above the table) straight down is out of reach, the tilted pose is not (the tilt brings the tool nearer to the
robot): there the tilt is raised until J5 x cos(J4) = 10 deg (`tilt_out_of_reach()`, up to ~35 deg); straight down, some image
turns would be just reachable there and others not, and the camera would jump ~100 deg between them. Replay of two
recorded robot runs (orientation follower, ideal tracking): J4 steps of more than 150 deg (wrist switching) 3 / 14
without the tilt, 0 / 0 with it; J4 within -82..83 deg, J5 >= 9.7 deg.

Edge of the reach: another image turn / orientation is only taken for the joint margin if it gains at least 2 deg
(`MARGIN_GAIN`). Right below wbase (J3 at its limit, the piglet ~200 mm high) the margin is set by J3 and hardly
depends on the turn (9.9 deg wanted, 10.2 deg 100 deg away): without that threshold the camera turns ~100 deg and
back for those tenths. With it the point is skipped there and the camera keeps its orientation (replay of three
recorded runs: camera turns of more than 45 deg while the piglet kept its heading 10 / 21 / 26 without, 0 / 0 / 0
with the threshold).
Tilting the camera on the hinge does not help: the singular point becomes a ring across the table.

Real robot: the same with `--real --speed 0.1`. The z of the point is used (point below the table: aimed at the
table). Reachable with the camera 300 mm above the neck (neck 220 mm above the table, table 0.640 m; IK only, joint
limits, no collision check, image rotations in 30 deg steps), in the table frame: with some image rotation about
x -0.68..0.67 m, y -0.15..1.08 m (1.36 m²), with every image rotation about x -0.65..0.65 m, y -0.12..1.08 m
(1.29 m²); widest at y 0.5 (around wbase). Targets outside are skipped. `tools/show_reach.py` shows the area in RViz.

IK on the command line: `uv run --project ~/NeuroStun python ~/NeuroStun/kinematics/inverse_kinematics_wall.py 150 600 180 --camera 200 [--offset 0 -100]`.

## 4. Run on the real robot

Prepare the controller first, ROS only moves the robot in this state:

- **AUTO mode**: pendant ON -> "Mode Change" -> AUTO -> ENTER
- **all alarms reset** (fix the cause, then RESET on the pendant)
- **teach pendant switched OFF** (ON/OFF switch top left)
- **payload set** (MENU -> 0 -> SYSTEM -> Payload)

Nobody in the cell, someone at the e-stop. It moves without asking.

Network: PC and robot controller in the same subnet; the robot's IP is `robot.ip` in `config.yaml`
(launch argument `robot_ip`); test with `ping -c 4 <robot IP>`. Controller software V10.10P/26 or newer with J519 Stream Motion + R912 Remote Motion
(or S636). `RMIT-016 Please Cycle Power.` at the first connection: switch the controller off and on, start again.

Terminal 1:

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py
```

Terminal 2:

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1
```

Without `--real` the script only runs with the simulation; with `--real` only with the real robot (`--speed` up to 1.0).

### Camera mode on the real robot

Same preparation as above. Terminal 1 starts the same wall MoveIt config (`camera_optical` from the hand-eye calibration, camera and
holder in the collision check):

```bash
ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py
```

Terminal 2, first with the test circle (no camera / AI needed), then with the real points:

```bash
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1 --test-circle 300
uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --real --speed 0.1
```

At startup it prints where wbase lies in the table frame (`wbase at x 0 y 454 z 1008 mm`) and
`camera (TF flange -> camera_optical): 184.9 -4.6 8.1 mm, looks 2.2 deg off the tool axis` (from the hand-eye
calibration); if it stops with `no TF flange -> camera_optical` or `no TF base_link -> table`, terminal 1 does
not run the wall MoveIt config. The status line
shows how well the camera aims (`camera axis .. mm from the target, .. mm away, tilt .. deg`).
Ctrl+C in terminal 2 brakes the robot smoothly.

## Options

| Option | Default | |
|---|---|---|
| `--topic-2d` | `/target_point_2d` | 2D target topic |
| `--topic-3d` | `/target_point_3d` | 3D target topic; takes priority while fresh |
| `--three-d-timeout` | 0.5 | seconds without a 3D point before switching back to 2D (bridges short 3D dropouts); after the switch the robot waits for a NEW 2D point, the stored one is dropped |
| `--min-3d-points` | 3 | 3D only takes over from 2D after this many agreeing 3D points in a row (gaps < 0.3 s, each within `--agree-mm` of the previous): single wrong detections (e.g. the tail) are ignored; 1 = at once |
| `--min-2d-points` | 2 | after the switch back to 2D (and at the start) the robot only drives once this many NEW 2D points agree (gaps < 1 s, within `--agree-mm`); 1 = the first new point |
| `--agree-mm` | 100 | mm in x-y (table plane): how close a point must be to the previous one to count as "agreeing" |
| `--deadband XY Z` | 3 4 | mm (x-y, height): a target closer than this to the last sent one does not move the robot; `0 0` = off |
| `--min-height-3d` | 30 | mm, 3D points less than this above the table are dropped (the table taken for the piglet); they never take over from 2D |
| `--distance` | 300 | mm, camera above the target point (2D and 3D points) |
| `--offset X Y` | 0 0 | mm, camera to the side of the point (table axes), tilted to look at it |
| `--aim` | point | `point` = look at the 3D point, `table` = ignore its z, look at the table below it |
| `--speed` | 0.2 | fraction of the joint limits (max 1.0, also with `--real`) |
| `--lead` | 0.006 | s, a new trajectory starts this long after the point arrived; must be longer than 'slowest calc' in the status line |
| `--no-collision-check` | off | skip the MoveIt collision check (only for tests without MoveIt) |
| `--controller-topic` | `/joint_trajectory_controller/joint_trajectory` | trajectory topic of the controller |
| `--test-circle R` | – | publish a test target: circle with radius R mm on the table around the point below wbase |
| `--test-period` | 10 | s per turn of the test circle |
| `--debug [DIR]` | off | record the received points, every follower attempt (IK / Ruckig / collision check timings) and the joint states as CSV into `DIR/run_<date>_<time>/` (DIR default `~/NeuroStun/debug/logs`); summary at Ctrl+C |
| `--real` | off | real robot |
| `--target-velocity` | on | 3D points while the piglet moves (from 50 mm/s): a velocity command instead of a move to rest at the point (section below) |
| `--servo-gain K` | 4 | 1/s, with `--target-velocity`: how fast the remaining gap (position, height, orientation) is corrected; > 0 |
| `--servo-ff F` | 0.8 | with `--target-velocity`: fraction of the piglet velocity commanded directly (1 = least lag, lower = less overshoot) |

All options: `uv run --project ~/NeuroStun python ~/NeuroStun/ruckig/follow_target.py --help`

### `--target-velocity`: move with the piglet instead of stopping at each point

On by default; `--no-target-velocity` switches it off.

Without it, every 3D point is a move **to rest** at the point, so the camera lags ~240 ms (`--speed 0.3`). With it,
while the piglet moves faster than 50 mm/s (off again below 25 mm/s), every 3D point becomes a **velocity command**:

```
joint velocity = --servo-ff x piglet velocity (through the IK: the pose 50 ms later along its path)
               + --servo-gain x (IK of the target - commanded joints)      (closes the gap; also turns / lifts / tilts)
```

- Piglet position and velocity: line fit over the last 5 3D points (capture times); the position is moved on by the
  velocity for the age of the point.
- Ruckig (velocity control) brings the joints to that velocity, keeps it 0.15 s, then a braking tail (the controller
  only accepts trajectories that end at rest); the next point replaces it long before.
- Slower than 25 mm/s, a jump of more than 150 mm, or no IK / Ruckig solution: the normal move to rest. The first one
  after a velocity command is always sent (the robot ends 10-30 mm past the target there), then the deadband applies
  again.
- Code: `servo_velocity()`, `plan_servo()`, `CruisePath`, `ChainPath` in `follow_target.py`.

Robot runs (orientation follower, `--speed 0.3`, lead 6 ms), from `debug/tracking_metrics.py`:

| | lag | error > 200 mm/s | camera / piglet path | past the turning points (median) |
|---|---|---|---|---|
| without the option | 240 ms | 74 mm | 0.98 | 1 mm |
| `--target-velocity` (gain 4, ff 0.8) | 120–140 ms | 37–53 mm | 1.09–1.18 | 13–28 mm |

Alternatives measured on the robot, all worse: ff 0.7 (slower, not calmer), a limit on the catch-up speed (calmer but too slow), a Kalman filter
(`ruckig_kalman/`, 160–230 ms), Ruckig position + target velocity (sprints and swings), all moves as straight paths.
The overshoot only shows at abrupt stops; a real piglet decelerates.
