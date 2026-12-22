#!/usr/bin/env bash
# Start the whole cell in 5 tabs of a terminal window (gnome-terminal):
#   1 robot + MoveIt (wall config)        2 2D publisher (ceiling cameras)
#   3 3D publisher (flange camera)        4 rosbag recording
#   5 the follower (started last)
# Started from a gnome-terminal, the 5 tabs open in THAT window (6 tabs in one
# window: the 6th is the one you started from, e.g. for stop); started from
# elsewhere (e.g. VS Code), in one new window.
# The same commands as in docs/RUNNING.md, "Run on the real robot". Tabs 2-5 wait
# until MoveIt is ready, the follower tab also until both publishers have loaded
# their models (their topics have a publisher; at most PUBLISHER_WAIT s) and,
# with run.ask_before_follower, for Enter. A tab stays open if
# its program ends by itself (crash: the error can be read), it closes after
# stop. Switch tabs: Ctrl+PageUp / Ctrl+PageDown.
#
# Start:  ~/NeuroStun/follow.sh start
# Stop:   ~/NeuroStun/follow.sh stop    (any terminal; the safe order: follower
#         first, it brakes the robot; then publishers, rosbag, MoveIt; their
#         tabs close). By hand instead: Ctrl+C in each tab, the follower first.
#         In an emergency: the e-stop.
# The settings (real robot or simulation, follower, speed, options of the
# programs, rosbag) are in config.yaml, section run.

# ---------------------------------------------------------------- settings
MOVEIT_TIMEOUT=120     # s to wait for MoveIt (/check_state_validity) to be ready
PUBLISHER_WAIT=15      # s at most to wait for the publishers (models load), then the follower starts anyway
# ---------------------------------------------------------------- end of settings

# ---------------------------------------------------------------- stop
# PIDs whose command line matches $1 (pgrep -f), without shells: a terminal in
# which such a command was just typed (or this script) is never hit
find_pids() {
    local pid
    for pid in $(pgrep -f "$1"); do
        case "$(cat /proc/"$pid"/comm 2>/dev/null)" in
            bash|sh|dash|zsh|"") ;;
            *) echo "$pid" ;;
        esac
    done
}

# Ctrl+C (SIGINT) to the processes matching $2, wait up to $3 s for them to
# end, then SIGTERM if still running; $1 = name for the messages
stop_part() {
    local name=$1 pattern=$2 wait=$3 pids
    pids=$(find_pids "$pattern")
    if [ -z "$pids" ]; then
        echo "$name: not running"
        return
    fi
    echo -n "$name: Ctrl+C "
    kill -INT $pids 2>/dev/null
    for _ in $(seq $((wait * 2))); do
        [ -z "$(find_pids "$pattern")" ] && { echo "stopped"; return; }
        echo -n "."; sleep 0.5
    done
    echo " still running after $wait s: SIGTERM"
    kill -TERM $(find_pids "$pattern") 2>/dev/null
}

# command lines of the parts (find_pids): only the Python processes themselves,
# not the uv wrappers (they would pass the Ctrl+C on a second time)
P_FOLLOWER='\.venv/bin/python3? -u .*/(ruckig|ruckig_kalman)/follow_target'
P_PUBLISHERS='\.venv/bin/python3? .*/ids_publishers/ids_[23]d_target_pub\.py'
P_ROSBAG='ros2 bag record -o .*/bag_[0-9]{8}_[0-9]{6} '
P_MOVEIT='ros2 launch fanuc_lrmate200id_camera_wall_moveit_config'

case "${1:-}" in
    start)
    # a second start would run every part twice (two followers command the robot)
    for part in "5 follower:$P_FOLLOWER" "2+3 publishers:$P_PUBLISHERS" "4 rosbag:$P_ROSBAG" "1 MoveIt:$P_MOVEIT"; do
        if [ -n "$(find_pids "${part#*:}")" ]; then
            echo "${part%%:*} is still running: ./follow.sh stop first"
            exit 1
        fi
    done ;;
    stop)
    # the tabs of the newest start close when their program has ended
    LAST=$(ls -dt /tmp/neurostun_start_* 2>/dev/null | head -1)
    [ -n "$LAST" ] && touch "$LAST/stopping"
    stop_part "5 follower" "$P_FOLLOWER" 15
    stop_part "2+3 publishers" "$P_PUBLISHERS" 20
    stop_part "4 rosbag" "$P_ROSBAG" 15
    stop_part "1 MoveIt" "$P_MOVEIT" 30
    echo "done"
    exit 0 ;;
    *)
    echo "usage: follow.sh start | stop"
    echo "  start  MoveIt, publishers, rosbag and the follower in tabs (THE ROBOT MOVES)"
    echo "  stop   all of them, in the safe order (follower first: it brakes)"
    exit 1 ;;
esac
# ---------------------------------------------------------------- start

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # the folder of this script
export NEUROSTUN_CONFIG="${NEUROSTUN_CONFIG:-$REPO/config.yaml}"   # settings of the cell
# value of a setting in config.yaml, e.g. cfg run.speed (true/false for yes/no;
# a relative path starts at the folder of config.yaml)
cfg() {
    python3 -c 'import functools, os, sys, yaml
v = functools.reduce(lambda d, k: d[k], sys.argv[2].split("."), yaml.safe_load(open(sys.argv[1])))
print(str(v).lower() if isinstance(v, bool) else os.path.expanduser(str(v)))' "$NEUROSTUN_CONFIG" "$1"
}
cfg_path() {
    local p
    p=$(cfg "$1") || return 1
    (cd "$(dirname "$NEUROSTUN_CONFIG")" && realpath -m "$p")
}
REAL=$(cfg run.real) || exit 1
SPEED=$(cfg run.speed) || exit 1
FOLLOWER=$(cfg run.follower) || exit 1
FOLLOWER_ARGS=$(cfg run.follower_args) || exit 1
PUB_2D_ARGS=$(cfg run.publisher_2d_args) || exit 1
PUB_3D_ARGS=$(cfg run.publisher_3d_args) || exit 1
RECORD_BAG=$(cfg run.record_bag) || exit 1
ASK_BEFORE_FOLLOWER=$(cfg run.ask_before_follower) || exit 1
ROS_WS=$(cfg_path paths.ros_workspace) || exit 1
LOGS=$(cfg_path paths.logs) || exit 1
STAMP_DATE=$(date +%Y%m%d_%H%M%S)      # one time stamp for the bag and the log
STAMP_TIME=$(date +%H%M%S)
TABS=$(mktemp -d /tmp/neurostun_start_XXXXXX)   # the scripts the tabs run

case "$FOLLOWER" in
    kalman) FOLLOWER_PY="$REPO/ruckig_kalman/follow_target_orientation.py"
            LOG_NAME="orient_kalman_servo_$STAMP_TIME.log" ;;
    servo)  FOLLOWER_PY="$REPO/ruckig/follow_target_head_orientation.py"
            LOG_NAME="orient_servo_$STAMP_TIME.log" ;;
    *)      echo "run.follower in config.yaml must be kalman or servo, not '$FOLLOWER'"; exit 1 ;;
esac
if [ "$REAL" = true ]; then
    MOCK_ARG=""
    REAL_ARG="--real"
else
    MOCK_ARG="use_mock:=true"
    REAL_ARG=""
fi

# wait in a tab until MoveIt answers (its collision check service is what the
# follower needs); after MOVEIT_TIMEOUT s the tab gives up and starts nothing
WAIT_MOVEIT="echo -n 'waiting for MoveIt (at most $MOVEIT_TIMEOUT s) '
end=\$((SECONDS + $MOVEIT_TIMEOUT))
until ros2 service list 2>/dev/null | grep -q '^/check_state_validity\$'; do
    [ -e $TABS/stopping ] && exit 0
    if [ \$SECONDS -ge \$end ]; then
        echo; echo 'MoveIt not ready after $MOVEIT_TIMEOUT s (see tab 1 MoveIt): not started'
        exec bash
    fi
    echo -n .; sleep 2
done
echo ' ready'"

# write the script of tab $1 (title $2): ROS sourced, then $3 (waiting, may be
# empty), then the command $4; the tab stays open afterwards
write_tab() {
    cat > "$TABS/tab$1.sh" <<EOF
source /opt/ros/jazzy/setup.bash
source $ROS_WS/install/setup.bash
export NEUROSTUN_CONFIG=$NEUROSTUN_CONFIG
export ORT_DISABLE_TELEMETRY=1      # onnxruntime: send no telemetry to Microsoft
cd $REPO
$3
[ -e $TABS/stopping ] && exit 0     # stopped while waiting (e.g. at the Enter prompt): start nothing
$4
echo; echo '[$2 ended]'
[ -e $TABS/stopping ] && exit 0     # stopped with follow.sh stop: close the tab
exec bash                           # ended by itself (crash?): stay open
EOF
}

mkdir -p "$LOGS"
FOLLOW_CMD="uv run --project $REPO python -u $FOLLOWER_PY $REAL_ARG --speed $SPEED $FOLLOWER_ARGS 2>&1 | tee $LOGS/$LOG_NAME"
# the publishers create their topics once their models are loaded: wait until both have a publisher (at most
# PUBLISHER_WAIT s; a publisher not started or crashed: the follower starts anyway, it waits for points itself)
FOLLOW_WAIT="$WAIT_MOVEIT
echo -n 'waiting for the publishers (at most $PUBLISHER_WAIT s) '
end=\$((SECONDS + $PUBLISHER_WAIT))
until ros2 topic info /target_point_2d 2>/dev/null | grep -q 'Publisher count: [1-9]' \\
        && ros2 topic info /target_point_3d 2>/dev/null | grep -q 'Publisher count: [1-9]' && echo -n ' ready'; do
    [ -e $TABS/stopping ] && exit 0
    if [ \$SECONDS -ge \$end ]; then echo -n ' not both ready, starting anyway'; break; fi
    echo -n .; sleep 0.5
done
echo"
if [ "$ASK_BEFORE_FOLLOWER" = true ]; then
    FOLLOW_WAIT="$FOLLOW_WAIT
read -p 'Press Enter to start the follower (THE ROBOT MOVES), Ctrl+C to cancel: '"
fi

write_tab 1 "1 MoveIt" "" \
    "ros2 launch fanuc_lrmate200id_camera_wall_moveit_config lrmate200id_camera_wall_moveit.launch.py $MOCK_ARG"
write_tab 2 "2 2D publisher" "$WAIT_MOVEIT" \
    "uv run --project $REPO python $REPO/ids_publishers/ids_2d_target_pub.py $PUB_2D_ARGS"
write_tab 3 "3 3D publisher" "$WAIT_MOVEIT" \
    "uv run --project $REPO python $REPO/ids_publishers/ids_3d_target_pub.py $PUB_3D_ARGS"
write_tab 4 "4 rosbag" "$WAIT_MOVEIT" \
    "ros2 bag record -o $LOGS/bag_$STAMP_DATE /target_point_2d /target_point_3d /joint_states /joint_trajectory_controller/joint_trajectory /tf /tf_static /fanuc_gpio_controller/robot_status"
write_tab 5 "5 follower ($FOLLOWER)" "$FOLLOW_WAIT" "$FOLLOW_CMD"

# one tab per part (tab 4 only with run.record_bag): in the gnome-terminal window
# this script runs in, else (e.g. from VS Code) in one new window
if [ -n "${GNOME_TERMINAL_SCREEN:-}" ]; then
    WHERE="this window"
    ARGS=(--tab)
else
    WHERE="a new window"
    ARGS=(--window)
fi
ARGS+=(--title="1 MoveIt" --command="bash $TABS/tab1.sh"
      --tab --title="2 2D publisher" --command="bash $TABS/tab2.sh"
      --tab --title="3 3D publisher" --command="bash $TABS/tab3.sh")
[ "$RECORD_BAG" = true ] && ARGS+=(--tab --title="4 rosbag" --command="bash $TABS/tab4.sh")
ARGS+=(--tab --title="5 follower ($FOLLOWER)" --command="bash $TABS/tab5.sh")

echo "follower: $FOLLOWER ($FOLLOWER_PY), --speed $SPEED $FOLLOWER_ARGS $REAL_ARG"
[ "$REAL" = true ] && echo "REAL ROBOT: controller in AUTO, alarms reset, pendant OFF, nobody in the cell."
gnome-terminal "${ARGS[@]}"
echo "started in $WHERE (tab scripts in $TABS); the follower log goes to $LOGS/$LOG_NAME"
echo "stop: $REPO/follow.sh stop"
