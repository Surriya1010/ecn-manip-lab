#!/usr/bin/env bash
# Run Exercises 1-6 on one robot: simulation + student controller + GUI driver.
# Usage: run_robot.sh <kr16|turret|ur10>

ROBOT="$1"
S="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS=/home/oasis/Downloads/ecn_subj/MANIPU/manipu_labs
OUT="$S/runs/$ROBOT"
rm -rf "$OUT"; mkdir -p "$OUT"
source /opt/ros/lyrical/setup.bash
source "$WS/install/setup.bash"
export QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1

cleanup() {
    kill -INT "${CTRL:-}" "${SIM:-}" 2>/dev/null
    sleep 2
    pkill -f "rviz2|arm_bridge.py|robot_state_publisher" 2>/dev/null
    pkill -f "$WS/build/ecn_manip/control" 2>/dev/null
}
trap cleanup EXIT

setsid ros2 launch "$S/sim_nogui_launch.py" robot:="$ROBOT" rviz_cfg:="$S/rviz/$ROBOT.rviz" \
    > "$OUT/sim.log" 2>&1 < /dev/null &
SIM=$!
timeout 40 bash -c 'until xwininfo -root -tree 2>/dev/null | grep -q "RViz\": (\"rviz2"; do sleep 1; done'
sleep 4
"$WS/build/ecn_manip/control" > "$OUT/control.log" 2>&1 &
CTRL=$!
sleep 2
python3 "$S/driver.py" "$ROBOT" "$OUT" 2>&1 | tee "$OUT/driver.log"
