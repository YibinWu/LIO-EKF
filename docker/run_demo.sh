#!/usr/bin/env bash
# Play the complete street_08 sequence at real time into lio_ekf_node and score the trajectory.
set -eo pipefail
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-/out}
RATE=${RATE:-1}
HERE=$(cd "$(dirname "$0")" && pwd)
BAG=$DATA_DIR/street_08_lidar_imu.bag
TRUTH=$DATA_DIR/street_08_gt.txt
if [[ ! -f $BAG || ! -f $TRUTH ]]; then
  echo "[demo] no data in $DATA_DIR: run docker/fetch_data.py <data> on the host first"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
ROS_HOME=$(mktemp -d)
export ROS_HOME ROSCONSOLE_STDOUT_LINE_BUFFERED=1
export LIO_EKF_TIMING=$OUT_DIR/correction_ms.txt
rm -f "$OUT_DIR"/odo.txt "$OUT_DIR"/odo_tum.txt "$LIO_EKF_TIMING"

echo "[demo] load average at start: $(cut -d' ' -f1-3 /proc/loadavg)"
roslaunch "$HERE/headless.launch" outputdir:="$OUT_DIR" > "$OUT_DIR/node.log" 2>&1 &
LAUNCH=$!
trap 'kill "$LAUNCH" 2>/dev/null || true; wait "$LAUNCH" 2>/dev/null || true' EXIT
until rostopic list 2>/dev/null | grep -q '^/odometry$'; do
  kill -0 "$LAUNCH" || { cat "$OUT_DIR/node.log"; echo "[demo] RESULT: FAIL"; exit 1; }
  sleep 1
done

echo "[demo] playing $(basename "$BAG") at ${RATE}x"
rosbag play --quiet --delay=3 --rate="$RATE" "$BAG" < /dev/null
# The node keeps a queue; wait until it writes no more poses.
last=-1
now=$(wc -l < "$OUT_DIR/odo_tum.txt")
while [[ $now != "$last" ]]; do
  sleep 5
  last=$now
  now=$(wc -l < "$OUT_DIR/odo_tum.txt")
done
echo "[demo] load average at end: $(cut -d' ' -f1-3 /proc/loadavg)"
# The node has its own SIGINT handler and keeps running (roslaunch ends it after 15 s with
# SIGTERM), so ask it to stop through ROS. Every pose is already in the file.
timeout 30 rosnode kill /lio_ekf_node > /dev/null || echo "[demo] the node had already ended"
for _ in {1..30}; do
  kill -0 "$LAUNCH" 2>/dev/null || break
  sleep 1
done
kill "$LAUNCH" 2>/dev/null || true

python3 "$HERE/evaluate.py" "$TRUTH" "$OUT_DIR" | tee "$OUT_DIR/result.txt"
grep -q "RESULT: PASS" "$OUT_DIR/result.txt"
