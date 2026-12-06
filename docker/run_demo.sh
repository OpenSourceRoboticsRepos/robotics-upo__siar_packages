#!/bin/bash
# Headless replay of Experiment 1 of "RGBD-based Robot Localization in Sewer Networks"
# (IROS 2017) with amcl_sewer on the extracted subset of the public bag.
# env: DATA=/data/exp1.pkl  RATE=4  DURATION=(all)  OUT=/tmp/siar_out
#      MAX_MEAN_ERR=3.0 (PASS threshold on the mean AMCL error at manholes, m)
set -e
source /ws/devel/setup.bash
DATA=${DATA:-/data/exp1.pkl}; RATE=${RATE:-4}; OUT=${OUT:-/tmp/siar_out}; MAX_MEAN_ERR=${MAX_MEAN_ERR:-3.0}
mkdir -p "$OUT"; rm -f "$OUT"/errors.tsv
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11470}
PORT=${ROS_MASTER_URI##*:}; PORT=${PORT%%/*}
if [ ! -f "$DATA" ]; then
  echo "[demo] $DATA not found. Create it on the host with docker/fetch_bag_subset.py (see Dockerfile header)."
  echo "[demo] RESULT: FAIL"; exit 1
fi
echo "[demo] building subset bag from $DATA"
python /ws/src/siar_packages/docker/make_bag.py "$DATA" "$OUT/exp1_subset.bag" "${DURATION:-}"
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
sleep 4
roslaunch -p "$PORT" /ws/src/siar_packages/docker/amcl_experiment_1_headless.launch out_dir:="$OUT" > "$OUT/amcl.log" 2>&1 &
LPID=$!
python /ws/src/siar_packages/docker/eval_localization.py __name:=eval_localization \
  _gt_file:=/ws/src/localization_siar/manhole_detector/test/input_vector_2017-01-17-10_ground_truth \
  _out:="$OUT/errors.tsv" _initial_x:=3.0 _initial_y:=3.0 _initial_a:=0.73 > "$OUT/eval.log" 2>&1 &
EPID=$!
sleep 6
# first 4 s at real time so that amcl_node grabs its initial odom TF, then the rest at RATE
echo "[demo] replaying bag (rate $RATE)"
rosbag play -q --clock -u 4 > /dev/null "$OUT/exp1_subset.bag"
rosbag play -q --clock -s 4 -r "$RATE" "$OUT/exp1_subset.bag" > /dev/null
sleep 3
kill $EPID $LPID 2>/dev/null || true; sleep 2; pkill -f roscore || true
echo "[demo] amcl_node: $(grep -c 'Translation update' "$OUT/amcl.log") odometry updates, $(grep -c 'Performing Update with Manhole' "$OUT/amcl.log") manhole-weighted updates, $(grep -c 'In a fork' "$OUT/amcl.log") fork-weighted updates"
echo "[demo] per-manhole results (row id gt_x gt_y amcl_x amcl_y amcl_err odom_x odom_y odom_err):"
cat "$OUT/errors.tsv"
python - "$OUT/errors.tsv" "$MAX_MEAN_ERR" <<'PY'
import sys, numpy as np
try: e = np.atleast_2d(np.loadtxt(sys.argv[1]))
except Exception: e = np.zeros((0, 10))
if e.size == 0:
    print('[demo] no manhole passages evaluated'); print('[demo] RESULT: FAIL'); sys.exit(1)
a, o = e[:, 6], e[:, 9]
print('[demo] manholes evaluated: %d' % len(a))
print('[demo] AMCL-sewer error: mean %.2f m, median %.2f m, max %.2f m' % (a.mean(), np.median(a), a.max()))
print('[demo] odometry-only error: mean %.2f m, median %.2f m, max %.2f m' % (o.mean(), np.median(o), o.max()))
ok = a.mean() < float(sys.argv[2])
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL')); sys.exit(0 if ok else 1)
PY
