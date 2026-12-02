#!/usr/bin/env bash
# enqueue_stop.sh PRIORITY NAME DEVICE [stop_angle.py args...]: one minimal stop-angle run as a queue job.
set -eu
P=${XGP_R7_ROOT:?}; Q=$P/queue; mkdir -p $Q
prio=$1 name=$2 device=$3; shift 3
out=$P/output/stop_angle/$name
cat > $Q/${prio}_${name}.job <<JOB
#!/usr/bin/env bash
[ -f $out/stop_angle.json ] && { echo skip-existing; exit 0; }
mkdir -p $P/logs/stop_angle
XGP_R7_ROOT=$P XGP_R7_PYTHON=${XGP_R7_PYTHON:?} XGP_R7_DEVICE=$device XGP_R7_TIMEOUT_S=900 XGP_R7_CODE=$P/code_main XGP_R7_KIT_LOG=$P/logs/stop_angle/kit_$name.log \\
  bash $P/helpers/run_remote.sh $P/helpers/stop_angle.py --resources $P/resources/main --output $out $* > $P/logs/stop_angle/$name.log 2>&1
rc=\$?
grep -h STOP_ANGLE $P/logs/stop_angle/$name.log | cut -c1-400 || echo "rc \$rc no summary"
JOB
