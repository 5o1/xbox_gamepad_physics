#!/usr/bin/env bash
# enqueue.sh PRIORITY NAME VARIANT_DIR CASE DEVICE [ENV=VAL ...] -- [stick_click args...]
# Writes $Q/PRIORITY_NAME.job running tilt_diag.py (instrumented T4) for one case.
set -eu
P=${XGP_R7_ROOT:?}; Q=$P/queue; mkdir -p $Q
prio=$1 name=$2 variant=$3 case=$4 device=$5; shift 5
envs=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do envs+=("$1"); shift; done; [ $# -gt 0 ] && shift
C=$P/code_main/tests/acceptance
out=$P/output/$variant/T4_$case
cat > $Q/${prio}_${name}.job <<JOB
#!/usr/bin/env bash
out=$out
if [ -f \$out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' \$out/result.json; then echo skip-existing; exit 0; fi
mkdir -p $P/logs/$variant
env ${envs[@]:-} XGP_R7_ROOT=$P XGP_R7_PYTHON=${XGP_R7_PYTHON:?} XGP_R7_DEVICE=$device XGP_R7_TIMEOUT_S=1800 XGP_R7_CODE=$P/code_main XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log \\
  bash $P/helpers/run_remote.sh $P/helpers/tilt_diag.py --resources $P/resources/main --output \$out \\
  --protocol $C/isaac/stick_click_protocol.json --test T4 --case-id $case $* > $P/logs/$variant/$case.log 2>&1
rc=\$?
[ -f \$out/diag.jsonl ] && gzip -f \$out/diag.jsonl
python3 -I -c "import json;d=json.load(open('\$out/result.json'));print('rc',\$rc,d['status'],(d.get('score') or {}).get('target_min'))"
JOB
