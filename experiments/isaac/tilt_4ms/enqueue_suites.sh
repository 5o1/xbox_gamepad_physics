#!/usr/bin/env bash
# Enqueue the full-suite variants (priority 5) for the 4 ms tilt diagnosis.
set -eu
P=${XGP_R7_ROOT:?}; H=$P/helpers; C=$P/code_main/tests/acceptance
k=0
for spec in "v1_default_gpu v1 cuda:0 physx_default" "v1_production_cpu v1 cpu production" \
            "v2_production_gpu v2 cuda:0 production" "v2_default_gpu v2 cuda:0 physx_default" \
            "v2_production_cpu v2 cpu production" "v1_production_gpu v1 cuda:0 production"; do
  set -- $spec; variant=$1 suite=$2 device=$3 config=$4; k=$((k+1)); i=0
  for case in $(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))"); do
    i=$((i+1))
    bash $H/enqueue.sh 5_$k $(printf %02d $i)_${variant}_$case $variant $case $device -- --scene-config $config --suite $C/data/ruling20_sdf303_$suite.json
  done
done
ls $P/queue | wc -l
