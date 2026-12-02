#!/usr/bin/env bash
# One-at-a-time Isaac job queue for a shared station. Jobs are $Q/*.job bash files, run in name order,
# so lower names (diagnostics) run before queued suite cases. Exits when $Q/STOP exists and the queue is empty.
set -u
P=${XGP_R7_ROOT:?}; Q=$P/queue
own_busy() { pgrep -u "$(id -u)" -f "tests.acceptance.isaac.stick_click|tilt_diag.py" > /dev/null; }
guard() {
  while own_busy; do sleep 5; done
  for _ in $(seq 12); do
    if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then return 0; fi
    sleep 5
  done
  echo "STOP gpu busy: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2
}
while true; do
  job=$(ls $Q/*.job 2>/dev/null | sort | head -1)
  if [ -z "$job" ]; then
    [ -f $Q/STOP ] && { echo QUEUE_DONE; exit 0; }
    sleep 20; continue
  fi
  guard
  mv "$job" "$job.running"
  bash "$job.running" > "${job%.job}.log" 2>&1
  rc=$?
  mv "$job.running" "$job.done"
  echo "$(basename "$job" .job) exit=$rc $(tail -1 "${job%.job}.log" | cut -c1-160)"
done
