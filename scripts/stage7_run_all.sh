#!/usr/bin/env bash
# Stage 7 A-D: diagnostic -> lateral weight shift -> guarded lift -> guarded step.
# WARNING: this is a separate experimental ROS 2/MuJoCo node, not the Stage 6 bridge.
set -Eeuo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

for required in scripts/stage7/stage7_experiment.py scripts/stage7/stage7_math.py \
                src/humanoid_sim/mujoco_models/humanoid_biped.xml Makefile; do
  if [[ ! -f "$required" ]]; then echo "Missing: $required" >&2; exit 1; fi
done
if ! command -v docker >/dev/null 2>&1 || ! docker info >/dev/null 2>&1; then
  echo 'Docker is unavailable. Ensure Docker is running and your user can access it.' >&2
  exit 1
fi
if docker ps -a --format '{{.Names}}' | grep -Fxq humanoid-stage7-all; then
  echo 'Another humanoid-stage7-all container exists. Stop that run first.' >&2
  exit 1
fi
python3 -m py_compile scripts/stage7/stage7_experiment.py scripts/stage7/stage7_math.py

if [[ "${STAGE7_SKIP_TESTS:-0}" != "1" ]]; then
  echo '==> Building the official project image and running project + Stage 7 unit tests'
  make test
else
  echo '==> SKIPPING baseline tests by explicit request (STAGE7_SKIP_TESTS=1)'
  docker image inspect humanoid-lab:humble >/dev/null || {
    echo 'Image not built. Run make test first.' >&2; exit 1;
  }
fi

RUN_DIR="$ROOT/results/local/stage7_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"
echo "==> Writing raw traces and summary to $RUN_DIR"
echo '==> Running live ROS2 experimental controller (independent MuJoCo plant)'
echo '==> 7A logs backward-push contact geometry; 7B/C/D have strict progression gates'
set +e
docker run --rm --name humanoid-stage7-all \
  -e ROS_DOMAIN_ID=67 \
  -e MUJOCO_GL=egl \
  -v "$ROOT/scripts/stage7:/stage7:ro" \
  -v "$ROOT/src/humanoid_sim/mujoco_models:/models:ro" \
  -v "$RUN_DIR:/results:rw" \
  humanoid-lab:humble \
  python3 /stage7/stage7_experiment.py \
    --model /models/humanoid_biped.xml \
    --output-dir /results \
    --shift-y-m "${STAGE7_SHIFT_Y_M:-0.075}" \
    --shift-ticks "${STAGE7_SHIFT_TICKS:-450}" \
    --ros --realtime 2>&1 | tee "$RUN_DIR/stage7_console.log"
exitcode=${PIPESTATUS[0]}
set -e

echo
if [[ -f "$RUN_DIR/stage7_summary.json" ]]; then
  python3 - "$RUN_DIR/stage7_summary.json" <<'PY'
import json,sys
x=json.load(open(sys.argv[1],encoding='utf-8'))
for stage in ['A','B','C','D']:
 print(f'  Stage 7{stage}: {x.get(stage)}')
if x.get('failure_reason'): print('  Reason:',x['failure_reason'])
print('  Samples:',x.get('n_samples'))
print('  Full JSON:',sys.argv[1])
PY
else
  echo 'No JSON report was generated; inspect stage7_console.log for startup failures.' >&2
fi

if [[ -s "$RUN_DIR/stage7_timeseries.csv" ]]; then
  python3 scripts/stage7/stage7_analyze.py "$RUN_DIR" || true
fi

echo "Results folder: $RUN_DIR"
if [[ "$exitcode" != "0" ]]; then
  echo 'Stage 7 did not pass all gates. This is an experiment result, not a publishable walking success.' >&2
fi
exit "$exitcode"
