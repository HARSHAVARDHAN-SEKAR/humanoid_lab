#!/usr/bin/env bash
# Render captured Stage 7 states as an MP4; preserves failure labels.
set -Eeuo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
if [[ $# -ge 1 ]]; then
  RUN_DIR="$(realpath "$1")"
else
  RUN_DIR="$(find "$ROOT/results/local" -mindepth 1 -maxdepth 1 -type d -name 'stage7_20*' | sort | tail -1)"
fi
[[ -n "$RUN_DIR" && -f "$RUN_DIR/stage7_qpos.npz" ]] || { echo 'Missing stage7_qpos.npz. Re-run Stage 7 using the instrumented runner first.' >&2; exit 1; }
[[ -f "$RUN_DIR/stage7_summary.json" ]] || { echo 'Missing Stage 7 summary' >&2;exit 1; }
[[ -f "$RUN_DIR/stage7_timeseries.csv" ]] || { echo 'Missing Stage 7 CSV' >&2;exit 1; }
[[ -f "$ROOT/scripts/stage7/stage7_render_video.py" ]] || { echo 'Missing video render script' >&2; exit 1; }
docker image inspect humanoid-lab:humble >/dev/null
MODE="${MUJOCO_GL:-egl}"
set +e
docker run --rm -e MUJOCO_GL="$MODE" \
    -v "$ROOT/scripts/stage7:/stage7:ro" \
    -v "$ROOT/src/humanoid_sim/mujoco_models:/models:ro" \
    -v "$RUN_DIR:/results:rw" \
    humanoid-lab:humble \
    python3 /stage7/stage7_render_video.py \
      --run-dir /results --model /models/humanoid_biped.xml \
      --output /results/stage7_experiment_replay.mp4
STATUS=$?
set -e
if [[ "$STATUS" != 0 ]]; then
  echo 'Render failed. Try MUJOCO_GL=osmesa bash scripts/stage7_render_video.sh PATH_TO_RUN' >&2
  exit "$STATUS"
fi
echo "Video: $RUN_DIR/stage7_experiment_replay.mp4"
