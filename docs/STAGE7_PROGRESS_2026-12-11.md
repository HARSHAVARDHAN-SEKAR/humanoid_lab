# HUMANOID-LAB publication checklist — December 11, 2026

## Scope

The validated project comprises ROS 2 Humble + MuJoCo simulation of a 12-actuator biped, Stage 4 **world-fixed-torso supported stepping**, and Stage 6 **free-floating standing / bounded push recovery**. Do not describe this as continuous free-base walking or a hardware test.

Stage 7 is an **experimental work in progress**. Tests before the PI update: 96 passing in the official Docker image. Following the PI update, the complete regression suite must be rerun before claiming its updated total. The host `launch_testing` plugin mismatch can be avoided via `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest ...` or by using the Docker Makefile test target.

### Stage 7 recorded trials

| Trial | CoM Y shift | Left foot load share | Stage B result |
|---|---:|---:|---|
| Nov 16, 65 mm reference (PD) | 40.76 mm | 58.92% | FAIL |
| Nov 16, 75 mm reference (PD) | 47.1 mm | 60.2% | FAIL |
| Dec 11, 75 mm reference (PI) | 71 mm | 65.2% | FAIL |

For Dec 11, Stage 7A recorded 45 invalid support-polygon samples in a separate backward-push diagnostic trial. Stages 7C and 7D were NOT_RUN because Stage 7B missed the 70% left-load acceptance gate. Never mark C/D as success based on a generated command or rendered animation.

## Capture and render

1. Place the updated `scripts/stage7/stage7_experiment.py`, new `scripts/stage7/stage7_render_video.py`, and `scripts/stage7_render_video.sh` into the repository. This instrumentation preserves the PI controller law, thresholds and command path; it only records simulation `qpos` for video replay. The controller does not use this ground-truth recording as feedback.
2. Run: `STAGE7_SHIFT_Y_M=0.075 bash scripts/stage7_run_all.sh` (or `STAGE7_SKIP_TESTS=1 ...` only after a recent successful official Docker test).
3. Run: `bash scripts/stage7_render_video.sh`. It chooses the latest real `stage7_20*` run, excluding the `stage7_before_pi` backup folder.
4. Check the MP4 under the new results folder. The video always labels failed stages honestly; it never creates imaginary foot-lift frames.

For a ready-to-post video of the completed Stage 4/6 milestones, instead run:

```bash
bash scripts/make_portfolio_reel.sh
```

This produces `results/local/humanoid_lab_portfolio_reel.mp4`, built from the existing verified demo files in `docs/media/`. The replay clips are visualizations of captured robot states, not fresh physics simulations.

## Publish code to GitHub safely

Review `git status --short` and `git diff --stat` first. Do not run `git add -A`; there are unrelated untracked screen recordings and a README backup. Explicitly stage only the intended files. For example:

```bash
git add scripts/stage7_run_all.sh \
  scripts/stage7/stage7_math.py scripts/stage7/stage7_experiment.py \
  scripts/stage7/stage7_analyze.py scripts/stage7/stage7_render_video.py \
  scripts/stage7_render_video.sh scripts/make_portfolio_reel.sh \
  tests/test_stage7_math.py tests/test_stage7_roll_pi.py \
  docs/STAGE7_EXPERIMENT_README.md docs/STAGE7B_PI_FOLLOWUP.md \
  docs/STAGE7_PROGRESS_2026-12-11.md

git diff --cached --check
git diff --cached --stat
git commit -m "Document Stage 7 experimental weight transfer and add replay tools"
git push -u origin experiment/stage7-all-in-one
```

If adding a selected MP4 to GitHub, inspect size and frame labels before adding it. Prefer one curated video rather than raw multi-gigabyte recordings. Use GitHub branch + PR; merge only after review. The previous Stage 6 README's research-prototype warning should remain visible.

## LinkedIn description

Publish the verified Stage 4/6 demo reel, and make clear that Stage 7 is ongoing. The local Stage 7 result does not yet support claims of unsupported walking.
