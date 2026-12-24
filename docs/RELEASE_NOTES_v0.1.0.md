# HUMANOID-LAB v0.1.0 — Simulation research prototype

**Suggested GitHub release type: Pre-release.** This is an evidence-backed portfolio snapshot of ROS 2/MuJoCo experiments, **not** a release of independently walking humanoid software.

## Highlights
- 12-actuator simplified biped in MuJoCo; supported and free-floating model configurations.
- ROS 2 Humble launch, model, gait, safety, state-feedback and validation packages.
- Supported four-swing demonstration; free-base standing CoM feedback with ±40 N push-recovery experiments.
- Contact polygon measurements document the limits of posture-based stability conclusions.
- Stage 7 contact monitoring and experimental lateral roll PI: 71 mm CoM shift, 65.2% left-foot normal-load share; 70% acceptance gate not reached; single-support and forward step not executed.
- Docker regression suite: 101 tests passed in the December 24, 2026 run.
- Videos: [portfolio reel](../docs/media/humanoid_lab_portfolio_reel.mp4), [supported stepping](../docs/media/stage4_supported_stepping.mp4), [forward push](../docs/media/stage6n_ros_40N_forward.mp4), [backward push](../docs/media/stage6n_ros_40N_backward.mp4), [Stage 7 experiments](../docs/media/stage7_experiment_replay.mp4).

## Verification boundaries
Stage 4 torso is mechanically fixed. Stage 6L backward push failed continuous support-polygon validity (39 invalid out of 325 samples); independent Stage 7A recorded 45 invalid samples in its own backward trial. Stage 6N/7 MP4s replay captured MuJoCo poses and do not provide additional physics validation. Stage 7B failed its specified left-load gate and Stage 7C/D were not run.

## Reproduction

```bash
git clone https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab.git
cd humanoid_lab
make test
make stage4
bash scripts/stage6n_make_ros_sim_video.sh both
STAGE7_SHIFT_Y_M=0.075 bash scripts/stage7_run_all.sh
```

The Stage 7 command is expected to exit nonzero when a physical acceptance criterion fails; inspect the saved run summary before interpretation.

## Upcoming
Contact-geometry diagnosis, robust lateral load shift, verified single support and a first measured free-base step.
