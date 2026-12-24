# HUMANOID-LAB

**ROS 2 Humble · MuJoCo · 12-actuator biped · Leg kinematics · Supported stepping · Free-base CoM balance · Contact diagnostics**

[![Python/MuJoCo tests](https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/actions/workflows/tests.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/actions/workflows/tests.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Research prototype](https://img.shields.io/badge/status-simulation%20research-orange)](#project-scope--honest-claims)

> **What is it?** HUMANOID-LAB is an open-source learning and research platform for studying a simplified humanoid's leg motion, balance control, safety supervision, and foot–ground interactions. It uses **two distinct, tested experimental configurations**: a *world-supported gait* and a *free-floating standing/balance robot*. **This is simulation-only. Independent dynamic walking, real hardware operation, and hardware safety have not been demonstrated.**

![Stage 6N forward push: recorded ROS-controlled MuJoCo pose replay with CoM and tilt overlay](docs/media/stage6n_ros_40N_forward.png)

**Jump to:** [Videos](#videos--simulation-gallery) · [Results](#measured-results) · [Architecture](#system-architecture) · [Run locally](#quick-start-docker-first) · [Stage 7](#stage-7-contact-aware-weight-transfer-research) · [Limitations](#project-scope--honest-claims) · [Roadmap](#roadmap)

## Why this project?

A humanoid's controller must do more than move its joints: it needs valid coordinate transforms and leg geometry, reliable feedback, sufficient ground reaction forces, and a way to handle faults. This repository develops those ideas through reproducible simulation experiments rather than claiming a walking capability from a video alone.

The platform separates **planned motion**, **controller actions**, and **measured physical outcomes**. Each result below specifies what was and was not verified.

## Videos & simulation gallery

| Demo | Watch | What it shows |
|---|---|---|
| **Project highlights** | [24-second portfolio reel](docs/media/humanoid_lab_portfolio_reel.mp4) | Short compilation of supported gait and free-base balance demonstrations. |
| **Stage 4 — supported stepping** | [Four-step simulation clip](docs/media/stage4_supported_stepping.mp4) | Alternating planned swings and observed joint motion; **the torso is fixed to the world**. |
| **Stage 6N — +40 N push** | [Forward-push replay](docs/media/stage6n_ros_40N_forward.mp4) | Recorded ROS-controlled MuJoCo poses with CoM/torso-tilt overlay. |
| **Stage 6N — −40 N push** | [Backward-push replay](docs/media/stage6n_ros_40N_backward.mp4) | Posture response; continuous support-polygon validity is a documented limitation in the separate Stage 6L validation. |
| **Stage 7 — contact and weight shift** | [Stage 7 experiment replay](docs/media/stage7_experiment_replay.mp4) | Actual recorded 7A and 7B poses; **7B FAIL, 7C/D NOT RUN**. |

**Screenshots from project demonstrations** (the screenshots are visual references, not extra validation):

| ROS 2 / RViz model view | MuJoCo push experiment |
|:---:|:---:|
| ![Simplified biped as displayed in RViz](docs/media/rviz_robot_model.webp) | ![MuJoCo biped during the push-injection demonstration](docs/media/mujoco_push_screenshot.webp) |

All replay MP4s visualize states captured during a previous MuJoCo simulation. **A replay does not rerun physics or prove a new independent trial.** See [Stage 6N recording method](docs/STAGE6N_ROS_VIDEO.md) and [Stage 7 experiment documentation](docs/STAGE7_EXPERIMENT_README.md).

## Project scope & honest claims

| Component | Verified capability | Not established |
|---|---|---|
| **Stage 4 — gait** | Four commanded alternating swing steps, right → left → right → left, through a supported-body controller | Unsupported walking, measured pelvis travel, independent landing accuracy |
| **Stage 6 — balance** | Free-floating standing and recovery of posture metrics under tested ±40 N simulated pushes | Universal push recovery or continuously valid support during backward push |
| **Stage 7A — contact diagnostics** | Fresh −40 N contact-force/contact-geometry trace captured | A PASS for continuous backward contact support |
| **Stage 7B — lateral transfer** | Bounded PI roll controller produced 71 mm measured CoM-Y shift and 65.2% left-foot load share | The 70% acceptance criterion was **not met** |
| **Stage 7C/D — foot lift and step** | Experimental code and gated test definitions exist | These phases were **not run** in the published trial |
| **State estimation** | Model-derived CoM from simulator base pose and joint feedback | Independently validated IMU/contact/encoder-only floating-base localization |
| **Actuation** | MuJoCo joint-position actuators and constrained experimental controllers | Whole-body inverse-dynamics torque QP, physical motor interface |

No commercial humanoid, Unitree G1, or physical robot hardware is used or claimed.

## Robot and simulation model

| Property | Model configuration |
|---|---|
| Platform | Simplified two-leg humanoid, torso and feet |
| Actuators | **12** (6 per leg: hip yaw/roll/pitch, knee pitch, ankle pitch/roll) |
| Leg links | 0.30 m thigh + 0.30 m shank |
| Hip separation | 0.20 m |
| Free-base generalized positions/velocities | `nq=19`, `nv=18` (3-position + 4-quaternion + 12 joints; 18 velocities) |
| Simulation | MuJoCo, 1 ms model timestep; ROS bridge nominally 100 Hz |
| ROS distribution | ROS 2 Humble inside Docker |

Model files: [`humanoid_biped_supported.xml`](src/humanoid_sim/mujoco_models/humanoid_biped_supported.xml) (fixed torso) and [`humanoid_biped.xml`](src/humanoid_sim/mujoco_models/humanoid_biped.xml) (floating torso). The floating base is **underactuated**: the six base velocities have no dedicated motors.

## System architecture

The supported gait and free-base balance experiments are **separate launch/controller configurations**. Do not start two publishers for `/mujoco_bridge/joint_commands` against the same bridge.

```text
                  ┌─────────────────────────────┐
                  │ ROS 2 / Mission & Safety    │
                  └──────────────┬──────────────┘
                                 │
             ┌───────────────────┴────────────────────┐
             │                                        │
   STAGE 4: WORLD-SUPPORTED                STAGE 6: FREE-BASE STANDING
   Footstep sequence                        Floating-base MuJoCo
   Quintic X / raised-cosine Z             /torso_pose + /joint_states
   Sagittal leg inverse kinematics          Model-based CoM estimator
   Motion controller + safety              Bounded CoM-X ankle-PD
             │                                        │
             └───────────────────┬────────────────────┘
                                 │ (one pipeline at a time)
                     /mujoco_bridge/joint_commands
                                 │
                    12-actuator MuJoCo physics
                                 │
                  joint / IMU / force / contact data
```

**Stage 7 is a distinct, experimental harness:** one ROS telemetry node owns its own MuJoCo physics plant, computes contact geometry and tries a gated lateral weight shift. It is not yet a multi-node whole-body walking controller. The experiment keeps 7C/7D disabled when 7B fails.

### Implemented packages

| Package / directory | Responsibility |
|---|---|
| [`humanoid_sim`](src/humanoid_sim/) | Supported/free-base MJCF, ROS bridge, simulation joint/IMU/contact feedback and bounded push injection |
| [`humanoid_description`](src/humanoid_description/) | Robot description and RViz display |
| [`humanoid_kinematics`](src/humanoid_kinematics/) | Analytic planar two-link leg FK/IK |
| [`humanoid_gait_planner`](src/humanoid_gait_planner/) | Alternating footsteps and smooth swing targets |
| [`humanoid_motion_controller`](src/humanoid_motion_controller/) | IK-based supported-leg command composition, tracking/fault handling |
| [`humanoid_state_estimator`](src/humanoid_state_estimator/) | IMU attitude/contact signals and separate model-based CoM reconstruction |
| [`humanoid_balance_controller`](src/humanoid_balance_controller/) | Ankle balance feedback, CoM PD and capture-point math helpers |
| [`humanoid_mission_manager`](src/humanoid_mission_manager/) | Mission sequencing: stand, shift, step, walk, stop and hold |
| [`humanoid_safety`](src/humanoid_safety/) | Feedback freshness, contact/tracking fault logic and state gating |
| [`humanoid_benchmarks`](src/humanoid_benchmarks/) | Reproducible simulation tests and analyses |
| [`humanoid_bringup`](src/humanoid_bringup/) | Stage-specific ROS launch and configuration |
| [`humanoid_hardware`](src/humanoid_hardware/) | Example configuration only; **not** a working hardware interface |
| [`scripts/stage7/`](scripts/stage7/) | Separate gated experimental test, contact logs, diagnostics and pose replay |

### Controller and kinematics concepts

The supported planner uses a two-link sagittal leg model and a fixed torso; the ankle reference approximately counter-rotates hip and knee pitch to preserve nominal foot pitch. Horizontal swing movement uses the minimum-jerk/quintic interpolation `10τ³ − 15τ⁴ + 6τ⁵`, while foot clearance uses a raised cosine.

The Stage 6 controller regulates sagittal CoM position/velocity through bounded, rate-limited **ankle pitch position references**, not motor-torque commands:

```text
ankle_reference_correction = -Kp * (CoM_x - reference_x) - Kd * CoM_velocity_x
```

The support diagnostic builds a 2D convex hull of loaded MuJoCo foot–floor contact points and evaluates the projected CoM's signed margin. This is a **quasi-static geometric check**, not a full ZMP/CoP or whole-body dynamic-stability proof.

## Measured results

### Stage 4 — world-supported stepping

The planner completed a commanded four-swing sequence (`right → left → right → left`). This demonstrates ROS mission sequencing, foot target generation, leg IK, and joint-command execution in the **supported rig**. It does **not** measure unsupported distance traveled.

### Stage 6L — free-base ±40 N disturbance tests

These values come from the **separate November 4 ROS validation trials**, not the Stage 6N rendered video runs:

| Metric | +40 N forward | −40 N backward |
|---|---:|---:|
| Peak CoM X displacement | 18.37 mm | 35.74 mm |
| Maximum torso tilt | 3.202° | 4.212° |
| Final CoM X displacement | +0.11 mm | −0.16 mm |
| Valid sampled post-push 2D support polygons | **325/325** | **286/325** |
| Invalid/degenerate polygons | **0** | **39** |
| Minimum margin *among valid polygons* | 41.98 mm | 33.43 mm |
| Posture-recovery criterion | PASS | PASS |
| Strict continuous-support criterion | **PASS** | **FAIL** |

Stage 6M grouped the backward invalid contact polygons into one interval of about **0.78 s**. Both feet still carried load, but the loaded points did not form a valid 2D support region throughout that interval. The backward result must not be relabeled PASS. See [Stage 6 ROS report](docs/STAGE6_ROS_PUSH_RECOVERY_VALIDATION_2026-11-04.md) and [contact-window analysis](results/validation/stage6m_contact_window_summary.json).

### Stage 7 — contact-aware weight-transfer research

Stage 7A and Stage 7B are **independent from Stage 6**. Stage 7A recorded a new −40 N experiment; Stage 7B starts from a reset simulation state.

| Trial | Requested CoM shift | Measured CoM-Y shift | Left-foot normal-load fraction | Gate |
|---|---:|---:|---:|---|
| Nov 16, proportional/derivative control | 65 mm | 40.76 mm | 58.92% | FAIL |
| Nov 16, proportional/derivative control | 75 mm | ~47 mm | 60.2% | FAIL |
| Dec 24, bounded integral feedback | 75 mm | **71 mm** | **65.2%** | **FAIL** |

The Stage 7B acceptance test requires **at least 70%** left-foot load, plus CoM/tilt and contact-validity gates. In the December 24 run, the selected 7B polygon-validity ratio was 100%, but **the load-transfer criterion failed**. Stage 7C right-foot lift and 7D forward step were **NOT RUN**. In the independent 7A backward test, **45 invalid sampled contact polygons** were recorded in the post-push window.

**Tests:** The December 24 Ubuntu Docker run reported **101 automated tests passing**. Passing software tests is not equivalent to the physics acceptance test passing. Read [Stage 7 experimental design](docs/STAGE7_EXPERIMENT_README.md), [PI tuning follow-up](docs/STAGE7B_PI_FOLLOWUP.md), and [Stage 7 progress notes](docs/STAGE7_PROGRESS_2026-12-11.md).

## Quick start (Docker-first)

Requirements: Linux/Ubuntu, Docker access, GNU Make, enough disk space for the ROS 2 image. ROS 2 Humble runs **inside the container**; no host ROS installation is required. Internet connectivity is needed for initial image/dependency downloads.

```bash
git clone https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab.git
cd humanoid_lab
make test                 # build Docker image and run Python/MuJoCo tests
make validate-supported   # fixed-torso benchmark
make stage4               # headless supported stepping (NOT free walking)
```

For GUI demos, use the stage-specific helper and its documented display environment:

```bash
bash scripts/stage4_supported_walk_gui.sh
# Use scripts/stage4_trigger_steps.sh if instructed by the helper/its console.
```

The GUI helper may require X11 access on the host. A viewer shutdown error is not evidence that the physics test succeeded; inspect the experiment logs and reported status separately.

### Reproduce a new Stage 6N push-recovery recording

```bash
bash scripts/stage6n_make_ros_sim_video.sh both
```

This captures new ROS-controlled MuJoCo states for separate forward/backward trials and renders MP4s under `results/local/`. The resulting MP4s are **offline pose replays**, not additional physics rollouts. The archived Stage 6L CSVs came from validation helpers not all committed, so this command does not claim byte-for-byte regeneration of those measurements.

### Run Stage 7A–D experimental sequence

```bash
STAGE7_SHIFT_Y_M=0.075 bash scripts/stage7_run_all.sh
bash scripts/stage7_render_video.sh
```

The Stage 7 runner executes its phases in order with **physical acceptance gates**. A nonzero exit code can mean an intended experimental FAIL; always inspect the saved JSON and CSV before interpreting it as an installation problem. If 7B fails, 7C/D will not run.

New data and videos are saved to timestamped, Git-ignored `results/local/stage7_YYYYMMDD_HHMMSS/` folders. Expect a summary JSON, per-sample telemetry CSV, contact JSONL and, after rendering, a pose-replay MP4. **Do not substitute animation frames for missing experiment data.**

To regenerate the short project-highlight reel from existing published clips:

```bash
bash scripts/make_portfolio_reel.sh
```

### Test-suite note

If `pytest` on the Ubuntu **host** reports a ROS `launch_testing`/`pluggy` hook incompatibility, prefer `make test`: the official Docker test invocation disables third-party pytest plugin autoloading.

## Research limitations

- **No independent free-base walking:** Stage 4 fixes the torso; Stage 7 did not advance beyond weight transfer in its documented final trial.
- **No generalized recovery guarantee:** Stage 6L backward 40 N failed continuous support-polygon validity.
- **Not a hardware estimator:** CoM reconstruction uses the simulator's base pose, not independently estimated hardware localization.
- **No full spatial walking IK or contact-constrained torque QP:** the currently demonstrated gait uses sagittal IK and joint-position references.
- **No physical safety certification:** simulated watchdogs and fault handling do not establish human-safe robot operation.
- **No invented performance claims:** planned foot targets, rendered video poses and passing unit tests are different types of evidence.

## Roadmap

1. Diagnose and fix backward-push edge contact and degenerate support geometry.
2. Close the Stage 7B lateral load-transfer gap while keeping the 70% acceptance threshold.
3. Demonstrate a measured, stable **single-support foot lift and return** with free torso.
4. Verify one forward step with measured touchdown, stance load and post-step stabilization.
5. Only then integrate repeating footstep selection, full spatial IK, capture-point replanning, and potentially constrained whole-body torque control.

## Further documentation

- [Architecture and design trade-offs](docs/ARCHITECTURE.md)
- [Stage 4 supported stepping video notes](docs/STAGE4_SUPPORTED_STEPPING_VIDEO.md)
- [Stage 6N capture/replay procedure](docs/STAGE6N_ROS_VIDEO.md)
- [Stage 6 ROS push-recovery validation](docs/STAGE6_ROS_PUSH_RECOVERY_VALIDATION_2026-11-04.md)
- [Stage 7 experimental runner and acceptance gates](docs/STAGE7_EXPERIMENT_README.md)
- [Stage 7B PI controller follow-up](docs/STAGE7B_PI_FOLLOWUP.md)
- [Stage 7 progress and publishing checklist](docs/STAGE7_PROGRESS_2026-12-11.md)
- [Recorded validation artifacts](results/validation/)

## Author and portfolio

Project by [HARSHAVARDHAN-SEKAR](https://github.com/HARSHAVARDHAN-SEKAR). For a short overview, watch the [portfolio reel](docs/media/humanoid_lab_portfolio_reel.mp4), then consult the measurable experiment results above and the linked source code. Feedback and reproducible bug reports are welcome.

## License

MIT — see [LICENSE](LICENSE).
