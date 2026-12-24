# HUMANOID-LAB — Technical Project Report and Full-Body Development Roadmap

**Version:** v0.1.0 research snapshot (proposed pre-release)  
**Date:** 24 December 2026  
**Author:** Harshavardhan Sekar  
**Platform:** ROS 2 Humble · MuJoCo · Python · Docker  
**Repository:** https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab

> **Scope:** Evidence-backed simulation research. No independent humanoid walking, physical Unitree G1 robot, or certified hardware safety is claimed.


## Executive summary

HUMANOID-LAB is an open-source, simulation-only research prototype for a simplified 12-actuator biped. It studies ROS 2/MuJoCo integration, analytic leg kinematics, supported footstep sequencing, free-floating standing balance, contact diagnostics, and evidence-based experimentation. This report documents the version-controlled system as of 24 December 2026 and defines the engineering path to a full-body humanoid.

> **Key point:** Release decision: the current work is appropriate for a clearly labeled v0.1.0 simulation-research pre-release. It is not a validated independent-walking humanoid, a Unitree G1 implementation, or a hardware safety demonstration.

| Demonstration | Evidence-backed result | Boundary |
| --- | --- | --- |
| Stage 4: supported stepping | Four commanded right-left-right-left swing steps | Torso fixed to world; no independent dynamic walking |
| Stage 6: free-base standing | Posture recovery in recorded +/-40 N tests | Backward push failed strict continuous 2D support-polygon diagnostic |
| Stage 7: contact and weight shift | 71 mm CoM-Y shift; 65.2% left-foot load | 70% gate failed; foot lift/forward step not run |
| Software verification | 101 Python/MuJoCo tests passed in Ubuntu Docker, 24 Dec 2026 | Does not substitute for physical gait acceptance |

Repository: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab  |  Current main merge: 18e695d (README/portfolio PR #5). The v0.1.0 report is a newly prepared publication artifact; at writing time the release itself was not confirmed published.


## 1. Problem statement and research objectives

Humanoid locomotion combines joint-space control, multi-body geometry, momentum regulation, ground contact, and safety. Demonstrating leg motion while the pelvis is fixed does not establish self-balanced walking; conversely, recovering an upright posture after a push does not guarantee that the ground contacts maintained a valid support region throughout the disturbance.

- Build a reproducible ROS 2 Humble + MuJoCo experiment stack with a simple biped and explicit safety boundaries.
- Verify leg FK/IK, smooth swing trajectories, mission sequencing and measured joint motion in the supported rig.
- Evaluate free-floating CoM feedback during bounded simulated torso disturbances, including contact geometry.
- Use strict acceptance gates for lateral weight transfer and refrain from claims of unsupported walking until measured.
- Evolve toward a visually complete full-body humanoid only after protecting the reproducible baseline.

## 2. Robot model and dynamics


![Figure 1. Current simplified biped versus proposed full-body expansion. Right-hand model is conceptual, not implemented.](media/report_current_vs_future.png)

*Figure 1. Current simplified biped versus proposed full-body expansion. Right-hand model is conceptual, not implemented.*

| Parameter | Current prototype |
| --- | --- |
| Actuated leg joints | 12 total: hip yaw / roll / pitch, knee pitch, ankle pitch / roll per leg |
| Geometry | Thigh 0.30 m; shank 0.30 m; hip separation 0.20 m |
| Free-base coordinates | nq = 19; nv = 18; nu = 12. Four quaternion coordinates describe three rotational DOFs. |
| Model mass | Approximately 24.9 kg in the simplified MuJoCo model |
| Physics/controller timing | MuJoCo model timestep 0.001 s; nominal ROS bridge/control period 0.01 s |
| Models | humanoid_biped_supported.xml (fixed torso); humanoid_biped.xml (floating torso) |

The torso is not absent: it is modeled as a simple rigid body with no articulated waist, arms, neck or head. This was an intentional reduction in complexity to isolate leg control and contact physics before introducing upper-body momentum and coupled dynamics.

The standard floating-base equation is M(q) vdot + h(q,v) = S^T tau + Jc(q)^T lambda, where S selects the 12 actuated joints. The six floating-base velocities have no dedicated motors. Current tests command MuJoCo position actuators; there is no verified whole-body inverse-dynamics torque QP.


## 3. Software architecture and experimental configurations


![Figure 2. Existing Stage 4 and Stage 6 pipelines are separate modes; Stage 7 owns its own experimental MuJoCo plant.](media/report_architecture.png)

*Figure 2. Existing Stage 4 and Stage 6 pipelines are separate modes; Stage 7 owns its own experimental MuJoCo plant.*

Implemented packages include humanoid_sim (MuJoCo models and ROS bridge), humanoid_description (URDF/RViz), humanoid_kinematics (analytic sagittal IK), humanoid_gait_planner (footstep and swing targets), humanoid_motion_controller (joint references and fault response), humanoid_state_estimator (IMU and model-based CoM), humanoid_balance_controller (ankle PD and capture-point helpers), humanoid_mission_manager (FSM), humanoid_safety, humanoid_benchmarks, humanoid_bringup and example-only humanoid_hardware configuration.

Stage 4 and Stage 6 require mutually exclusive actuator command publishers when using the shared MuJoCo bridge. Stage 7 is a distinct ROS telemetry harness using a separate simulator-owned plant; it is not an integrated multi-node whole-body walking stack.

| Mode | Authoritative control path | Primary observation |
| --- | --- | --- |
| Stage 4 | Footstep + swing planner -> analytic IK -> joint-position controller | Commanded swing sequence and joint feedback |
| Stage 6 | Simulator base pose + joints -> CoM estimator -> bounded ankle pitch PD | CoM displacement, torso tilt, support polygon |
| Stage 7 | Separate MuJoCo plant + contact logging + lateral roll PI + gates | Foot load split, CoM-Y, contact geometry; C/D blocked if B fails |


## 4. Methods: supported gait and CoM feedback


### 4.1 Supported gait

For the planar two-link leg of length l1 = l2 = 0.30 m, ankle position relative to the hip is x = l1 sin(qh) + l2 sin(qh+qk), z = -l1 cos(qh) - l2 cos(qh+qk). The IK solver chooses a knee-flexion branch, enforces geometric reachability and applies joint limits; ankle pitch approximately counters hip and knee pitch for nominal horizontal foot orientation.

The footstep generator alternates sides, while horizontal swing uses a minimum-jerk/quintic interpolation s(u) = 10u^3 - 15u^4 + 6u^5 and vertical clearance uses a raised cosine. These equations generate leg targets, not a balance-proof dynamic locomotion trajectory.


### 4.2 Free-base CoM balance

The Stage 6 model-based CoM estimator reconstructs mass-weighted body positions from simulator-provided torso pose and joint states. It is not an independent hardware-ready inertial/contact base estimator. A sagittal ankle correction is calculated as delta_q = -Kp (CoM_x - x_ref) - Kd CoM_vx, then bounded and rate-limited before publishing joint-position references.

MuJoCo solver contact forces are analyzed to form a convex hull of loaded foot-floor contact points. The resulting signed margin of projected CoM is a quasi-static geometry diagnostic; it must not be presented as a full dynamic-stability, ZMP or capture-point verification.


### 4.3 Stage 7 contact-aware experiment

Stage 7A resets to a fresh plant and records a backward -40 N push plus per-contact force and geometry. Stage 7B uses a separate fresh plant with bounded mirrored hip/ankle roll commands and a lateral CoM PI term, then evaluates the measured left-foot normal-load fraction, CoM displacement, torso tilt and support-polygon validity. Foot lifting (7C) and stepping (7D) are gated on preceding criteria.

The controller did not have a closed-loop left/right load-sharing objective in the published tests, which is an important candidate explanation for improved CoM tracking without sufficient unloading. This is a hypothesis for future experiments, not a verified failure mechanism.


## 5. Results and experimental evidence


### 5.1 Stage 6L - separate push-recovery trials

| Metric | +40 N forward | -40 N backward |
| --- | --- | --- |
| Peak CoM X displacement | 18.37 mm | 35.74 mm |
| Maximum torso tilt | 3.202 deg | 4.212 deg |
| Final CoM X displacement | +0.11 mm | -0.16 mm |
| Valid support polygons | 325 / 325 | 286 / 325 |
| Invalid / degenerate polygons | 0 | 39 |
| Min margin among valid samples | 41.98 mm | 33.43 mm |
| Posture recovery | PASS | PASS |
| Strict continuous support | PASS | FAIL |

The backward 40 N trial included 39 invalid polygons grouped into one approximately 0.78-second interval. Both feet still carried load in parts of this interval; nonzero load does not imply a valid two-dimensional support polygon. The Stage 6N videos are visual replays of other captured runs, not independent verification of the Stage 6L numeric results.


![Figure 3. Actual Stage 6N forward-push replay frame with recorded CoM-X shift and torso tilt overlay. Different trial from the Stage 6L comparison table.](media/stage6n_ros_40N_forward.png)

*Figure 3. Actual Stage 6N forward-push replay frame with recorded CoM-X shift and torso tilt overlay. Different trial from the Stage 6L comparison table.*


### 5.2 Stage 7B - lateral transfer study

| Trial | Requested shift | Measured CoM-Y | Left load | Gate |
| --- | --- | --- | --- | --- |
| PD / 16 Nov | 65 mm | 40.76 mm | 58.92% | FAIL |
| PD / 16 Nov | 75 mm | ~47.1 mm | 60.2% | FAIL |
| PI / 24 Dec | 75 mm | 71 mm | 65.2% | FAIL |


![Figure 4. Measured load fractions in documented Stage 7B trials. The 70% line is the unchanged experimental acceptance gate.](media/report_stage7_load.png)

*Figure 4. Measured load fractions in documented Stage 7B trials. The 70% line is the unchanged experimental acceptance gate.*

In the December 24 PI trial, the last-window valid-polygon ratio was reported as 100%, while the left-load requirement was not met. Stage 7C single-support lift and 7D forward step were therefore NOT_RUN. The independent Stage 7A backward-push recording measured 45 invalid polygon samples within its post-push period, which must not be mixed with Stage 6L values.


### 5.3 Software verification and demonstration artifacts

The Ubuntu Docker build reported 101 passing automated Python/MuJoCo tests on 24 December 2026. The GitHub CI run for the main-branch Stage 7 merge also completed successfully; these results establish regression checks, not physical locomotion performance. A 24-second portfolio video and individual Stage 4, Stage 6N and Stage 7 pose replay MP4s exist in docs/media/.


## 6. Interpretation, limitations and validity

- Successful four-step supported gait is an integration demonstration with a world-fixed torso, not self-balanced walking.
- Posture recovery after a push and continuously valid foot-ground support are different criteria: the Stage 6L backward case fails the latter.
- Stage 7 PI reduced CoM tracking error substantially but did not satisfy the 70% left-foot load criterion. The gate correctly prevented the higher-risk lift/step phases.
- The observed contact/CoP data do not establish ZMP or centroidal-dynamics control; no torque QP, real robot SDK control, or hardware safety certification is present.
- The original Stage 6L helper scripts were not all committed, so the Stage 6N one-command recorder should not be claimed to exactly reproduce the archived Stage 6L CSV files.
- Robot pose replays are presentations of recorded simulation states, not additional physics rollouts; planned step targets are not measured pelvis travel.
The most direct next experiment should log a per-foot CoP and active stance wrench alongside left/right loads, command saturation and CoM error, and design a load-aware controller that is validated against unchanged safety gates.


## 7. Roadmap: from lower-body prototype to full humanoid


### 7.1 Why a full body changes the research problem

Arms, head and articulated waist alter mass distribution and inertia, produce additional self-collision pairs, and enable angular-momentum regulation. They also add IK tasks, actuator limits and sensor/reference-frame complexity. Therefore, a new full-body model must be validated in standing, contact and disturbance tests; old balance metrics cannot simply be transferred to it.


### 7.2 Proposed development choices

| Path | Configuration | Recommendation |
| --- | --- | --- |
| A: Independent custom full-body biped | Example 29 actuator design: 12 legs + 3 waist + 12 arms (6 each) + 2 neck. Original simplified geometry; dimensions/masses must be specified and measured in simulation. | Best for learning and ownership of model/control math |
| B: Separately attributed Unitree G1 model profile | Official g1_description has 23/29 DOF variants; 29-DOF body typically includes 12 legs, 3 waist, 14 arms. The G1+ 31-DOF variant also adds 2 neck joints. | Best for credible full-body visual fidelity and comparison; preserve source attribution/license |

Official Unitree describes the G1 platform as roughly 1.32 m tall and variants with 23-43 joint motors. Those are manufacturer figures, not dimensions or claims for HUMANOID-LAB. The official unitree_ros G1 description includes URDF/MJCF assets; verify the exact asset licensing, simulator version, mesh references and model revision before importing.

Recommended engineering decision: keep the current 12-actuator models untouched and add a full-body profile under a separate launch path. For a recognizably G1-like visual model, use the official G1 description in a correctly attributed third-party profile. If designing an original robot, call it a custom full-body humanoid, not Unitree G1.


### 7.3 Proposed future file structure

src/humanoid_description/urdf/fullbody_custom_29dof.urdf.xacro; src/humanoid_sim/mujoco_models/fullbody_custom_29dof.xml; configs/robots/{simplified_biped,fullbody_custom,unitree_g1_reference}.yaml; src/humanoid_bringup/launch/fullbody_model_view.launch.py; tests/test_fullbody_structure.py; docs/FULLBODY_DESIGN_DECISIONS.md. These paths are proposed and DO NOT currently exist in the released project.


### 7.4 Milestones and acceptance criteria

| Milestone | Main work | Evidence required |
| --- | --- | --- |
| v0.1.0 - present | Document Stage 4/6/7 research prototype | README/report/video links, passing tests, explicit failed gates |
| v0.2.0 - full-body model | Full body in URDF/MJCF, arms/waist/head or G1 model reference | Correct joint counts, joint limits, model load, stable supported pose, RViz/MuJoCo images |
| v0.3.0 - full-body standing | CoM reconstruction and controller retuning for new inertia | Balance trials, contact plots, matched disturbance comparisons |
| v0.4.0 - first free-base step | Resolve load transfer, lift, touchdown, post-step hold | Measured swing clearance, contact transitions, displacement, repeated valid trials |
| v0.5.0 - manipulation study | Arm FK/Jacobians and reaching while supported | Reach tracking error, collision avoidance, stable support |

Do not bypass Stage 7B physics acceptance merely to produce a walking animation. A full-body RViz/ MuJoCo model can be built in parallel with this contact-control research, but neither proves the other complete.


## 8. Reproducibility and operational commands

Use Ubuntu with Docker access. ROS 2 Humble runs in the project image. Recorded results are run-specific, and downloads of third-party models require their own provenance checks.

git clone https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab.git
cd humanoid_lab
make test
make stage4
bash scripts/stage6n_make_ros_sim_video.sh both
STAGE7_SHIFT_Y_M=0.075 bash scripts/stage7_run_all.sh
bash scripts/stage7_render_video.sh

The Stage 7 script is allowed to return nonzero when a physical acceptance gate fails. Inspect stage7_summary.json and stage7_timeseries.csv under the new results/local/stage7_* run directory. The host pytest launch_testing/pluggy mismatch can be avoided with the official make test Docker workflow.

Verified demonstration locations: docs/media/stage4_supported_stepping.mp4, docs/media/stage6n_ros_40N_forward.mp4, docs/media/stage6n_ros_40N_backward.mp4, docs/media/stage7_experiment_replay.mp4, and docs/media/humanoid_lab_portfolio_reel.mp4.


## 9. Release proposal and publication checklist

> **Key point:** Recommended label: HUMANOID-LAB v0.1.0 - Simulation Research Prototype (Pre-release). Completed scope: supported leg-motion pipeline, experimental free-base standing balance, bounded push tests and measured contact diagnostics. Unfinished scope: verified dynamic walking and full-body humanoid.

- Merge the current detailed README; PR #5 was verified merged on 24 December 2026.
- Commit this report as docs/HUMANOID_LAB_TECHNICAL_REPORT_v0.1.0.md and optionally the PDF after checking rendered links/figures and file sizes.
- Attach release notes from docs/RELEASE_NOTES_v0.1.0.md; state failed Stage 6L backward-contact and Stage 7B load-transfer results.
- Keep a testable command set and verify video links, image links, CI and license notices before creating a tag.
- Do not title the release "Unitree G1 walking", "autonomous humanoid" or "full-body control" until the corresponding code and evidence exist.
- Open a separate branch for full-body development and keep v0.1.0 reproducibility unchanged.

## 10. Conclusion

HUMANOID-LAB has produced a credible, portfolio-ready simulation research baseline with transparent positive and negative outcomes. Its strongest technical contribution is not a claim of walking, but the disciplined separation of planned leg motion, floating-base feedback, contact geometry and physical acceptance criteria. The next step is to preserve that evidence in v0.1.0, then build and validate a separate full-body model profile while continuing to resolve Stage 7 load-transfer limitations.


## References and traceability

- [R1] HUMANOID-LAB source repository, main branch: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab
- [R2] README and repository model: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/blob/main/README.md
- [R3] Stage 6 ROS report: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/blob/main/docs/STAGE6_ROS_PUSH_RECOVERY_VALIDATION_2026-11-04.md
- [R4] Stage 7 experimental design: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/blob/main/docs/STAGE7_EXPERIMENT_README.md
- [R5] Stage 7 PI follow-up: https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/blob/main/docs/STAGE7B_PI_FOLLOWUP.md
- [R6] GitHub CI workflow on main (24 Dec 2026): https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab/actions/runs/51605002806
- [R7] Unitree G1 official manufacturer specification: https://www.unitree.com/g1/
- [R8] Official Unitree G1 URDF/MJCF model README: https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/README.md
- [R9] Unitree ROS repository BSD-3-Clause license: https://github.com/unitreerobotics/unitree_ros/blob/master/LICENSE
Report provenance: source facts refer to the public HUMANOID-LAB repository and user-supplied Ubuntu terminal results dated November-December 2026. The full-body roadmap, acceptance criteria and proposed paths are forward-looking recommendations, not completed experimental outcomes.
