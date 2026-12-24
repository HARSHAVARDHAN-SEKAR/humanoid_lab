# HUMANOID-LAB v0.2 — Full-Body Humanoid Development Plan

**Status:** Proposed engineering design — **no full-body implementation is claimed**.  
**Baseline:** HUMANOID-LAB v0.1.0, ROS 2 Humble + MuJoCo, 12 actuated leg joints.  
**Date:** 24 December 2026.  
**Repository:** https://github.com/HARSHAVARDHAN-SEKAR/humanoid_lab

## Why the existing project has only legs and a box torso

The existing model deliberately reduces the dynamics to leg FK/IK, supported swing motion, free-base posture feedback, and contact validity. The torso is present as a rigid mass; upper-body articulation is not. Adding two articulated arms, a waist, and a neck changes the mass matrix, centroidal momentum, joint limits, collision pairs, foot contact loads, and balance gains. It cannot be treated as just adding visual geometry. The existing model and experiment results must remain separately reproducible.

## Model selection — two different paths

**Path 1: original custom full-body educational robot.** Proposed **29 actuated DOF**: 12 legs (6/leg), 3 waist, 12 arms (6/arm), 2 neck. This is a new independent model with original lengths, masses, limits and inertias. It is **not** geometrically or dynamically equivalent to Unitree G1, despite the matching total count in one G1 variant.

**Path 2: attributed official Unitree G1 reference profile (recommended if the main goal is recognizably G1-like geometry).** Official `unitree_ros/robots/g1_description` supplies URDF/MJCF variants, including 23 and 29 actuated DOF. The 29-DOF configuration documented in that package uses **12 leg + 3 waist + 14 arm** joints; G1+ 31 DOF adds two neck joints. Model files, meshes, dynamics, transmissions, and variant names must be taken from the same tagged/pinned revision. Review the official BSD-3-Clause license, preserve notice/attribution, and confirm any additional asset terms. Use clear language: *"research experiments using an attributed Unitree G1 simulation model"*, **not** *"we built a Unitree G1"*. These are simulation profiles, not robot hardware integration.

Official sources:
- https://www.unitree.com/g1/
- https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/README.md
- https://github.com/unitreerobotics/unitree_ros/blob/master/LICENSE

## Target v0.2 deliverable

A complete articulated model that **loads in both MuJoCo and RViz**, with correct joint names, frame transforms, dynamic parameters, visual meshes, actuator mapping and reproducible pose snapshots. The first release of this new profile is **model-only**. Do not claim stable unsupported walking, lifting, grasping or learned skills.

### Recommended repository layout (proposed, not currently present)

```text
src/humanoid_description/urdf/fullbody_custom_29dof.urdf.xacro
src/humanoid_sim/mujoco_models/fullbody_custom_29dof.xml
src/humanoid_bringup/launch/fullbody_model_view.launch.py
configs/robots/simplified_biped.yaml
configs/robots/fullbody_custom_29dof.yaml
configs/robots/unitree_g1_reference.yaml
third_party/README.md                         # upstream version/license/attribution
scripts/validate_fullbody_model.py
tests/test_fullbody_structure.py
docs/FULLBODY_MODEL_VALIDATION.md
```

If choosing the official G1 source, use an explicitly pinned submodule or documented asset extraction that keeps third-party source separate. Don't blindly overwrite the existing MJCF or copy proprietary images and trademarks into original models.

## Engineering milestones

**M1 — Model import and structure.** Load the specified URDF/MJCF with no missing meshes. Audit mass/inertia, joint-axis orientation, parent-child hierarchy, limit values, actuator count and floating-base coordinates. For a 29-hinge-actuator free-base MuJoCo variant, the expected nominal counts are `nq = 36`, `nv = 35`, and `nu = 29` if the representation consists of a single freejoint plus 29 scalar hinge joints. Verify actual values from the loaded model, not just documentation.

**M2 — Visualization.** Record full body in RViz and MuJoCo from comparable standing configurations. Move one joint at a time (left/right shoulder and elbow, waist, neck) and verify transforms, limits and left/right sign conventions. No physics success implied by a static screenshot.

**M3 — Dynamic standing baseline.** Choose stable foot geometry and nominal joint configuration; retune actuator position gains and CoM feedback for the new mass distribution. Log torso height, pitch/roll, CoM, foot loads and valid support polygon fraction. Compare against new model-specific baselines, **not** the old 12-DOF thresholds without retesting.

**M4 — Upper-body motion.** Implement arm FK, geometric/spatial Jacobians, collision checking and joint-tracking diagnostics. Execute a slow arm reach while maintaining a supported stable stance. Report end-effector error and CoM/contact effect.

**M5 — Unrestricted contact transitions.** Return to the Stage 7B load-share problem, integrate load feedback and transition from double support to verified single support. Only after that, attempt actual foot lift/landing and dynamic free-base walking. Keep C/D gates strict and record physical truth.

## Minimum tests and publication evidence

| Test | Expected evidence |
|---|---|
| Model load | MuJoCo `MjModel.from_xml_path` and URDF parse succeed, no missing assets |
| Dynamics sanity | Finite/positive masses, reasonable inertias, stable unloaded simulation integration |
| Joint mapping | Names, counts, limits, positions and actuator mapping match the selected variant |
| Frame sanity | Robot model tree, world/base transforms, left/right mirrored axes |
| Collision sanity | No large initial penetration; meaningful foot-ground contacts |
| Neutral standing | 10+ seconds simulated stable in selected model/controller, explicit pass threshold |
| Arm reach | Recorded joint and end-effector traces, no unexplained collisions |
| Documentation | Screenshot, model provenance/commit, launch command, validation summary and limitations |

## Release strategy

- **v0.1.0:** publish validated existing simulation research; the report accompanying it is generated separately.
- **v0.2.0:** full-body model and supported/static control, with its own accepted evidence.
- **v0.3.0:** retuned free-base standing and upper-body momentum experiments.
- **v0.4.0:** measured single-support transition and first free-base step, only after it succeeds.

**Engineering rule:** preserve the published 12-actuator baseline; use a feature branch for the full-body model and never relabel an unexecuted gait phase as a success.
