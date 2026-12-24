# HUMANOID-LAB Stage 7 A–D — experimental one-command test

This overlay adds **new files only**. It does not replace or overwrite the
validated Stage 4 or Stage 6 controllers, MJCF, Dockerfile, ROS bridge, or test
measurements. It was prepared against `main` as inspected on 16 Nov 2026.

## What it really tests

Run `bash scripts/stage7_run_all.sh` from an Ubuntu Docker-capable checkout.
This performs the project `make test` baseline, then runs a self-contained
ROS 2 Python controller containing a new MuJoCo physics plant. It publishes
its experimental telemetry to ROS 2 and records unmodified contact-solver
measurements. **Do not run it alongside the existing Stage 6 bridge**: it owns
its own plant and actuator targets. This is an intermediate research harness,
not the final multi-node integrated Stage 7 stack, a real robot controller,
or a complete torque-based walking controller.

The one invocation attempts all four phases **in order with gates**:

- **7A — Contact diagnosis**: fresh robot, baseline, then a -40 N horizontal
  torso push for 0.1 simulated seconds, using nominal standing position
  control plus sagittal CoM-PD. Saves each active foot-floor contact's XYZ,
  normal solver force and contact-frame wrench, as well as foot pitch, CoM,
  CoP, polygon area and projected CoM margin. The 7A probe is **a separate
  experiment**, not a reproduction of the archived Stage 6L dataset.
- **7B — Lateral CoM transfer**: reset to a fresh robot, stand, then apply
  bounded and rate-limited mirrored hip/ankle roll posture commands. Check
  measured left load fraction >= 70%, CoM Y shift >= 25 mm, torso tilt < 12°,
  and >= 95% valid support polygons over the last 0.5 simulated seconds.
- **7C — Single support / unloaded right foot**: only if 7B passes, command
  a 25 mm foot lift using MuJoCo site Jacobian resolved-rate x/z IK. Require
  measured lift >= 15 mm, right load <= 15 N, left load >= 80 N and torso
  tilt < 12° over the final 0.5 s.
- **7D — Exploratory forward step**: only if 7C passes, command a 50 mm
  advance, controlled lower, and load transfer. Require measured net right
  foot advance >= 25 mm, right and left foot normal loads >= 20 N, torso
  tilt < 12° and >= 95% valid support polygons during final stabilization.

**There is no guarantee of success.** An exploratory controller cannot be
considered tuned without executing the actual MuJoCo ROS trial. If 7B fails,
7C and 7D are `NOT_RUN`, rather than potentially dropping the robot to satisfy
an unconditional “run all” instruction. Likewise if 7C fails, 7D is `NOT_RUN`.
One successful trial would still not establish continuous stable walking.

## Installation

From the correct repository checkout:

```bash
cd ~/Projects/humanoid_lab
# Inspect local edits first; do not overwrite them
 git status --short
 git switch main
 git pull --ff-only origin main
 git switch -c experiment/stage7-all-in-one
# Extract overlay from Downloads. The archive includes only new paths:
unzip -n ~/Downloads/HUMANOID_STAGE7_ALL_IN_ONE.zip -d .
# Run the full automated suite:
bash scripts/stage7_run_all.sh
```

The launcher automatically runs `make test` to rebuild the image and run the
existing suite plus five new pure-math unit tests. Requires Docker and network
access for first-time builds, as with the original repository. If you already
ran `make test` after installing the overlay and only want to re-run the
physics experiment:

```bash
STAGE7_SKIP_TESTS=1 bash scripts/stage7_run_all.sh
```

The script does not create commits, delete raw media, modify tracked
controller files, or push to GitHub.

## Results

Each run creates a distinct ignored output directory:

```
results/local/stage7_YYYYMMDD_HHMMSS/
    stage7_timeseries.csv          # per-sample CoM, loads, foot positions, tilt, support
    stage7_contacts.jsonl          # raw per-contact XYZ, normal forces, contact wrench
    stage7_contact_diagnosis.json  # grouped invalid-polygon windows from 7A
    stage7_summary.json            # PASS / FAIL / RECORDED / NOT_RUN + actual values
    stage7_console.log            # container console output and errors
```

A nonzero exit code normally means one of the physical acceptance gates failed;
the traces are preserved for diagnosis. A startup error before outputs are
created indicates a packaging, ROS or container issue instead.

## Tuning and diagnostics

The initial implementation uses *exploratory* roll signs inferred from the
MJCF mirrored axes, an ankle-pitch CoM PD baseline, and damped x/z site
Jacobian IK for the right foot. These are **not** full 3D swing-foot orientation
IK, WBC, a contact-constrained QP, or explicit torque commands. Controller
signs and gains have **not** been validated on the actual 7B-D rollout.

If 7B fails, inspect `com_y_m`, `left_load_fraction`, `torso_tilt_deg` and the
contact JSONL. Don't bypass its gate without demonstrating actual weight
transfer. You may rerun a different *candidate* shift request within the
allowed 0.035–0.085 m range:

```bash
STAGE7_SKIP_TESTS=1 STAGE7_SHIFT_Y_M=0.055 bash scripts/stage7_run_all.sh
```

Compare each run's raw results and never present a requested target as the
measured physical result. The experimental acceptance thresholds are
engineering starting points, not established hardware safety guarantees.

## ROS telemetry

The standalone experimental Node `/stage7_experiment` publishes:

```
/stage7/phase                  std_msgs/String
/stage7/foot_loads_n           std_msgs/Float64MultiArray [left,right]
/stage7/com_position           geometry_msgs/PointStamped
/stage7/support_polygon_valid  std_msgs/Bool
```

These topics exist inside its dedicated Docker ROS environment. The original
`/mujoco_bridge/joint_commands` is **not** used; that avoids accidentally
running competing controllers against one plant. The controller itself uses
MuJoCo's actuation interface directly. A later integration milestone should
use the existing multi-node bridge, separate the contact monitor and control
Node, and make ROS 2 feedback/command timing independently testable.

## Evidence standard

The Stage 6L backward 40 N test remains a **FAIL** under strict continuous
support validity (39 invalid samples of 325 in the published trial). This new
7A experiment must not overwrite or relabel those measurements. An A status
of `RECORDED` means data capture completed, **not** that support was valid.
Only commit Stage 7 results after investigating any failures and reproducing
claimed achievements across independent trials.

If the diagnostic push triggers a major posture/height failure, the 7A status
is `RECORDED_PARTIAL`, with its reason. The next trial resets the simulator
and may still attempt 7B. This is not a successful 7A investigation; examine
the CSV and contact windows. The overall command returns nonzero unless
7A captures its full window and the B/C/D acceptance gates all pass.
