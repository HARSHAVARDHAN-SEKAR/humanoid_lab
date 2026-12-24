# Stage 7B — Bounded lateral CoM PI follow-up

## Evidence that motivated this change

Two independent trial summaries from 16 November 2026:

| Requested lateral shift | Measured CoM Y shift | Left load share | Measured CoP Y | Valid polygon fraction |
|---|---:|---:|---:|---:|
|65 mm|40.76 mm|58.92%|40.78 mm|100%|
|75 mm|47.1 mm|60.2%|47.1 mm|100%|

Both controllers had nearly zero CoM lateral velocity at the end. Their P-D
lateral roll feedback thus admitted a steady-state tracking error. This patch
hypothesizes that an integral term can remove that error without artificially
weakening the >=70% left-load acceptance gate. The predicted outcome is **not
validated** until measured in a new full MuJoCo rollout.

## Implementation

- Added `LateralRollPI` pure math class to `scripts/stage7/stage7_math.py`.
- Keeps original P=2.7, velocity damping=0.42, roll limit +/-0.20 rad,
  and 1 rad/s rate limit; adds bounded integral gain 2.2.
- Uses conditional integration to reduce actuator-reference windup when
  commanded roll exceeds the limit; integral contribution is bounded
  to +/-0.13 rad.
- Uses an extra 1.5 seconds for Stage 7B settling (450 ticks vs 300).
- Does NOT change the required >=70% left load share. Additional checks
  consider whole-shift tilt and support geometry and the other foot's
  sustained normal load before entering Stage 7C.
- Records `roll_command_rad`, `roll_desired_rad`, `roll_integral_term_rad`,
  `roll_error_m`, `roll_saturated`, and `target_y_ref_m` in the CSV and
  summary diagnostic fields. Stage 7A is unchanged and run from a separate
  fresh MuJoCo plant.

## Installation and test

Save ZIP in `~/Downloads`, then from project root:

```bash
mkdir -p results/local/stage7_before_pi
cp scripts/stage7/stage7_math.py scripts/stage7/stage7_experiment.py scripts/stage7_run_all.sh results/local/stage7_before_pi/
unzip -o ~/Downloads/HUMANOID_STAGE7B_PI_UPDATE.zip -d .
python3 -m pytest -q tests/test_stage7_math.py tests/test_stage7_roll_pi.py
bash -n scripts/stage7_run_all.sh
STAGE7_SKIP_TESTS=1 STAGE7_SHIFT_Y_M=0.075 bash scripts/stage7_run_all.sh
```

Since the updated Stage 7 experiment code is bind-mounted into the existing
Docker image, the skip option is for a **rapid experimental retest only**.
It does not rerun the full 96-test baseline or rebuild the ROS image.
For a full test pass against the new files, run `make test` later.

The experiment returns non-zero when a Stage 7 gate fails; that is an
experiment result, not necessarily a software crash.

## Interpreting the next trial

- If `left_load_fraction_mean_last_0p5s >= .70` and all other gates pass,
  the runner can attempt 7C and 7D. Do **not** describe it as repeatable
  walking until reproduced under contact-aware control.
- If `com_y_error_m_mean_last_0p5s` is small but left load share remains
  below .70, investigate **contact and load redistribution**, not gains.
- If `roll_saturated_fraction_last_0p5s` is large and target error remains,
  the reference authority is exhausted. Do not keep increasing the target.
- If foot contacts become degenerate or body tilts too far, the run must
  fail under unchanged or stricter acceptance checks.

**Scope:** This is an independent simulator-owned ROS telemetry experiment,
not the Stage 6 bridge; the PI modifies roll position references, not torques.
No new physical success claims are made by this patch.
