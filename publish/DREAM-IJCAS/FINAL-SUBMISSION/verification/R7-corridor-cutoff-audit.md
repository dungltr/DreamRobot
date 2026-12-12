# R7 (F4c) — Corridor offline cutoff audit (S5 / Table m7)

**Date:** 2026-12-12. **Repo commit:** `da82a70df938087bacdba7daa97ccdf3c0ae2595`.
**Script:** `benchmark_m7_corridor.py` (read-only; not re-run — requires ROS 2 Humble,
whose `rclpy` C extension is not importable under the session Python 3.12).

## Code-level conventions (verified by source inspection)

### Forward recording — `record_forward(mode)`

- Runs the deployed dashboard forward motion (`sim.dashboard_control`) at the
  deployed 20 Hz cadence, integrating `(x, y, yaw)` and cumulative forward
  distance `dist` with `sim.DT`, and appends `(t, x, y, yaw, dist, v)` per step.
- Returns `(recon, total)` where `total = sim.nominal_forward_length(mode)`.

### Return cutoff — `return_result(recon, idx, frac)`

- `n = len(recon)`.
- `k = max(2, int(round(frac * n)))` — the camera-loss cutoff is applied to the
  **sample count** `n` and rounded with Python `round` (banker's rounding), floored
  by `int`, then floored at `2`.
- `if k > n - 1: k = n - 1` — clamped to `n-1`.
- `recon_fwd = recon[:k]`; landmarks are filtered with `idx = [i for i in idx if i < k]`
  (no landmark after vision loss).

Note the docstring says "70/80/90/100% of the forward distance", but the code
applies `frac` to the number of recorded samples `n`, not to `dist`. For a
non-uniform-speed trace these differ; this convention is not restated in the
manuscript text (which uses "four-loss-fraction"/"loss-timing"), so no number is
affected.

### Printed landmark count — `main()`

- `sum(1 for i in full_idx if i < int(frac * len(recon)))` — the printed `N`
  uses `int(frac * n)` (**truncation / floor**), whereas the actual return
  cutoff uses `int(round(frac * n))`. These coincide for the printed
  `N`-range columns but differ by at most one sample at the boundary; they are
  two distinct cutoff conventions in the same script (documented, not changed).

### Two panels, one return loop

- Panel (a) "completion loop" and panel (b) "clearances/intersections" are both
  produced inside the single `while t < 180.0` return loop of `return_result`,
  which returns `(final_err, completed, min_wall, min_obst, coll)`. The caption's
  "two separate offline kinematic corridor sweeps" describes the two reported
  panels, not two independent controller simulations.
- `completed` = controller reached `RECOVERY_FINAL_TOL` (0.03 m) before 180 s.
- `min_wall`/`min_obst` = minimum footprint clearances accumulated per pose;
  `coll` = `sim.collision_kind` (first intersection kind, or None).

### Sampler map (`SAMPLERS`)

- two-rate `rb.baseline_sampler`; sweep-angle `bb.sweep_angle(angle=0.5)`;
  sweep-angle+speed `bp.sweep_angle_speed(angle=0.5, r2_th=0.98)`;
  DREAM `rb.dream_sampler(r2_threshold=0.98, max_window_size=5000, max_window_arc=1.0)`;
  OPW-TR `bb.opw_tr(eps=0.05)`.

## Scope / limits

- Not re-run (ROS 2 Humble `rclpy` C extension unavailable under Python 3.12;
  no new Gazebo/ROS trials were executed, per the scientific-content freeze).
- No S5 number was changed: without a reproduction the printed `N`-range,
  final-distance, completion and clearance values are left as-is.
- This audit does not use Gazebo physics Table 8 (`tab:auto`) to confirm S5;
  the offline kinematic sweep is documented separately from the physics campaign.
