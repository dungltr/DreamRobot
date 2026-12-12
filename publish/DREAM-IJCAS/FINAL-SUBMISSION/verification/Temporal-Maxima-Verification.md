# Temporal-Maxima-Verification.md — P0-8 evidence

**Snapshot:** `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` (tag `dream-ieee-revision-v35`).
**Local check:** the decoder and sampler functions used below are unchanged between the pinned snapshot and the local working tree for `benchmark_e3_timeaware.py`, `benchmark_e4_trajectories.py`, `benchmark_matched_budget.py`, `benchmark_baselines_gazebo.py`, `benchmark_speed_channel.py`, `src/vslam_recovery_core/src/dream_core.py`, `bench_data/odom_B.csv` and `bench_data/odom_C.csv` (byte-identical). Two imported modules differ from the snapshot only in unrelated code: `benchmark_pareto.py` (Pareto figure styling/legend) and `run_gazebo_benchmark.py` (a noise-robustness per-run CSV helper); the functions they provide to this audit (`sweep_angle_speed`, `reconstruct`, `dream_sampler`, `baseline_sampler`) are byte-identical. SHA-256 pairs are recorded in `GitHub-Verification.md`.

**Method.** The existing arc-increment decoder is used unchanged (`benchmark_speed_channel.arc_s_error` / `arc_v_error`). For every retained landmark set, `e_s = max_i |s(t_i) - s_decoded(t_i)|` and `e_v = max_i |v(t_i) - v_decoded(t_i)|` are computed over the full decoded arrays; the maximizing sample index (0-based), its timestamp, and the enclosing retained-landmark indices/timestamps are recorded. Ties are resolved by taking the first maximum in scan order, matching the decoder's `max` accumulation. No new experiment or trajectory was created; the same archived `bench_data/odom_B.csv` / `odom_C.csv` and the `benchmark_e4_trajectories.py` generators are used.

**Output.** `Temporal-Maxima-Audit.csv` (56 rows) contains the per-trace maxima and interval bounds.

## Hybrid speed-row findings (main Tables 4/5)

On Worlds B and C, the four speed-augmented geometric triggers share the same first retained interval `(left=0, right=5)`:

| method | e_s max (m) | e_s argmax | e_v max (m/s) | e_v argmax | first interval |
|---|---|---|---|---|---|
| sweep-angle+speed | 0.001158833097 | 2 | 0.053150752159 | 0 | (0, 5) |
| sweep-abs+speed | 0.001158833097 | 2 | 0.053150752159 | 0 | (0, 5) |
| segment-error+speed | 0.001158833097 | 2 | 0.053150752159 | 0 | (0, 5) |
| OPW-TR+speed | 0.001158833097 | 2 | 0.053150752159 | 0 | (0, 5) |

The identical values are therefore the same per-trace maximum located in the same shared first interval (the start landmark to the first retained non-start sample at retained index 5), not a coincidence of rounded display and not evidence of identical full waypoint sets. DREAM path+speed has a different first interval `(0, 10)` and different maxima (0.003918021801 m / 0.092330970167 m/s on B), as expected. Because no per-channel event log was used, index 5 is described only as the first retained non-start sample, not as an event triggered by a specific channel.

**Historical note (review 0758ff1):** the four speed-augmented geometric rows (`sweep-angle+speed`, `sweep-abs+speed`, `segment-error+speed`, `OPW-TR+speed`) in `Temporal-Maxima-Audit.csv` were computed at snapshot `84a2798` before the 0.2~s minimum-interval spacing guard of the current release was introduced. Their values (e.g. first-interval $e_s = 0.001158833$~m on World~B) are therefore historical and do not match the current-release hybrid numbers, which use the 0.2~s spacing. They are retained as a historical record, not as the current hybrid-table source.

## Table S20 (ESM) findings — oscillatory regime, per realization

`e_s` per-trace maxima, three realizations per family:

| family | realization 0 | realization 1 | realization 2 | family mean (displayed) |
|---|---|---|---|---|
| straight | 0.070395073670 | 0.070395073670 | 0.070395073670 | 0.070 |
| slalom | 0.070395073670 | 0.070395073670 | 0.070395073670 | 0.070 |
| gentle-arc | 0.070395073670 | 0.070395073670 | 0.070395073670 | 0.070 |
| s-curve | 0.070395073670 | 0.070395073670 | 0.070395073670 | 0.070 |
| l-turn | 0.070395073670 | 0.070395073670 | 0.070395073670 | 0.070 |
| figure-eight | 0.063168066598 | 0.051671724357 | 0.040268090107 | 0.052 |

So `0.070 m` is the arithmetic mean of three identical per-trace maxima `0.070395073670 m`; `0.052 m` is the mean of the three figure-eight per-trace maxima (rounded from 0.051702627021 m). The values are per-trace maxima, not a maximum taken over averaged curves, and the CSV stores each realization separately.

## Conventions

- Sample indices and retained-landmark indices are **0-based**.
- A maximizing interval is the enclosing retained landmark pair `(left, right)` such that `left <= argmax < right` in scan order.
- Ties: the **first** maximum encountered in increasing sample order is recorded (same behavior as the decoder's `max` accumulation).
- Endpoints and knots: the first retained sample defines no interval; `e_s`/`e_v` are evaluated only over samples whose enclosing right landmark exists. When the argmax coincides with the left knot of an interval, it is still attributed to that interval (see figure-eight realization 2, `e_v` at index 54).

## Audit script and reproducibility

- Script: `temporal_maxima_audit.py` (saved in this folder).
- Command: `python3 temporal_maxima_audit.py` run from the repository root.
- Python: CPython 3.12.3 (local); dependencies are the repository modules only (no third-party packages beyond the standard library).
- Inputs: `bench_data/odom_B.csv`, `bench_data/odom_C.csv`, and the synthetic `benchmark_e4_trajectories.py` generators.
- Output: `Temporal-Maxima-Audit.csv`; the script also prints a per-run log line for each row (saved as `Temporal-Maxima-Audit.log`).
- SHA-256 of inputs/scripts/outputs are recorded in `SHA256-Verification.txt` (snapshot vs local where applicable).

## Status

- P0-8 evidence is now recorded at the trace/realization level with argmax and enclosing interval.
- No event-source attribution is inferred (no per-channel event log was used).
- The rounded values (0.0012 m / 0.053 m/s, 0.070 m / 0.052 m) are historical: they refer to the pre-spacing snapshot `84a2798` above, not the current-release hybrid values (which use the 0.2 s spacing), so they must not be cited as current published numbers.
