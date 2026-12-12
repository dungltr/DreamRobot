# R6 — S21 operating points (partial verification)

> **Resolved in R2 (F3), 2026-12-12:** the abs+speed angle for S21 was confirmed
> as **1.5 rad** by direct reproduction with `benchmark_e3_frontier.sweep_abs_angle_speed`
> at `angle=1.5`, `r2_th=0.98` (population std, ddof=0). All 54 S21 result cells
> reproduce to printed precision. See `R2-F3-S21-operating-points.md` and
> `R2-F3-S21-108records.csv`. The sentence before S21 in `ESM_1.tex` now states the
> fixed operating points.

## Confirmed (from source inspection)

- DREAM: τ = 0.98 (benchmark_e3_timeaware.py and benchmark_e4_trajectories.py use r2_threshold=0.98).
- OPW-TR: ε = 0.05 m (benchmark_e3_timeaware.py, line ~114, 191: `bb.opw_tr(recon, eps=0.05)`).
- Standard deviation: population std (ddof=0) per the ESM cell audit (S21 note); S21 reports per-family dispersion as mean ± std over six configurations, not a confidence interval.

## Not yet fully confirmed

- abs+speed θ = 1.5 rad for S21 specifically. `benchmark_e3_timeaware.py` uses 1.5 rad for World B and 3.0 rad for World C (`_abs_turn_geo`, line ~77), but the family-study S21 generator (per-family competitor table, tab:e4_competitors) was not located in this pass; `e3_frontier.csv` only has abs+speed angles 0.3/0.5/0.8/1.2/1.6 (no 1.5), so the CSV alone cannot confirm the S21 operating point.

## Decision

R6 is "verify before applying". The guide's suggested sentence (fixed operating points DREAM 0.98 / abs+speed 1.5 rad / OPW-TR 0.05 m) was NOT applied because the S21-specific abs+speed operating point (1.5 rad) and the exact generator remain unconfirmed. To complete R6, locate the script that emits tab:e4_competitors (family study) and confirm its abs+speed angle and std convention.
