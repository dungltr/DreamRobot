# Statistics policy (M05)

This manuscript reports means with 95% confidence intervals (CI), population
standard deviations (S21), and empirical success fractions. The policy below is
the single convention used across all quantitative tables.

## Confidence intervals

- A reported `mean ± half-width` is the **Student-t 95% CI of the mean**: for
  sample size `n`, half-width = `t_{0.975}(n-1) · s / sqrt(n)` where `s` is the
  sample standard deviation (ddof=1).
  - n=50 → t≈2.009575; n=30 → t≈2.045230; n=20 → t≈2.093024.
- **Paired** differences (e.g. DREAM − baseline) are computed per matched run
  (same seed/config), then the per-run difference series is passed to the same
  Student-t CI. No pairing is assumed from seed sharing alone.
- Population dispersion (S21, per-family dispersion) uses `pstdev` (ddof=0) and
  is **not** a confidence interval.

## Success fractions

- Success is `PE_true < 0.06 m` per run, reported as a fraction over the
  evaluated denominator. Controller completion (estimate frame) is reported
  separately and is not success.
- Eligibility exclusions (e.g. fewer-than-two-landmark gate) reduce the
  denominator; the evaluated/attempted counts are reported.

## Rounding

- Intermediate quantities are never rounded before aggregation. Printed values
  are rounded from full-precision aggregates using round-half-to-even at the
  displayed precision.

## Correction applied (2026-12-13)

`reproduce_S16_openloop.py` previously used `z=1.96`; it now uses the Student-t
factor. Affected cells (S16, n=50): B DREAM `0.413±0.027→0.028`, C baseline
`0.100±0.010→0.011`, C DREAM `0.453±0.057→0.058`. S25 already used Student-t.
`benchmark_baselines_gazebo.py` and `benchmark_m11_vslam_frame.py` still use
`z=1.96`; the S18/S25 table CI values were therefore recomputed with Student-t
before being treated as matching (documented in the cell audit and
`CI-Audit-R5.csv`). Five CI cells changed at R5 (R4 → R5 Final):

| Cell | R4 | R5 Final |
|---|---|---|
| S18 C sweep-abs-angle heading RMSE | 0.036 ± 0.002 | 0.036 ± 0.001 |
| S19 curved 40 m paired diff | −0.023 ± 0.012 | −0.023 ± 0.013 |
| S19 curved 100 m paired diff | −0.063 ± 0.054 | −0.063 ± 0.056 |
| S24 C raw DR | 90.6% ± 0.5% | 90.6% ± 0.6% |
| S25 A corrected-map | 0.0534 ± 0.0072 | 0.0534 ± 0.0071 |

These values are verified; no further correction is requested in this pass.
