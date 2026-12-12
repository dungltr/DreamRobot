# R2 — F1: S4(b) full-precision verification (q_cont convention)

**Date:** 2026-12-12. **Repo commit:** `da82a70df938087bacdba7daa97ccdf3c0ae2595`.
**Python:** 3.12.3 (main, Nov 25 2026, 18:13:16) [GCC 13.3.0].
**Generator:** `benchmark_speed_profile.discrete_arc` (unchanged at commit `063810c` protocol).
**Sampler:** `dream_core.DreamSampler(r2_threshold=0.98, regress_speed=False, max_window_size=5000)`.

## Method

The two S4(b) deviation columns were recomputed from unrounded event spans using the
**continuous root** `q_cont`, i.e. `dev = 100*(W_meas / (q_cont/kappa) - 1)`, where
`q_cont` is the root of the continuous path-linearity `L(q) = 0.98`
(`q_cont = 1.097081946575551`). The leading-order root is
`q_th = sqrt(60*(1-0.98)) = 1.095445115010333`. The generator parameters are
`dt=0.01 s`, `v=0.2 m/s`, ramp `v_i=0.05+0.35 i/(n-1)`, sinusoidal
`v_i=0.225+0.175 sin(2 pi i/(n-1))`, `omega_i = kappa v_i`, `n=3000` steps.

## Full-precision results (see `R2-F1-S4b-fullprecision.csv`)

| kappa | profile | W_meas | W_pred (q_cont) | dev (q_cont) | printed dev |
|---|---|---|---|---|---|
| 0.5 | ramp | 2.210277759253 | 2.194163893151 | +0.734396649% | +0.7% |
| 0.5 | sinusoidal | 2.204733444488 | 2.194163893151 | +0.481712026% | +0.5% |
| 1.0 | ramp | 1.102526008670 | 1.097081946576 | +0.496231126% | +0.5% |
| 1.0 | sinusoidal | 1.099651578340 | 1.097081946576 | +0.234224232% | **+0.2%** |
| 2.0 | ramp | 0.550682560854 | 0.548540973288 | +0.390415242% | +0.4% |
| 2.0 | sinusoidal | 0.549425992832 | 0.548540973288 | +0.161340645% | **+0.2%** |

## Verdict

The two sinusoidal rows were under the q_th convention in the prior audit
(`+0.3%` and `+0.1%`). Under the q_cont convention (the one stated in the S4(b)
caption), the correct one-decimal values are **+0.2%** for both kappa = 1.0 and
kappa = 2.0 sinusoidal. All six rows match the guide's full-precision table to
< 5e-10.

## Applied changes

- `ESM_1.tex` S4(b): `+0.3% -> +0.2%` (kappa=1.0 sinusoidal) and
  `+0.1% -> +0.2%` (kappa=2.0 sinusoidal). W measured / predicted cells already
  correct (1.100/1.097 and 0.549/0.549).
- `ESM_1.tex` S4(b) note: added "Percentage deviations are computed from
  unrounded event spans and continuous-root predictions."
- `DREAM_ESM_cell_audit.csv`: the four `D` cells (S4 sagitta 3.0, S4 dev 1.0,
  S4 dev 2.0, S32 chord) updated to `A` with old/new history. Sagitta 0.048 and
  S32 chord 0.190 were already applied (commit `5cf4d43`) and remain unchanged.

Rounding rule: print to one decimal from the unrounded deviation (standard
round-half-to-even on the full-precision value); no intermediate rounding of
W_meas or W_pred.
