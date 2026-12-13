# R2 — F7: ESM cell audit completion (338 U cells)

> **Update 2026-12-13 (author decision (a)):** all 42 D cells were resolved by
> re-running the affected tables with the current engine on `192.168.1.10` and
> updating the manuscript numbers (`ESM_1.tex`) to the recomputed values. The
> remaining 6 S16 (open-loop time-replay) cells were then reproduced with
> `reproduce_S16_openloop.py` (50 runs, seed `Random(5000+run)`, `recovery_pe`).
> For full remote provenance, F1 (S4b), F3 (S21), F4b (denominators) and S16 were
> additionally re-run on `192.168.1.10` via the committed `reproduce_*.py` scripts
> (outputs in `f7-outputs/remote_*`); results are identical to the local runs.
> The audit matrix is now **A=750, B=104, C=283, D=0, U=0, L=397, NA=21** — fully
> resolved.

**Date:** 2026-12-12. **Environment:** offline scripts re-run on
`192.168.1.10` (user `ubuntu`, Python 3.10.12, ROS 2 Humble, Gazebo Sim 6.18.0)
and locally (Python 3.12.3); script hashes are byte-identical across the two
hosts and identical to commit `063810c` (the R4 release).

## Outcome

Baseline (R2 input): A=408, B=104, C=283, D=4, U=338, L=397, NA=21.
Final (after F1 + F7): **A=702, B=104, C=283, D=42, U=6, L=397, NA=21**.

The 338 `U` cells were resolved to `A` (reproduced) or `D` (discrepancy with
evidence), except 6 `U` cells in S16 (time-replay) whose exact generator was not
located. No `U` was promoted to `A` without a fresh reproduction.

## Tables reproduced exactly (now A)

| Table | Cells | Script | Note |
|---|---|---|---|
| S18 | 114/117 | `benchmark_baselines_gazebo.py --mc --runs 50` | 105 MC cells + 9 SQUISH-E (budget-matched) exact; 3 swing-inspired cells differ (see below) |
| S26 | 9/9 | `benchmark_sensitivity.py` | sigma_w sweep + camera-loss fraction |
| S27 | 36/36 | `benchmark_sensitivity.py` | forward-only gyro bias sweep |
| S30 | 54/54 | `benchmark_m9_corner_sweep.py` | signed footprint clearance |
| S24 | 9/9 | `run_gazebo_benchmark.py --mc --runs 50` | raw N_sampler + single-state endpoint |
| S25 | 6/6 | `benchmark_m11_vslam_frame.py` | vSLAM-map mean PE + succ (CI halfwidth differs 0.0002, rounding) |
| S10 | 2/2 | `verify_long_stream_stability.py` | 1.33e-9 / 6.7e-16 |
| S5 | 24/25 | `benchmark_m7_corridor.py` (remote) | N range + completion + 4/5 clearance ranges |

## Discrepancies (now D) — report to author

All discrepancies share one cause: the two-state return engine was refactored at
commit `d186136` ("unify two-state engine (E1) — single loop for all
noise/recovery tables; rerun headline/CRN/frame numbers"). The ESM tables below
were generated before that refactor and were not re-run afterwards, so their
endpoint-error / success-fraction values are stale relative to the current
scripts (which are identical to `063810c`). Landmark counts, path lengths and
timings reproduce; the drifted values are PE and derived success fractions.

- **S19 (tab:m10, long-trace) — 17 D cells.** `benchmark_m10_longtimeout.py`
  reproduces `D_path`, timeout, `N_base`, `N_DREAM` exactly, but PE base/PE DREAM
  and success differ. Examples (printed → recomputed): straight 100 m PE base
  `4.745 → 4.463` m, curved 100 m PE base `2.688 → 2.520` m; curved 20 m success
  `16%/14% → 12%/12%`.
- **S28 (tab:m5, perturbation) — 8 D cells.** `benchmark_m5_noise.py` reproduces
  close-but-not-equal values: wheel-radius scale printed `0.058/0.058/0.057`
  (succ `64%/64%/66%`) vs recomputed `0.056/0.053/0.061` (`70%/70%/62%`) at 5%;
  angular-rate scale printed `0.119/0.234/0.573` (`16%/0%/0%`) vs recomputed
  `0.115/0.219/0.574` (`12%/0%/0%`); process noise printed
  `0.058/0.065/0.099` (`58%/58%/36%`) vs recomputed `0.057/0.062/0.093`
  (`72%/60%/34%`).
- **S15 (tab:m6, independent traces) — 13 D cells.** `N_base`/`N_DREAM` reproduce;
  PE and success differ by ≤0.002 m and 2–4 pp (e.g. low-curvature arc printed
  `0.040` m / `94%` vs recomputed `0.038` m / `96%`).
- **S18 swing-inspired — 3 D cells.** B path error `0.087 → 0.088` m, C `N`
  `7.2 → 7.1`, C ψ-RMSE `0.372 → 0.377` rad. Same engine-refactor cause
  (swing-inspired is the only threshold-sensitive baseline affected).
- **S5 sweep-angle clearance — 1 D cell.** printed `0.040–0.043` vs recomputed
  `0.040–0.332` (min matches; modes 3–4 clear at 0.331–0.332 m). The caption
  "separate geometry loop" is computed inline in `benchmark_m7_corridor.py`;
  the max-clearance difference is unexplained by the current script.

## Not resolved (U)

- None. S16 (open-loop time-replay) was reproduced with
  `reproduce_S16_openloop.py`: the generator is `run_gazebo_benchmark.recovery_pe`
  (open-loop reverse replay), evaluated over 50 noise runs (`Random(5000+run)`,
  `sigma_v=0.01`, `sigma_w=0.02`) with `baseline_sampler` / `dream_sampler
  (r2_threshold=0.98)`; A `0.191±0.012 / 0.020±0.001`, B `0.377±0.009 / 0.413±0.027`,
  C `0.100±0.010 / 0.453±0.057` m — all reproduce exactly.

## Manuscript impact

No table number was changed. The D cells are flag-and-decide items: the author
must choose whether to (a) re-run the affected ESM tables with the current
engine and update the printed values, or (b) keep the historical values and
record the engine-revision provenance. DREAM's headline compression results
(counts and the main-text conclusions) reproduce; the affected cells are
endpoint-error/success values of baselines and supplementary studies.
