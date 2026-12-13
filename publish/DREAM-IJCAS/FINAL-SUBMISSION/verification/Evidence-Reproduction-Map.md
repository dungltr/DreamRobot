# Evidence-Reproduction-Map — DREAM–IJCAS (R5)

Complements `Table-Reproduction-Map.md` (main tables 1–10). This map covers the
ESM tables and figures with the R2/R3 data-integrity evidence, pinned to
commit `eb23199` (evidence, R5) / manuscript TeX hashes `76731057…` (main) and
`51018ded…` (ESM, R5) — R5 input fingerprints.

Evidence types (per M12): analytic, synthetic-numerical, offline-recorded-replay,
stochastic-kinematic, Gazebo-physics, external-dataset, host-runtime, illustration.

## Main tables (10)

See `Table-Reproduction-Map.md`. R2/R3 deltas: Table 6/7 paired statistics now
Student-t (t(49)=2.0096); Table 8 unchanged (campaign `20261210T170000Z`);
Table 10 author-reprocessing (30/30 non-timing cells cross-checked).

## ESM tables (S1–S32)

| Table(s) | Evidence type | Source / evidence | Status |
|---|---|---|---|
| S1 (method summary) | analytic/qualitative | citation map; `DOI-Audit.csv`, `R2-F5-DOI-resolved.csv` | verified |
| S4 (arc validation) | synthetic-numerical | `reproduce_F1_S4b.py`; `remote_F1_S4b.txt` (q_cont) | PASS |
| S5 (corridor offline) | offline-recorded-replay | `benchmark_m7_corridor.py`; `R7-corridor-reproduction-remote.txt`; `R7-corridor-cutoff-audit.md` | PASS (1 cell: sweep-angle clearance range UNKNOWN cause, min matches) |
| S6 (long traces) | stochastic-kinematic | `benchmark_m10_longtimeout.py`; `remote_s19.txt` | PASS |
| S8/S12/S20/S21 (families) | synthetic-numerical | `benchmark_e4_trajectories.py`, `benchmark_e3_frontier.py`; `reproduce_F3_S21.py`; `R2-F3-S21-108records-remote.csv` | PASS (18 geometries / 36 signal configs) |
| S10 (stream stability) | analytic/numerical | `verify_long_stream_stability.py`; `remote_s10.txt` | PASS |
| S15 (independent traces) | stochastic-kinematic | `benchmark_m6_traces.py`; `remote_s15.txt` | PASS |
| S16 (time replay) | stochastic-kinematic | `reproduce_S16_openloop.py` (Student-t); `S16-perrun-R5.csv` (300 obs) | PASS |
| S18 (baselines MC) | offline-recorded-replay | `benchmark_baselines_gazebo.py --mc --runs 50`; `remote_s18.txt` | PASS (swing-inspired 3 cells UNKNOWN cause) |
| S19 (long timeout) | stochastic-kinematic | `benchmark_m10_longtimeout.py`; `remote_s19.txt` | PASS |
| S24/S26/S27 (sensitivity) | stochastic-kinematic | `benchmark_sensitivity.py`; `R7-sensitivity-denominators-remote.csv` | PASS (0/3150 excluded) |
| S25 (vSLAM frame) | stochastic-kinematic | `benchmark_m11_vslam_frame.py`; `remote_s25.txt` (Student-t) | PASS |
| S28 (perturbations) | stochastic-kinematic | `benchmark_m5_noise.py`; `remote_s28.txt` | PASS |
| S30 (corner sweep) | synthetic-numerical | `benchmark_m9_corner_sweep.py`; `remote_s30.txt` | PASS |
| S31 (Lemma 1) | analytic | `dream_theory_check.py` | analytic |
| others (S2/S3/S7/S9/S11/S13/S14/S17/S22/S23/S29/S32) | as recorded | `DREAM_ESM_cell_audit.csv` / `cell-audit-current.csv` | see cell audit |

## Figures (7 numbered)

| Figure | Type | Source |
|---|---|---|
| Fig. 1 | illustration | illustrative point clouds |
| Fig. 2 | architecture diagram | `fig1_Architecture_new.tex` (TikZ provenance noted) |
| Fig. 3–5 | data | Fig. 3 raw 33/3 vs stored 35/4; Fig. 4 sampled nondominated grid; Fig. 5 campaign GT (Auto-4 run01, 13769 samples, ~0.05548 m) |
| Fig. S1–S2 | data | Fig. S1 noise success; Fig. S2 raw counts |

## Discrepancy ledger

`verification/discrepancy-ledger.csv`: 40 confirmed discrepancies (S5=1, S18=3,
S19=17, S15=13, S28=6) resolved to current-engine values; 2 S28 gyro-bias cells
were false positives (reproduce exactly). Cause status: S15/S19/S28 = HYPOTHESIS
(two-state refactor `d186136`, not run at pre-refactor commit); S18/S5 = UNKNOWN.

## Statistics

`verification/statistics-policy.md`: Student-t 95% CI (ddof=1), paired CI on
per-run differences, population SD for S21, success over evaluated denominator.
