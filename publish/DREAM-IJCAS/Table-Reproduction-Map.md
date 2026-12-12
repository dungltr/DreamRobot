# Table Reproduction Map — DREAM-IJCAS

This map records, for each main manuscript table, the protocol, source
script/data, benchmark values, and the verification level reached during the
revision reviews (0758ff1 → 5369ca4 → 5d48ff9 → V2). Verification levels:

- **recomputed** — values re-derived from the archived raw/CSV data in this review series.
- **cross-checked** — values matched to an archived CSV/backing file without an independent full re-run.
- **identified** — the generating script is identified; no independent recomputation was performed.

| Table | Source / check direction | Benchmark values | Verification |
|---|---|---|---|
| 1 (DR/PE) | `run_gazebo_benchmark.py --compare`; `bench_data/odom_A/B/C.csv`; common boundary-inclusive accounting | raw 9/2, 26/8, 33/3; stored 11/3, 28/9, 35/4; DR 72.7/67.9/88.6%; PE_cl 0.030 m | recomputed |
| 2 (return-path quality) | `benchmark_return_safety.py`; backing `figS2_threshold.csv`; offline replay protocol (not physics) | DREAM lateral/endpoint per metric | cross-checked (DREAM); baseline not fully re-run |
| 3 (missed events / flush) | `benchmark_missed_event.py`, `benchmark_long_curve_dmax.py`; `missed_event_map.csv`, `long_curve_dmax.csv` | 10 raw, 11 stored at Dmax=2; full grid kept | cross-checked (rounding corrected) |
| 4 (matched budget) | `benchmark_speed_channel.py`, `matched_budget.csv`; ESM protocol | DREAM path+speed N=3/9/4 on clean A/B/C | recomputed (six DREAM rows); others cross-checked |
| 5 (time-aware) | `benchmark_e3_timeaware.py`, `e3_timeaware.csv` | SQUISH-E C 0.110481 → 0.110 m | cross-checked (rounding corrected) |
| 6 (temporal ablation MC1) | `benchmark_mc1_speedprofiles.py`, `mc1_speedprofiles_stats.csv` | improvement factors 1.17–3.09, median 1.66 (means before rounding) | cross-checked (statistics) |
| 7 (two-state noise) | `two_state_runs.csv`; paired seed aggregation, Student-t t(49)=2.0096 | paired C −0.2 ±1.9 mm; A +0.0 ±0.1 mm; B −0.5 ±0.3 mm | recomputed (300 rows) |
| 8 (corridor) | campaign `20261210T170000Z`; `summary.csv`; 5 GT logs; offline geometry source separate | GT 0.05537/0.00388\*/0.05557/0.05548 m; Auto-2 settle 0.02888 m | recomputed (5 GT logs); offline counts/clearances not re-run |
| 9 (runtime) | `benchmark_e4_runtime.py`, `e4_runtime.csv` | historical timing/allocation, measured host | cross-checked (archival); not re-measured |
| 10 (Intel) | `benchmark_real_intel_comparison.py` (byte-identical to 063810c); `Intel-Table10-Reprocessing.md`; intel.clf SHA-256 `8db0ad62…` | 23908 samples, 508.7 m; counts/errors per Table 10 | author reprocessing; 30/30 non-timing cells cross-checked against author report |

## Commit / version disambiguation

Distinct roles; do not attribute all measurements to a single commit:

| Commit | Role |
|---|---|
| `84a2798` | benchmark snapshot (historical) |
| `7bcec6c` | deque/anchor sampler implementation |
| `063810c` | release tag `v2.0-ijcas-final` (annotated) |
| `e8916e9` | physics execution (four run01) |
| `a2a59b1` | five-run archive + settle patch |
| `1199dd1c` + patch | Auto-2 settle diagnostic |
| `0758ff1` | figure audit package |
| `5d48ff9` | wrapper PASS + backing data |
| `1585b2c` | documentation sync |

Commands that can regenerate CSVs should be run on a worktree/copy; do not run
the default recording mode of `run_gazebo_benchmark.py`.

## Clarifications (Revision Guide M1-M4)

- Tables 4-5: boundary-inclusive convention; arc-increment decoder; matched count vs operating point are distinct. Table 5 speed hybrids use the 0.2 s guard.
- Table 6: `benchmark_mc1_speedprofiles.py` + `mc1_speedprofiles_stats.csv`; 30 noise realizations per profile (5 profiles); fixed-threshold ablation, not matched budget. The `matched_budget_path_only()` helper is not used for the main ablation and is not treated as new evidence.
- Table 7: per-run CSV; 300 rows (3 worlds x 2 samplers x 50 seeds); Student-t statistics; the CSV-export capability is versioned separately from the historical snapshot (aggregate-only at 84a2798, per-run export at 063810c).
- Table 8: campaign `20261210T170000Z` (execution e8916e9, archive a2a59b1); `summary.csv` + raw GT; Auto-2 settle diagnostic (1199dd1c+patch) is separate; offline geometry is not pooled with physics columns.
- Table 10: `benchmark_real_intel_comparison.py` at tag 063810c; intel.clf is outside the repo (checksum in Intel-Table10-Reprocessing.md); the Intel evidence is author reprocessing, independently cross-checked (not an independent re-execution).
- Fig. 3-5 and S1-S2: linked to the Figure Audit backing CSVs, wrapper status, and committed figure manifests; re-exported PDFs are not claimed byte-identical to the committed set.
