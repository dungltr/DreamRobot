# V5-PROVENANCE-FIX-ACCEPTANCE — DREAM–IJCAS

Post-freeze acceptance report for the `Table-Engine-Provenance.csv` correction
(F01–F07) and report synchronization (G01). This is a documentation-only
supplement to the frozen V4 submission; no manuscript, code, data, seed, log,
figure, benchmark, or tag was modified, and no benchmark was rerun.

- Date: 2026-12-14
- Repo: https://github.com/dungltr/DreamRobot
- Frozen tag: `v2.1-ijcas-submission` → `3937257c1402ea74ce3add072a238df9f9275a22`
- V5 base commit (prior state): `f63f11515867972ce198a878056d1fb2a418b77e`
- Correction commit: `45571470754d296f1f03b7889de25fc7ad6fe3c9`

## 1. Scope

Only the four whitelisted files under
`publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/` were touched:

| File | Action |
|---|---|
| `Table-Engine-Provenance.csv` | Corrected F01–F07 |
| `V5-PROVENANCE-VERIFICATION.md` | Synced counts, F01–F07 table, archive refs |
| `V5-REVIEWER-RESPONSE.md` | Added pointer to the corrected provenance record |
| `V5-PROVENANCE-FIX-ACCEPTANCE.md` | This acceptance report (new) |

## 2. Invariant fingerprints

### 2.1 Frozen manuscript artifacts (unchanged)

| File | SHA-256 | Status |
|---|---|---|
| `DREAM-IJCAS.tex` | `5d84e17b48a47620c01d6c03eb4fed215269983408b48e0b26535917c14d38cd` | MATCH V4 |
| `DREAM-IJCAS.pdf` | `69cc82e108b66361a4486e8bb20958220b1690dd98fe3eb11418e7a06d844263` | MATCH V4 |
| `ESM_1.tex` | `8e622e35c8e3b911cfdb1b41ca3babe1c9f280fb23bd67d1fa6d2ea4f2bc87b1` | MATCH V4 |
| `ESM_1.pdf` | `50894616253659ca4d9aa6eec876d4cbb7e9ee4a9625f2899d46f214a7a33956` | MATCH V4 |

### 2.2 Provenance index (the corrected file)

| State | SHA-256 |
|---|---|
| Before (`f63f115…`) | `c0f1157f8382c6d2bc14516744ec9dd4aa54676909b29cca5efd81b313470b98` |
| After (`4557147…`) | `088486550b4e4721f48b30b854e2d3d0833290e1a65c5819ae2af570e0ee79fd` |

## 3. Field-by-field diff (old → new)

| Key | Field | Old | New |
|---|---|---|---|
| `MAIN,T6,all` | `seed_policy` | `Random(5000+run); 30 noise realizations per profile (5 profiles); n=30; t(29)=2.045230` | `Random(7000+run); run=0..29; 30 noise realizations per profile (5 profiles); n=30; t(29)=2.045230` |
| `MAIN,T6,all` | `archive_ref_commit` | (empty) | `f63942e4dec82040e32782d14282f124b754a2f1` |
| `ESM,S13,all` | `evidence_type` | `stochastic-kinematic (matched-budget MC)` | `stochastic-kinematic (fixed-threshold comparison at similar mean counts)` |
| `ESM,S13,all` | `input_ref` | `bench_data/matched_budget_mc.csv` | `bench_data/odom_B.csv; bench_data/odom_C.csv; protocol re-integrated noise (sigma_v=0.01, sigma_w=0.02) via benchmark_matched_budget.py::noisy_recon` |
| `ESM,S13,all` | `output_path` | `bench_data/matched_budget_mc.csv` | `bench_data/matched_budget_mc.csv; bench_data/matched_budget_mc_paired.csv` |
| `ESM,S13,all` | `archive_ref_commit` | (empty) | `063810c1e4e81cede208cd8bba29175507ca701f` |
| `ESM,S13,all` | `aggregation_ref` | (empty) | `benchmark_matched_budget.py::run_mc @ 063810c1e4e81cede208cd8bba29175507ca701f` |
| `ESM,S13,all` | `seed_policy` | `Random(5000+run); per-run source limited` | `Random(7000+run); run=0..29; 30 re-integrated noise runs per world; paired contrasts` |
| `ESM,S13,all` | `limitations` | `Per-run source not fully identified; S18 matched-budget SQUISH-E is deterministic and separate from the 1800 MC rows.` | `Aggregate and paired-aggregate CSVs are available and cross-checked against Table S13; per-run observations are not fully identified; counts are similar on average and not matched per run; exact execution commit is NOT_ESTABLISHED.` |
| `ESM,S18,all` | `seed_policy` | `Random(5000+run); 50 runs per method per world (1800 MC rows); 9 SQUISH-E matched-budget rows deterministic` | `Random(5000+run); 50 runs per method per world; 1800 MC records (3 worlds x 12 methods x 50); 3 additional deterministic matched-budget SQUISH-E rows (one per world) excluded from the MC record count` |
| `ESM,S18,all` | `archive_ref_commit` | (empty) | `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| `ESM,S18,all` | `limitations` | `3 swing-inspired cells UNKNOWN cause; C sweep-abs-angle heading RMSE 0.036+-0.001 (Student-t, CI-Audit-R5.csv).` | `3 swing-inspired cells UNKNOWN cause; C sweep-abs-angle heading RMSE 0.036+-0.001 (Student-t, CI-Audit-R5.csv). The 3 deterministic matched-budget SQUISH-E rows (one per world) are outside the 1800-record per-run CSV and their specific source is not identified there.` |
| `ESM,S24,all` | `script_path` | `benchmark_sensitivity.py` | `run_gazebo_benchmark.py (reconstruct_noisy; dream_sampler; recovery_pe_closed_loop); publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/reproduce_N06_perrun.py::export_S24` |
| `ESM,S24,all` | `script_ref_commit` | `063810c1e4e81cede208cd8bba29175507ca701f` | `run_gazebo_benchmark.py @ 063810c1e4e81cede208cd8bba29175507ca701f; reproduce_N06_perrun.py @ db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| `ESM,S24,all` | `engine_or_dependency_ref` | `single-state model (estimate=evaluated)` | `single-state diagnostic; reconstruct_noisy; dream_sampler; recovery_pe_closed_loop (run_gazebo_benchmark.py)` |
| `ESM,S24,all` | `input_ref` | `three selected worlds x 50 runs` | `bench_data/odom_A.csv; bench_data/odom_B.csv; bench_data/odom_C.csv; additive odometry noise (sigma_v=0.01; sigma_w=0.02)` |
| `ESM,S24,all` | `archive_ref_commit` | (empty) | `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| `ESM,S24,all` | `aggregation_ref` | (empty) | `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/reproduce_N06_perrun.py::export_S24 (per-run export); CI-Audit-R5.csv (aggregate CI)` |
| `ESM,S24,all` | `seed_policy` | `Random(5000+run); 50 runs per world (150 rows)` | `Random(5000+run); 50 runs per world; 150 records` |
| `ESM,S24,all` | `limitations` | `Single-state diagnostic; C raw DR 90.6%+-0.6% (Student-t, CI-Audit-R5.csv).` | `Single-state diagnostic; C raw DR 90.6%+-0.6% (Student-t, CI-Audit-R5.csv). CSV contains only DREAM raw count/DR/PE; no per-run baseline inferred.` |
| `ESM,S25,all` | `archive_ref_commit` | (empty) | `02c36edfb141fe55ef95a1eae962c3a722b9ccb0` |
| `ESM,S26,all` | `archive_ref_commit` | (empty) | `7abdfd582461682cc3901306a2cf61dad93c09c5` |
| `ESM,S26,all` | `seed_policy` | `Random(5000+run); 50 runs per setting (3150 rows combined S26/S27)` | `Random(5000+run) forward; Random(9000+run) return; 50 runs per setting; eligibility len(d)>=2 (else excluded); 3150 rows combined S26/S27` |
| `ESM,S27,all` | `archive_ref_commit` | (empty) | `7abdfd582461682cc3901306a2cf61dad93c09c5` |
| `ESM,S27,all` | `seed_policy` | `Random(5000+run); 50 runs per setting (shared S26/S27 CSV)` | `Random(5000+run) forward; Random(9000+run) return; 50 runs per setting; forward-only gyro-bias sweep with bias applied to the forward reconstruction (return is not noise-free); shared S26/S27 CSV` |
| `ESM,S32,all` | `evidence_type` | `synthetic-numerical (gap-split arc)` | `archived recorded-odometry replay (A/B/C) + synthetic stress diagnostic (gap-split arc)` |
| `ESM,S32,all` | `input_ref` | `synthetic arc traces` | `bench_data/odom_A.csv; bench_data/odom_B.csv; bench_data/odom_C.csv; synthetic stress trace generated by sp.speed_profile_recon() in benchmark_gapsplit_arc.py` |
| `ESM,S32,all` | `output_path` | `bench_data (gapsplit arc)` | `NOT_ESTABLISHED` |
| `ESM,S32,all` | `limitations` | `Temporal reconstruction with budget-matched point placement.` | `Temporal reconstruction with budget-matched point placement; script prints to stdout and no archived output/log file is identified.` |
| `ESM,S5,all` | `archive_ref_commit` | (empty) | `7abdfd582461682cc3901306a2cf61dad93c09c5` |
| `ESM,S16,all` | `archive_ref_commit` | (empty) | `eb231999177855b09b0354498a3e4fc8dc011ce9` |

## 4. Evidence backing the corrections (read-only)

- F01: `benchmark_mc1_speedprofiles.py` line 203 and
  `reproduce_Table6_perrun.py` line 17 both use `random.Random(7000 + run)`.
- F02/F03: `benchmark_matched_budget.py::run_mc` iterates
  `("B", 1.5), ("C", 3.0)`, seeds `random.Random(7000 + run)`, and writes
  `bench_data/matched_budget_mc.csv` (6 aggregate rows) and
  `bench_data/matched_budget_mc_paired.csv` (2 paired-aggregate rows). Both
  blobs exist at `063810c1e4e81cede208cd8bba29175507ca701f`.
- F04: `reproduce_N06_perrun.py::export_S18` emits
  `3 worlds x 12 methods x 50 = 1800` per-run rows; the 3 deterministic
  matched-budget SQUISH-E rows are separate and outside that CSV.
- F05: `reproduce_N06_perrun.py::export_S24` calls
  `rb.reconstruct_noisy`, `rb.dream_sampler` and
  `rb.recovery_pe_closed_loop` from `run_gazebo_benchmark.py`; the wrapper was
  introduced at `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd`.
- F06: `benchmark_gapsplit_arc.py::load_recon` reads
  `bench_data/odom_A/B/C.csv` and `main()` adds
  `sp.speed_profile_recon()` as the stress trace; the script writes no output
  file (stdout only), so `output_path` is `NOT_ESTABLISHED`.
- F07: `reproduce_S26S27_perrun.py::run_one` seeds
  `random.Random(5000 + run)` (forward) and `random.Random(9000 + run)`
  (return), with eligibility `len(d) >= 2`; S27 bias is applied in the forward
  reconstruction (`_reconstruct_noisy_bias`).

## 5. Archive snapshot checks (F07.1, read-only)

Each archive file was confirmed to exist at its cited snapshot and to be
byte-identical (`git rev-parse <ref>:<path>`) to the copy at `f63f115…`:

| Table | Archive file | Rows | Snapshot (full SHA) |
|---|---|---:|---|
| T6 | `Table6-perrun-R4.csv` | 600 | `f63942e4dec82040e32782d14282f124b754a2f1` |
| S5 | `S5-prefix-audit-R4.csv` | 80 | `7abdfd582461682cc3901306a2cf61dad93c09c5` |
| S15 | `S15-perrun-R4.csv` | 400 | `e218534867f2f1e9c845890362dc1f286f2425be` |
| S16 | `S16-perrun-R5.csv` | 300 | `eb231999177855b09b0354498a3e4fc8dc011ce9` |
| S18 | `S18-perrun-R4.csv` | 1800 | `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| S19 | `S19-perrun-R4.csv` | 300 | `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| S24 | `S24-perrun-R4.csv` | 150 | `db4e4aaa83969c53ee50f8b6c167a2eb987d31dd` |
| S25 | `S25-perrun-R4.csv` | 300 | `02c36edfb141fe55ef95a1eae962c3a722b9ccb0` |
| S26/S27 | `S26S27-perrun-R4.csv` | 3150 | `7abdfd582461682cc3901306a2cf61dad93c09c5` |
| S28 | `S28-perrun-R4.csv` | 550 | `e218534867f2f1e9c845890362dc1f286f2425be` |

## 6. Static checks (G01)

The guide's read-only CSV check passed:

```
Structure and targeted fields: PASS (not full experimental verification)
Verification levels: {'RECOMPUTED_FROM_ARCHIVE': 23, 'CROSS_CHECKED': 6,
'IDENTIFIED_ONLY': 1, 'AUTHOR_VERIFIED': 1, 'ANALYTIC': 9, 'PARTIAL': 3}
Execution references: {'UNKNOWN': 1, 'NOT_ESTABLISHED': 30,
'e8916e93882a1ad9e1d7443679a5373505750801': 1, 'N/A': 11}
```

- 18 columns, 43 rows, unique `(scope, table_id, component)` keys.
- 42/42 tables covered (T8 split into two components).
- All `submission_commit` = `3937257c1402ea74ce3add072a238df9f9275a22`.
- T6/S13 `seed_policy` contain `7000+` and no `5000+`; S13 `PARTIAL`; S13
  `output_path` names both aggregate CSVs; S26/S27 `seed_policy` contain both
  `5000` and `9000`; all F07.1 `archive_ref_commit` fields are non-empty.

Note on `git diff --check`: it reports "trailing whitespace" for the changed
CRLF lines because the repository CSVs use CRLF line endings (confirmed with
`git ls-files --eol`) and no `.gitattributes` marks `cr-at-eol`. There is no
actual trailing space/tab; with `git -c core.whitespace=cr-at-eol diff --check`
the output is clean. The CRLF convention is preserved.

## 7. Acceptance status

| ID | Criterion | Status | Note |
|---|---|---|---|
| F01 | T6 seed `7000+run`; archive ref | PASS | both scripts read; archive blob verified |
| F02 | S13 seed `7000+run`, similar mean counts (not exact matched) | PASS | `run_mc` read |
| F03 | Both S13 aggregate CSVs; `PARTIAL` retained | PASS | 6 + 2 rows verified |
| F04 | S18 = 1800 MC + 3 deterministic | PASS | ESM/wrapper read |
| F05 | S24 script + wrapper roles split | PASS | `export_S24` read |
| F06 | S32 archived A/B/C + synthetic stress | PASS | `benchmark_gapsplit_arc.py` read |
| F07 | Archive/aggregation refs + S26/S27 seed | PASS | blob/ref checks |
| G01 | 42/42 tables, 43 rows, 18 cols, unique keys; 4 hashes + tag unchanged | PASS | static check |

## 8. Residual limitations (unchanged from V5)

- Historical A/B/C recording-session logs and the original execution commit are
  unavailable; offline recomputation is distinct from the original recording.
- The original historical Table 8 logs are unavailable.
- Intel Table 10 is author-verified, not an independent reviewer re-download.
- S13 per-run observations are not fully identified; S25 export script is not
  fully identified; S19 completion/timeout flags are incomplete and the wrapper
  has a silent-skip path. These remain `PARTIAL`.
- The `d186136` two-state refactor remains a `HYPOTHESIS` for S15/S19/S28; S18/S5
  cause status is `UNKNOWN`.

Provenance verification is static (git/checksum/CSV), not an independent full
re-execution of any benchmark. No PASS above asserts re-execution or independent
reviewer access.
