# V5-PROVENANCE-VERIFICATION — DREAM–IJCAS

Post-freeze provenance supplement (V5). This document verifies the frozen V4
submission and the commit-pinned sources, and records the coverage and limits of
the new `Table-Engine-Provenance.csv`. It does not modify the frozen snapshot,
manuscript artifacts, code, archived data, or the tag.

- Date: 2026-12-14
- Repo: https://github.com/dungltr/DreamRobot
- Frozen tag: `v2.1-ijcas-submission`
- Resolved commit: `3937257c1402ea74ce3add072a238df9f9275a22`

## 1. Frozen release verification (V5-02)

Read-only git checks performed on the project checkout:

| Check | Result |
|---|---|
| `git rev-parse 'v2.1-ijcas-submission^{commit}'` | `3937257c1402ea74ce3add072a238df9f9275a22` |
| `git cat-file -t v2.1-ijcas-submission` | `tag` (annotated) |
| Remote `refs/tags/v2.1-ijcas-submission` | tag object `62d7093053481111a4d4d6e007bf219b3e7e073b` → peeled `3937257c…` |
| Local HEAD (at the initial V5-01 check, 2026-12-14; historical, not the current HEAD) | `3937257c1402ea74ce3add072a238df9f9275a22` (= `origin/main` at that time) |

The annotated tag resolves to the approved packaging commit; the tag object hash
(`62d70930…`) is distinct from the commit SHA (`3937257c…`).

## 2. Commit-pinned source comparisons

| Document | Cited ref | Ancestor of tag | ahead/behind vs tag | Content in tag | Blob |
|---|---|---|---|---|---|
| `Evidence-Reproduction-Map.md` | `4066408bfffd71f6ee2ba375149475d4a825265d` | yes | 0/3 | MATCH | `f9303988db3bf5065103bcb44bddbcc85970c98e` |
| `discrepancy-ledger.csv` | `15df400971eef607ab3167cf8a11e0425aafdcc7` | yes | 0/4 | MATCH | `54be08b956033c464aed40cdfbb9b6cfb34f5704` |
| `Table-Reproduction-Map.md` | `767907b9f3dff380fa0f3d86835cfd238b9a3684` | yes | 0/35 | MATCH | `0816709f9d39f653bccaf53b04d36834cf1a37e4` |

`git rev-list --left-right --count <ref>...<tag>` returned 0/3, 0/4, 0/35
respectively, matching the expected values. All three cited documents are
ancestors of the frozen tag and are byte-identical (`git rev-parse <ref>:<path>`)
to their copies inside the tag.

These checks confirm document immutability and ancestry, not independent
re-execution of any benchmark.

## 3. Manuscript artifact fingerprints (V4, unchanged)

| File | Bytes | SHA-256 |
|---|---|---|
| `DREAM-IJCAS.tex` | 94791 | `5d84e17b48a47620c01d6c03eb4fed215269983408b48e0b26535917c14d38cd` |
| `DREAM-IJCAS.pdf` | 658555 | `69cc82e108b66361a4486e8bb20958220b1690dd98fe3eb11418e7a06d844263` |
| `ESM_1.tex` | 130864 | `8e622e35c8e3b911cfdb1b41ca3babe1c9f280fb23bd67d1fa6d2ea4f2bc87b1` |
| `ESM_1.pdf` | 843404 | `50894616253659ca4d9aa6eec876d4cbb7e9ee4a9625f2899d46f214a7a33956` |

These match the V4 input fingerprints and the frozen `Artifact-Manifest.csv`
`output` rows (`final submission (V4)`). The four TeX/PDF files are kept outside
Git per the repository ignore policy; the tag fixes only the Git-tracked
delivery (verification records, README note, manifest).

## 4. Table-Engine-Provenance.csv (V5-01)

- Path: `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/Table-Engine-Provenance.csv`
- Schema: 18 columns (`scope,table_id,component,evidence_type,script_path,script_ref_commit,engine_or_dependency_ref,execution_commit,execution_evidence,input_ref,output_path,archive_ref_commit,aggregation_ref,seed_policy,verification_level,evidence_link,limitations,submission_commit`).
- Coverage: **42/42 tables** (T1–T10 + S1–S32), **43 component rows** (Table 8 split into `physics_original_protocol` and `offline_geometry`). Unique key `(scope, table_id, component)`; no empty required fields; every `submission_commit` = `3937257c1402ea74ce3add072a238df9f9275a22`.

Verification-level counts:

| Level | Rows |
|---|---|
| RECOMPUTED_FROM_ARCHIVE | 23 |
| CROSS_CHECKED | 6 |
| ANALYTIC | 9 |
| PARTIAL | 3 (S13, S19, S25) |
| IDENTIFIED_ONLY | 1 (T8 offline) |
| AUTHOR_VERIFIED | 1 (T10 Intel) |

Execution-commit counts: `NOT_ESTABLISHED` 30, `N/A` 11 (analytic/inventory),
`e8916e93882a1ad9e1d7443679a5373505750801` 1 (T8 physics), `UNKNOWN` 1 (T1
historical recording). No execution commit is asserted without specific
evidence; `NOT_ESTABLISHED` is used rather than fabricating a source.

## 4b. F01–F07 provenance-index correction (2026-12-14)

`Table-Engine-Provenance.csv` was corrected in this session to align its seed
descriptions, source scripts, archive references and record counts with the
existing benchmark implementations and archived outputs. Schema (18 columns),
row count (43), unique keys, verification-level counts and execution-commit
counts in §4 are unchanged.

| ID | Key | Field(s) | Correction |
|---|---|---|---|
| F01 | `MAIN,T6,all` | `seed_policy` | `Random(5000+run)` → `Random(7000+run)` (matches `benchmark_mc1_speedprofiles.py:203` and `reproduce_Table6_perrun.py:17`) |
| F01 | `MAIN,T6,all` | `archive_ref_commit` | → `f63942e4dec82040e32782d14282f124b754a2f1` |
| F02 | `ESM,S13,all` | `evidence_type`, `seed_policy` | fixed-threshold comparison at similar mean counts; `Random(7000+run)` |
| F03 | `ESM,S13,all` | `input_ref`, `output_path`, `archive_ref_commit`, `aggregation_ref`, `limitations` | both aggregate CSVs identified; `PARTIAL` retained |
| F04 | `ESM,S18,all` | `seed_policy`, `archive_ref_commit`, `limitations` | 1800 MC + 3 deterministic rows (was "9"); archive `db4e4aaa…` |
| F05 | `ESM,S24,all` | `script_path`, `script_ref_commit`, `engine_or_dependency_ref`, `input_ref`, `archive_ref_commit`, `aggregation_ref`, `seed_policy`, `limitations` | `run_gazebo_benchmark.py` + `reproduce_N06_perrun.py::export_S24` |
| F06 | `ESM,S32,all` | `evidence_type`, `input_ref`, `output_path`, `limitations` | archived A/B/C replay + synthetic stress; output `NOT_ESTABLISHED` |
| F07 | `ESM,S5/S16/S18/S24/S25/S26/S27` | `archive_ref_commit`; `ESM,S26/S27` `seed_policy` | verified snapshots; S26/S27 seed adds `Random(9000+run)` return stream |

Archive files were re-checked read-only (each blob is identical between its
cited snapshot and `f63f11515867972ce198a878056d1fb2a418b77e`). Data-row counts
(header excluded):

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

Full field-by-field old→new diffs, before/after hashes, the frozen-tag check and
the residual limitations are recorded in `V5-PROVENANCE-FIX-ACCEPTANCE.md`.

## 5. README / Table 8 clarification (V5-03)

The frozen README (tag) still contains the pre-freeze wording "pending author
approval" for `v2.1-ijcas-submission`, even though the tag now exists and the
V4 acceptance report records PASS. This is recorded here as historical wording,
and is not corrected by moving the tag.

Table 8 reports the newly executed, archived repeat campaign under the original
termination protocol (execution `e8916e9…`, archive `a2a59b1…`, campaign
`20261210T170000Z`). The earlier historical Table 8 campaign logs are
unavailable; the archived repeat campaign is not a recovery or reconstruction of
those missing logs. The Auto-2 settle diagnostic (`1199dd1c…` + archived driver
patch) remains separate. The 0.06 m driver gate is not a general accuracy or
safety guarantee. These clarifications are documentation-only; no numerical
result, seed, code, log, or tag was changed.

## 6. Limitations and items requiring author decision

- Historical A/B/C recording-session logs and the original execution commit are
  unavailable; offline recomputation is distinct from the original recording.
- The original historical Table 8 logs are unavailable.
- Intel Table 10 retrieval is author-verified, not an independent reviewer
  re-download.
- S13 per-run source is not fully identified; S25 export script is not fully
  identified; S19 completion/timeout flags are incomplete and the wrapper has a
  silent-skip path. These remain `PARTIAL` and are not marked PASS.
- The `d186136` two-state refactor remains a `HYPOTHESIS` for S15/S19/S28
  historical-to-current corrections (pre-refactor reproduction not performed);
  S18/S5 cause status is `UNKNOWN`.
- The README/evidence-map "pending author approval" wording is historical and
  left unchanged in the frozen snapshot; updating it on the current branch is an
  optional author decision.

Provenance verification is static (git/checksum/CSV aggregation), not an
independent full re-execution of any benchmark.
