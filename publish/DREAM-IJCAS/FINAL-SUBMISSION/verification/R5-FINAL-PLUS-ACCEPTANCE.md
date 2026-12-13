# R5 Final+ — Acceptance report

Per `DREAM-IJCAS-R5-FINAL-PLUS-REVISION-GUIDE.md`. Editorial/documentation revision
only; the algorithm, controller, data and figures are unchanged.

- Input manuscript SHA-256 (R5 Final base, four files):
  - `DREAM-IJCAS.tex` `4916d62ca6d49aac6d3a8419b6add6dd3079f40b7fcedfec5568213467d94bbb` (93528 B)
  - `DREAM-IJCAS.pdf` `bcbc93dbdc500f262dc6487d96ddde3fa5e5cc8e70d74e0590ac59a0105def73` (657353 B)
  - `ESM_1.tex` `51018ded7f514f7835d0d0b4436c1648e09dcd94cedd326b013d11cf7aec4e51` (129063 B)
  - `ESM_1.pdf` `8c0bb1c3810446a004e0265a4532f28b83ec09ba161c9024b00216f8c2b7fd3a` (841112 B)
- Initial repository commit: `8ae8dc572d75f766421fd30748fe6f84921a5aaf`
- Evidence commit: `c51a1519b80960c4372bc3b026e00741934ba40f`
- Final artifact/manifest commit: `1de5f5d07fe10cb39f8ca53fbfa55cad9142bd65`
- Release tag: PENDING AUTHOR APPROVAL
- New experiments executed: NONE
- Existing benchmark reruns: NONE
- Algorithm/controller/data/figure changes: NONE (verified by diff/hash)

## Item status

| ID | Status | Files/labels changed | Evidence/check performed | Remaining limitation |
|---|---|---|---|---|
| A01 | PASS | `ESM_1.tex` (noise/reproduction sentence) | Opening sentence now cites the repository evidence map and discrepancy ledger; added closing sentence distinguishing observed discrepancies from unverified causes. Seed/metric text unchanged. | Ledger cause statuses remain HYPOTHESIS/UNKNOWN; no pre-refactor re-run. |
| A02 | PASS | `DREAM-IJCAS.tex` (Table 8 caption + body phrase) | Caption now says "from the archived repeat campaign under the original termination protocol"; body uses "four archived repeat runs under the original protocol". Table 8 values, two physical columns and Auto-2 footnote unchanged. | Historical Table-8 logs still unavailable. |
| A03 | PASS | `ESM_1.tex` (Table S6 `Long traces` row) | Row now reports mean true endpoint errors 0.229–4.449 m (DREAM) and 0.236–4.463 m (baseline). S19 data and CIs unchanged. | Metre-scale drift limit remains as stated. |
| A04 | PASS | `DREAM-IJCAS.tex` (Section 4.4 bullet) | Bullet reworded to a conditional guard and explicit flush-off of the short-world headline results; Eq. (15), Algorithm 1 and guards unchanged; no epsilon added. | Discrete overshoot note retained. |
| A05 | PASS | `DREAM-IJCAS.tex` (Section 6.3 sentence) | Replaced "This is incremental-cost ablation…" with empirical framing of the temporal channel; line 177 (R²=15/16, not every start) kept. No equal-budget claim added. | Oscillatory-family disadvantage unchanged. |
| A06 | PASS | `DREAM-IJCAS.tex` (Related Work + bibliography) | Added OPERB sentence and `lin2017operb` bibitem (ref [30], DOI 10.14778/3067421.3067432); compiled citation resolved; main refs 31→32. | OPERB not re-implemented or benchmarked. |
| A07 | PASS | `Evidence-Reproduction-Map.md`, `cell-audit-current.csv`, `statistics-policy.md`, `clean-checkout-report.md`, `ABC-recording-provenance.md`, main Data Availability URL | Evidence map: fixed input fingerprints, split Table 6/7 Student-t constants, relabelled S5, added per-run links. Cell audit: synced S6/S18/S19/S24/S25 provenance. Statistics policy: five R5 CI corrections recorded. Clean checkout: scoped scripts and S19 silent-exception limitation. Data Availability: evidence-map URL pinned to `c51a1519…`. | Some sources remain author-verified/limited; S13, S25 export and S19 completion/timeout flags noted with limits. |
| G01 | PASS | `Artifact-Manifest.csv`, compiled PDFs | Compiled main+ESM from same sources: 17 + 38 pages, 10 + 32 tables, 5 + 2 figures, 32 + 7 references, 0 undefined refs/citations, 0 `??`. Manifest updated with real byte lengths + SHA-256. | Release tag not created (pending author approval). |

## Final artifacts

| File | Bytes | SHA-256 | Pages |
|---|---|---|---|
| `DREAM-IJCAS.tex` | 94328 | `7fece08971908e71e126a9288bebf8e3d08c73cf32cf7c879f39cc1dc5f9b92f` | — |
| `DREAM-IJCAS.pdf` | 658118 | `dc047363b2b05a4cd7f83f962fccf9ede7ab906844964b1ea9f436d4671f43ed` | 17 |
| `ESM_1.tex` | 129319 | `4b283802d4d76cb8a19ea5dada7df1159a5404e40d5445083d9ed07b0909c452` | — |
| `ESM_1.pdf` | 841214 | `a5262da1b31c01ef13a2243c9a7586eda6ff1253cd7e90a5f78893e85c9a98a1` | 38 |

Build: `latexmk -pdf -interaction=nonstopmode -halt-on-error DREAM-IJCAS.tex` and
`ESM_1.tex` (IJCAS.cls / sn-jnl.cls). Cross-reference check (main↔ESM
`\DreamExternalRef`): 30 + 20 used labels all agree. No undefined reference or
citation, no `??` in extracted PDF text.

## Known limitations

- Historical A/B/C recording-session logs and the original execution commit are
  unavailable (`ABC-recording-provenance.md`); the current repository contains the
  recording implementation, whose identity with the exact historical
  implementation is not established.
- The corridor Table 8 is an archived repeat campaign under the original protocol;
  its physics timing/contact-log limitations remain as documented (Online
  Resource 1).
- Intel Table 10 retrieval is author-verified, not an independent reviewer
  re-download (`Intel-Table10-retrieval-record.md`).
- The manuscript TeX/PDF files are kept local per the repository ignore policy;
  the tracked delivery consists of the verification records and the manifest.
- No release tag was created; the suggested `v2.1-ijcas-submission` tag requires
  supervisor approval.
