# V4-FINAL-ACCEPTANCE — DREAM–IJCAS

Title: DREAM: Dual-Linearity Event-Triggered Odometry Compression for Recovery-Oriented Mobile Robot Path Recording

- Input fingerprints (V4 input = R5 Final+ files):
  - `DREAM-IJCAS.tex` `7fece08971908e71e126a9288bebf8e3d08c73cf32cf7c879f39cc1dc5f9b92f` (94328 B)
  - `DREAM-IJCAS.pdf` `dc047363b2b05a4cd7f83f962fccf9ede7ab906844964b1ea9f436d4671f43ed` (658118 B)
  - `ESM_1.tex` `4b283802d4d76cb8a19ea5dada7df1159a5404e40d5445083d9ed07b0909c452` (129319 B)
  - `ESM_1.pdf` `a5262da1b31c01ef13a2243c9a7586eda6ff1253cd7e90a5f78893e85c9a98a1` (841214 B)
- Initial repository commit: `15df400971eef607ab3167cf8a11e0425aafdcc7`
- Evidence commit: `4066408bfffd71f6ee2ba375149475d4a825265d`
- Final packaging commit: this commit (full SHA recorded in the post-release log)
- Frozen tag / remote verification: PASS — `v2.1-ijcas-submission` (author-approved; annotated tag created at this packaging commit and pushed; full SHA in the post-release log)
- New experiments: NONE
- Existing benchmark reruns: NONE
- Algorithm/controller/data/figure changes: NONE (verified by diff; only title/positioning text, an un-numbered ESM changelog block, and reproducibility docs changed)

## Item status

| ID | Status | Evidence |
|---|---|---|
| V4-01 | PASS | Title synced in main `\title` + `pdftitle`, ESM `\title` + `pdftitle`, PDF metadata. Abstract opening and Conclusion closing sentences updated. Running head kept. |
| V4-02 | PASS | 7-row un-numbered `tabularx` changelog added in ESM Section S4.1 (no `\caption`/`\label`/numbered float); values match `discrepancy-ledger.csv`. ESM grew 38 → 39 pages (anticipated; readability prioritized). |
| V4-03 | PASS | Contribution 1 reworded to shared dual-linearity structure; Contribution 3 scoped "headline comparison with segment-length flushing disabled". No O(1)-exclusivity/equal-budget/drift claims added. |
| V4-04 | PASS | Data Availability: frozen-submission sentence links the `v2.1-ijcas-submission` tag URL and the evidence-map URL is pinned to `4066408`. `Evidence-Reproduction-Map.md` and `README.md` updated with the frozen-release entry point. Historical provenance preserved. |
| V4-05 | PASS | Both PDFs compiled clean; 0 undefined references/citations, 0 `??`; cross-refs (30+20 external labels) agree; `Artifact-Manifest.csv` updated with real byte length + SHA-256. |
| V4-06 | PASS | Author approved; annotated tag `v2.1-ijcas-submission` created at this packaging commit and pushed to origin (full SHA in the post-release log). |

## Selected changelog rows (V4-02): 7/7

S19 straight 20 m baseline PE 0.491→0.450 m; S19 straight 100 m baseline PE 4.745→4.463 m; S28 angular-rate scale 1% success 16→12%; S28 process noise 0.01/0.02/0.05 rad/s success 58→72%, 58→60%, 36→34%; S15 self-crossing DREAM success 82→80%.

## Build / verification

| Metric | Main | ESM |
|---|---:|---:|
| Pages | 17 | 39 (38 + 1 changelog) |
| Numbered tables | 10 | 32 |
| Figures | 5 | 2 |
| References | 32 | 7 |
| Undefined refs/citations | 0 | 0 |
| `??` in PDF text | 0 | 0 |

Build: `latexmk -pdf -interaction=nonstopmode -halt-on-error DREAM-IJCAS.tex` and `ESM_1.tex` (IJCAS.cls / sn-jnl.cls). PDF title metadata = approved title in both files.

## Final artifacts

| File | Bytes | SHA-256 |
|---|---|---|
| `DREAM-IJCAS.tex` | 94791 | `5d84e17b48a47620c01d6c03eb4fed215269983408b48e0b26535917c14d38cd` |
| `DREAM-IJCAS.pdf` | 658555 | `69cc82e108b66361a4486e8bb20958220b1690dd98fe3eb11418e7a06d844263` |
| `ESM_1.tex` | 130864 | `8e622e35c8e3b911cfdb1b41ca3babe1c9f280fb23bd67d1fa6d2ea4f2bc87b1` |
| `ESM_1.pdf` | 843404 | `50894616253659ca4d9aa6eec876d4cbb7e9ee4a9625f2899d46f214a7a33956` |

## Remaining limitations

- Historical A/B/C recording-session logs and the original execution commit are unavailable; the original Table 8 logs are unavailable.
- Intel Table 10 retrieval is author-verified, not an independent reviewer re-download.
- S13, S25 export, and S19 completion/timeout evidence remain incomplete as recorded.
- The frozen tag `v2.1-ijcas-submission` was created after author approval; the four manuscript TeX/PDF files remain local per the repository ignore policy (the tag fixes only the Git-tracked delivery: verification records, README note, and manifest).
