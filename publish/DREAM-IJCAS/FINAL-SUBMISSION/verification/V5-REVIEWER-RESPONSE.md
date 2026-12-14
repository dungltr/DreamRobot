# V5-REVIEWER-RESPONSE — DREAM–IJCAS

Post-freeze reviewer-response supplement (V5). This document answers the v5
reviewer points on provenance and positioning. It distinguishes what was already
fixed in the frozen V4 manuscript from what is supplemented here after freeze.
No manuscript, code, data, seed, log, figure, or tag is modified.

Frozen tag: `v2.1-ijcas-submission` → `3937257c1402ea74ce3add072a238df9f9275a22`.

## Verified locations in the frozen V4 LaTeX

| Reviewer point | Location |
|---|---|
| Abstract scope; OPW-TR attains lower progress on Intel | `DREAM-IJCAS.tex` line 69 |
| Three self-citations and inherited regression framework | `DREAM-IJCAS.tex` line 95 |
| Contribution 1 — shared dual-linearity + synchronized resets | `DREAM-IJCAS.tex` line 106 |
| New elements vs inherited framework; no native error bound | `DREAM-IJCAS.tex` line 115 |
| Uniform 2 s and matched-count trade-off | `DREAM-IJCAS.tex` line 427 |
| No universal speed/memory/reconstruction advantage claim | `DREAM-IJCAS.tex` line 677 |
| Conclusion scope and limits | `DREAM-IJCAS.tex` line 689 |
| Frozen submission link | `DREAM-IJCAS.tex` line 707 |
| Table 8 provenance, maps and evidence-map URL | `DREAM-IJCAS.tex` line 714 |
| ESM seed/pairing and historical corrections | `ESM_1.tex` lines 990, 993–1015 |

## Response A — Novelty, limitations and references

Thank you for emphasizing the positioning of DREAM. The frozen V4 manuscript
identifies the shared spatial and signed progress–time linearity window,
synchronized resets, and interpretable local motion-design aids as its
distinguishing features (Introduction, Contribution 1, Related Work, and
Discussion). Amortized constant-time statistical updates and bounded working
storage are implementation properties, not claimed as exclusive innovations. The
Related Work explicitly distinguishes the new elements from the earlier
regression-triggering framework. The abstract and Section 6.7 acknowledge the
lower Intel progress errors attained by OPW-TR; Section 6.3 reports the lower
geometric errors of uniform 2 s sampling at greater waypoint counts. We retain
the relevant localization and recovery references for the application context,
without claiming general reconstruction or recovery superiority.

## Response B — Engine provenance and historical corrections

We agree that table-specific provenance is important. The reported results
originate from study-specific analytical calculations, archived odometry inputs,
offline replay implementations, host-runtime measurements, external-dataset
processing, and ROS 2/Gazebo execution campaigns. A single execution commit for
all tables would not be supported by the available records. The supplementary
provenance index `Table-Engine-Provenance.csv` (committed in `verification/`
together with this supplement) distinguishes script reference versions,
execution commits where established, data archives, statistical aggregation
evidence, and verification limitations. The historical values in the correction
block are superseded by the documented current results. The two-state refactor
remains a possible explanation, not an established cause. Missing historical
execution records are explicitly identified rather than reconstructed.

## Response C — Frozen release, commit-pinned sources

The frozen submission tag `v2.1-ijcas-submission` resolves to commit
`3937257c1402ea74ce3add072a238df9f9275a22`. We verified that the cited
evidence-map commit (`4066408bfffd71f6ee2ba375149475d4a825265d`),
discrepancy-ledger commit (`15df400971eef607ab3167cf8a11e0425aafdcc7`), and
table-reproduction-map commit (`767907b9f3dff380fa0f3d86835cfd238b9a3684`) are
ancestors of this snapshot and that the cited files have identical contents in
the frozen tag (see `V5-PROVENANCE-VERIFICATION.md`). The distinct historical
execution and archive references are retained to avoid attributing different
studies to a single execution. The manuscript artifacts are preserved separately
with matching SHA-256 fingerprints in the frozen manifest. The additional
provenance index is a documentation supplement to V4, not a modification of the
frozen release.

## Response D — README and Table 8

The frozen README already distinguishes the historical unregularized baseline
from the reproduced raw and boundary-inclusive counts, the finite-sample
coefficient from the continuous limit, and the separately managed manuscript
drafts from the public reproducibility records. Table 8 reports an archived
repeat campaign under the original termination protocol, not a reconstruction of
the unavailable earlier historical logs. The execution and archival commits have
distinct roles; the Auto-2 settle diagnostic remains separate. The post-freeze
documentation clarifies this wording without altering numerical results or the
frozen tag.

## Response E — Post-freeze provenance index correction

After the frozen V4 submission, the supplementary provenance index
`Table-Engine-Provenance.csv` was corrected (F01–F07) to align its seed
descriptions, source scripts, archive references and record counts with the
benchmark implementations and archived outputs, without changing any manuscript,
code, data, seed, log, figure, benchmark, or tag. The corrected provenance
index (together with the synced `V5-PROVENANCE-VERIFICATION.md`) is committed
as `45571470754d296f1f03b7889de25fc7ad6fe3c9`; the field-by-field diff,
before/after hashes, the unchanged V4 manuscript fingerprints and the residual
limitations are recorded in `V5-PROVENANCE-FIX-ACCEPTANCE.md`. The frozen V4
manuscript artifacts and the submission tag remain unchanged.
