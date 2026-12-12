# Figure-set provenance note (Review 5d48ff9)

Two distinct figure-PDF sets exist and must not be conflated:

1. **Committed/embedded set** — the 10 PDFs under `figures/` at HEAD. These are the
   figures embedded in the manuscript and are blob-verified 10/10 (Git blob SHA-1
   matches, and their decoded page content streams match the manuscript PDF
   XObjects). This set is unchanged.

2. **Offline re-export set** — the PDFs produced by running
   `regenerate_from_pinned_repository.py` (original Python wrapper). Their SHA-256
   differs from the committed set for 9/10 figures (Fig.2 unchanged) because PDF
   serialization metadata differs; this is not evidence of a data change.

`evidence/SHA256SUMS.txt` records the **committed** figure/data set (51 files under
`Figures/DREAM-Figure-Audit/`, excluding the local-only manuscript `.tex` copies).
The `original_python_reproduction_status.txt` PASS is evidence for the **backing
data** regeneration (1695 unrounded World-C samples, 74 Pareto rows, 15 threshold
rows, 1200 per-run noise rows), not a claim that the two PDF sets are byte-identical.
