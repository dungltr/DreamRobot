# Intel Research Lab dataset — retrieval record (M10)

**Date:** 2026-12-13. **Parser:** `benchmark_real_intel_comparison.py`
(byte-identical to `063810c`). Full regeneration record: `Intel-Table10-Reprocessing.md`.

## Input artifact

- File: `bench_data/real_intel/intel.clf` — 16,433,447 bytes.
- SHA-256: `8db0ad6231b48bad4118e6a2dc78e83213b2c306be3b4ed80a90969891abfe7b`.
- Source: Intel Research Lab laser-odometry log (Dirk Hähnel); manuscript
  citation `intelradish`.
- Processed: 23,908 samples, duration 2691.3 s, length 508.7 m (after filtering).

## Download / redistribution

- **Canonical download URL: to be confirmed by the author.** The raw CLF file is
  not re-distributed in this repository; a redistribution license/terms statement
  was not located. Until the author provides the verified download URL and access
  date, the retrieval record is recorded as **URL unverified** (not a fake URL).

## Parser record

- Command: `python3 benchmark_real_intel_comparison.py` in a clean checkout at
  `063810c` (script byte-identical to the release tag).
- Output rows for all Table 10 methods are in `Intel-Table10-Reprocessing.md`
  (30/30 non-timing cells cross-checked against the author report; timing is
  host-dependent and not a numerical reproducibility target).

## Scope

- Metrics: N_raw, N_stored, associated-segment geometry error, payload-only
  progress error (`e_s`), runtime, peak allocation. DREAM path+speed uses 34.6×
  the path-only count; OPW-TR achieves lower progress error — a trade-off, not
  dominance.
