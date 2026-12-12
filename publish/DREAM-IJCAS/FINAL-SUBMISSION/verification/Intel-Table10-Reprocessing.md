# Intel Research Lab trace — Table 10 regeneration record

**Date:** 2026-12-12
**Script:** `benchmark_real_intel_comparison.py` (byte-identical to release
`v2.0-ijcas-final` / commit `063810c1e4e81cede208cd8bba29175507ca701f`; `git
diff 063810c..HEAD -- benchmark_real_intel_comparison.py` is empty).

## Input

- File: `bench_data/real_intel/intel.clf` (16,433,447 bytes).
- Source: Intel Research Lab laser-odometry log provided by Dirk Hähnel
  (manuscript citation `intelradish`).
- SHA-256: `8db0ad6231b48bad4118e6a2dc78e83213b2c306be3b4ed80a90969891abfe7b`

## Environment

- Python 3.12.3, numpy 1.26.4.
- Host: Vivobook, Ubuntu 24.04 (x86_64).

## Regenerated output

    Loaded 23908 filtered samples, duration=2691.3s, length=508.7m

    Method                       |  N_raw | N_stored | Path err (m) | e_s payload (m) |  us/sample | Peak (KiB)
    ---------------------------------------------------------------------------------------------------------
    DREAM path-only (tau=0.98)   |    111 |      112 |        4.405 |           5.874 |       2.38 |      108.8
    DREAM path+speed (tau=0.98)  |   3876 |     3877 |        0.041 |           0.799 |       2.50 |      158.6
    Segment-error (eps=0.05 m)   |    297 |      298 |        0.050 |           2.036 |      10.81 |       24.0
    Segment-error (eps=0.10 m)   |    212 |      213 |        0.100 |           2.179 |      10.47 |       28.2
    OPW-TR (eps=0.05 m)          |   4931 |     4932 |        0.048 |           0.067 |       7.30 |      198.5
    OPW-TR (eps=0.10 m)          |   2363 |     2364 |        0.097 |           0.161 |       7.36 |       97.7

## Match against manuscript Table 10

All `N_raw`, `N_stored`, associated-segment path error, `e_s`, and peak
allocation values match the manuscript Table 10. The `us/sample` runtime differs
slightly (e.g. DREAM path-only 2.38 here vs 2.30 in the manuscript; OPW-TR 7.30
vs 7.29) because it is best-of-seven host timing; this is a host-dependent
measurement, not a data discrepancy, consistent with the review note that
legacy runtime need not match exactly on a new host.
