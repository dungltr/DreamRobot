# Gazebo Protocol Addendum — corridor campaign (post-audit)

**Date:** 2026-12-11
**Audit HEAD:** `a2a59b1dbfecf0baa6a7110c8f055543df1eaeb1`

This addendum records the corridor-campaign provenance and limitations after
the GitHub audit. It does not modify the earlier verification records, which
remain historical snapshots.

## Five-run mapping (`campaign_20261210T170000Z`)

| Run | code_commit | Driver odom (m) | Last GT (m) | contacts | status |
|---|---|---|---|---|---|
| auto1/run01 | `e8916e9` | 0.05960 | 0.05537 | 0 | last GT stable |
| auto2/run01 | `e8916e9` | 0.05994 | 0.00388 | 0 | last GT mid-motion |
| auto3/run01 | `e8916e9` | 0.05980 | 0.05557 | 0 | last GT stable |
| auto4/run01 | `e8916e9` | 0.05971 | 0.05548 | 0 | last GT stable |
| auto2/run02_settle | `1199dd1c`+settle-patch | 0.02888 | 0.02888 | 0 | diagnostic; excluded from common-protocol Table 8 |

The four run01 rows are the physics-data source for the revised manuscript
Table 8; the run02_settle row is a separate diagnostic, not a replacement row.

## Limitations

- Odometry is sampled before process cleanup; the world value is the last
  recorded ground-truth sample. The two are not guaranteed to be time-aligned.
- The bumper contact channel has not been independently validated by a
  positive-control capture; the empty contact files (Git blob
  `e69de29bb2d1d6434b8b29ae775ad8c2e48c5391`, 0 bytes) support "no recorded
  contact events", not a certified collision-free guarantee.
- The Gazebo OdometryPublisher pose is passed through the sanitizer (finite xy
  positions forwarded; yaw reconstructed from angular velocity), so the
  integration is not an independent wheel/gyro dead-reckoning test.

## Source pointers

- Campaign root: `bench_data/gazebo_physics/campaign_20261210T170000Z/`
- Original-protocol driver: `run_headless_auto_test.py` (execution commit
  `e8916e9`)
- Settle patch + diagnostic: execution commit `1199dd1c` plus the archived
  driver patch
- Controller: `src/vslam_recovery_core/src/recovery_controller.cpp`
- Sanitizer: `src/vslam_recovery_core/src/odom_sanitizer.py`
- Sampler: `src/vslam_recovery_core/src/dream_sampler_node.py`
