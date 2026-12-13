# Clean-checkout reproduction report (N08)

**Date:** 2026-12-13. **Reproduced commit (evidence):** `db4e4aa`.

## Environment

- Offline scripts: run on `192.168.1.10` (user `ubuntu`), Python 3.10.12,
  ROS 2 Humble, Gazebo Sim 6.18.0. S5 (`benchmark_m7_corridor.py`) requires the
  ROS 2 Humble `rclpy` import (transitive via `test_auto_recovery_sim`); the
  offline replay itself is kinematic (no Gazebo launch).
- Local: Python 3.12.3 (offline scripts give byte-identical results to the
  remote for the deterministic seeded tables).
- Script hashes are byte-identical between local and remote and to `063810c`.

## Reproduction commands (offline)

The following offline scripts were checked to run from a clean checkout using a
`Path`-based repo-root locator resolved from `__file__` (no absolute paths, no
hidden `PYTHONPATH`):

| Table(s) | Command | Output |
|---|---|---|
| S4 | `python3 reproduce_F1_S4b.py` | `remote_F1_S4b.txt` |
| S5 | `python3 reproduce_S5_prefix_audit.py` (ROS Humble) | `S5-prefix-audit-R4.csv` |
| S16 | `python3 reproduce_S16_openloop.py` | 300 records, Student-t |
| S18/S19/S24 | `python3 reproduce_N06_perrun.py` | `S18/S19/S24-perrun-R4.csv` |
| S21 | `python3 reproduce_F3_S21.py` | 108 records |
| S26/S27 | `python3 reproduce_S26S27_perrun.py` | `S26S27-perrun-R4.csv` |
| S10 | `python3 verify_long_stream_stability.py` | `remote_s10.txt` |

## Not re-run / limitations

- Gazebo physics campaign (`Table 8`, Fig. 5) is an archived result
  (`campaign_20261210T170000Z`); no new Gazebo run was executed.
- Intel Table 10 parser is byte-identical to `063810c`; the author verified the
  download URL and SHA-256 (`8db0ad62…`) at commit `2c4b711`
  (`Intel-Table10-retrieval-record.md`). This is an author-verified download, not an
  independent reviewer re-download.
- Historical A/B/C recording logs/rosbag are unavailable
  (`ABC-recording-provenance.md`).
- `reproduce_N06_perrun.py` wraps the S19 export in `try/except` and prints
  `S19 skipped (API mismatch)` while continuing, so a clean-checkout run can
  terminate successfully without producing S19 rows. This is recorded as a
  limitation and is not treated as a full clean-checkout success for S19; no
  code change or re-run was performed in this pass.

## Verification gates

- `cell-audit-current.csv` parses strict (`csv.reader(strict=True)`): 1555 rows,
  0 field-mismatch, 0 duplicate keys.
- Both PDFs build clean: main 17 pages, ESM 38 pages, 0 undefined references.
