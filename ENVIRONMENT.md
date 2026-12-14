# ENVIRONMENT — DREAM–IJCAS

Consolidated environment information for the DREAM repository, compiled from
existing verification records, package metadata and static inspection only. This
document does not install anything, does not import scripts with side effects,
and does not execute any benchmark. Version entries carry an evidence type:

- **documented historical** — recorded in an existing verification report/log;
- **current observation** — inspected statically in this session;
- **suggested installation** — a recommended command, not a verified historical pin;
- **not established** — no source found; do not assert a specific value.

## 1. Component / environment table

| Component | Environment | Version | Source ref / path | Evidence type | Limitation |
|---|---|---|---|---|---|
| Offline benchmark scripts (remote) | Python | 3.10.12 | `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/clean-checkout-report.md` | documented historical | Applies to the offline scripts listed in that report; not asserted for every script in the repo |
| Offline benchmark scripts (local) | Python | 3.12.3 | `clean-checkout-report.md` | documented historical | Deterministic seeded tables byte-identical to remote; not a claim about non-deterministic paths |
| ROS 2 middleware | ROS 2 | Humble | `clean-checkout-report.md`; `install/` setup files | documented historical | S5 (`benchmark_m7_corridor.py`) needs the transitive `rclpy` import; offline replay itself is kinematic |
| Gazebo simulator | Gazebo Sim (Fortress) | 6.18.0 | `clean-checkout-report.md` | documented historical | Physics campaign (Table 8 / Fig. 5) is archived; no new Gazebo run was executed |
| ROS packages | `vslam_recovery_core`, `recovery_interfaces` | — | `src/*/package.xml` | current observation | Each `package.xml` declares `<license>Apache-2.0</license>`; this is per-package metadata, not a repository-wide license grant (see §3) |
| Figure generation | numpy, pandas, matplotlib | unpinned | `Figures/DREAM-Figure-Audit/README.md` (regeneration command `pip install numpy pandas matplotlib`) | suggested installation | No historical version pin recorded |
| This inspection host | Python | 3.12.3 | `python3 --version` | current observation | Present-time observation only, not evidence of the historical recording environment |
| This inspection host | numpy / pandas / matplotlib / scipy / yaml | present | static `importlib.util.find_spec` | current observation | Presence is not a version pin |

## 2. Working-directory and path conventions

- The audited verification wrappers use `Path(__file__)`-based repository-root
  resolution as documented in the clean-checkout report. Some legacy benchmark
  scripts use repository-relative paths (e.g., `benchmark_gapsplit_arc.py`) and
  should be invoked from the repository root.
- ROS workspaces use `source /opt/ros/humble/setup.bash` then
  `source install/setup.bash` (see the project README §1.3).

## 3. License status

- No root `LICENSE` or `LICENSE.md` file is present in the repository
  (`git ls-tree -r --name-only HEAD`).
- The two ROS packages declare `Apache-2.0` in `package.xml`.
- Repository-wide licensing is **DEFERRED — AUTHOR APPROVAL REQUIRED**: no
  copyright holder, license choice or scope has been author-approved yet, so no
  root `LICENSE` file is added in this pass. See `V5.1-ACCEPTANCE.md`.

## 4. Requirements files

No historical lock files were identified, so no `requirements-offline.txt` or
`requirements-figures.txt` is committed in this pass. ROS 2/Gazebo system
packages must not be represented as pip requirements.

## 5. Known limitations (unchanged from prior verification)

- S19 completion/timeout export has a silent `try/except` skip path; a
  clean-checkout run can terminate without producing S19 rows.
- S25 per-run export script is not fully identified.
- Intel Table 10 is author-verified (URL + SHA-256), not an independent reviewer
  re-download.
- Historical A/B/C recording-session logs/rosbag are unavailable.
