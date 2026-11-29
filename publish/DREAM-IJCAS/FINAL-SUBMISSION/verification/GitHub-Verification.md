# GitHub-Verification.md — A.3 (P0-11)

**Checked on:** 2026-11-28, from the local workspace with network access to github.com.

## Repository and snapshot

- Repo: `https://github.com/dungltr/DreamRobot` (publicly reachable; `git ls-remote` and the GitHub REST API both returned successfully).
- Pinned commit cited in the manuscript: `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e`.
  - GitHub API confirms the commit exists (HTTP 200).
  - Message: `revise: E3 — joint frontier sweep over 36 configs (DREAM off low-error N-path frontier; on N-e_s frontier at both extremes) (revision 30)`.
  - Author/committer: `dungltr <dung80@gmail.com>`, date `2026-11-16T04:09:16Z`.
- Tags pointing at the same commit: `dream-ieee-revision-v35`, `dream-ieee-revision-v34`, `dream-ieee-revision-v33`, `dream-ieee-revision-v32`, `dream-ieee-revision-v31`, `dream-ieee-revision-v30`.
  - The manuscript's Data and code availability cites the SHA (not a tag), which is the more robust identifier; the tag `dream-ieee-revision-v35` is the matching release label.
- No GitHub Releases exist for the repository.
- Current default branch HEAD is now `e1770761ca539bd4bd472070868a245d5a73be08` (documentation commit pushed 2026-11-28: adds the manuscript benchmark accounting section to the public README and corrects a legacy DR value). The manuscript's benchmark snapshot remains `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e`; the manuscript does not cite HEAD.

## Snapshot correspondence of the files used for the V5 checks

SHA-256 (pinned commit `84a2798…` vs local working tree). "MATCH" means byte-identical; the two non-matching files differ only in unrelated code (see notes).

| File | Snapshot SHA-256 | Local SHA-256 | Status |
|---|---|---|---|
| `benchmark_m9_corner_sweep.py` | `2acd9ad9…e64f49` | `2acd9ad9…e64f49` | MATCH |
| `benchmark_e3_timeaware.py` | `91145140…b1fc4` | `91145140…b1fc4` | MATCH |
| `benchmark_e4_trajectories.py` | `066f39b4…8a91` | `066f39b4…8a91` | MATCH |
| `benchmark_matched_budget.py` | `7a72a773…2c9c` | `7a72a773…2c9c` | MATCH |
| `benchmark_baselines_gazebo.py` | `46829205…12da` | `46829205…12da` | MATCH |
| `benchmark_speed_channel.py` | `46f46edb…6658` | `46f46edb…6658` | MATCH |
| `src/vslam_recovery_core/src/dream_core.py` | `649025ef…7634` | `649025ef…7634` | MATCH |
| `src/vslam_recovery_core/src/recovery_dashboard_gui.py` | `9e7bf807…164e` | `9e7bf807…164e` | MATCH |
| `src/vslam_recovery_core/src/recovery_controller.cpp` | `d0e14324…3e08` | `d0e14324…3e08` | MATCH |
| `bench_data/odom_A.csv` | `68fc45fa…598b` | `68fc45fa…598b` | MATCH |
| `bench_data/odom_B.csv` | `49182b0e…5fdc` | `49182b0e…5fdc` | MATCH |
| `bench_data/odom_C.csv` | `9f2e8aae…4077` | `9f2e8aae…4077` | MATCH |
| `bench_data/two_state_runs.csv` | `3e43cde7…4d67` | `3e43cde7…4d67` | MATCH |
| `benchmark_pareto.py` | `5cc5cf6a…5860` | `a380fdf5…81ff` | DIFFER (figure styling/legend only; `sweep_angle_speed` unchanged) |
| `run_gazebo_benchmark.py` | `734fde21…5302` | `66994256…6472` | DIFFER (noise-robustness CSV helper only; `reconstruct`/`dream_sampler`/`baseline_sampler` unchanged) |

Full SHA-256 strings are recorded in `SHA256-Verification.txt` (source/data files, figure assets, audit deliverables). The diffs for the two non-matching files are saved as `benchmark_pareto.patch` and `run_gazebo_benchmark.patch`.

Notes on the two DIFFER files (verified by `git diff 84a2798… HEAD`):

- `benchmark_pareto.py` differs only inside `make_pareto_figure()` (docstring wording, DREAM marker style `o-` → `o`, and legend on both panels). The `sweep_angle_speed` function used by the temporal-maxima audit is unchanged.
- `run_gazebo_benchmark.py` differs only in `run_noise_robustness()` and a new `_complete_waypoint_count()` helper (per-run `two_state_runs.csv` export). The `reconstruct`, `dream_sampler` and `baseline_sampler` functions used by the audit are unchanged.

## Not yet verified independently

- The public README at HEAD was updated in commit `e177076` with the manuscript accounting section (raw vs stored counts, 5/7 fields, chord/arc, headline reductions) and a corrected World-A DR value. The README at the immutable pinned snapshot `84a2798…` still contains the older examples, which is expected and matches the manuscript's caveat.
- The archive/tag contents beyond the files listed above (all 40 tables' inputs, figures, world files, launch/config files) have not been enumerated exhaustively in this pass.
- The only repository change made was the documentation commit `e177076` (README.md only). No benchmark scripts, data, tags or history were modified.

## Commands used (evidence)

```bash
git ls-remote https://github.com/dungltr/DreamRobot.git HEAD
curl -sS https://api.github.com/repos/dungltr/DreamRobot/commits/84a2798cd46565b3dd72f9210511a7f5f7f1cf1e
curl -sS https://api.github.com/repos/dungltr/DreamRobot/tags?per_page=20
git fetch --no-tags origin 84a2798cd46565b3dd72f9210511a7f5f7f1cf1e
git show 84a2798cd46565b3dd72f9210511a7f5f7f1cf1e:<path> | sha256sum   # per key file
```
