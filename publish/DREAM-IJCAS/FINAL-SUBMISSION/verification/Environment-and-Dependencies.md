# Environment-and-Dependencies.md — WP3

**Date:** 2026-11-28. This records the *verification machine*, not the (unknown) original benchmark machine.

## Verification machine

- OS: Linux (Ubuntu-family workspace).
- Python: 3.12.3 (CPython).
- TeX: TeX Live 2023, `pdflatex` (pdfTeX 3.141592653-2.6-1.40.25).
- Git: available; repo `https://github.com/dungltr/DreamRobot`, verified HEAD at time of check.

## Original benchmark environment

- **UNVERIFIED** — no captured environment manifest was found in the repository. The manuscript states ROS 2 Humble + Gazebo Fortress (Gazebo Sim 6.18) on Ubuntu 22.04, differential-drive robot (wheel radius 0.05 m, separation 0.24 m); this is taken as the manuscript's claim, not independently reproduced here.

## Python dependencies used by the verification scripts

- Repository modules only (`run_gazebo_benchmark`, `benchmark_*`, `dream_core`, `benchmark_speed_channel`, etc.).
- Standard library (`math`, `csv`, `json`, `urllib`, `random`, `re`).
- No third-party Python packages are required by the offline verification scripts used here (no numpy/pandas/scipy).

## Repository/licensing

- Repository is public; the pinned snapshot `84a2798…` has **no LICENSE file** at the repository root (`git ls-tree -r --name-only` shows only `README.md` and `README_VN.md`). License is therefore **UNVERIFIED/ABSENT at snapshot**, not assumed.
- Pinned benchmark snapshot: `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` (tag `dream-ieee-revision-v35`).
