# README — Self-check guide for the DREAM system (robot that recovers when the camera is lost)

This guide is written for people who are **not programmers**. You only need to
**copy-paste** the commands below into a Terminal window and compare what you see
with the **“Expected result”** sections. You do not need to modify any code.

---

## 0. What is this project?

The system simulates a robot that navigates with vSLAM. When the **camera signal is
lost**, the robot must **drive itself back to the starting point** without seeing
anything, relying only on **“landmarks”** recorded earlier along its path.

DREAM is a **smart landmark-recording** algorithm: it records landmarks only where
they are actually needed (turns, speed changes) and **skips** uniform straight
segments. As a result it **reduces the number of landmarks that must be stored**
while still returning accurately.

The project now ships **three DREAM sampling strategies**, selectable from the GUI
or the command line. Only **geometry** is the strategy described and evaluated in
the paper (`DREAM-ArXiv.tex`); the other two are experimental code-only
alternatives and are not part of the paper's results:

- **geometry** (default) — the paper's method: path linearity `(x,y)` + speed
  linearity `s(t)`.
- **velocity** — coefficient of determination `R²` on linear velocity `v(t)` +
  angular velocity `ω(t)` (experimental code-only alternative).
- **speed_error** — a deadband on velocity, normalized by the max speed
  `|x − x_anchor| / x_max` with a 15% threshold (experimental code-only
  alternative; avoids the `R²` constant-signal degeneracy).

The goal of this README: help you **re-run the tests** and **verify for yourself**
that the numbers in the draft (the paper) match the actual results.

---

## Manuscript benchmark snapshot and accounting

The manuscript reports the benchmark snapshot `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e`. See the manuscript and its supporting protocol (Table S9) for the exact sampling, payload and noise conventions. Legacy examples in this README are not the manuscript benchmark totals.

- Raw sampler emissions (`N_sampler`) exclude wrapper-added boundaries. DREAM counts the start emission and regression/optional flush emissions. For reconstruction the stored set is the sorted unique union of sampler indices, the start and endpoint; `N_stored` counts this set.
- On the selected clean recorded paths A/B/C the raw baseline/DREAM counts are 9/2, 26/8, 33/3; the boundary-inclusive baseline/DREAM counts are 11/3, 28/9, 35/4. The corresponding waypoint reductions are 72.7%, 67.9%, 88.6%. These are the reproduced two-rate reference and DREAM path+speed, not the unregularized legacy reference.
- Both methods use seven fields in the boundary-inclusive comparison. Estimated storage is `56*N_stored+16` bytes, not measured ROS 2 serialized size. The five-field legacy view is a separate accounting convention.
- Table 4 uses an offline refinement at cap 0.10 m from DREAM plus both endpoints; the refinement count includes boundary and inserted points. The independent Douglas–Peucker comparator uses 0.05 m.
- Archived noise runs: `bench_data/two_state_runs.csv`. Do not claim that aggregate command output reproduces the archived file byte-for-byte without verification.

**Submission snapshot:** the IJCAS V4 submission is versioned in this repository;
the frozen entry point is the Git tag `v2.1-ijcas-submission` (created and approved
per the V4 acceptance record). The table/figure evidence map is
`publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/Evidence-Reproduction-Map.md`,
and the byte length + SHA-256 of the four manuscript files are recorded in
`publish/DREAM-IJCAS/Artifact-Manifest.csv`.

**Submission and post-freeze verification.**

- Frozen V4: https://github.com/dungltr/DreamRobot/tree/v2.1-ijcas-submission (commit `3937257c1402ea74ce3add072a238df9f9275a22`).
- V5 (accepted post-freeze verification): https://github.com/dungltr/DreamRobot/tree/ffb8034b2780597f00ff6d1a35c722c1602fcef9/publish/DREAM-IJCAS/FINAL-SUBMISSION/verification
- V5.1 documentation and acceptance: [verification records](https://github.com/dungltr/DreamRobot/tree/900a5da202088a3295c4b27a4eb5265fac9f5043/publish/DREAM-IJCAS/FINAL-SUBMISSION/verification), including [V5.1-ACCEPTANCE.md](https://github.com/dungltr/DreamRobot/blob/900a5da202088a3295c4b27a4eb5265fac9f5043/publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/V5.1-ACCEPTANCE.md).

---

## 1. One-time setup

### 1.1 Prerequisites (quick check)

Open a Terminal and type each command in turn. If each prints a version, you are
ready:

```bash
python3 --version        # expected: Python 3.10.x
ros2 --help | head -1    # expected: contains "usage: ros2"
ign gazebo --version     # expected: "Gazebo Sim, version 6.18.x"
Xvfb -help 2>&1 | head -1  # expected: contains "use: X"
```

If any command reports `command not found`, that component is not installed (see
section 7 for how to install it).

### 1.2 Go to the correct project folder

Every time you open a new Terminal, the first thing to do is enter the project
folder:

```bash
cd ~/codewhale_recoveryRobotDREAM
```

> If the project is located elsewhere, adjust the path. You know you are in the
> right place when `ls` (list files) shows names such as `run_gazebo_demo.sh`,
> `test_auto_recovery_sim.py`, `src/`, `bench_data/`...

### 1.3 “Activate” the ROS 2 environment (type this at the start of every Terminal session)

ROS is like a “toolbox” that must be switched on before use. Type these two lines:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

> It is normal if nothing is printed after you type these lines — that means they
> succeeded. These two lines only take effect in the **current Terminal window**.
> If you open a new Terminal, you must type them again.
>
> **Tip for beginners:** think of these two lines as the “unlock” step to do at the
> start of every working session. A few commands (sections 2.2, 2.3) do not strictly
> require them, but typing them is **harmless** — so just type them to be safe and
> avoid having to remember which command needs them.

### 1.4 Rebuild everything (do this once, or after modifying code)

```bash
colcon build --packages-select recovery_interfaces vslam_recovery_core --symlink-install
```

Success indicator: the last line looks like

```
Summary: 2 packages finished [...]
```

---

## 2. The checks (run from fast → slow)

> General rule: **run them in order**. The checks in sections 2.1 → 2.3 run in a few
> seconds to a few minutes and **do not need a virtual display**. Checks 2.4 and 2.5
> need more time and/or a virtual display.

---

### 2.1 FASTEST check: 4 Auto modes + camera loss at 100% (no Gazebo needed)

This is the core “correctness” check: it runs the **actual control law from the code**
on a simple robot model, loses the camera at 100% of the path, and then measures
whether the robot returns successfully. It checks **all three DREAM strategies**
(geometry, velocity, speed_error) × the 4 Auto modes.

```bash
cd ~/codewhale_recoveryRobotDREAM
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 test_auto_recovery_sim.py
```

To run just one strategy, pass it as an argument: `python3 test_auto_recovery_sim.py geometry`.

**Expected result** — three `--- Strategy: ... ---` blocks, 4 `PASS` lines each, and a
final `ALL PASS` line:

```
--- Strategy: geometry ---
Mode 1: PASS  n_lm=  9  final_err=0.030 m  wall_margin=0.269 m  obst_clear=0.293 m  coll=None
Mode 2: PASS  n_lm=  9  final_err=0.030 m  wall_margin=0.273 m  obst_clear=0.299 m  coll=None
Mode 3: PASS  n_lm=  4  final_err=0.029 m  wall_margin=0.282 m  obst_clear=0.239 m  coll=None
Mode 4: PASS  n_lm=  4  final_err=0.029 m  wall_margin=0.282 m  obst_clear=0.251 m  coll=None
--- Strategy: velocity ---
... 4 PASS ...
--- Strategy: speed_error ---
... 4 PASS ...
RESULT: ALL PASS
```

How to read it:

- `n_lm` = the number of DREAM landmarks recorded (fewer = more memory saved).
- `final_err` = the error when returning to the starting point (in meters). `0.030` ≈ 3 cm.
- `coll=None` = **no collision** (a collision would print `wall` or `obstacle`).
- `wall_margin` / `obst_clear` = minimum safe distance to the wall / obstacle (m).

**This is the result you compare with the “End-to-end corridor demonstration” table in
the paper.** (Note: the paper's table uses real Gazebo data `0.060 m`; this file uses the
offline model so it is `0.030 m` — both mean the robot returns accurately, they just come
from different data sources.)

---

### 2.2 THEORY check: the scaling law (no robot needed)

This check confirms the mathematical formula in the paper
(`L ≈ 1 − c(κW)²`, finite-sample `c ≈ 0.0168`; continuous limit `c = 1/60 ≈ 0.016667`).

```bash
cd ~/codewhale_recoveryRobotDREAM
python3 dream_theory_check.py
```

**Expected result:** a line near the end prints `c ~= 0.01681`, and the values in the
`(1-linear)/(kW)^2` column are all around `0.0168` (0.01679 → 0.01683).

> For the continuous uniformly sampled circular arc in Lemma 1, the leading-order
> coefficient is c = 1/60 ≈ 0.016667. The numerical check uses 201 endpoint-inclusive
> samples (200 intervals), giving a finite-sample ratio (1-L)/q² of approximately 0.0168
> over the tested q values. These results are consistent under their respective sampling
> conventions; the local approximation is not a uniform geometric-error bound.

---

### 2.3 Benchmark DATA check on RECORDED Gazebo data

The `bench_data/` folder contains **real odometry data** recorded from Gazebo for 3
worlds: `odom_A.csv` (straight corridor), `odom_B.csv` (slalom), `odom_C.csv`
(S-shaped). The commands below **recompute the tables in the paper** from that data.

> To **re-record** the odometry yourself (instead of recomputing from the saved CSVs),
> the sensor-enabled worlds need a virtual display:
> `xvfb-run -a python3 run_gazebo_benchmark.py`. The offline commands below
> (`--compare`, `--mc`, `--ablate`) need no display.

#### 2.3.1 DR / recovery-error table (main table)

```bash
cd ~/codewhale_recoveryRobotDREAM
python3 run_gazebo_benchmark.py --compare
```

**Expected result** (note the last `PE_*_cl` column is always `0.030`):

```
[A] ... N_baseline=9 N_dream=2  DR= 77.8%  ... PE_base_cl=0.030 m  PE_dream_cl=0.030 m
[B] ... N_baseline=26 N_dream=8  DR= 69.2%  ... PE_base_cl=0.030 m  PE_dream_cl=0.030 m
[C] ... N_baseline=33 N_dream=3  DR= 90.9%  ... PE_base_cl=0.030 m  PE_dream_cl=0.030 m
```

| World | Raw baseline/DREAM | Raw DR | Stored baseline/DREAM | Stored DR (Table 1) |
|---|---:|---:|---:|---:|
| A | 9/2 | 77.8% | 11/3 | 72.7% |
| B | 26/8 | 69.2% | 28/9 | 67.9% |
| C | 33/3 | 90.9% | 35/4 | 88.6% |

Meaning: `--compare` is the offline comparison on raw sampler counts. Table 1 uses
boundary-inclusive stored counts under a common seven-field schema. The regularized
two-rate baseline (yaw deadband 1e-9) and DREAM path+speed produce the raw counts
above; the earlier unregularized example (A: 19/2, 89.5%) is historical and not the
manuscript comparison. The approximately 0.03 m stopping distances are clean offline
replay, not Gazebo world-frame recovery endpoints.

#### 2.3.2 R²_th threshold sweep table

```bash
cd ~/codewhale_recoveryRobotDREAM
python3 sweep_r2_threshold.py
```

**Expected result:** for every reconstructable threshold (≥ 2 landmarks), the
`PE_dream_cl` column is `0.030 m`; only cases with just `1` landmark print `inf`.

#### 2.3.3 Monte-Carlo (noise) and ablation tables

```bash
cd ~/codewhale_recoveryRobotDREAM
python3 run_gazebo_benchmark.py --mc --runs 20 --noise 0.02 --ablate
```

**Protocol distinction.** The legacy `--mc` diagnostic evaluates single-state offline
replay and must not be interpreted as the true-position endpoint metric of Table 7. The
approximately 0.030 m endpoint in historical examples is associated with the replay
stopping tolerance, not a true-position recovery guarantee. The manuscript's two-state
noise study separates the estimated state used by the controller from the true state
used for evaluation. Its archived results are provided in `bench_data/two_state_runs.csv`.
The `--noise-robustness` mode implements a distinct two-state study; consult the
version-pinned protocol, archived results and seed policy rather than assuming a new
command output reproduces the archived file byte-for-byte.

Table 7 uses 50 runs per world/method with forward seed `5000+r` and return seed
`9000+r`; this seed policy is not universal (Tables 6 and S13 use `7000+r`). The nominal
true-position endpoints of about 0.054–0.062 m are reported measurements, not a safety
guarantee.

#### 2.3.4 Offline baseline comparison (on Gazebo data)

```bash
cd ~/codewhale_recoveryRobotDREAM
python3 benchmark_baselines_gazebo.py --mc
```

**Expected output and manuscript comparison.** This command performs an offline Monte
Carlo comparison of twelve methods (eleven baselines plus DREAM) on archived odometry
traces. The reported counts and reconstruction errors depend on the sampler
configuration, noise protocol, and counting convention. For manuscript-specific results,
refer to Table S18, its archived per-run records, and the version-pinned reproduction
map. Earlier example outputs should not be interpreted as the expected values of the
final manuscript configuration. The archived Monte Carlo file contains 1,800 records
(three worlds, twelve methods, fifty runs); the three deterministic matched-budget
SQUISH-E rows are separate and are not included in that file.

- Table S18 per-run archive: [`S18-perrun-R4.csv`](https://github.com/dungltr/DreamRobot/blob/db4e4aaa83969c53ee50f8b6c167a2eb987d31dd/publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/S18-perrun-R4.csv)
- Version-pinned reproduction map: [`Evidence-Reproduction-Map.md`](https://github.com/dungltr/DreamRobot/blob/4066408bfffd71f6ee2ba375149475d4a825265d/publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/Evidence-Reproduction-Map.md)

---

### 2.4 FULL check on real Gazebo (headless, slow ~15 min)

> **Version note (Table 8):** `main` now terminates each mode with a settle
> criterion (extended post-trigger timeout). The manuscript Table 8 corridor
> endpoints are from the archived repeat campaign under the original termination
> protocol: the four `run01` rows at execution commit `e8916e9`, archived at
> commit `a2a59b1`
> (`bench_data/gazebo_physics/campaign_20261210T170000Z/`). The `0.060 m` below
> is the driver's odometry-gate report, not a general accuracy promise; the last
> ground-truth sample is not guaranteed to be time-aligned with that report (the
> Auto-2 `run01` last-GT value was recorded mid-motion). The Auto-2 `run02_settle`
> row is a separate settle diagnostic and is excluded from Table 8. Offline
> geometric diagnostics (`test_auto_recovery_sim.py`, nominal 100% camera loss)
> are a separate check, not the physics campaign. The original historical Table 8
> logs are unavailable; the archived repeat campaign is not a recovery of those
> logs.

This check runs the **entire real ROS 2 system** (headless Gazebo + ROS nodes) to drive
the robot and return it home. It runs all 4 Auto modes:

```bash
cd ~/codewhale_recoveryRobotDREAM
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 run_headless_auto_test.py
```

**Expected result** (4 `PASS` lines):

```
Mode 1: PASS  final_err=0.060 m  wall=0.269 m  obst=0.293 m  coll=None
Mode 2: PASS  final_err=0.060 m  wall=0.273 m  obst=0.299 m  coll=None
Mode 3: PASS  final_err=0.060 m  wall=0.282 m  obst=0.239 m  coll=None
Mode 4: PASS  final_err=0.060 m  wall=0.282 m  obst=0.251 m  coll=None
```

> To run faster (one mode only), add `--mode 4` to the end of the command.

---

### 2.5 GUI check (Gazebo GUI + RViz + Dashboard, optional)

This step opens **graphical windows** so you can see the system with your own eyes.
Because the machine has no physical display, you need a **virtual Xvfb display** first.

Open a Terminal and type:

```bash
Xvfb :99 -screen 0 1920x1080x24 -nolisten tcp &
export DISPLAY=:99
```

Then, in the same Terminal:

```bash
cd ~/codewhale_recoveryRobotDREAM
source /opt/ros/humble/setup.bash
source install/setup.bash
./run_gazebo_demo.sh
```

`./run_gazebo_demo.sh` prints a small menu so you can pick the world before
launch:

```
  1) recovery_corridor.sdf  (demo corridor, 2 obstacles)
  2) world_a_straight.sdf   (benchmark World A)
  3) world_b_slalom.sdf     (benchmark World B)
  4) world_c_scurve.sdf     (benchmark World C)
```

(You can also pass the world directly, e.g. `./run_gazebo_demo.sh world_b_slalom.sdf`.)

To start with a different DREAM strategy, set `STRATEGY`:

```bash
STRATEGY=geometry ./run_gazebo_demo.sh      # default
STRATEGY=velocity ./run_gazebo_demo.sh
STRATEGY=speed_error ./run_gazebo_demo.sh
```

You can also switch strategy **while it is running**: in the Dashboard press the
**`DREAM Strategy`** button, which cycles `geometry → velocity → speed_error`.

In the **`Failure Simulation`** panel you choose when the camera signal is cut
**automatically** during an Auto run: **70%, 80%, 90%, or 100%** of the forward
distance (default **100%**). When the forward distance reaches the chosen
percentage, the camera fails and the robot returns from that pose. Pressing
**`CUT CAMERA SIGNAL NOW (return from this pose)`** cuts the camera immediately
at the robot's current position.

The **`Benchmark Experiment (open-loop profile)`** panel runs the manuscript
benchmark for the **currently loaded world**:

1. Pick the world from the launch menu (or pass it as an argument).
2. In the Dashboard press **`Run benchmark (auto-cut → return)`**.

The Dashboard drives the same scripted open-loop `(v, ω)` profile used by
`run_gazebo_benchmark.py`, auto-cuts the camera at the chosen 70–100% fraction,
and returns to the start through the recovery controller.

Success indicator: the log shows `Dashboard GUI started.`, `rviz2`, and `ign gazebo`
running; the topics `/odom_raw`, `/odom`, `/cmd_vel` appear.

To **view from another machine** (VNC), open an additional Terminal:

```bash
x11vnc -display :99 -forever -nopw -rfbport 5900
```

then use a VNC client to connect to `machine_address:5900`.

---

## 3. Quick cross-reference: “what the paper says ↔ which command to run”

| Content in the paper | Check command | Number that must match |
|---|---|---|
| DR / recovery-error table (3 worlds, raw sampler-output) | `python3 run_gazebo_benchmark.py --compare` | DR `77.8/69.2/90.9%`, PE `0.030 m` (offline replay stopping distance) |
| R²_th threshold sweep table | `python3 sweep_r2_threshold.py` | PE `0.030 m` (except `inf`) |
| Theory table (finite-sample c ≈ 0.0168; continuous limit 1/60) | `python3 dream_theory_check.py` | `c ~= 0.0168` (finite-sample) |
| Monte-Carlo table (single-state replay) | `run_gazebo_benchmark.py --mc ...` | PE `0.030±0.000 m` (replay stopping tolerance, not Table 7 true position) |
| Ablation table (single-state replay) | `run_gazebo_benchmark.py ... --ablate` | PE `0.030` (except over-compressed `inf`) |
| Offline baseline comparison (Table S18) | `python3 benchmark_baselines_gazebo.py --mc` | see Table S18 archive (`S18-perrun-R4.csv`); not a byte-identical reproduction |
| 4 Auto modes + 100% failure table | `python3 test_auto_recovery_sim.py` (offline) or `run_headless_auto_test.py` (real Gazebo) | error `0.030 m` (offline) / `0.060 m` (Gazebo), `coll=None` |
| Strategy comparison (geometry vs velocity vs speed_error) | `python3 benchmark_strategy_comparison.py` | N / DR / path error per strategy |

---

## 4. How to tell whether a result is “correct” or “wrong”

A check is considered **PASSED** when:

1. The robot **returns** to the starting point: `final_err` or `PE_*_cl` is small (≤ 0.06 m).
2. **No collision**: `coll=None` (or the words `wall`/`obstacle` do not appear).
3. **DREAM uses fewer landmarks than baseline**: `N_dream < N_baseline` (that is the point of data reduction).

If you see:
- `FAIL` or `coll=wall` / `coll=obstacle` → the system has an error that needs fixing.
- `PE = inf` → the path was over-compressed (only 1 landmark left), so it cannot be reconstructed.
- `ImportError ... librcl_action.so` → you **forgot to type the two `source ...` lines** in section 1.3.

---

## 5. Important files (so you know where things live)

- `src/vslam_recovery_core/src/dream_core.py` — the DREAM algorithm (core; three samplers: `DreamSampler`, `VelocityDreamSampler`, `SpeedDeadbandSampler`).
- `src/vslam_recovery_core/src/dream_sampler_node.py` — the ROS 2 node that records DREAM landmarks (`strategy` param).
- `src/vslam_recovery_core/src/recovery_controller.cpp` — the **closed-loop return** controller.
- `src/vslam_recovery_core/src/recovery_recorder_server.cpp` — the node that writes landmarks to YAML.
- `src/vslam_recovery_core/src/recovery_dashboard_gui.py` — the control GUI (4 Auto modes + `DREAM Strategy` toggle).
- `test_auto_recovery_sim.py` — quick check (offline).
- `run_headless_auto_test.py` — full headless Gazebo check.
- `run_gazebo_benchmark.py`, `sweep_r2_threshold.py`, `benchmark_baselines_gazebo.py` — generate the benchmark tables.
- `benchmark_strategy_comparison.py` — compares the three DREAM strategies (geometry / velocity / speed_error) on the recorded odometry.
- `benchmark_footprint.py` — measures the DREAM per-update CPU time and memory.
- `bench_data/odom_A/B/C.csv` — recorded Gazebo odometry data.
- The full manuscript LaTeX/PDF drafts are managed separately. Public reproducibility checklists and verification records are available under `paper/` and `publish/`; the benchmark code, data and figure-provenance artifacts are tracked in the repository.

---

## 6. “All in one” command (if you want it quick)

Copy this entire block and paste it into a Terminal (after completing section 1.3):

```bash
cd ~/codewhale_recoveryRobotDREAM
source /opt/ros/humble/setup.bash
source install/setup.bash
echo "== 1) Offline 4 modes ==" && python3 test_auto_recovery_sim.py
echo "== 2) Theory ==" && python3 dream_theory_check.py
echo "== 3) Benchmark DR/PE ==" && python3 run_gazebo_benchmark.py --compare
echo "== 4) Threshold sweep ==" && python3 sweep_r2_threshold.py
echo "== 5) Offline baseline comparison (12 methods) ==" && python3 benchmark_baselines_gazebo.py --mc
```

---

## 7. Installing missing components (only when section 1.1 reports something missing)

```bash
# ROS 2 Humble + Gazebo Fortress (follow the official ROS 2 guide for Ubuntu 22.04)
# Virtual display Xvfb (to open the GUI without a real screen):
sudo apt-get update
sudo apt-get install -y xvfb x11-utils
# Remote GUI viewing via VNC (optional):
sudo apt-get install -y x11vnc
```

> Note: the `sudo apt-get ...` commands require the administrator (root) password. If you
> are inside a sandbox where `sudo` is blocked, you must run these install commands on
> your own machine/container.

---

## 8. If the results do not match

Record the **entire Terminal output** (screenshot or copy) and report it, including:
1. Which step you are on.
2. The exact command you ran.
3. The last 5–10 lines shown on the screen.

That way the person helping you will know exactly what went wrong without guessing.
