# Reproducibility checklist — DREAM revision

Checklist to support a clean-room reproduction of every reported number, per
reviewer request (§9). Each item names the script, its inputs, and the
table/figure it regenerates. All offline scripts read only the recorded
odometry under `bench_data/`; no live Gazebo/ROS run is required for the
offline tables.

## 1. Snapshot and environment

- **Snapshot**: benchmark snapshot commit
  `84a2798cd46565b3dd72f9210511a7f5f7f1cf1e` (release tags
  `dream-ieee-revision-v30`..`dream-ieee-revision-v35`), the pinned snapshot cited
  by the manuscript and reachable from `main`. Snapshot verification was
  performed 2026-11-28 against a clean local working tree: 13 key source/data
  files are byte-identical (SHA-256 `MATCH`), and 2 files
  (`benchmark_pareto.py`, `run_gazebo_benchmark.py`) differ only in unrelated
  code (diffs archived as `.patch`). See
  `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/` (`GitHub-Verification.md`,
  `SHA256-Verification.txt`).
- **OS/container**: Ubuntu 22.04; recommend recording `Dockerfile`/`os-release`.
- **Runtime**: Python 3.10.x; ROS 2 Humble (`source /opt/ros/humble/setup.bash`)
  only for the Gazebo recording and corridor demo, not for the offline tables.
- **Gazebo**: Gazebo Fortress (Sim 6.18) headless; `Xvfb` for the GUI figures.

## 2. Regeneration commands (offline, no Gazebo)

| Script | Regenerates |
|---|---|
| `python3 sweep_r2_threshold.py` | Table `tab:sweep` (threshold sweep) |
| `python3 run_gazebo_benchmark.py --compare` | Table `tab:drpe` (DR / PE) |
| `python3 run_gazebo_benchmark.py --mc --runs 50` | Table `tab:mc` (single-state MC) |
| `python3 run_gazebo_benchmark.py --ablate` | Table `tab:ablate` + `tab:window_sweep` |
| `python3 run_gazebo_benchmark.py --noise-robustness --runs 50` | Table `tab:return_noise` (two-state); at historical snapshot `84a2798` aggregate-only, at Git tag `063810c` also exports per-run `bench_data/two_state_runs.csv` |
| `python3 benchmark_sensitivity.py` | Table `tab:sensitivity` |
| `python3 benchmark_baselines_gazebo.py --mc --runs 50` | Table `tab:baselines` (incl. segment-error) |
| `python3 benchmark_baselines_gazebo.py` | Table `tab:baselinesweep` (clean) |
| `python3 benchmark_pareto.py` | `bench_data/pareto_grid.csv`, Fig. `fig10_pareto.pdf` |
| `python3 benchmark_speed_profile.py` | Table `tab:speed` / `tab:gapsplit` / `tab:theory_validation` |
| `python3 benchmark_return_safety.py` | Table `tab:safety` (clearance / lateral) |
| `python3 benchmark_missed_event.py` | Table `tab:missed` + `bench_data/missed_event_map.csv` |
| `python3 benchmark_m5_noise.py` | Table `tab:m5` (extended noise / envelope) |
| `python3 benchmark_m6_traces.py` | Table `tab:m6` (trajectory generalization) |
| `python3 benchmark_m7_corridor.py` | Table `tab:m7` (corridor sampler/loss-fraction) |
| `python3 benchmark_footprint.py` | CPU/RAM + storage bytes |
| `python3 dream_theory_check.py` | Table `tab:theory` (Lemma 1) |
| `python3 make_figures.py` | `fig1..fig8` |
| `python3 test_dream_sampler.py` | unit smoke test of the sampler |

## 3. Table/figure -> script -> input -> output

- **Inputs**: `bench_data/odom_{A,B,C}.csv` (recorded odometry, columns
  `t,x,y,v,w`), `odom_{A,B,C}_lowfric.csv`, `odom_{A,B,C}_run{0,1,2}.csv`,
  `pareto_grid.csv`, `two_state_runs.csv`, `state_trace_A_run0.txt`.
- **Seed convention**: forward phase `random.Random(5000+r)`, return phase
  `random.Random(9000+r)` for run `r=0..49`; identical per-phase seed lists are
  shared by both samplers.

## 4. Historical revision notes (not new pre-submission run requirements)

1. `run_gazebo_benchmark.py`: the `N_sampler >= 2` replay gate was removed for
   the closed-loop replay — a single emitted landmark now builds a
   camera-loss-pose→origin return path. Re-run `sweep_r2_threshold.py` and
   `--ablate` (the previously-`n/a` cells are now `0.030 m`).
2. `dream_core.DreamSampler`: added optional `max_segment_length` guard
   (off by default; see `benchmark_missed_event.py`).
3. `benchmark_baselines_gazebo.py`: added the online `segment_error` trigger;
   re-run the `--mc` baseline table.
4. `benchmark_footprint.py`: per-update CPU percentiles and serialized byte
   sizes (float64 fields + 16-byte header).
5. `benchmark_m5_noise.py` / `benchmark_m6_traces.py` / `benchmark_m7_corridor.py`:
   extended noise model (scale errors, both-sign bias, process noise,
   clearance), independent synthetic trajectories with a progress-constrained
   replay, and the corridor sampler/loss-fraction comparison. `m7` needs the
   ROS environment sourced (imports the dashboard), but runs offline (no
   Gazebo).

## 5. Unit-test checks (add if missing)

- [ ] straight path → two-rate and Douglas–Peucker reconstruct with ~0 error;
- [ ] duplicate endpoint handling in the waypoint set;
- [ ] stop/zero-speed samples do not trigger the temporal channel;
- [ ] wrapped headings in the sweep-angle trigger;
- [ ] capped window (m_max / W_cap) drops samples without emitting;
- [ ] Conditional segment-length flush is checked on eligible windows with `G >= tau` and `s - s_anchor >= D_max`; discrete overshoot and eligibility limits apply. No hard distance, error or safety bound is implied.
- [ ] chord vs arc decoder (`rb.chord_payload_s_error` vs arc diagnostic).

## 6. Known gaps

- The corridor demo (`run_headless_auto_test.py`, `test_auto_recovery_sim.py`)
  and the Gazebo recording require a live ROS 2 + Gazebo Fortress stack; they
  are not covered by the offline commands above. `run_headless_auto_test.py`
  now logs the Gazebo ground-truth trajectory per mode to
  `bench_data/corridor_run_{1..4}.csv` (odom_sanitizer noise is off, so the
  logged odometry is the simulator-provided odometry pose, not the raw
  ground-truth pose; driver and GT-logger timestamps are not guaranteed to
  coincide), streams the chassis bumper contact
  topic to `contact.log`, and accepts `--sigma-v/--sigma-w/--yaw-bias-rate/--runs`
  for noise-injected, multi-seed runs. The corridor world
  (`recovery_corridor.sdf`) now loads the `ignition-gazebo-contact-system` and a
  chassis `bumper` contact sensor.
- Snapshot re-verification (SHA-256) was completed 2026-11-28 and is archived in
  `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/`; the two files that differ
  from the pinned snapshot change only unrelated code, with patches archived
  alongside.

## 7. Native Ubuntu 22.04 corridor-demo reproduction (2026-12-11)

The four-mode end-to-end corridor demonstration (`run_headless_auto_test.py`,
Table `tab:corridor`) was re-run on a native Ubuntu 22.04 host (Python 3.10.12,
ROS 2 Humble, Gazebo Fortress 6.18) at commit
`e8916e93882a1ad9e1d7443679a5373505750801`, superseding the invalid campaign
archived in `bench_data/gazebo_physics/campaign_20261210T145000Z/` (which used
a Python 3.10 shim + a dashboard stub and produced unreliable odometry). Two
environment fixes were required on this host (no code change): (i)
`pip install --user "numpy<2"` because apt `matplotlib 3.5.1` is incompatible
with numpy 2.x; (ii) `IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1` because the host's
VPN (`tun1`) and Docker (`docker0`) interfaces break ignition-transport and DDS
topic discovery.

Reproduction command:
`IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1 python3 run_headless_auto_test.py`.

### Current manuscript Table 8 and archived corridor campaign

The four original-protocol run01 records in campaign_20261210T170000Z
(execution e8916e9; immutable archive a2a59b1) are the source of the
current manuscript Table 8 physics columns. Driver odometry / last
world-frame distances (m) are:

| Mode | Driver odom | Last GT |
|---|---:|---:|
| Auto-1 | 0.05960 | 0.05537 |
| Auto-2 | 0.05994 | 0.00388 |
| Auto-3 | 0.05980 | 0.05557 |
| Auto-4 | 0.05971 | 0.05548 |

The Auto-2 run01 last GT sample is mid-motion, not a stationary
endpoint. The separate Auto-2 run02_settle diagnostic (1199dd1c plus
archived driver patch) reports 0.02888 m in both the driver report and
the last GT pose; it is not substituted for the common-protocol row.
The driver and GT timestamps are not guaranteed to coincide. No
chassis bumper contact events were recorded in the archived contact
files; this is not a certified collision-free recovery result.

The earlier Table 8 values (0.05562, 0.05543, 0.05546, 0.05554 m) are
historical and are not pooled with these records. The earlier invalid
campaign remains a separate historical record. The current Table 8
landmark counts and geometric clearances come from a separate offline
protocol. Figure 5 plots recorded Auto-4 run01 world-frame poses;
maximum x is not an identified vision-loss timestamp.
