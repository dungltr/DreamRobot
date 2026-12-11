# Four-mode Gazebo physics campaign — VALID reproduction (native Ubuntu 22.04)

This directory archives one successful run per Auto mode (1–4) under the
documented corridor configuration. Unlike the earlier invalid campaign
(`../campaign_20261210T145000Z`), this reproduction ran on a **native
Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress** stack with
`/usr/bin/python3.10` and the real `recovery_dashboard_gui` (no shim, no
stub), and it reproduces the manuscript Table 8 corridor endpoints.

## Results vs Table 8

| Mode | Return odom (m) | Return world (m) | Wall (m) | Obst (m) | contacts |
|---|---|---|---|---|---|
| Auto 1 | 0.05960 | 0.05537 | 0.269 | 0.294 | 0 |
| Auto 2 | 0.05994 | 0.00388 | 0.273 | 0.299 | 0 |
| Auto 3 | 0.05980 | 0.05557 | 0.282 | 0.239 | 0 |
| Auto 4 | 0.05971 | 0.05548 | 0.283 | 0.251 | 0 |

Manuscript Table 8 world endpoints (Auto 1–4): 0.05562 / 0.05543 / 0.05546 /
0.05554 m.

Auto 1, 3 and 4 reproduce Table 8 within run-to-run physics variation
(0.05537 / 0.05557 / 0.05548 vs 0.05562 / 0.05546 / 0.05554 m); the headline
Auto-4 value 0.05548 m is 0.06 mm from the manuscript 0.05554 m. Auto 2 in this
particular run returned to a world-frame endpoint of 0.00388 m while its
odometry read 0.05994 m — a larger odometry-vs-world divergence in the
adaptive-speed waypoint mode (wheel slip) — so that single cell does not
reproduce Table 8's 0.05543 m in this run. It is archived as-is, not used to
overwrite the manuscript value. All four modes completed collision-free
(`coll=None`) with zero chassis bumper contacts.

## Auto-2 settle-corrected re-run (2026-12-11)

The Auto-2 cell above (world 0.00388 m) was later found to be truncated: the
driver's `2 s + odom < 0.06 m` gate fired while the adaptive-speed waypoint
controller was still creeping at its 0.02 m/s minimum command, so `gt.log.gz`
in `auto2/run01` ends mid-motion. A settle-corrected re-run
(`auto2/run02_settle/`) ends the run only after the recovery controller
commands zero `/cmd_vel` for 6 s:

| Run | Return odom (m) | Return world (m) | contacts |
|---|---|---|---|
| run01 (0.06 m gate) | 0.05994 | 0.00388 (mid-motion) | 0 |
| run02_settle | 0.02888 | 0.02888 (settled) | 0 |

The settle-corrected final resting position is x = +0.027366 m, y = -0.009237 m
(distance 0.02888 m), with odometry and world frame agreeing and the last
simulated second showing zero motion. It is a diagnostic result, not used to
overwrite the manuscript Table 8 value.

## Environment and the two required fixes (no code change)

- OS: Ubuntu 22.04 (native), Python 3.10.12.
- ROS 2 Humble (native rclpy), Gazebo Fortress 6.18.
- Repository commit at run time: `e8916e93882a1ad9e1d7443679a5373505750801`.
- Driver: `run_headless_auto_test.py` (headless Gazebo + real stack).

1. `python3 -m pip install --user "numpy<2"` — the apt `matplotlib 3.5.1` is
   incompatible with numpy 2.x (`numpy.core.multiarray failed to import`).
2. `IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1` — the host has a VPN interface
   (`tun1`) and a Docker bridge (`docker0`) that break ignition-transport and
   DDS topic discovery; Gazebo published topics but the ROS bridge and
   `ign topic -e` saw 0 topics, so the robot never moved. Forcing loopback
   discovery fixes it.

Reproduction command:

    IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1 python3 run_headless_auto_test.py

## Files per run

- `gt.log.gz` — world-frame ground-truth pose stream
  (`/world/recovery_corridor/dynamic_pose/info`).
- `contact.txt` — bumper contact stream (empty = zero chassis bumper contacts).
- `path_landmarks.yaml` — landmarks recorded by the DREAM sampler.
- `run.log` — raw four-mode driver stdout.
- `summary.csv` — machine-readable per-mode summary.
