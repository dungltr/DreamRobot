# Archived four-mode Gazebo integration campaign (original driver) and Auto-2 settle diagnostic

The four run01 recordings are the physics-data source for the revised
manuscript Table 8. They use the same original driver protocol, with a 0.06 m
odometry gate. The odometry value is sampled before cleanup and the world value
is the last recorded ground-truth distance; they are not guaranteed to be
time-aligned. Auto-2 run01 ended mid-motion. The separate Auto-2 run02_settle
is a diagnostic, not a replacement Table 8 row. All five archived contact
files are empty; this supports the statement that no chassis bumper contact
events were recorded, not a validated collision-free guarantee.

The earlier historical Table 8 reported world distances 0.05562/0.05543/0.05546/
0.05554 m. Its original raw logs are unavailable. Those historical values are
not the source of the revised Table 8. The archived four-mode campaign and the
earlier failed reproduction are retained separately; numerical closeness is
descriptive, not a run-to-run variance estimate.

## Original-protocol archived results

| Mode | Driver odom (m) | Last GT (m) | Wall (m) | Obst (m) | contacts |
|---|---|---|---|---|---|
| Auto 1 | 0.05960 | 0.05537 | 0.269 | 0.294 | 0 |
| Auto 2 | 0.05994 | 0.00388 | 0.273 | 0.299 | 0 |
| Auto 3 | 0.05980 | 0.05557 | 0.282 | 0.239 | 0 |
| Auto 4 | 0.05971 | 0.05548 | 0.283 | 0.251 | 0 |

Driver odom is sampled before cleanup following the 0.06 m gate; Last GT is the
last world-frame pose distance in the archived log, not necessarily at the same
instant. Auto-2 run01 was still moving at its last GT sample; the separate
run02_settle diagnostic yielded a stationary final distance of 0.02888 m. The
wall/obstacle figures here are the odometry-based driver geometry, not the
offline columns of the manuscript.

## Auto-2 settle diagnostic (run02_settle)

A separate diagnostic re-run with an extended driver termination criterion (six
wall-clock seconds since the last received nonzero /cmd_vel, with the
post-trigger timeout extended from 120 s to 210 s) yielded a stationary final
distance of 0.02888 m in both the odometry and world frames. It is not
substituted into the common-protocol Table 8 rows. See
`auto2/run02_settle/README.md`.

## Environment

- OS: Ubuntu 22.04 (native), Python 3.10.12.
- ROS 2 Humble (native rclpy), Gazebo Fortress 6.18.
- Repository commit at run time: `e8916e93882a1ad9e1d7443679a5373505750801`.
- Driver: `run_headless_auto_test.py` (headless Gazebo + real stack).

Two environment fixes were required on this host (no code change):

1. `python3 -m pip install --user "numpy<2"` — the apt `matplotlib 3.5.1` is
   incompatible with numpy 2.x (`numpy.core.multiarray failed to import`).
2. `IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1` — the host has a VPN interface
   (`tun1`) and a Docker bridge (`docker0`) that break ignition-transport and
   DDS topic discovery.

Historical reproduction command (for a separate checkout at the execution
commit; not required to be re-run):

    git worktree add --detach ../DreamRobot-run01 e8916e93882a1ad9e1d7443679a5373505750801
    # In that revision, follow the original dependency/build instructions.
    IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1 python3 run_headless_auto_test.py

## Files per run

- `gt.log.gz` — world-frame ground-truth pose stream
  (`/world/recovery_corridor/dynamic_pose/info`).
- `contact.txt` — bumper contact stream; empty, so zero matching chassis bumper
  contact events were recorded (not a validated positive-control capture).
- `path_landmarks.yaml` — landmarks recorded by the DREAM sampler.
- `summary.csv` — machine-readable per-mode summary at the campaign root
  (`run.log` is not present in the public campaign archive).
