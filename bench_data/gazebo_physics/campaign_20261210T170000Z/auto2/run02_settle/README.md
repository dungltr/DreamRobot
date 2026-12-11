# Auto-2 settle-corrected re-run (recovery_corridor.sdf)

This directory archives a second, settle-corrected Auto-2 physics run performed
on 2026-12-11. It is a diagnostic re-run of the `run01` run in
`../run01/`, which ended its ground-truth recording while the robot was still
moving.

## Why this re-run exists

In `run01`, the driver's termination gate was:

```python
if time.time() - t_trigger > 2.0 and math.hypot(x, y) < 0.06:
    break
```

Auto-2's odometry read 0.05994 m — just below the 0.06 m gate — while the
adaptive-speed waypoint controller was still creeping at its 0.02 m/s minimum
command (the controller's own stop tolerance is 0.03 m odometry). The recording
therefore stopped mid-motion, so `run01`'s world endpoint 0.00388 m was not the
robot's final resting position (see the trailing poses in `run01/gt.log.gz`,
which drift linearly at ~0.019 m/s until the stream is cut).

## Fix applied (no controller or physics change)

`run_headless_auto_test.py` was changed so the run ends only after six
wall-clock seconds since the last received nonzero `/cmd_vel` (|v| or |w| >
1e-3), with the post-trigger timeout extended from 120 to 210 s, instead of the
`2 s + odom < 0.06 m` gate. The controller, sampler, recorder, sanitizer, bridge
and world are unchanged. The patch changes the driver termination/cleanup timing
and timeout, not the recovery-controller source. A command-message gap can also
satisfy the gate, so physical rest is checked separately from the recorded
ground-truth trajectory. The equality of the reported odometry and world
distances is consistent with the simulator-provided pose input and is not
independent evidence of drift compensation.

## Result

```
Mode 2 run 0: PASS  final_err(odom)=0.02888 m  gt_err(world)=0.02888 m
completed=True  wall=0.273 m  obst=0.300 m  coll=None  contacts=0
```

Final resting position (odometry and world frame agree to five decimals):

- x = +0.027366 m
- y = -0.009237 m
- distance from origin = **0.02888 m**

Settling verified independently from `gt.log.gz`: the last 12 `recovery_robot`
poses and the entire final simulated second are constant (maximum position
change over the last 1.0 s = 0.0 m). The odom trajectory `bench_data/corridor_run_2.csv`
ends at the same (x, y).

## Provenance

- Run date: 2026-12-11 (single headless Gazebo run, Auto-2 only, DREAM sampler).
- Environment: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress 6.18
  (`ign gazebo -s -r`), odom_sanitizer noise off, 20 Hz recovery controller.
- Repository commit at run time: `1199dd1c`, with `run_headless_auto_test.py`
  patched to the settle-completion criterion (the patch is committed with this
  archive).
- Command:
  `IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1 python3 run_headless_auto_test.py --mode 2`

## Files

- `gt.log.gz` — `ign topic -e -t /world/recovery_corridor/dynamic_pose/info`
  stream (world-frame ground-truth poses, 15 817 recovery_robot samples).
- `contact.txt` — bumper contact stream; empty (0 bytes); zero matching chassis
  bumper contact events were recorded.
- `path_landmarks.yaml` — 12 landmarks recorded by the DREAM sampler (the
  physics recorder keeps recording after the camera cut, so this includes the
  return-phase landmarks; it is not the offline forward-only count).

## Scope note

This is a diagnostic Auto-2 re-run to recover the final resting position that
`run01` missed. It is not used to overwrite the manuscript Table 8 value.
