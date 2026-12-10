# Gazebo physics run — Auto 4 (recovery_corridor.sdf)

Archived local physics log for the Auto-4 corridor demonstration.

## IMPORTANT — this is an independent re-run, not Table 8's source

This directory archives ONE headless Gazebo Auto-4 re-run performed during the
revision (2026-12-09). It is **not** the raw log of the original four-mode
campaign behind Table 8; those original logs were never archived in the
repository. The archived re-run therefore does **not** reproduce Table 8's
numbers exactly.

Observed differences vs Table 8 (Auto 4):

| Quantity | Table 8 | This re-run | Difference |
|---|---|---|---|
| World-frame endpoint | 0.05554 m | 0.055675 m | +0.135 mm (run-to-run physics) |
| DREAM landmark count | 4 (offline, forward) | 9 total (6 forward + 3 return) | see note below |

Landmark-count note: `path_landmarks.yaml` records 9 landmarks because the
physics driver's recorder keeps recording after the camera cut, so the 3
return-phase landmarks are included; and the live odometry adds a start-up
transient landmark plus the camera-cut pi-turn landmark that the deterministic
offline count (4) does not include. Table 8's `N_DREAM=4` is the offline
forward-only count, not this physics-run count.

## Provenance

- Run date: 2026-12-09 (single headless Gazebo run, DREAM sampler).
- Environment: Gazebo Fortress 6.18 (`ign gazebo -s -r`), ROS 2 Humble via a
  Python 3.10 shim, odom_sanitizer noise off, deployed 20 Hz recovery controller.
- Repository commit at run time: `063810c` (release tag `v2.0-ijcas-final`).
- Driver: `run_headless_auto_test.py --mode 4` (headless Gazebo + real stack).

## Files

- `gt.log.gz` — `ign topic -e -t /world/recovery_corridor/dynamic_pose/info`
  stream (world-frame ground-truth poses). Decompress with `gunzip`.
- `contact.txt` — `ign topic -e -t …/chassis/sensor/bumper/contact` stream.
  It is empty (0 bytes): the bumper contact sensor published no contact events,
  i.e. zero chassis bumper contacts during the run.
- `path_landmarks.yaml` — landmarks recorded by the DREAM sampler (9 total).

## Verifying the physics endpoint

After `gunzip gt.log.gz`, the final `recovery_robot` pose is the last
`pose { name: "recovery_robot" … }` block:

```
pose {
  name: "recovery_robot"
  position { x: 0.0547125  y: -0.0103090  z: 0.05 }
  ...
}
```

World-frame endpoint distance = `sqrt(0.0547125^2 + 0.0103090^2)` ≈ **0.055675 m**.

## Scope note

This is one Auto-4 re-run, not the four Auto modes, and not the removed
two-rate/OPW-TR single-run diagnostic. The bumper contact evidence is the empty
`contact.txt`; the kinematic clearance check (positive wall/obstacle margins) is
computed by the driver, not stored here.
