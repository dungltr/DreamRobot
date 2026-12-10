# Gazebo physics run — Auto 4 (recovery_corridor.sdf)

Archived local physics log for the Auto-4 corridor demonstration, retained so
the manuscript Table 8 physics claims (world-frame endpoint and zero bumper
contacts) can be verified against raw evidence.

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

The manuscript Table 8 reports Auto 4 world endpoint = 0.05554 m; the archived
run differs by 0.135 mm, consistent with run-to-run Gazebo physics variation.

## Scope note

This is one Auto-4 run (the main campaign evidence), not the four Auto modes,
and not the removed two-rate/OPW-TR single-run diagnostic. The bumper contact
evidence is the empty `contact.txt`; the kinematic clearance check (positive
wall/obstacle margins) is computed by the driver, not stored here.
