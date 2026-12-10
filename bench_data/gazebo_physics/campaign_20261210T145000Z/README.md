# Four-mode Gazebo physics campaign — INVALID (reproduction unreliable)

This directory archives one official run per Auto mode (1–4) under the
documented corridor configuration. **The results are not usable for Table 8:
the reproduction drifted off-corridor and produced unreliable odometry**, so
these runs are archived as a failed attempt, not as verified endpoints.

## Observed driver output (per mode)

| Mode | final_err (odom, m) | gt_err (world, m) | completed | min wall (m) | contacts |
|---|---|---|---|---|---|
| Auto 1 | 0.00000 | 5.83392 | True | -0.428 | 0 |
| Auto 2 | 0.00000 | 0.00000 | True | -0.428 | 0 |
| Auto 3 | 0.00050 | 0.00050 | True | -0.437 | 0 |
| Auto 4 | 0.00000 | 0.00000 | True | -0.464 | 0 |

The `min wall` metric (computed from odometry) is negative for every mode, and
Auto 1's world endpoint is 5.8 m from the origin, indicating the robot drove
off the intended corridor during forward motion and the odometry diverged from
the ground truth. Zero physical bumper contacts were recorded, but the contact
logger was not independently heartbeat-verified, so "zero contacts" is not a
certified result.

## Root-cause status

Not fully resolved. The reproduction used a non-native Python 3.10 shim (snap)
plus a stub for `recovery_dashboard_gui` because the ROS 2 Humble rclpy C
extension is built for Python 3.10 while the system default is 3.12. A prior
single Auto-4 run in this same environment returned 0.0557 m (within run-to-run
variation of the historical 0.05554 m), but the four-mode campaign did not
reproduce that. The campaign is therefore marked invalid and must not be used
to overwrite the historical Table 8 endpoints.

## Files per run

- `gt.log.gz` — world-frame ground-truth pose stream.
- `contact.log` — bumper contact stream (empty).
- `path_landmarks.yaml` — landmarks recorded by the DREAM sampler.

## Recommendation

Re-run the four-mode campaign in a native Ubuntu 22.04 + ROS 2 Humble +
Gazebo Fortress environment with `/usr/bin/python3.10` and the real
`recovery_dashboard_gui` (no stub), and verify the contact logger with a
separate instrumentation smoke test before treating the results as valid.
