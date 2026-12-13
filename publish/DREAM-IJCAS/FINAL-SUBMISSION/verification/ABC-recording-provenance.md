# ABC recording provenance (M08)

The three benchmark inputs are the recorded odometry CSVs
`bench_data/odom_{A,B,C}.csv`. This records what is known and the limits of that
knowledge.

## Inventory

| World | File | Samples | Approx length (m) | raw two-rate/DREAM | stored two-rate/DREAM |
|---|---|---|---|---|---|
| A | `bench_data/odom_A.csv` | 1002 | 3.987 | 9/2 | 11/3 |
| B | `bench_data/odom_B.csv` | 1346 | 4.026 | 26/8 | 28/9 |
| C | `bench_data/odom_C.csv` | 1695 | 4.060 | 33/3 | 35/4 |

CSV columns (5 fields, no header): `t, x, y, v, ω` — header timestamp (s),
planar position (m), linear velocity `twist.linear.x` (m/s), angular velocity
`twist.angular.z` (rad/s). `run_gazebo_benchmark.reconstruct(raw)` integrates ω
(with the code's time guard) into heading ψ and accumulates Euclidean position
increments into progress `s`, producing the reconstructed tuple
`(t, x, y, ψ, s, v)`. The noisy reconstruction uses a different protocol and is
not conflated with the clean one.

## Provenance

- Execution commit: **UNKNOWN** for the three selected traces. The selected
  final-world traces were recorded after the obstacle-free redesign at commit
  `ed9ce1b`; the earlier repeated-run files
  `bench_data/odom_{A,B,C}_run{0,1,2}.csv` predate that redesign.
- `A_run1` and `A_run2` are byte-identical (disclosed in the manuscript, S8);
  they are **not** independent repetitions and are not used as evidence for the
  final trace.
- The current repository contains the recording implementation; its identity
  with the exact historical recording implementation has not been established.
  The original recording-session logs and execution commit are unavailable.

## Consistency checks performed

- Sample count, first/last timestamp, monotonic timestamps, and arc length were
  recomputed and match the reported counts/lengths.
- Raw vs stored landmark counting follows the common boundary-inclusive
  convention (see `cell-audit-current.csv`).

## Conclusion

The A/B/C CSVs are the authoritative benchmark inputs for all offline replay
tables; their provenance is documented to the extent available, with the
historical recording log explicitly recorded as unavailable.
