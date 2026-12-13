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

CSV columns (5 fields, no header): `t, x, y, psi, s` (elapsed time, position,
heading, cumulative progress). `s` is the accumulated path length (Euclidean
increments between consecutive dense recorded positions); the clean
reconstruction re-accumulates dense position increments rather than integrating
velocity.

## Provenance

- Execution commit: **UNKNOWN** for the three selected traces. The selected
  final-world traces were recorded after the obstacle-free redesign at commit
  `ed9ce1b`; the earlier repeated-run files
  `bench_data/odom_{A,B,C}_run{0,1,2}.csv` predate that redesign.
- `A_run1` and `A_run2` are byte-identical (disclosed in the manuscript, S8);
  they are **not** independent repetitions and are not used as evidence for the
  final trace.
- No original rosbag, launch log, or recording logger for these three CSVs is
  present in the repository. If the author retains them, they should be linked;
  otherwise this is recorded as a **historical-origin limitation**.

## Consistency checks performed

- Sample count, first/last timestamp, monotonic timestamps, and arc length were
  recomputed and match the reported counts/lengths.
- Raw vs stored landmark counting follows the common boundary-inclusive
  convention (see `cell-audit-current.csv`).

## Conclusion

The A/B/C CSVs are the authoritative benchmark inputs for all offline replay
tables; their provenance is documented to the extent available, with the
historical recording log explicitly recorded as unavailable.
