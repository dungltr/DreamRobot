#!/usr/bin/env python3
"""R4 N01 — S5 prefix audit WITH ot.configure (the benchmark calls it before
record_forward; the R3 script omitted it). Reproduces the 80 configurations and
compares legacy (filter full_idx by cutoff) vs prefix (sampler on the truncated
forward trajectory), and prints the printed landmark counts for the S5 log.

Run: python3 reproduce_S5_prefix_audit.py  (requires ROS 2 Humble for
test_auto_recovery_sim -> recovery_dashboard_gui -> rclpy import).
"""
import csv
import hashlib
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / 'benchmark_m7_corridor.py').is_file()
            and (p / 'bench_data').is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src/vslam_recovery_core/src'))

import benchmark_m7_corridor as m7  # noqa: E402
import optimal_trajectory as ot  # noqa: E402
import run_gazebo_benchmark as rb  # noqa: E402
import benchmark_baselines_gazebo as bb  # noqa: E402
import benchmark_pareto as bp  # noqa: E402


def fwd_hash(recon):
    h = hashlib.sha256()
    for row in recon:
        h.update(repr(tuple(row)).encode())
    return h.hexdigest()[:16]


SAMPLERS = {
    "two-rate": lambda recon: rb.baseline_sampler(recon),
    "sweep-angle": lambda recon: bb.sweep_angle(recon, angle=0.5),
    "sweep-angle+speed": lambda recon: bp.sweep_angle_speed(recon, angle=0.5, r2_th=0.98),
    "DREAM": lambda recon: rb.dream_sampler(recon, r2_threshold=0.98,
                                            max_window_size=5000, max_window_arc=1.0),
    "OPW-TR": lambda recon: bb.opw_tr(recon, eps=0.05),
}


def main():
    ot.configure(m7.sim.WORLD)  # <- the R3 script omitted this
    rows = [["mode", "sampler", "frac", "forward_sha256", "n", "k_return",
             "k_count", "legacy_printed_N", "legacy_indices", "prefix_indices",
             "count_match", "prefix_match"]]
    for mode in (1, 2, 3, 4):
        recon, _total = m7.record_forward(mode)
        n = len(recon)
        fh = fwd_hash(recon)
        for sname, fn in SAMPLERS.items():
            full_idx = fn(recon)
            for frac in (0.7, 0.8, 0.9, 1.0):
                k_return = min(n - 1, max(2, int(round(frac * n))))
                k_count = int(frac * n)
                legacy = sorted(i for i in full_idx if i < k_return)
                prefix = sorted(fn(recon[:k_return]))
                legacy_printed_N = sum(1 for i in full_idx if i < k_count)
                rows.append([mode, sname, frac, fh, n, k_return, k_count,
                             legacy_printed_N, str(legacy), str(prefix),
                             legacy == prefix, legacy_printed_N == len(prefix)])
    out = HERE / 'S5-prefix-audit-R4.csv'
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print('wrote', out, len(rows) - 1, 'configs')
    rng = defaultdict(lambda: [999999, -1])
    for r in rows[1:]:
        v = r[7]
        rng[r[1]][0] = min(rng[r[1]][0], v)
        rng[r[1]][1] = max(rng[r[1]][1], v)
    for s, (lo, hi) in sorted(rng.items()):
        print(f'  {s}: printed N range {lo}--{hi}  (S5 log expects two-rate 77-140, sweep-angle 3-7, sweep-angle+speed 6-11, DREAM 4-9, OPW-TR 8-9)')


if __name__ == '__main__':
    main()
