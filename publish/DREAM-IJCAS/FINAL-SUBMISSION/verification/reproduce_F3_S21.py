#!/usr/bin/env python3
"""R2 F3 — S21 (tab:e4_competitors) 108-record reproduction.

Reproduce the fixed operating points (DREAM tau=0.98, abs+speed 1.5 rad,
OPW-TR eps=0.05 m) over 36 configurations (6 families x 3 realizations x 2
progress-signal configurations), population std (ddof=0) over the six
configurations per family. Writes a 108-record CSV.

Run: python3 reproduce_F3_S21.py
"""
import csv
import os
import sys

from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / "run_gazebo_benchmark.py").is_file()
            and (p / "bench_data").is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src/vslam_recovery_core/src"))

import benchmark_e3_frontier as e3  # noqa: E402
import benchmark_baselines_gazebo as bb  # noqa: E402
from dream_core import DreamSampler  # noqa: E402
from statistics import mean, pstdev  # noqa: E402
from collections import defaultdict  # noqa: E402


def dream_idx(recon):
    s = DreamSampler(r2_threshold=0.98, regress_speed=True)
    idx = []
    for i, (t, x, y, psi, ss, v) in enumerate(recon):
        if s.update(t, x, y, ss):
            idx.append(i)
    return idx


def main():
    configs = e3.gen_configs()
    rows = []
    for (fam, r, sp, recon) in configs:
        for method, fn in [
            ("DREAM tau=0.98", dream_idx),
            ("abs+speed theta=1.5", lambda rc: e3.sweep_abs_angle_speed(
                rc, angle=1.5, r2_th=0.98)),
            ("OPW-TR eps=0.05", lambda rc: bb.opw_tr(rc, eps=0.05)),
        ]:
            idx = fn(recon)
            N, p, es, ev = e3.metrics(recon, idx)
            rows.append([fam, r, sp, method,
                         f"{N:.12f}", f"{p:.12f}", f"{es:.12f}", f"{ev:.12f}"])

    out = os.path.join(HERE, "R2-F3-S21-108records-remote.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["family", "realization", "speed", "method",
                    "N", "path_err", "e_s", "e_v"])
        w.writerows(rows)
    print(f"wrote {out} ({len(rows)} records)")

    # per-family mean +/- population std (ddof=0)
    g = defaultdict(lambda: defaultdict(list))
    for (fam, r, sp, method, N, p, es, ev) in rows:
        g[method][fam].append((float(N), float(p), float(es)))
    print(f"{'method':22} {'family':12} {'N mean+/-std':18} "
          f"{'path mean+/-std':20} {'e_s mean':10}")
    for method in ["DREAM tau=0.98", "abs+speed theta=1.5", "OPW-TR eps=0.05"]:
        for fam in ["straight", "slalom", "gentle-arc", "s-curve", "l-turn",
                    "figure-eight"]:
            vals = g[method][fam]
            Ns = [v[0] for v in vals]
            Ps = [v[1] for v in vals]
            Es = [v[2] for v in vals]
            print(f"{method:22} {fam:12} {mean(Ns):.6f}±{pstdev(Ns):.6f}  "
                  f"{mean(Ps):.6f}±{pstdev(Ps):.6f}  {mean(Es):.6f}")


if __name__ == "__main__":
    main()
