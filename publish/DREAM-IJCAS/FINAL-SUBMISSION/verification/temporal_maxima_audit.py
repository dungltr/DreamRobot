#!/usr/bin/env python3
"""
temporal_maxima_audit.py — regenerate Temporal-Maxima-Audit.csv for P0-8.

Run from the repository root:

    python3 publish/DREAM-IJCAS/temporal_maxima_audit.py

The script re-derives, for Table 9 (Worlds B/C) and Table S20 (E4 trajectory
families, oscillatory regime), the per-trace maxima e_s = max_i |s(t_i) -
s_decoded(t_i)| and e_v = max_i |v(t_i) - v_decoded(t_i)| using the existing
arc-increment decoder. For each maximum it records the 0-based argmax sample
index/time and the enclosing retained-landmark indices/times.

No new experiment is created; the same archived traces and synthetic generators
are used.
"""

import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "src", "vslam_recovery_core", "src"))

import run_gazebo_benchmark as rb          # noqa: E402
import benchmark_baselines_gazebo as bb    # noqa: E402
import benchmark_pareto as bp              # noqa: E402
import benchmark_speed_channel as sc       # noqa: E402
import benchmark_e3_timeaware as et        # noqa: E402
import benchmark_e4_trajectories as e4     # noqa: E402

SNAP = "84a2798cd46565b3dd72f9210511a7f5f7f1cf1e"
OUT = os.path.join(HERE, "Temporal-Maxima-Audit.csv")


def load_recon(name):
    raw = []
    with open(os.path.join(REPO, "bench_data", f"odom_{name}.csv")) as fh:
        for row in csv.reader(fh):
            if row:
                raw.append(tuple(float(v) for v in row))
    return rb.reconstruct(raw)


def full_idx(idx, n):
    return sorted(set([0] + idx + [n - 1]))


def metric_max(recon, idx, metric):
    """Return (max_value, argmax_sample_index, (left, right))."""
    f = full_idx(idx, len(recon))
    j = 0
    mx = -1.0
    arg = None
    lr = None
    for i, (t, _x, _y, _p, s, v) in enumerate(recon):
        while j + 1 < len(f) and f[j + 1] <= i:
            j += 1
        if j + 1 >= len(f):
            break
        i0, i1 = f[j], f[j + 1]
        if metric == "e_s":
            frac = (i - i0) / (i1 - i0) if i1 > i0 else 0.0
            sh = recon[i0][4] + frac * (recon[i1][4] - recon[i0][4])
            d = abs(sh - s)
        else:  # e_v
            if i1 == i0:
                vh = 0.0
            else:
                vh = (recon[i1][4] - recon[i0][4]) / (recon[i1][0] - recon[i0][0])
            d = abs(vh - v)
        if d > mx:
            mx = d
            arg = i
            lr = (i0, i1)
    return mx, arg, lr


def add(rows, trace_id, realization, regime, method, metric, mx, arg, lr,
        recon, evidence):
    i0, i1 = lr
    rows.append({
        "sha": SNAP,
        "trace_id": trace_id,
        "realization": realization,
        "regime": regime,
        "method": method,
        "metric": metric,
        "max": f"{mx:.12f}",
        "unit": "m" if metric == "e_s" else "m/s",
        "argmax_sample": arg,
        "argmax_time": f"{recon[arg][0]:.6f}",
        "left_landmark_index": i0,
        "right_landmark_index": i1,
        "left_landmark_time": f"{recon[i0][0]:.6f}",
        "right_landmark_time": f"{recon[i1][0]:.6f}",
        "aggregation_level": "per_trace",
        "evidence_file": evidence,
    })


def main():
    rows = []

    # Table 9 (main): Worlds B and C.
    for name in ("B", "C"):
        recon = load_recon(name)
        methods = [
            ("DREAM path+speed",
             rb.dream_sampler(recon, r2_threshold=0.98, regress_speed=True)),
            ("sweep-angle+speed",
             bp.sweep_angle_speed(recon, angle=0.5, r2_th=0.98)),
            ("sweep-abs+speed",
             et._speed_hybrid(recon, et._abs_turn_geo, 0.98)),
            ("segment-error+speed",
             et._speed_hybrid(recon, et._seg_err_geo, 0.98)),
            ("OPW-TR+speed",
             et._speed_hybrid(recon, et._opw_geo, 0.98)),
        ]
        for meth, idx in methods:
            for metric in ("e_s", "e_v"):
                mx, arg, lr = metric_max(recon, idx, metric)
                add(rows, f"World {name}", 0, "clean", meth, metric, mx, arg,
                    lr, recon, f"bench_data/odom_{name}.csv")

    # Table S20 (ESM): E4 trajectory families, oscillatory regime, 3 realizations.
    for fam, seg_fn in e4.FAMILIES.items():
        for r in range(3):
            recon = e4._with_speed(seg_fn, r, e4.SPEEDS["osc"])
            d = rb.dream_sampler(recon, r2_threshold=0.98)
            for metric in ("e_s", "e_v"):
                mx, arg, lr = metric_max(recon, d, metric)
                add(rows, fam, r, "osc", "DREAM", metric, mx, arg, lr, recon,
                    "benchmark_e4_trajectories.py (synthetic)")

    with open(OUT, "w", newline="") as fh:
        fieldnames = [
            "sha", "trace_id", "realization", "regime", "method", "metric",
            "max", "unit", "argmax_sample", "argmax_time",
            "left_landmark_index", "right_landmark_index",
            "left_landmark_time", "right_landmark_time",
            "aggregation_level", "evidence_file",
        ]
        w = csv.DictWriter(fh, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)

    for r in rows:
        print(
            f"{r['trace_id']:<12} r={r['realization']} {r['regime']:<5} "
            f"{r['method']:<20} {r['metric']:>4} max={r['max']} "
            f"arg={r['argmax_sample']:>4} t={r['argmax_time']} "
            f"interval=({r['left_landmark_index']},{r['right_landmark_index']})"
        )
    print(f"[OK] wrote {OUT} rows={len(rows)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
