#!/usr/bin/env python3
"""R2 F1 — S4(b) full-precision reproduction (q_cont convention).

Reproduce the six S4(b) deviation cells from unrounded event spans using the
continuous root q_cont (root of continuous path linearity L(q) = tau).
Generator: benchmark_speed_profile.discrete_arc; sampler: dream_core.DreamSampler.

Run: python3 reproduce_F1_S4b.py
"""
import math
import os
import sys

from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / "run_gazebo_benchmark.py").is_file()
            and (p / "bench_data").is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src/vslam_recovery_core/src"))

import benchmark_speed_profile as bsp  # noqa: E402
import dream_core  # noqa: E402

TAU = 0.98
DT = 0.01
V = 0.2


def continuous_L(q):
    lt = 0.5 - math.sin(q) / (2.0 * q)
    ln = 0.5 + math.sin(q) / (2.0 * q) - (2.0 * math.sin(q / 2.0) / q) ** 2
    return lt / (lt + ln)


def root(f, lo, hi, tol=1e-15, maxit=500):
    flo, fhi = f(lo), f(hi)
    for _ in range(maxit):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if abs(fm) < tol or (hi - lo) < tol:
            return mid
        if (flo > 0) == (fm > 0):
            lo, flo = mid, fm
        else:
            hi, fhi = mid, fm
    return 0.5 * (lo + hi)


def main():
    q_cont = root(lambda q: continuous_L(q) - TAU, 1e-6, 2.0)
    q_th = math.sqrt(60.0 * (1.0 - TAU))
    print(f"q_cont = {q_cont:.16f}")
    print(f"q_th   = {q_th:.16f}")
    print(f"{'kappa':>6} {'profile':>10} {'W_meas':>18} {'W_pred(q_cont)':>18} "
          f"{'dev_q_cont%':>14} {'1-digit':>8}")
    for kappa in (0.5, 1.0, 2.0):
        for prof in ("ramp", "osc"):
            recon = bsp.discrete_arc(kappa, 6.0, speed_profile=prof)
            sampler = dream_core.DreamSampler(r2_threshold=TAU,
                                              regress_speed=False,
                                              max_window_size=5000)
            events = []
            anchor_s = 0.0
            for (t, x, y, psi, s, vv) in recon:
                if sampler.update(t, x, y, s):
                    events.append(s - anchor_s)
                    anchor_s = s
            w_meas = events[1]
            w_pred = q_cont / kappa
            dev = 100.0 * (w_meas / w_pred - 1.0)
            print(f"{kappa:>6.2f} {prof:>10} {w_meas:>18.12f} {w_pred:>18.12f} "
                  f"{dev:>14.9f} {dev:+0.1f}%")


if __name__ == "__main__":
    main()
