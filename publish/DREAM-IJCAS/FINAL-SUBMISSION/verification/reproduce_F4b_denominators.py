#!/usr/bin/env python3
"""R2 F4b — sensitivity fewer-than-two-landmark gate denominators.

Re-run the sensitivity wrapper over all 63 reported settings (noise grid,
forward-only bias, camera-loss fraction) x 50 seeds and record
attempted / excluded (len(d)<2) / evaluated / success (PE_true<0.06).
Writes a per-setting CSV.

Run: python3 reproduce_F4b_denominators.py
"""
import csv
import math
import os
import random
import sys

from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / "run_gazebo_benchmark.py").is_file()
            and (p / "bench_data").is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src/vslam_recovery_core/src"))

import run_gazebo_benchmark as rb  # noqa: E402
import benchmark_sensitivity as bs  # noqa: E402


def instrumented(name, sigma_v, sigma_w, frac=1.0, gyro_bias=0.0, runs=50):
    raw = bs.load(name)
    true_full = rb.reconstruct(raw)
    attempted = excluded = evaluated = success = 0
    for run in range(runs):
        attempted += 1
        rng = random.Random(5000 + run)
        est_full = bs._reconstruct_noisy_bias(raw, sigma_v, sigma_w, gyro_bias, rng)
        k = int(frac * len(est_full))
        true_recon = true_full[:k]
        est = est_full[:k]
        d = rb.dream_sampler(est, r2_threshold=0.98)
        if len(d) < 2:
            excluded += 1
            continue
        r1 = random.Random(9000 + run)
        pe_true, _, _, _ = rb.recovery_pe_closed_loop_noisy_2state(
            true_recon, est, d, sigma_v, sigma_w, r1)
        evaluated += 1
        if pe_true < 0.06:
            success += 1
    return attempted, excluded, evaluated, success


def main():
    rows = []
    for name in "ABC":
        for sw in bs.SW_LIST:
            a, e, ev, s = instrumented(name, 0.01, sw)
            rows.append(["S1a", name, f"sigma_w={sw}", a, e, ev, s])
        for sv in bs.SV_LIST:
            a, e, ev, s = instrumented(name, sv, 0.02)
            rows.append(["S1b", name, f"sigma_v={sv}", a, e, ev, s])
        for bias in (0.0005, 0.001, 0.002, 0.003, 0.004, 0.005, 0.01, 0.02):
            a, e, ev, s = instrumented(name, 0.01, 0.02, gyro_bias=bias)
            rows.append(["S2", name, f"bias={bias}", a, e, ev, s])
        for frac in (0.7, 0.8, 0.9, 1.0):
            a, e, ev, s = instrumented(name, 0.01, 0.02, frac=frac)
            rows.append(["S3", name, f"frac={frac}", a, e, ev, s])

    out = os.path.join(HERE, "R7-sensitivity-denominators-remote.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["study", "world", "setting", "attempted", "excluded",
                    "evaluated", "success"])
        w.writerows(rows)
    print(f"wrote {out} ({len(rows)} settings)")
    excl = [r for r in rows if r[4] > 0]
    print(f"settings with exclusions: {len(excl)}")
    print(f"total excluded runs: {sum(r[4] for r in rows)} "
          f"of {sum(r[3] for r in rows)} attempted")


if __name__ == "__main__":
    main()
