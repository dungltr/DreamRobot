#!/usr/bin/env python3
"""R2 F7 — S16 (tab:openloop_noise) reproduction.

Open-loop time-replay endpoint error (baseline vs DREAM) under odometry noise.
Protocol: for each world A/B/C, re-integrate the recorded odometry with noise
(seed Random(5000+run), sigma_v=0.01, sigma_w=0.02), take the two-rate
baseline and DREAM landmark sets, and evaluate run_gazebo_benchmark.recovery_pe
(open-loop reverse replay: pi-turn, then replay recorded linear velocity v_k
for each inter-landmark duration T_k, steering toward the reversed heading
psi_k+pi with a proportional rate command clamped to +-0.25 rad/s).
Report mean +- 95% CI (z=1.96, ddof=1).

Run: python3 reproduce_S16_openloop.py
"""
import sys, os, csv, random
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "src", "vslam_recovery_core", "src"))
import run_gazebo_benchmark as rb

RUNS = 50
SIGMA_V, SIGMA_W = 0.01, 0.02


def mean_ci(values, z=1.96):
    m = sum(values) / len(values)
    var = sum((v - m) ** 2 for v in values) / (len(values) - 1)
    return m, z * (var / len(values)) ** 0.5


def main():
    for name in "ABC":
        raw = []
        with open(os.path.join("bench_data", f"odom_{name}.csv")) as fh:
            for row in csv.reader(fh):
                if row:
                    raw.append(tuple(float(v) for v in row))
        pb, pd = [], []
        for run in range(RUNS):
            rng = random.Random(5000 + run)
            est = rb.reconstruct_noisy(raw, SIGMA_V, SIGMA_W, rng)
            b = rb.baseline_sampler(est)
            d = rb.dream_sampler(est, r2_threshold=0.98)
            pb.append(rb.recovery_pe(est, b))
            pd.append(rb.recovery_pe(est, d))
        mb, cb = mean_ci([v for v in pb if v != float("inf")])
        md, cd = mean_ci([v for v in pd if v != float("inf")])
        print(f"{name}: baseline {mb:.3f}±{cb:.3f} m | DREAM {md:.3f}±{cd:.3f} m")


if __name__ == "__main__":
    main()
