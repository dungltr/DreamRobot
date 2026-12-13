#!/usr/bin/env python3
"""R2 F7 — S16 (tab:openloop_noise) reproduction.

Open-loop time-replay endpoint error (baseline vs DREAM) under odometry noise.
Protocol: for each world A/B/C, re-integrate the recorded odometry with noise
(seed Random(5000+run), sigma_v=0.01, sigma_w=0.02), take the two-rate
baseline and DREAM landmark sets, and evaluate run_gazebo_benchmark.recovery_pe
(open-loop reverse replay: pi-turn, then replay recorded linear velocity v_k
for each inter-landmark duration T_k, steering toward the reversed heading
psi_k+pi with a proportional rate command clamped to +-0.25 rad/s).
Report mean +- 95% Student-t CI (t.ppf(0.975, n-1), ddof=1).

Run: python3 reproduce_S16_openloop.py
"""
import sys, os, csv, random
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / 'run_gazebo_benchmark.py').is_file()
            and (p / 'bench_data').is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src/vslam_recovery_core/src'))
from scipy.stats import t as _t
import run_gazebo_benchmark as rb

RUNS = 50
SIGMA_V, SIGMA_W = 0.01, 0.02


def mean_ci(values):
    x = [v for v in values if v != float("inf")]
    m = sum(x) / len(x)
    var = sum((v - m) ** 2 for v in x) / (len(x) - 1)
    return m, _t.ppf(0.975, len(x) - 1) * (var / len(x)) ** 0.5


def main():
    rows = [['world', 'sampler', 'run', 'seed_forward', 'n_raw', 'endpoint',
             'finite', 'evaluated', 'exclusion_reason']]
    for name in "ABC":
        raw = []
        with open(ROOT / 'bench_data' / f'odom_{name}.csv') as fh:
            for row in csv.reader(fh):
                if row:
                    raw.append(tuple(float(v) for v in row))
        pb, pd = [], []
        for run in range(RUNS):
            rng = random.Random(5000 + run)
            est = rb.reconstruct_noisy(raw, SIGMA_V, SIGMA_W, rng)
            b = rb.baseline_sampler(est)
            d = rb.dream_sampler(est, r2_threshold=0.98)
            for sampler, idx in [('baseline', b), ('DREAM', d)]:
                pe = rb.recovery_pe(est, idx)
                finite = pe != float('inf')
                evaluated = len(idx) >= 2
                excl = '' if evaluated else 'len(d)<2'
                rows.append([name, sampler, run, 5000 + run, len(idx), pe,
                             finite, evaluated, excl])
            pb.append(rb.recovery_pe(est, b))
            pd.append(rb.recovery_pe(est, d))
        mb, cb = mean_ci([v for v in pb if v != float("inf")])
        md, cd = mean_ci([v for v in pd if v != float("inf")])
        print(f"{name}: baseline {mb:.3f}±{cb:.3f} m | DREAM {md:.3f}±{cd:.3f} m")
    out = HERE / 'S16-perrun-R5.csv'
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print('wrote', out, len(rows) - 1, 'per-run rows')


if __name__ == "__main__":
    main()
