#!/usr/bin/env python3
"""R4 N02 — per-run export for S26/S27 (sensitivity), with real completion.

For each reported setting (noise grid, bias, camera-loss fraction) x 50 seeds,
records per-run PE_true, PE_odom, completed and timed_out taken directly from
`recovery_pe_closed_loop_noisy_2state` (the R3 script discarded the last three
and reused the eligibility flag as "completed"). Writes S26S27-perrun-R4.csv.

Run: python3 reproduce_S26S27_perrun.py
"""
import csv
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / 'run_gazebo_benchmark.py').is_file()
            and (p / 'bench_data').is_dir())
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src/vslam_recovery_core/src'))

import run_gazebo_benchmark as rb  # noqa: E402
import benchmark_sensitivity as bs  # noqa: E402


def run_one(name, sv, sw, frac=1.0, bias=0.0, run=0):
    raw = bs.load(name)
    true_full = rb.reconstruct(raw)
    rng = random.Random(5000 + run)
    est_full = bs._reconstruct_noisy_bias(raw, sv, sw, bias, rng)
    k = int(frac * len(est_full))
    d = rb.dream_sampler(est_full[:k], r2_threshold=0.98)
    eligible = len(d) >= 2
    if not eligible:
        return dict(eligible=False, n_raw=len(d), pe_true=None, pe_odom=None,
                    completed=None, timed_out=None, success=None,
                    exclusion='len(d)<2')
    r1 = random.Random(9000 + run)
    pe_true, pe_odom, completed, timed_out = (
        rb.recovery_pe_closed_loop_noisy_2state(
            true_full[:k], est_full[:k], d, sv, sw, r1))
    return dict(eligible=True, n_raw=len(d), pe_true=pe_true, pe_odom=pe_odom,
                completed=completed, timed_out=timed_out,
                success=pe_true < 0.06, exclusion='')


FIELDS = ['study', 'world', 'setting', 'run', 'n_raw', 'eligible', 'pe_true',
          'pe_odom', 'completed', 'timed_out', 'success', 'exclusion']


def main():
    rows = []
    for name in 'ABC':
        for sw in bs.SW_LIST:
            for run in range(50):
                r = run_one(name, 0.01, sw, run=run)
                rows.append(['S1a', name, f'sigma_w={sw}', run, r['n_raw'],
                             r['eligible'], r['pe_true'], r['pe_odom'],
                             r['completed'], r['timed_out'], r['success'],
                             r['exclusion']])
        for sv in bs.SV_LIST:
            for run in range(50):
                r = run_one(name, sv, 0.02, run=run)
                rows.append(['S1b', name, f'sigma_v={sv}', run, r['n_raw'],
                             r['eligible'], r['pe_true'], r['pe_odom'],
                             r['completed'], r['timed_out'], r['success'],
                             r['exclusion']])
        for bias in (0.0005, 0.001, 0.002, 0.003, 0.004, 0.005, 0.01, 0.02):
            for run in range(50):
                r = run_one(name, 0.01, 0.02, bias=bias, run=run)
                rows.append(['S2', name, f'bias={bias}', run, r['n_raw'],
                             r['eligible'], r['pe_true'], r['pe_odom'],
                             r['completed'], r['timed_out'], r['success'],
                             r['exclusion']])
        for frac in (0.7, 0.8, 0.9, 1.0):
            for run in range(50):
                r = run_one(name, 0.01, 0.02, frac=frac, run=run)
                rows.append(['S3', name, f'frac={frac}', run, r['n_raw'],
                             r['eligible'], r['pe_true'], r['pe_odom'],
                             r['completed'], r['timed_out'], r['success'],
                             r['exclusion']])

    out = HERE / 'S26S27-perrun-R4.csv'
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows(rows)
    print('wrote', out, len(rows), 'per-run records')
    excl = sum(1 for r in rows if r[11] == 'len(d)<2')
    completed = sum(1 for r in rows if r[8] is True)
    print(f'excluded: {excl} / {len(rows)} | completed (engine): {completed}')


if __name__ == '__main__':
    main()
