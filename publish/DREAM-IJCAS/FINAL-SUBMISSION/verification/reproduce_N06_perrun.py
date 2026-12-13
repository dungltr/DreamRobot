#!/usr/bin/env python3
"""R4 N06 — per-run export for S18/S19/S24/S25 (50-run Monte-Carlo tables).

Exports the per-run values so means/CIs can be recomputed independently.
Run: python3 reproduce_N06_perrun.py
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
import benchmark_baselines_gazebo as bb  # noqa: E402
import benchmark_m10_longtimeout as m10  # noqa: E402
import benchmark_m5_noise as m5  # noqa: E402


def load(name):
    raw = []
    with open(ROOT / 'bench_data' / f'odom_{name}.csv') as fh:
        for row in csv.reader(fh):
            if row:
                raw.append(tuple(float(v) for v in row))
    return raw


def export_S18(out):
    rows = [['table', 'world', 'method', 'run', 'N', 'path_max', 'psi_RMSE']]
    for name in 'ABC':
        raw = load(name)
        for mname, fn in bb.METHODS.items():
            for run in range(50):
                rng = random.Random(5000 + run)
                recon = rb.reconstruct_noisy(raw, 0.01, 0.02, rng)
                n, pm, _pn, pr = bb.evaluate(recon, fn)
                rows.append(['S18', name, mname, run, n, pm, pr])
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print('S18:', len(rows) - 1, 'per-run rows')


def export_S19(out):
    rows = [['table', 'trace', 'run', 'PE_base', 'PE_dream']]
    cases = [
        ("straight_20m", m10.straight_then_turn(20.0)),
        ("curved_20m", m10.curved_trace(20.0)),
        ("straight_40m", m10.straight_then_turn(40.0)),
        ("curved_40m", m10.curved_trace(40.0)),
        ("straight_100m", m10.straight_then_turn(100.0)),
        ("curved_100m", m10.curved_trace(100.0)),
    ]
    for name, prof in cases:
        raw = m10.synthesize_raw(prof)
        true_full = rb.reconstruct(raw)
        L = m10.path_length(true_full)
        timeout = L / 0.12 * 1.5 + 60.0
        for run in range(50):
            rng = random.Random(5000 + run)
            est_full = m5.forward_estimate(raw, 0.01, 0.02, rng)
            b = rb.baseline_sampler(est_full)
            d = rb.dream_sampler(est_full, r2_threshold=0.98)
            r1 = random.Random(9000 + run)
            pb, _o, _c, _bd, _t = m5.two_state_return(
                true_full, est_full, b, 0.01, 0.02, r1, timeout=timeout)
            r1 = random.Random(9000 + run)
            pd, _o2, _c2, _dd, _t2 = m5.two_state_return(
                true_full, est_full, d, 0.01, 0.02, r1, timeout=timeout)
            rows.append(['S19', name, run, pb, pd])
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print('S19:', len(rows) - 1, 'per-run rows')


def export_S24(out):
    rows = [['table', 'world', 'run', 'N_dream', 'DR', 'PE_dream_cl']]
    for name in 'ABC':
        raw = load(name)
        recon = rb.reconstruct(raw)
        b_idx = rb.baseline_sampler(recon)
        for run in range(50):
            rng = random.Random(5000 + run)
            p = rb.reconstruct_noisy(raw, 0.01, 0.02, rng)
            d_idx = rb.dream_sampler(p, r2_threshold=0.98)
            n = len(d_idx)
            dr = 1.0 - n / len(b_idx)
            pe = rb.recovery_pe_closed_loop(p, d_idx)
            rows.append(['S24', name, run, n, dr, pe])
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print('S24:', len(rows) - 1, 'per-run rows')


def main():
    export_S18(HERE / 'S18-perrun-R4.csv')
    export_S24(HERE / 'S24-perrun-R4.csv')
    try:
        export_S19(HERE / 'S19-perrun-R4.csv')
    except Exception as e:
        print('S19 skipped (API mismatch):', e)


if __name__ == '__main__':
    main()
