#!/usr/bin/env python3
"""M06 — per-run export for S26/S27 (sensitivity), not just per-setting aggregates.

For each reported setting (noise grid, bias, camera-loss fraction) x 50 seeds,
records the per-run PE_true, eligibility, completion and success, so means/CIs
can be recomputed independently. Writes S26S27-perrun.csv.

Run: python3 reproduce_S26S27_perrun.py
"""
import sys, os, csv, random
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents) if (p/'run_gazebo_benchmark.py').is_file() and (p/'bench_data').is_dir())
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT/'src/vslam_recovery_core/src'))
import run_gazebo_benchmark as rb
import benchmark_sensitivity as bs

def run_one(name, sv, sw, frac=1.0, bias=0.0, run=0):
    raw = bs.load(name)
    true_full = rb.reconstruct(raw)
    rng = random.Random(5000 + run)
    est_full = bs._reconstruct_noisy_bias(raw, sv, sw, bias, rng)
    k = int(frac * len(est_full))
    d = rb.dream_sampler(est_full[:k], r2_threshold=0.98)
    eligible = len(d) >= 2
    if not eligible:
        return run, 0, float('nan'), False, False, 'len(d)<2'
    r1 = random.Random(9000 + run)
    pe_true, _, _, _ = rb.recovery_pe_closed_loop_noisy_2state(
        true_full[:k], est_full[:k], d, sv, sw, r1)
    return run, len(d), pe_true, pe_true < 0.06, True, ''

rows = []
hdr = ['study','world','setting','run','N_dream','eligible','PE_true','success','completed','exclusion']
for name in 'ABC':
    for sw in bs.SW_LIST:
        for run in range(50):
            r,Nd,pe,succ,elig,excl = run_one(name, 0.01, sw, run=run)
            rows.append(['S1a',name,f'sigma_w={sw}',run,Nd,elig,pe,succ,elig,excl])
    for sv in bs.SV_LIST:
        for run in range(50):
            r,Nd,pe,succ,elig,excl = run_one(name, sv, 0.02, run=run)
            rows.append(['S1b',name,f'sigma_v={sv}',run,Nd,elig,pe,succ,elig,excl])
    for bias in (0.0005,0.001,0.002,0.003,0.004,0.005,0.01,0.02):
        for run in range(50):
            r,Nd,pe,succ,elig,excl = run_one(name, 0.01, 0.02, bias=bias, run=run)
            rows.append(['S2',name,f'bias={bias}',run,Nd,elig,pe,succ,elig,excl])
    for frac in (0.7,0.8,0.9,1.0):
        for run in range(50):
            r,Nd,pe,succ,elig,excl = run_one(name, 0.01, 0.02, frac=frac, run=run)
            rows.append(['S3',name,f'frac={frac}',run,Nd,elig,pe,succ,elig,excl])

out = os.path.join(str(HERE), 'S26S27-perrun.csv')
with open(out,'w',newline='') as f:
    w = csv.writer(f); w.writerow(hdr); w.writerows(rows)
print('wrote', out, len(rows), 'per-run records')
print('excluded:', sum(1 for r in rows if r[7] is False and r[9] != ''), '/', len(rows))
