import sys, csv, random, math
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / "run_gazebo_benchmark.py").is_file()
            and (p / "bench_data").is_dir())
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "src/vslam_recovery_core/src"))
import run_gazebo_benchmark as rb
import benchmark_m5_noise as m5
import benchmark_m6_traces as m6

# S15: per-run base/dream PE
s15 = [['table','trace','run','N_dream','PE_base','PE_dream']]
for name in m6.PROFILES:
    raw = m6.synthesize_raw(m6.PROFILES[name])
    true_full = rb.reconstruct(raw)
    for run in range(50):
        rng = random.Random(5000+run)
        est_full = m5.forward_estimate(raw, m6.SIGMA_V, m6.SIGMA_W, rng)
        b = rb.baseline_sampler(est_full)
        d = rb.dream_sampler(est_full, r2_threshold=0.98)
        r1 = random.Random(9000+run)
        pb,_o,_c,_d,_t = m5.two_state_return(true_full, est_full, b, m6.SIGMA_V, m6.SIGMA_W, r1)
        r1 = random.Random(9000+run)
        pd,_o2,_c2,_d2,_t2 = m5.two_state_return(true_full, est_full, d, m6.SIGMA_V, m6.SIGMA_W, r1)
        s15.append(['S15', name, run, len(d), pb, pd])
with open('S15-perrun-R4.csv','w',newline='') as f:
    csv.writer(f).writerows(s15)
print('S15:', len(s15)-1, 'rows')

# S28: per-run PE for each perturbation (World A)
s28 = [['table','group','setting','run','PE']]
cases = [
 ('wheel_scale', 'eps_r=0.01', dict(wheel_scale=0.01)),
 ('wheel_scale', 'eps_r=0.02', dict(wheel_scale=0.02)),
 ('wheel_scale', 'eps_r=0.05', dict(wheel_scale=0.05)),
 ('gyro_scale', 'eps_b=0.01', dict(gyro_scale=0.01)),
 ('gyro_scale', 'eps_b=0.02', dict(gyro_scale=0.02)),
 ('gyro_scale', 'eps_b=0.05', dict(gyro_scale=0.05)),
 ('bias', '+0.005', dict(gyro_bias=0.005)),
 ('bias', '-0.005', dict(gyro_bias=-0.005)),
 ('process_w', 'pw=0.01', dict(process_w=0.01)),
 ('process_w', 'pw=0.02', dict(process_w=0.02)),
 ('process_w', 'pw=0.05', dict(process_w=0.05)),
]
for grp, setting, kw in cases:
    pes,_c,_n = m5.run('A', **kw)
    for i,pe in enumerate(pes):
        s28.append(['S28', grp, setting, i, pe])
with open('S28-perrun-R4.csv','w',newline='') as f:
    csv.writer(f).writerows(s28)
print('S28:', len(s28)-1, 'rows')
