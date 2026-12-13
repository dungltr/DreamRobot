import sys, csv, random
from pathlib import Path
HERE = Path(__file__).resolve().parent
ROOT = next(p for p in (HERE, *HERE.parents)
            if (p / "run_gazebo_benchmark.py").is_file()
            and (p / "bench_data").is_dir())
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "src/vslam_recovery_core/src"))
import run_gazebo_benchmark as rb
import benchmark_baselines_gazebo as bb
import benchmark_pareto as bp
import benchmark_mc1_speedprofiles as mc

rows = [['table','profile','run','method','N','e_s','e_v']]
for pname in mc.PROFILES:
    clean = mc.recon_from_clean(pname)
    for run in range(30):
        rng = random.Random(7000+run)
        recon = mc.noisy_recon(clean, rng)
        for mname, idx in [
            ('path-only', rb.dream_sampler(recon, r2_threshold=0.98, regress_speed=False)),
            ('path+speed', rb.dream_sampler(recon, r2_threshold=0.98, regress_speed=True)),
            ('sweep', bb.sweep_angle(recon, angle=0.5)),
            ('sweep+speed', bp.sweep_angle_speed(recon, angle=0.5, r2_th=0.98)),
        ]:
            n, es, ev = mc.n_es_ev(recon, idx)
            rows.append(['Table6', pname, run, mname, n, es, ev])
with open('Table6-perrun-R4.csv','w',newline='') as f:
    csv.writer(f).writerows(rows)
print('Table6:', len(rows)-1, 'rows')
