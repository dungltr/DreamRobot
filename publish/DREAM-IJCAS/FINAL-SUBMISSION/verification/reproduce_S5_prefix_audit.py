import sys, os, csv
sys.path.insert(0, "/home/ubuntu/codewhale_recoveryRobotDREAM")
sys.path.insert(0, "/home/ubuntu/codewhale_recoveryRobotDREAM/src/vslam_recovery_core/src")
import benchmark_m7_corridor as m7
import run_gazebo_benchmark as rb
import benchmark_baselines_gazebo as bb
import benchmark_pareto as bp

SAMPLERS = {
    "two-rate": lambda recon: rb.baseline_sampler(recon),
    "sweep-angle": lambda recon: bb.sweep_angle(recon, angle=0.5),
    "sweep-angle+speed": lambda recon: bp.sweep_angle_speed(recon, angle=0.5, r2_th=0.98),
    "DREAM": lambda recon: rb.dream_sampler(recon, r2_threshold=0.98, max_window_size=5000, max_window_arc=1.0),
    "OPW-TR": lambda recon: bb.opw_tr(recon, eps=0.05),
}
rows = [["mode","sampler","frac","n","k_return","legacy_indices","prefix_indices","match"]]
for mode in (1,2,3,4):
    recon, _ = m7.record_forward(mode)
    n = len(recon)
    for sname, fn in SAMPLERS.items():
        full_idx = fn(recon)
        for frac in (0.7,0.8,0.9,1.0):
            k = min(n-1, max(2, int(round(frac*n))))
            legacy = sorted(i for i in full_idx if i < k)
            prefix = sorted(fn(recon[:k]))
            match = legacy == prefix
            rows.append([mode, sname, frac, n, k, str(legacy), str(prefix), match])
with open("/tmp/s5_prefix_audit.csv","w",newline="") as f:
    csv.writer(f).writerows(rows)
diffs = [r for r in rows[1:] if not r[-1]]
print("total configs:", len(rows)-1, "| legacy==prefix mismatches:", len(diffs))
for r in diffs:
    print("  MISMATCH", r[0], r[1], r[2], "legacy", r[5], "prefix", r[6])
