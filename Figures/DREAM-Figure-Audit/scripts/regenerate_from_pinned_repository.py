#!/usr/bin/env python3
"""Full precision offline regeneration using ORIGINAL repository Python functions.
No Gazebo process, no ROS node, no new recording, no writes to checkout.
Run: python scripts/regenerate_from_pinned_repository.py --repo /path/DreamRobot --out /path/new_figure_audit
This entry point was syntax-checked here; the original Python modules could not be
materialized into this environment. Independent numeric checks were performed instead.
"""
import argparse,csv,hashlib,math,os,random,shutil,subprocess,sys
from pathlib import Path
import numpy as np
import pandas as pd
ROOT=Path(__file__).resolve().parents[1]
REF='bb8e9d3c31ddf74e57943d87901be593f2fd40d0'
SOURCES={
'bench_data/odom_A.csv':'8a692f9e736a99cdc20315c5127b970279097f97',
'bench_data/odom_B.csv':'b886ee6305c3f0a43b6f41bb5c432f9c09e92f87',
'bench_data/odom_C.csv':'fc7cc29f4c5b305ed103dad6b149d58693ff4913',
'benchmark_baselines_gazebo.py':'818b61b5c1ea5b5d14163aab7eebc8d766b1dca3',
'benchmark_m5_noise.py':'8f0a11b6226491c4082b70aeb2dc6b07d9fc1027',
'benchmark_pareto.py':'952d4ba7d05dd8940dc19d5a7257e9116e82a8cc',
'benchmark_return_safety.py':'4fb41409a62ac5c47798216fc4345127c7e27252',
'benchmark_sensitivity.py':'d96fe514ff0e10865f4520ae2d7c3b80248baf74',
'make_figures.py':'8997e6b9de648003f636067041beb7ebbbdee02d',
'make_noise_sweep_figure.py':'1425417575020a9b3132cfc3bf14b5fbe5a62d7b',
'run_gazebo_benchmark.py':'bb05fa6c0b75b3578c667c9a02269f0a0b68eb34',
'src/vslam_recovery_core/src/dream_core.py':'9ddffa6c9ec55339e7dea93f8a2625471aa8d1ed',
'src/vslam_recovery_core/src/benchmark_profiles.py':'ea1603a9ff007ef7f05761562accc45ec8dbbedf',
'src/vslam_recovery_core/worlds/recovery_corridor.sdf':'a94d46361865b8f7d539f18a209cbf6e9d303eb3',
'bench_data/gazebo_physics/campaign_20261210T170000Z/auto4/run01/gt.log.gz':'90b532a4454f47b0af48b32d0ea5883810c38718'}
def blob(p):
    b=p.read_bytes();return hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()
def main():
    p=argparse.ArgumentParser();p.add_argument('--repo',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args();repo=a.repo.resolve();out=a.out.resolve();
    assert out!=repo and repo not in out.parents,'Choose output outside repository'
    if out.exists():raise FileExistsError('Use a new output directory')
    for name,sha in SOURCES.items():assert blob(repo/name)==sha,(name,'blob mismatch')
    shutil.copytree(ROOT,out);D=out/'backing_data';E=out/'evidence';os.chdir(repo);sys.path.insert(0,str(repo));sys.path.insert(0,str(repo/'src/vslam_recovery_core/src'))
    import run_gazebo_benchmark as rb,make_figures as mf,benchmark_baselines_gazebo as bb,benchmark_pareto as bp,benchmark_return_safety as bs,benchmark_sensitivity as sens
    raw={w:list(map(lambda row:tuple(map(float,row)),csv.reader((repo/f'bench_data/odom_{w}.csv').open()))) for w in 'ABC'};rec={w:rb.reconstruct(r) for w,r in raw.items()};assert [len(rec[w]) for w in 'ABC']==[1002,1346,1695]
    C=rec['C'];bi=rb.baseline_sampler(C);di=rb.dream_sampler(C);assert len(bi)==33 and di==[0,10,373]
    pd.DataFrame(C,columns=['t_s','x_m','y_m','psi_rad','s_m','v_mps']).to_csv(D/'world_C_full_precision.csv',index=False)
    rows=[]
    for kind,ix in [('DREAM',di),('baseline',bi),('boundary',[len(C)-1])]:
        for i in ix:rows.append([i,*C[i][:4],kind])
    pd.DataFrame(rows,columns=['index','t_s','x_m','y_m','psi_rad','kind']).to_csv(D/'fig3_landmark_exact.csv',index=False)
    rt=np.array(mf._replay_path_closed_loop(C,di));assert len(rt)==2095 and abs(math.hypot(*rt[-1])-.029811011088271167)<1e-8
    pd.DataFrame({'step':np.arange(len(rt)),'t_s':np.arange(len(rt))*.02,'x_m':rt[:,0],'y_m':rt[:,1]}).to_csv(D/'fig3c_original_replay.csv',index=False)
    rows=[]
    for w in 'ABC':
        r=rec[w]
        for tau in [.85,.90,.95,.98,1.]:
            ix=rb.dream_sampler(r,r2_threshold=tau);N,e=bp.fair_n_err(r,ix);track,pe,_=bs.simulate_return(r,ix);rows.append([w,tau,len(ix),N,e,bs.max_lateral(track,r),pe])
    df=pd.DataFrame(rows,columns=pd.read_csv(D/'figS2_threshold.csv').columns);prior=pd.read_csv(D/'figS2_threshold.csv');assert np.array_equal(df.N_sampler,prior.N_sampler);assert np.allclose(df[['path_error_m','lateral_error_m','endpoint_m']],prior[['path_error_m','lateral_error_m','endpoint_m']],atol=1e-8,rtol=0);df.to_csv(D/'figS2_threshold.csv',index=False)
    rows=[]
    for w in 'BC':
        r=rec[w]
        methods=[('DREAM',[.85,.90,.95,.96,.97,.98,.99,1.],lambda x:rb.dream_sampler(r,r2_threshold=x)),('sweep-angle',[.1,.15,.2,.25,.3,.35,.4,.5,.6,.8,1,1.2,1.5],lambda x:bb.sweep_angle(r,angle=x)),('sweep-angle+speed',[.15,.2,.3,.35,.4,.5,.6,.8,1.],lambda x:bp.sweep_angle_speed(r,angle=x,r2_th=.98)),('segment-error',[.01,.02,.05,.1,.15,.2,.3],lambda x:bb.segment_error(r,eps=x))]
        for method,grid,call in methods:
            for x in grid:rows.append([w,method,x,*bp.fair_n_err(r,call(x))])
    df=pd.DataFrame(rows,columns=pd.read_csv(D/'fig4_pareto.csv').columns);prior=pd.read_csv(D/'fig4_pareto.csv');assert np.array_equal(df.N_stored,prior.N_stored);assert np.allclose(df.path_error_m,prior.path_error_m,atol=1e-8,rtol=0);df.to_csv(D/'fig4_pareto.csv',index=False)
    settings=[(.01,.005),(.01,.01),(.01,.02),(.01,.03),(.01,.05),(.005,.02),(.02,.02),(.03,.02)];per=[];summary=[]
    for w in 'ABC':
        for sv,sw in settings:
            outrows=[]
            for i in range(50):
                est=sens._reconstruct_noisy_bias(raw[w],sv,sw,0.,random.Random(5000+i));ix=rb.dream_sampler(est,r2_threshold=.98);pe,odom,complete,timeout=rb.recovery_pe_closed_loop_noisy_2state(rec[w],est,ix,sv,sw,random.Random(9000+i));outrows.append([w,sv,sw,i,5000+i,9000+i,len(ix),len(ix)>=2,pe,odom,complete,timeout,pe<.06])
            per+=outrows;inc=[row for row in outrows if row[7]];summary.append([w,sv,sw,50,len(inc),sum(row[12] for row in inc),sum(row[12] for row in outrows),sum(row[10] for row in outrows),min(row[6] for row in outrows),sum(row[8] for row in inc)/len(inc),min(abs(row[8]-.06) for row in outrows)])
    pd.DataFrame(per,columns=['world','sigma_v','sigma_w','run','forward_seed','return_seed','N_sampler','included_legacy_gate','PE_true_m','PE_odom_m','completed','timed_out','success']).to_csv(D/'figS1_per_run_original_python.csv',index=False)
    prior=pd.read_csv(D/'figS1_noise.csv');df=pd.DataFrame(summary,columns=prior.columns);assert np.array_equal(df[['included','success']],prior[['included','success']]);df.to_csv(D/'figS1_noise.csv',index=False)
    subprocess.run([sys.executable,str(out/'scripts/render_verified_backing.py')],check=True);subprocess.run([sys.executable,str(out/'scripts/plot_corridor_groundtruth.py'),str(repo/'bench_data/gazebo_physics/campaign_20261210T170000Z/auto4/run01/gt.log.gz'),'--out',str(out)],check=True)
    (E/'original_python_reproduction_status.txt').write_text('PASS: pinned Git blobs, original Python functions, 1695 unrounded World C samples, 74 Pareto rows, 15 threshold rows, 1200 per-run noise results, archived physics GT. No new Gazebo/ROS execution.\n')
    # Invalidate the copied preview-run hashes; write new ones for the exact-data outputs.
    (E/'SHA256SUMS.txt').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(out))+'\n' for p in sorted(out.rglob('*')) if p.is_file() and p.name!='SHA256SUMS.txt' and '__pycache__' not in p.parts))
if __name__=='__main__':main()
