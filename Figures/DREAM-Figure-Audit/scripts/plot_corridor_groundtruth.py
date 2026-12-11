#!/usr/bin/env python3
"""Plot archived Gazebo poses, never simulate or integrate motion."""
import argparse,csv,gzip,hashlib,re,math,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
BLOB='90b532a4454f47b0af48b32d0ea5883810c38718'

def parse(path):
    b=Path(path).read_bytes()
    blob=hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()
    if blob!=BLOB: raise ValueError(f'Unexpected Auto-4 archive blob {blob}')
    rows=[]
    for block in gzip.decompress(b).decode().split('header {')[1:]:
        h=re.search(r'stamp\s*\{\s*sec:\s*(\d+)\s*nsec:\s*(\d+)\s*\}',block)
        # Gazebo protobuf text can omit zero fields; this run has both fields.
        p=re.search(r'pose\s*\{\s*name:\s*"recovery_robot"\s*id:\s*(\d+)\s*position\s*\{([^}]*)\}\s*orientation\s*\{([^}]*)\}',block)
        if p is None: continue
        # A few whole-second messages omit nsec; do not drop those.
        if h: sec,ns=map(int,h.groups())
        else:
            hs=re.search(r'stamp\s*\{([^}]*)\}',block)
            if not hs: raise ValueError('Missing stamp')
            d=dict(re.findall(r'(sec|nsec):\s*(\d+)',hs[1]));sec,ns=int(d.get('sec',0)),int(d.get('nsec',0))
        xyz={k:float(v) for k,v in re.findall(r'([xyz]):\s*([^\s]+)',p[2])}
        q={k:float(v) for k,v in re.findall(r'([xyzw]):\s*([^\s]+)',p[3])}
        rows.append([sec,ns,int(p[1]),*[xyz.get(k,0.) for k in 'xyz'],*[q.get(k,0.) for k in 'xyzw']])
    assert len(rows)==13769,len(rows)
    assert {r[2] for r in rows}=={34}
    t=np.array([r[0]+r[1]*1e-9 for r in rows]); assert np.all(np.diff(t)>0)
    a=np.array(rows); x,y=a[:,3],a[:,4]; r=np.hypot(x,y)
    assert abs(r[-1]-.05548)<.000005
    return rows,t,x,y,r,blob

def main():
    p=argparse.ArgumentParser();p.add_argument('log');p.add_argument('--out',default=str(Path(__file__).resolve().parents[1]));args=p.parse_args()
    root=Path(args.out); (root/'backing_data').mkdir(exist_ok=True,parents=True);(root/'figures').mkdir(exist_ok=True,parents=True);(root/'evidence').mkdir(exist_ok=True,parents=True)
    rows,t,x,y,r,blob=parse(args.log)
    peak=int(np.argmax(x)); start=np.array([x[0],y[0]]); last=np.array([x[-1],y[-1]])
    # This is a descriptive spatial split only, not the camera-loss timestamp.
    with (root/'backing_data/fig5_world_pose.csv').open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(['sample_index','sim_sec','sim_nsec','entity_id','x_m','y_m','z_m','qx','qy','qz','qw','phase_by_max_x_proxy']);wr.writerows([[i,*row,'up_to_max_x' if i<=peak else 'after_max_x'] for i,row in enumerate(rows)])
    plateau=len(x)-1
    while plateau>0 and x[plateau-1]==x[-1] and y[plateau-1]==y[-1]: plateau-=1
    meta=dict(git_blob_sha1=blob,sha256=hashlib.sha256(Path(args.log).read_bytes()).hexdigest(),samples=len(x),first_sim_s=t[0],last_sim_s=t[-1],peak_x_index=peak,peak_x_sim_s=t[peak],peak_x_m=x[peak],last_x_m=x[-1],last_y_m=y[-1],last_gt_m=r[-1],last_relative_to_start_m=np.linalg.norm(last-start),last_constant_xy_sim_s=t[-1]-t[plateau],trigger_timestamp='not archived in this pose stream; not inferred',max_sample_step_m=float(np.max(np.hypot(np.diff(x),np.diff(y)))))
    (root/'evidence/fig5_world_pose.json').write_text(json.dumps(meta,indent=2)+'\n')
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False,'path.simplify':False})
    fig,ax=plt.subplots(figsize=(7.1,2.65),layout='constrained')
    ax.axhspan(-.85,.85,color='#f3f5f7',zorder=0);ax.axhline(.85,color='#666',lw=.9);ax.axhline(-.85,color='#666',lw=.9)
    for ox,oy in [(1.5,.3),(3.,-.3)]:ax.add_patch(plt.Circle((ox,oy),.2,facecolor='#b54b45',edgecolor='#823c36',lw=.8,zorder=3))
    ax.plot(x[:peak+1],y[:peak+1],color='#007b83',lw=1.5,label='Up to max. $x$ (recorded GT)')
    ax.plot(x[peak:],y[peak:],color='#243b63',ls='--',lw=1.3,label='After max. $x$ (recorded GT)')
    ax.scatter(*start,marker='o',facecolor='white',edgecolor='black',s=30,zorder=5,label='First pose')
    ax.scatter(*last,marker='x',color='#a34124',s=35,zorder=6,label='Last pose')
    ax.set(xlim=(-.45,12.45),ylim=(-1.05,1.05),xlabel='$x$ [m]',ylabel='$y$ [m]');ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.18)
    ax.legend(loc='lower center',bbox_to_anchor=(.5,1.015),ncol=2,fontsize=8,frameon=False,columnspacing=1.4)
    fig.savefig(root/'figures/fig9_corridor_groundtruth.pdf',bbox_inches='tight');fig.savefig(root/'figures/fig9_corridor_groundtruth.png',dpi=220,bbox_inches='tight');plt.close(fig)
    print(json.dumps(meta,indent=2))
if __name__=='__main__':main()
