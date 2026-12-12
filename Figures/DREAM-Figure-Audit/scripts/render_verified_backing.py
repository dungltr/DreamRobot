#!/usr/bin/env python3
"""Render figures from connector-computed backing arrays and the local GT export.
Numerical checks for the clean and noise studies were performed on original GitHub CSVs
in a separate independent implementation. Dense World C display coordinates use a
1e-6-unit export only (all samples, no resampling); retained rows are full precision.
"""
import math,json,re,csv,sys
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1];D=ROOT/'backing_data';F=ROOT/'figures';E=ROOT/'evidence'
F.mkdir(exist_ok=True);E.mkdir(exist_ok=True)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False,'path.simplify':False,'axes.labelsize':9,'legend.fontsize':8})
COL={'A':'#276b9a','B':'#008678','C':'#b74437'}
def save(fig,name):
    fig.savefig(F/(name+'.pdf'),bbox_inches='tight');fig.savefig(F/(name+'.png'),dpi=190,bbox_inches='tight');plt.close(fig)
def grid(ax):ax.grid(alpha=.2,lw=.6)
def legend(ax,cols=3):ax.legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=cols,frameon=False,columnspacing=1.1,handlelength=2)
def decode_axis(z,scale,n):
    abc='ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/'
    packed=re.sub(r'(.)\{(\d+)\}',lambda m:m[1]*int(m[2]),z['data']);v=d=shift=k=0;out=[];h=2166136261
    for ch in packed:
        i=abc.index(ch);k+=(i&31)<<shift
        if i>=32:shift+=5;continue
        d+=k//2 if k%2==0 else -(k+1)//2;v+=d;out.append(v);h=((h^(v&0xffffffff))*16777619)&0xffffffff;k=shift=0
    assert len(out)==n and f'{h:08x}'==z['hash'];return np.asarray(out)/scale

def norm(a):
    while a>math.pi:a-=2*math.pi
    while a< -math.pi:a+=2*math.pi
    return a
def clamp(v,l,h):return max(l,min(h,v))
def slew(a,b,step):return b if abs(b-a)<=step else a+(step if b>a else -step)
def replay_from_knots(landmarks,end):
    # Same position-only kinematic diagnostic as make_figures._replay_path_closed_loop.
    # Only exact initial pose and exact retained positions are needed by this loop.
    x,y,yaw=end;dt=.02;pts=[(x,y)];target=norm(yaw+math.pi);rt=0.
    while rt<12.:
        err=norm(target-yaw)
        if abs(err)<.03:break
        w=clamp(2*err,-.8,.8);yaw=norm(yaw+w*dt);pts.append((x,y));rt+=dt
    path=[(x,y)]+list(reversed(landmarks))
    if math.hypot(*path[-1])>1e-3:path.append((0.,0.))
    samples=[]
    for (x0,y0),(x1,y1) in zip(path,path[1:]):
        dx,dy=x1-x0,y1-y0;n=max(1,math.ceil(math.hypot(dx,dy)/.05))
        for j in range(n):f=j/n;samples.append((x0+dx*f,y0+dy*f))
    samples.append(path[-1]);last_v=last_w=t=0.
    while t<180.:
        d=math.hypot(x,y)
        if d<.03:break
        best=min(range(len(samples)),key=lambda i:(samples[i][0]-x)**2+(samples[i][1]-y)**2);acc=0.;gx,gy=samples[-1]
        for i in range(best,len(samples)-1):
            acc+=math.hypot(samples[i+1][0]-samples[i][0],samples[i+1][1]-samples[i][1])
            if acc>=.45:gx,gy=samples[i+1];break
        a=norm(math.atan2(gy-y,gx-x)-yaw);vd=.12*max(0.,math.cos(a));vd=min(vd,max(.02,.12*clamp(d/.4,0.,1.)));wd=clamp(2.*vd*math.sin(a)/.45,-.25,.25)
        v=slew(last_v,vd,.20*dt);w=slew(last_w,wd,.50*dt);last_v,last_w=v,w;v=max(0.,v);w=clamp(w,-.25,.25)
        x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw=norm(yaw+w*dt);pts.append((x,y));t+=dt
    return np.array(pts)
# Fig1: analytic illustration only.
straight=np.array([(i*.1,.2*i*.1+.05*math.sin(2*i)) for i in range(30)])
arc=np.array([(math.sin(i*.05),1-math.cos(i*.05)) for i in range(60)])
fig,axes=plt.subplots(1,2,figsize=(5.8,2.15),layout='constrained')
for ax,pts,col,label in zip(axes,[straight,arc],['#276b9a','#b74437'],['Near-collinear','Curved']):
    C=np.cov(pts.T,bias=True);v=np.linalg.eigvalsh(C);L=v[-1]/sum(v);ax.plot(pts[:,0],pts[:,1],'o',color=col,ms=3.3);ax.plot(pts[[0,-1],0],pts[[0,-1],1],'k--',lw=.9);ax.set_title(f'{label}: $L={L:.3f}$',fontsize=10);ax.set_aspect('equal');ax.axis('off')
fig.suptitle(r'Illustrative point clouds: $L=\lambda_1/(\lambda_1+\lambda_2)$',fontsize=10)
save(fig,'fig2_linearity')
pd.concat([pd.DataFrame({'cloud':lab,'x':p[:,0],'y':p[:,1]}) for lab,p in [('near_collinear',straight),('circular_arc',arc)]]).to_csv(D/'fig1_illustrative_points.csv',index=False)
# Fig3: all recorded sample positions and integrated heading (1e-6-unit transport).
z=json.loads((D/'world_C_plot_encoded.json').read_text());x,y,psi=[decode_axis(z[k],z['scale'],z['n']) for k in ['x','y','psi']];n=len(x);t=np.arange(1,n+1)*.02
full=D/'world_C_full_precision.csv'
if full.exists():
    q=pd.read_csv(full,float_precision='round_trip');assert len(q)==n
    assert np.max(np.abs(q.t_s.to_numpy()-t))<1e-12
    for old,k in [(x,'x_m'),(y,'y_m'),(psi,'psi_rad')]:assert np.max(np.abs(old-q[k].to_numpy()))<.50001e-6
    t,x,y,psi=[q[k].to_numpy(float) for k in ['t_s','x_m','y_m','psi_rad']]
r=pd.read_csv(D/'fig3_landmark_exact.csv',float_precision='round_trip');b=r[r.kind=='baseline'].sort_values('index');d=r[r.kind=='DREAM'].sort_values('index');end=r[r.kind=='boundary'].iloc[0]
assert len(b)==33 and list(d['index'])==[0,10,373]
for row in r.itertuples():assert abs(x[row.index]-row.x_m)<.500001e-6 and abs(y[row.index]-row.y_m)<.500001e-6 and abs(psi[row.index]-row.psi_rad)<.500001e-6
# use unrounded knot positions and heading in the plots and decoder.
for row in r.itertuples():x[row.index]=row.x_m;y[row.index]=row.y_m;psi[row.index]=row.psi_rad
# Match raw-index reconstruction; leave outside supported right-open intervals blank, including baseline pre-first interval.
def interp(df):
    out=np.full(n,np.nan);ii=df['index'].to_numpy(int);p=df.psi_rad.to_numpy(float)
    for i in range(len(ii)-1):
        k=np.arange(ii[i],ii[i+1]);out[k]=p[i]+(k-ii[i])/(ii[i+1]-ii[i])*(p[i+1]-p[i])
    return out
pb,pd_=interp(b),interp(d)
# Explicitly suppress unsupported pre-first extrapolation, unlike legacy make_figures._interp_psi.
back=pd.DataFrame({'index':np.arange(n),'t_s':t,'x_m_plot':x,'y_m_plot':y,'psi_integrated_rad_plot':psi,'baseline_interpolated_rad':pb,'DREAM_interpolated_rad':pd_});back.to_csv(D/'fig3a_heading.csv',index=False)
fig,ax=plt.subplots(figsize=(6.6,2.4),layout='constrained');ax.plot(t,psi,'k-',lw=1.15,label='Integrated odometry heading');ax.plot(t,pb,color='#276b9a',ls='--',lw=1.1,label='Two-rate (33 raw)');ax.plot(t,pd_,color='#b74437',ls='-.',lw=1.2,label='DREAM (3 raw)');
for tt in d.t_s:ax.axvline(tt,color='#b74437',alpha=.32,lw=.6)
ax.set(xlabel='Time [s]',ylabel=r'$\psi$ [rad]',xlim=(0,34));grid(ax);legend(ax,3);save(fig,'fig3_reconstruction')
back[['index','t_s','x_m_plot','y_m_plot']].to_csv(D/'fig3b_recorded_positions.csv',index=False)
fig,ax=plt.subplots(figsize=(5.2,2.5),layout='constrained');ax.plot(x,y,color='#444',lw=1.2,label='Recorded odometry');ax.scatter(b.x_m,b.y_m,s=22,facecolors='none',edgecolors='#276b9a',lw=1,label='Two-rate (33 raw)',zorder=3);ax.scatter(d.x_m,d.y_m,s=30,marker='s',color='#b74437',label='DREAM (3 raw)',zorder=4);ax.set(xlabel='$x$ [m]',ylabel='$y$ [m]',ylim=(-.025,.21));grid(ax);legend(ax,3);save(fig,'fig7_landmarks')
ret=replay_from_knots(list(zip(d.x_m,d.y_m)),(end.x_m,end.y_m,end.psi_rad));pe=math.hypot(*ret[-1]);assert abs(pe-.029811011088271167)<1e-9 and len(ret)==2095,(pe,len(ret))
pd.DataFrame({'step':np.arange(len(ret)),'t_s':np.arange(len(ret))*.02,'x_m':ret[:,0],'y_m':ret[:,1]}).to_csv(D/'fig3c_kinematic_return.csv',index=False)
fig,ax=plt.subplots(figsize=(5.2,2.5),layout='constrained');ax.plot(x,y,color='#008678',lw=1.3,label='Recorded forward odom.');ax.plot(ret[:,0],ret[:,1],ls='--',lw=1.3,color='#276b9a',label='Offline kinematic return');ax.scatter(x[0],y[0],marker='o',s=25,facecolors='white',edgecolors='#111',zorder=4,label='Start');ax.scatter(*ret[-1],marker='x',color='#b74437',s=34,zorder=5,label='Return end');ax.set(xlabel='$x$ [m]',ylabel='$y$ [m]');grid(ax);legend(ax,2);save(fig,'fig8_return_path')
# Fig4, nondominance with no equal-coordinate loophole, at exported 1e-9 m precision.
p=pd.read_csv(D/'fig4_pareto.csv');assert len(p)==74
fig,axes=plt.subplots(1,2,figsize=(7.0,3.25),layout='constrained');styles={'DREAM':('o','#b74437'),'sweep-angle':('s','#276b9a'),'sweep-angle+speed':('^','#008678'),'segment-error':('v','#8c6c24')};front=[]
for ax,w in zip(axes,'BC'):
    a=p[p.world==w];pairs=set(zip(a.N_stored,a.path_error_m));nd=sorted([q for q in pairs if not any(r[0]<=q[0] and r[1]<=q[1] and (r[0]<q[0] or r[1]<q[1]) for r in pairs)]);front.extend([[w,*q] for q in nd]);
    for name,(marker,c) in styles.items():
        a1=a[a.method==name];ax.scatter(a1.N_stored,a1.path_error_m,marker=marker,color=c,s=23,label=name,alpha=.88)
    ax.plot(*np.asarray(nd).T,'k--',lw=.85,label='Grid nondominance',zorder=1);ax.set(xlabel='Stored waypoints $N$',ylabel='Max. path error [m]',title=f'World {w}');grid(ax);ax.set_ylim(bottom=0)
handles,labels=axes[0].get_legend_handles_labels();fig.legend(handles,labels,loc='outside upper center',ncol=3,frameon=False,fontsize=8) if matplotlib.__version__.split('.')[0:2]>=['3','7'] else axes[0].legend(fontsize=7,frameon=False)
save(fig,'fig10_pareto');pd.DataFrame(front,columns=['world','N_stored','path_error_m']).to_csv(D/'fig4_nondominated.csv',index=False)
# FigS1. 24 unique world/noise settings; nominal appears in both panels.
noise=pd.read_csv(D/'figS1_noise.csv');assert len(noise)==24 and (noise.included==50).all() and (noise.success==noise.success_without_gate).all();expectedW={'A':[100,94,70,44,24],'B':[100,92,70,50,22],'C':[100,88,60,44,20]};expectedV={'A':[72,70,58,46],'B':[72,70,52,36],'C':[66,60,50,38]}
fig,axes=plt.subplots(1,2,figsize=(7.0,2.8),layout='constrained');
for ax,fixed,var,expect,title in [(axes[0],'sigma_v','sigma_w',expectedW,r'(a) $\sigma_v=0.01$ m/s'),(axes[1],'sigma_w','sigma_v',expectedV,r'(b) $\sigma_\omega=0.02$ rad/s')]:
    for w in 'ABC':
        a=noise[(noise.world==w)&(noise[fixed]==(.01 if fixed=='sigma_v' else .02))].sort_values(var);frac=(100*a.success/a.included).to_numpy();assert np.array_equal(frac,expect[w]);ax.plot(a[var].to_numpy(),frac,'o-',lw=1.2,ms=4,color=COL[w],label='World '+w)
    ax.set(xlabel=r'$\sigma_\omega$ [rad/s]' if var=='sigma_w' else r'$\sigma_v$ [m/s]',ylabel='Success fraction [%]',ylim=(0,105),title=title);grid(ax);ax.legend(frameon=False,loc='lower left')
save(fig,'fig_noise_sweep_2state')
# FigS2.
a=pd.read_csv(D/'figS2_threshold.csv');assert len(a)==15
expected={'A':[1,1,2,2,61],'B':[1,1,6,8,128],'C':[1,1,1,3,160]}
fig,ax=plt.subplots(figsize=(4.8,2.5),layout='constrained');
for w in 'ABC':
    b=a[a.world==w];assert b.N_sampler.tolist()==expected[w];ax.plot(b.tau.to_numpy(),b.lateral_error_m.to_numpy(),'o-',lw=1.2,ms=4,color=COL[w],label='World '+w)
ax.set(xlabel=r'$\tau$',ylabel='Max. lateral deviation [m]',ylim=(0,.31));grid(ax);legend(ax,3);save(fig,'fig5_tradeoff')
fig,ax=plt.subplots(figsize=(4.8,2.5),layout='constrained');xs=np.arange(5)
for i,w in enumerate('ABC'):
    b=a[a.world==w];bars=ax.bar(xs+(i-1)*.24,b.N_sampler.to_numpy(),width=.24,color=COL[w],label='World '+w)
    ax.bar_label(bars,fontsize=6,padding=1)
ax.set(xticks=xs,xticklabels=['0.85','0.90','0.95','0.98','1.00'],xlabel=r'$\tau$',ylabel='Raw emitted landmarks',ylim=(0,178));grid(ax);legend(ax,3);save(fig,'fig4_sweep')
(E/'render_check.json').write_text(json.dumps({'world_C_samples':n,'dense_transport_rounding_max_units':0 if full.exists() else .5e-6,'raw_baseline':len(r[r.kind=='baseline']),'raw_DREAM':len(d),'C_kinematic_return_samples':len(ret),'C_kinematic_return_endpoint_m':pe,'pareto_rows':len(p),'threshold_rows':len(a),'noise_unique_settings':len(noise),'noise_runs':int(noise.attempted.sum()),'noise_excluded':int((noise.attempted-noise.included).sum()),'noise_percentages_match_ESM':True},indent=2)+'\n')
print((E/'render_check.json').read_text())
