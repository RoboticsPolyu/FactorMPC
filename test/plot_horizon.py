"""Run with Python 3, NumPy and Matplotlib, passing completed SITL folders."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from horizon_errors import metrics

paths = [Path(p) for p in sys.argv[1:]]
runs = [metrics(path) for path in paths]
out = paths[0].parent
lead = runs[0][2][:, 0]
error = np.concatenate([r[0] for r in runs])
actual = np.concatenate([r[1] for r in runs])
rms = lambda x: np.sqrt(np.mean(x**2, axis=0))
norm = np.linalg.norm(error, axis=2)
rows = np.column_stack([lead, rms(error), rms(norm), np.percentile(norm, 95, axis=0), norm.max(axis=0)])
np.savetxt(out/'prediction_summary.csv', rows, delimiter=',', fmt='%.4f',
           header='lead_ms,x_rmse_cm,y_rmse_cm,z_rmse_cm,rmse_cm,p95_cm,max_cm', comments='')
print('Pooled RMSE, measured, terminal, P95, max, percent <= 15 cm', rms(norm.ravel()),
      rms(actual),rms(norm[:,-1]),np.percentile(norm,95),norm.max(),100*np.mean(norm<=15))
fig, (left,right) = plt.subplots(1,2,figsize=(12,4.8))
fig.subplots_adjust(left=.075, right=.975, top=.77, bottom=.22, wspace=.24)
ink='#19354b'
for ax in (left,right):
    ax.spines[:].set_visible(False)
    ax.grid(axis='y',color='#dde6ed')
    ax.tick_params(length=0, pad=7, colors=ink)
    ax.axhline(15,ls='--',lw=1.3,color='#c65428')
    ax.set_axisbelow(True)
    ax.set_ylim(bottom=0,top=max(30, 5*np.ceil(norm.max()/5)))
    ax.set_yticks(np.arange(0,ax.get_ylim()[1]+1,5))
for i, (err,meas,table) in enumerate(runs):
    color = ['#147766','#4274b7','#835ba1','#bb7230'][i%4]
    left.plot(lead,table[:,4],marker='.',ms=6,color=color,lw=1.8,label=f'Run {i+1}')
    d = np.loadtxt(paths[i]/'prediction.csv',skiprows=1,delimiter=',')
    goal = np.loadtxt(paths[i]/'goal.csv')
    t = d[(d[:,1]==0)&(np.linalg.norm(d[:,3:6]-goal,axis=1)<1e-7),0][:len(err)]
    right.plot(t-t[0],np.sqrt((err**2).sum(axis=2).mean(axis=1)),lw=1.6,color=color)
left.set_xticks(lead)
left.set_xlim(8,122)
left.set_ylim(0,20)
left.set_yticks(np.arange(0,21,5))
left.set_xlabel('Prediction lead (ms)',labelpad=9)
right.set_xlabel('Time from command (s)',labelpad=9)
right.set_xlim(0,4)
left.set_title('3D RMSE at each prediction step (cm)',loc='left',color=ink,pad=13)
right.set_title('3D RMSE across the 12 steps per solve (cm)',loc='left',color=ink,pad=13)
left.legend(loc='lower left',ncol=3,frameon=False,fontsize=9)
fig.text(.075,.92,'FactorMPC   /   PX4 SITL     •     25 cm position step',fontsize=17,weight='bold',color=ink)
fig.text(.075,.047,f'{len(paths)} flights   |   {len(error):,} solves   |   Pooled prediction RMSE {rms(norm.ravel()):.2f} cm   |   MAVROS position RMSE {rms(actual):.2f} cm',color=ink)
fig.text(.82,.92,'– –  15 cm threshold',color='#c65428',fontsize=11)
fig.savefig(out/'prediction.png',dpi=160)
