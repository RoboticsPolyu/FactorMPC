"""CSV tracking metrics from the C++ controller's SIH runner."""
from pathlib import Path
import sys
import csv
import numpy as np
from csv_reference import Reference

def analyze(folder):
    name=(folder/'source.txt').read_text().strip()
    path=Path(__file__).resolve().parent.parent/'outdoor'/'with_history'/name
    info=(folder/'flight.log').read_text()
    scale=float(info.split('h0 low hover scale')[1].splitlines()[0].split()[-1])
    ref=Reference(path,scale)
    data=np.genfromtxt(folder/'csv_track.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
    a=data[data['phase']=='csv']
    if not len(a) or a[-1]['t_s']<ref.time[-1]-.001:
        raise ValueError(f'{name}: incomplete playback')
    goal=np.stack([a['r'+k] for k in 'xyz'],axis=1)
    xyz=np.stack([a[k] for k in 'xyz'],axis=1)
    # Uniform source timestamps, including original endpoints.
    actual=np.column_stack([np.interp(ref.time,a['t_s'],v) for v in xyz.T])
    ref.place(goal[0,:2],a[0]['ground'])
    target=ref.values[:,:3]+ref.offset
    delta=actual-target
    errors=np.linalg.norm(delta,axis=1)
    rms=lambda e: np.sqrt(np.mean(e**2))
    h=data[data['phase']=='hover']
    z0=a[0]['ground']
    # Teardown after release can leave an incomplete final line. Require
    # complete coverage of the actual CSV segment before reporting metrics.
    lines=(folder/'prediction.csv').read_text().splitlines()
    if lines[-1].count(',')!=9:
        lines.pop()
    pred=np.loadtxt(lines[1:],delimiter=',')
    assert pred[0,0]<a[0]['unix'] and pred[-1,0]>a[-1]['unix']
    k=(pred[:,0]>=a[0]['unix'])&(pred[:,0]<=a[-1]['unix'])&(pred[:,1]>0)
    forecast=pred[k,9]
    np.savetxt(folder/'aligned.csv',np.column_stack([ref.time,target,actual,errors]),delimiter=',',
               header='t_s,rx,ry,rz,x,y,z,error_m',comments='')
    return dict(name=path.stem,run=folder.name,scale=scale,h0=ref.h0,h_low=ref.hlow,
                t_low=ref.time[ref.low],h_hover=ref.hover,hover_measured=np.mean(h['z'][-50:])-z0,
                csv_min_z=actual[:,2].min()-z0,all_rmse_cm=100*rms(errors),
                history_rmse_cm=100*rms(errors[ref.time<0]),reference_rmse_cm=100*rms(errors[ref.time>=0]),
                p95_cm=100*np.percentile(errors,95),peak_cm=100*errors.max(),
                prediction_rmse_cm=100*rms(forecast),samples=len(a),
                largest_gap_ms=1000*np.diff(a['t_s']).max()/scale,
                landed='landed and disarmed' in info,complete='hold 2.0 end' in info and 'Traceback' not in info)

if __name__=='__main__':
    rows=[analyze(Path(folder)) for folder in sys.argv[1:]]
    w=csv.DictWriter(sys.stdout,fieldnames=list(rows[0]))
    w.writeheader()
    for r in rows:
        w.writerow({k:round(v,5) if isinstance(v,float) else v for k,v in r.items()})
