"""Compare original-time and window-aligned tracking on 1x SITL logs."""
import csv
import sys
from pathlib import Path
import numpy as np
from reference_interval import FIXED_SHIFT_S, reference_end

def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def array(rows, keys):
    return np.array([[float(r[k]) for k in keys] for r in rows])

def interp(t, x, y):
    if np.any(np.diff(x)<=0) or t[0]<x[0]-1e-8 or t[-1]>x[-1]+1e-8:
        raise ValueError("Incomplete or unordered samples")
    return np.column_stack([np.interp(t,x,col) for col in y.T])

def evaluate(folder):
    flight=read(folder/'csv_track.csv')
    ref=[r for r in flight if r['phase']=='csv']
    t=array(ref,['t_s']).ravel()
    grid=np.arange(round(reference_end(folder)*100)+1)/100
    target=interp(grid,t,array(ref,['rx','ry','rz']))
    wall=interp(grid,t,array(ref,['unix'])).ravel()
    stamps=array(flight,['unix']).ravel()
    xyz=array(flight,'xyz')
    m=read(folder/'mpc.csv')
    # Match each actual window head to its original command. Require a unique match.
    def key(r):
        return tuple(float(r['r'+k]) for k in 'xyz')
    # A closed circle visits the same position at both endpoints.
    sent = {}
    for i, row in enumerate(ref):
        sent.setdefault(key(row), []).append(i)
    matches = {}
    for row in m:
        candidates = sent.get(key(row))
        if not candidates:
            continue
        stamp = float(row['first_stamp'])
        i = min(candidates, key=lambda idx: abs(stamp - float(ref[idx]['unix'])))
        gap = abs(stamp - float(ref[i]['unix']))
        if i not in matches or gap < matches[i][0]:
            matches[i] = (gap, row)
    pairs = [(t[i], matches[i][1]) for i in sorted(matches)]
    if not pairs:
        raise ValueError('No matching MPC command samples')
    times=np.array([p[0] for p in pairs])
    rows=[p[1] for p in pairs]
    span=array(rows,['last_stamp']).ravel()-array(rows,['first_stamp']).ravel()
    print('matched',len(rows),'of',len(ref),'median window (ms)',round(np.median(span)*1000,3), "fixed shift (ms)", FIXED_SHIFT_S*1000)
    estimates={
        'raw':interp(grid,t,array(ref,'xyz')),
        'shifted':interp(wall+FIXED_SHIFT_S,stamps,xyz),
        'window_head':interp(grid,times,array(rows,'xyz'))}
    print('method,rmse_cm,p95_cm,max_cm')
    errors=[]
    for name,measured in estimates.items():
        err=100*np.linalg.norm(measured-target,axis=1)
        errors.append(err)
        print(name,round(np.mean(err**2)**.5,3),round(np.percentile(err,95),3),round(err.max(),3),sep=',')
    np.savetxt(folder/'window_error.csv',np.column_stack([grid,*errors]),delimiter=',',
               header='t_s,raw_cm,shifted_cm,window_head_cm',comments='')

if __name__=='__main__':
    evaluate(Path(sys.argv[1]))
