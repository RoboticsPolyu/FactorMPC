"""Compare original-time and window-aligned 0..6 s tracking on 1x SITL logs."""
import csv
import sys
from pathlib import Path
import numpy as np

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
    grid=np.arange(601)/100
    target=interp(grid,t,array(ref,['rx','ry','rz']))
    wall=interp(grid,t,array(ref,['unix'])).ravel()
    stamps=array(flight,['unix']).ravel()
    xyz=array(flight,'xyz')
    m=read(folder/'mpc.csv')
    # Match each actual window head to its original command. Require a unique match.
    def key(r):
        return tuple(float(r['r'+k]) for k in 'xyz')
    lookup={key(r):float(r['t_s']) for r in ref}
    if len(lookup)!=len(ref):
        raise ValueError("Repeated reference positions require command IDs")
    pairs=[(lookup[key(r)],r) for r in m if key(r) in lookup]
    times=np.array([p[0] for p in pairs])
    rows=[p[1] for p in pairs]
    span=array(rows,['last_stamp']).ravel()-array(rows,['first_stamp']).ravel()
    delay=np.median(span)
    print('matched',len(rows),'of',len(ref),'median window (ms)',round(delay*1000,3))
    estimates={
        'raw':interp(grid,t,array(ref,'xyz')),
        'shifted':interp(wall+delay,stamps,xyz),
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
