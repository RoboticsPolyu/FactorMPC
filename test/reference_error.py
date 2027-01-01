"""Evaluate the nonnegative source interval only, using the same grid as the viewer."""
import csv
import sys
from pathlib import Path
import numpy as np
from reference_interval import reference_end


def summary(file):
    with file.open() as f:
        raw = [r for r in csv.DictReader(f) if r['phase']=='csv']
    if not raw:
        raise ValueError(f'No CSV samples in {file}')
    keys = 't_s rx ry rz x y z ground'.split()
    a = np.array([[float(r[k]) for k in keys] for r in raw])
    if not np.isfinite(a).all() or (np.diff(a[:,0])<=0).any():
        raise ValueError('Bad sample timestamps or values')
    count = round(reference_end(file.parent)*100) + 1
    grid = np.arange(count)/100.
    grid = grid[(grid >= a[0,0]) & (grid <= a[-1,0]+1e-8)]
    if not len(grid):
        raise ValueError('No reference samples')
    y = np.column_stack([np.interp(grid,a[:,0],v) for v in a[:,1:].T])
    err = np.linalg.norm(y[:,:3]-y[:,3:6],axis=1)*100
    source=file.parent/'source.txt'
    return [source.read_text().strip() if source.exists() else file.name,
            'complete' if len(grid)==count else 'partial',len(grid),grid[-1],
            *[round(float(x),3) for x in (np.sqrt(np.mean(err**2)),
                np.percentile(err,95),err.max(),(y[:,5]-y[:,6]).min(),np.diff(a[:,0]).max()*1000)]]


if __name__=='__main__':
    writer=csv.writer(sys.stdout)
    writer.writerow('name,status,n,end_s,rmse_cm,p95_cm,max_cm,min_z_m,max_source_gap_ms'.split(','))
    for arg in sys.argv[1:]:
        p=Path(arg)
        writer.writerow(summary(p/'csv_track.csv' if p.is_dir() else p))
