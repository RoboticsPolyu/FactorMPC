"""Summarize one or more SITL runs, weighting each prediction step equally."""
from pathlib import Path
import sys
import numpy as np


def metrics(folder):
    goal = np.loadtxt(folder / 'goal.csv')
    data = np.loadtxt(folder / 'prediction.csv', delimiter=',', skiprows=1)
    track = np.genfromtxt(folder / 'track.csv', delimiter=',', names=True, dtype=None, encoding='utf8')
    cmd = track[track['phase'] == 'command']
    assert len(cmd) and cmd['time'][-1] - cmd['time'][0] > 3.9
    same = np.linalg.norm(data[:, 3:6]-goal, axis=1) < 1e-7
    begin = data[same, 0].min()
    selected = data[same & (data[:, 0] < begin+4)]
    n = int(data[:,1].max())+1
    a = selected.reshape(-1, n, data.shape[1])
    assert np.all(a[:,:,1] == np.arange(n)) and np.all(a[:,:,0] == a[:,0:1,0])
    assert a[-1,0,0]-begin > 3.9
    errors = 100*(a[:,1:,6:9]-a[:,1:,3:6])
    norms = np.linalg.norm(errors, axis=2)
    actual = 100*np.linalg.norm(np.stack([cmd[k] for k in 'xyz'], axis=1)-goal, axis=1)
    rms = lambda v: np.sqrt(np.mean(v**2, axis=0))
    print(folder.name, len(a), 'cycles, cm: forecast, terminal, P95, max, measured, last40',
          np.round([rms(norms.ravel()), rms(norms[:,-1]), np.percentile(norms,95),
                    norms.max(), rms(actual), rms(actual[-40:])], 3))
    rows = np.column_stack([a[0,1:,2]*1000, rms(errors), rms(norms),
                            np.percentile(norms,95,axis=0), norms.max(axis=0)])
    np.savetxt(folder/'horizon.csv', rows, delimiter=',', fmt='%.5f',
               header='lead_ms,x_rmse_cm,y_rmse_cm,z_rmse_cm,rmse_cm,p95_cm,max_cm', comments='')
    return errors, actual, rows


if __name__ == '__main__':
    for name in sys.argv[1:]:
        metrics(Path(name))
