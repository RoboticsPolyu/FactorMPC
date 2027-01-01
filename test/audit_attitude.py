"""Offline comparison of archived reference, Mellinger–Kumar and MPC attitudes."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from reference_interval import FIXED_SHIFT_S


def unit(v):
    return v / np.linalg.norm(v, axis=1, keepdims=True)


def basis(force, yaw):
    z = unit(force)
    h = np.column_stack((np.cos(yaw), np.sin(yaw), np.zeros(len(yaw))))
    y = unit(np.cross(z, h))
    return Rotation.from_matrix(np.stack((np.cross(y, z), y, z), axis=2))


def rms(x):
    return np.sqrt(np.mean(x**2))


def angle(a, b):
    return np.degrees((a.inv()*b).magnitude())


def cols(data, names):
    return np.column_stack([data[k] for k in names.split()])


def audit(run):
    name = (run/'source.txt').read_text().strip()
    profile = json.loads((run/'profile.json').read_text())
    drag = profile.get('mpc.linear_drag_per_s', 0.0)
    ref = np.genfromtxt(run/name, delimiter=',', names=True)
    mpc = np.genfromtxt(run/'mpc.csv', delimiter=',', names=True)
    with (run/'csv_track.csv').open() as f:
        rows = list(csv.DictReader(f))
        motion = np.array([[float(r[k]) for k in ('unix','x','y','z')] for r in rows])
        track = np.array([[float(r[k]) for k in 't_s unix rx ry rz x y z'.split()]
                          for r in rows if r['phase'] == 'csv'])
    if track[0, 0] > 0 or track[-1, 0] < 6-1e-7:
        raise ValueError('Need complete 0–6 s tracking')
    # Compare at the playback timestamp, not the oldest MPC window sample.
    t = np.arange(601)/100
    wall = np.interp(t, track[:, 0], track[:, 1])
    shifted = wall + FIXED_SHIFT_S
    for stamps in (motion[:, 0], mpc['unix']):
        if np.any(np.diff(stamps) <= 0) or wall[0] < stamps[0] or shifted[-1] > stamps[-1]:
            raise ValueError('Need ordered telemetry through the full shifted interval')

    def sample(stamps, values, times=wall):
        return np.column_stack([np.interp(times, stamps, col) for col in values.T])

    r = sample(ref['t_s'], cols(ref, 'vx vy vz ax ay az yaw qx qy qz qw'), t)
    force = r[:, 3:6] + [0, 0, 9.81]
    paper = basis(force, r[:, 6])
    model = basis(force + drag*r[:, :3], r[:, 6])
    saved = Rotation.from_quat(r[:, 7:])
    if profile.get('reference_attitude') == 'csv':
        model = saved
    angles = np.unwrap(cols(mpc, 'roll pitch yaw'), axis=0)
    measured = Rotation.from_euler('xyz', sample(mpc['unix'], angles))
    aligned = Rotation.from_euler('xyz', sample(mpc['unix'], angles, shifted))
    target = sample(track[:, 0], track[:, 2:5], t)
    err = sample(track[:, 0], track[:, 5:8], t) - target
    shifted_err = sample(motion[:, 0], motion[:, 1:], shifted) - target
    required = model.apply([0, 0, 1])

    def axis_rms(rotation):
        cosine = (rotation.apply([0, 0, 1])*required).sum(axis=1)
        return rms(np.degrees(np.arccos(np.clip(cosine, -1, 1))))

    m = mpc[(mpc['unix'] >= wall[0]) & (mpc['unix'] <= wall[-1])]
    values = dict(drag=drag, saved_mpc_peak_deg=max(angle(saved, model)),
                  paper_mpc_rms_deg=rms(angle(paper, model)),
                  measured_paper_rms_deg=rms(angle(measured, paper)),
                  measured_mpc_rms_deg=rms(angle(measured, model)),
                  fixed_shift_ms=1000*FIXED_SHIFT_S,
                  aligned_paper_rms_deg=rms(angle(aligned, paper)),
                  aligned_mpc_rms_deg=rms(angle(aligned, model)),
                  thrust_axis_rms_deg=axis_rms(measured),
                  aligned_axis_rms_deg=axis_rms(aligned),
                  position_rmse_cm=100*rms(np.linalg.norm(err, axis=1)),
                  shifted_rmse_cm=100*rms(np.linalg.norm(shifted_err, axis=1)),
                  window_ms=1000*np.median(m['last_stamp']-m['first_stamp']),
                  peak_cmd_wz=max(abs(m['wz'])))
    return dict(run=run.name, source=name, **{k:float(f'{v:.6g}') for k,v in values.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    rows = [audit(run) for run in parser.parse_args().runs]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
