"""Offline consistency checks for 100 Hz, ENU/FLU FactorMPC reference CSVs.

The model takes specific thrust and body rates as inputs. The original CSVs
use ZYX Euler yaw and a gravity-only thrust model.
Report numerical residuals separately from controller limit violations.
"""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]


def norm(v):
    return np.linalg.norm(v, axis=1)


def dot(a, b):
    return np.sum(a*b, axis=1)


def mid(x):
    return (x[:-1] + x[1:]) / 2


def verify(path, drag, params):
    data = np.genfromtxt(path, names=True, delimiter=',', dtype=None, encoding='utf8')
    t = data['t_s']
    dt = np.diff(t)
    if len(dt) == 0 or not np.allclose(dt, .01, atol=1e-8, rtol=0):
        raise ValueError(f'{path}: expected strictly increasing 100 Hz samples')

    def cols(names):
        return np.column_stack([data[name] for name in names.split()])

    p, v, a, jerk, snap = [cols(' '.join(prefix+c for c in 'xyz'))
                           for prefix in ('p', 'v', 'a', 'jerk', 'snap')]
    quat = cols('qx qy qz qw')
    omega = cols('wx wy wz')
    heading = np.unwrap(data['yaw'])
    thrust = data['thrust_per_mass']
    if not np.isfinite(np.column_stack([p,v,a,jerk,snap,quat,omega,heading,thrust])).all():
        raise ValueError(f'{path}: nonfinite sample')
    rot = Rotation.from_quat(quat)
    x, y, z = rot.as_matrix().transpose(2, 0, 1)
    force = a + drag*v + [0, 0, 9.81]
    h = np.column_stack([np.cos(heading), np.sin(heading), np.zeros_like(t)])
    if np.any(force[:, 2] <= 0) or np.any(thrust <= 0) or np.any(dot(x, h) <= 1e-8):
        raise ValueError(f'{path}: nonpositive thrust, singular or reversed heading')

    # Independent differential check. Differentiate F = f*z and ZYX yaw.
    # In FLU axes z_dot = wy*x - wx*y and y_dot = wx*z - wz*x.
    # wx,wy,wz in the CSV are interval rates, so evaluate at midpoints.
    xm, ym = mid(x), mid(y)
    fdot = mid(jerk + drag*a)
    wx = -dot(ym, fdot)/mid(thrust)
    wy = dot(xm, fdot)/mid(thrust)
    # yaw_dot = (wy*sin(roll) + wz*cos(roll)) / cos(pitch)
    roll, pitch, _ = mid(np.unwrap(rot.as_euler('xyz'), axis=0)).T
    wz = (np.diff(heading)/dt*np.cos(pitch) - wy*np.sin(roll))/np.cos(roll)
    analytic = np.column_stack([wx, wy, wz])
    discrete = (rot[:-1].inv()*rot[1:]).as_rotvec()/dt[:, None]
    tilt = np.degrees(np.arccos(np.clip(z[:, 2], -1, 1)))
    controls = np.column_stack([thrust[:-1], omega[:-1]])
    limits = params['mpc']
    outside = np.any((controls < limits['control_min']) | (controls > limits['control_max']), axis=1)
    outside |= tilt[:-1] > params['control']['max_tilt_deg']
    errors = {name: norm(np.diff(low, axis=0)/dt[:, None] - mid(high))
              for name, low, high in [('velocity_mps', p, v), ('accel_mps2', v, a),
                                      ('jerk_mps3', a, jerk), ('snap_mps4', jerk, snap)]}
    errors['rate_from_jerk_rad_s'] = norm(analytic - omega[:-1])
    errors['rate_from_rotation_rad_s'] = norm(discrete - omega[:-1])
    # Reconstruct translation from logged velocity and attitude independently
    # of the CSV acceleration. Accumulate from the first sample across joins.
    integrated_p = p[0] + cumulative_trapezoid(v, t, axis=0, initial=0)
    from_attitude = thrust[:, None]*z - drag*v - [0., 0., 9.81]
    integrated_v = v[0] + cumulative_trapezoid(from_attitude, t, axis=0, initial=0)
    # Compare the body Z direction with that required by the velocity change.
    required = np.diff(v, axis=0)/dt[:, None] + drag*mid(v) + [0., 0., 9.81]
    direction_error = np.degrees(np.arctan2(norm(np.cross(mid(z), required)),
                                            dot(mid(z), required)))
    euler_yaw = np.arctan2(x[:, 1], x[:, 0])
    yaw_gap = abs(np.degrees(np.angle(np.exp(1j*(euler_yaw-heading)))))
    # Each phase includes its final interval up to the next phase boundary.
    phases = data['phase'][:-1]
    for phase in dict.fromkeys(phases):
        mask = phases == phase
        points = np.r_[mask, False] | np.r_[False, mask]
        peak = np.argmax(np.where(mask, errors['snap_mps4'], -1))
        yield dict(name=path.stem, phase=phase, intervals=int(mask.sum()),
                   max_integrated_position_error_mm=1000*norm((integrated_p-p)[points]).max(),
                   max_integrated_velocity_error_mps=norm((integrated_v-v)[points]).max(),
                   max_thrust_direction_error_deg=direction_error[mask].max(),
                   max_heading_vs_euler_yaw_deg=yaw_gap[points].max(),
                   max_quat_norm_error=abs(norm(quat[points])-1).max(),
                   max_force_error_mps2=norm((thrust[:, None]*z-force)[points]).max(),
                   max_heading_dot=abs(dot(x, np.cross([0, 0, 1], h))[points]).max(),
                   **{'max_'+key: value[mask].max() for key, value in errors.items()},
                   snap_peak_interval_end_s=t[peak+1], max_tilt_deg=tilt[points].max(),
                   max_abs_wx=abs(omega[:-1, 0][mask]).max(),
                   max_abs_wy=abs(omega[:-1, 1][mask]).max(),
                   max_abs_wz=abs(omega[:-1, 2][mask]).max(),
                   limit_violations=int(np.sum(outside & mask)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='*', type=Path, help='Default: all six generated runs')
    parser.add_argument('--drag', type=float, default=0., help='Reference linear drag coefficient (1/s)')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/factor_mpc.yaml')
    args = parser.parse_args()
    paths = args.paths or sorted((ROOT/'outdoor/with_transition').glob('*.csv'))
    if not paths:
        parser.error('No CSVs found. Run test/generate_transition.py first.')
    params = yaml.safe_load(args.config.read_text())['factor_mpc']['ros__parameters']
    rows = [row for path in paths for row in verify(path, args.drag, params)]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
