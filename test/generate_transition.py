"""Prepend a dynamically checked hover approach to the six moving-start CSVs."""
import argparse
import csv
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'outdoor/with_history'
NAMES = [f'{mode}_{shape}' for mode in ('Tracking', 'Avoidance')
         for shape in ('eight_figure', 'half_moon', 'spiral_outward')]
HZ = 100
DRAG = 0.0  # Original CSV thrust axes use acceleration plus gravity.


def approach(first, yaw_rate, duration):
    """Integrate a smooth velocity ramp backwards from the exact join position."""
    n = round(duration * HZ)
    if duration < 2 or not np.isclose(n/HZ, duration, rtol=0, atol=1e-9):
        raise ValueError('Use at least 2 seconds in 0.01 s increments')
    t = np.arange(n+1) / HZ
    u = t / duration
    # The local correction matches the source acceleration and jerk without
    # extrapolating them over the entire approach.
    width = .75
    q = np.clip((t-duration+width)/width, 0, 1)
    smooth = Polynomial([0, 0, 0, 10, -15, 6])
    slope = Polynomial([0, 0, 0, -4, 7, -3])
    curve = Polynomial([0, 0, 0, .5, -1, .5])
    bump = Polynomial([0, 0, 0, 140, -420, 420, -140])
    p, v, a, jerk = first[:12].reshape(4, 3)
    terms = [(smooth, u, duration, v), (slope, q, width, a*width),
             (curve, q, width, jerk*width**2)]
    # Keep hover at the original starting height. The bump integrates to one.
    dz = sum(poly.integ()(1)*scale*vec[2] for poly, _, scale, vec in terms)
    terms.append((bump, u, duration, np.array([0., 0., -dz/duration])))

    def derivative(order):
        result = np.zeros((n+1, 3))
        for poly, arg, scale, vec in terms:
            f = poly.integ() if order == -1 else poly.deriv(order)
            value = f(arg) / scale**order
            if order == 3 and arg is q:
                value[q == 0] = 0
            result += value[:, None] * vec
        return result

    displacement = derivative(-1)
    heading = first[12] + yaw_rate*width*slope(q)
    return np.column_stack([p + displacement - displacement[-1], derivative(0),
                            derivative(1), derivative(2), derivative(3), heading])


def attitude(samples, drag):
    """Use the same thrust direction and heading basis as thrustAlignedRotation."""
    force = samples[:, 6:9] + drag*samples[:, 3:6] + [0., 0., 9.81]
    if not np.isfinite(force).all() or np.any(force[:, 2] <= 0):
        raise ValueError('Invalid upward thrust')
    thrust = np.linalg.norm(force, axis=1)
    z = force / thrust[:, None]
    yaw = samples[:, -1]
    heading = np.column_stack([np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)])
    y = np.cross(z, heading)
    y /= np.linalg.norm(y, axis=1)[:, None]
    rotation = Rotation.from_matrix(np.stack([np.cross(y, z), y, z], axis=2))
    return rotation, thrust


def generate(source, destination, duration, params, drag=DRAG):
    if source.resolve() == destination.resolve():
        raise ValueError('Keep the original CSV separate')
    with source.open() as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        fields = reader.fieldnames
    if rows[0]['phase'] == 'transition':
        raise ValueError('Transition already present')
    keys = 'px py pz vx vy vz ax ay az jerkx jerky jerkz yaw'.split()
    original = np.array([[float(r[k]) for k in keys] for r in rows])
    first, second = original[:2]
    if not np.allclose(np.diff([float(r['t_s']) for r in rows]), 1/HZ):
        raise ValueError('Expected a 100 Hz trajectory')
    start = float(rows[0]['t_s'])
    dt = float(rows[1]['t_s']) - start
    ramp = approach(first, (second[-1]-first[-1])/dt, duration)
    if not np.allclose(ramp[-1, :12], first[:12], atol=1e-9):
        raise ValueError('Discontinuous trajectory join')
    # Synthesize only the missing approach. The source uses ZYX yaw and
    # specific thrust a + g. Use its actual quaternion at the join.
    f = ramp[:-1, 6:9] + drag*ramp[:-1, 3:6] + [0., 0., 9.81]
    yaw = ramp[:-1, -1]
    forward = f[:, 0]*np.cos(yaw) + f[:, 1]*np.sin(yaw)
    left = -f[:, 0]*np.sin(yaw) + f[:, 1]*np.cos(yaw)
    roll = np.arctan2(-left, np.hypot(forward, f[:, 2]))
    pitch = np.arctan2(forward, f[:, 2])
    entry = Rotation.from_euler('xyz', np.column_stack((roll, pitch, yaw)))
    source_q = np.array([[float(row[k]) for k in ('qx','qy','qz','qw')] for row in rows])
    rotations = Rotation.concatenate([entry, Rotation.from_quat(source_q)])
    thrust = np.r_[np.linalg.norm(f, axis=1), [float(row['thrust_per_mass']) for row in rows]]
    rates = (rotations[:-1].inv()*rotations[1:]).as_rotvec()*HZ
    tilt = np.degrees(np.arccos(np.clip(rotations.as_matrix()[:, 2, 2], -1, 1)))
    n = len(ramp)
    controls = np.column_stack([thrust[:n], rates[:n]])
    limits = params['mpc']
    if (not np.isfinite(controls).all() or np.any(controls < limits['control_min'])
            or np.any(controls > limits['control_max']) or tilt[:n].max() > params['control']['max_tilt_deg']):
        raise ValueError(f'{source.stem}: approach exceeds MPC limits')
    if ramp[:, 2].min() < min(float(r['pz']) for r in rows) - 1e-8:
        raise ValueError('Approach would lower the trajectory floor')
    # Original samples remain at 1x speed even if a later command is infeasible.
    later = np.column_stack([thrust[n:-1], rates[n:]])
    outside = np.any((later < limits['control_min']) | (later > limits['control_max']), axis=1)
    outside |= tilt[n:-1] > params['control']['max_tilt_deg']
    if outside.any():
        print(f'Warning: {source.stem} has {outside.sum()} original intervals beyond '
              'modeled limits after the transition. Check SITL tracking.')
    angles = rotations.as_euler('xyz')
    # yaw is the MPC heading command. Quaternions encode the complete attitude.
    quats = rotations.as_quat()
    values = np.column_stack([start + np.arange(1-n, 0)/HZ, ramp[:-1, :15],
                              quats[:n-1], angles[:n-1, :2], ramp[:-1, -1],
                              rates[:n-1], thrust[:n-1]])
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(fields)
        for sample in values:
            writer.writerow([*(f'{x:.10f}' for x in sample), 'transition'])
        writer.writerows([row[k] for k in fields] for row in rows)
    print(f'{source.stem}: {duration:g}s, join {np.linalg.norm(first[3:6]):.2f} m/s, '
          f'tilt {tilt[:n].max():.1f} deg, thrust {thrust[:n].min():.2f}..{thrust[:n].max():.2f} m/s², '
          f'peak absolute rates {np.abs(rates[:n]).max(axis=0).round(3)} rad/s')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=4.)
    parser.add_argument('--output-dir', type=Path, default=ROOT / 'outdoor/with_transition')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/factor_mpc.yaml')
    parser.add_argument('--source', type=Path, help='One moving-start file instead of all six')
    parser.add_argument('--drag', type=float, default=DRAG)
    args = parser.parse_args()
    params = yaml.safe_load(args.config.read_text())['factor_mpc']['ros__parameters']
    sources = [args.source] if args.source else [SOURCE / f'{name}.csv' for name in NAMES]
    for source in sources:
        if source.stem not in NAMES:
            parser.error(f'Expected one of {NAMES}')
        generate(source, args.output_dir / source.name, args.duration, params, args.drag)
