"""Generate a 30 s horizontal circle with smooth departure and arrival."""
import argparse
import csv
from pathlib import Path

import numpy as np

OUTPUT = Path(__file__).resolve().parents[1] / 'outdoor/with_history/Tracking_circle.csv'
HEADER = ('t_s px py pz vx vy vz ax ay az jerkx jerky jerkz snapx snapy snapz '
          'qx qy qz qw roll pitch yaw wx wy wz thrust_per_mass phase').split()


def circle(radius):
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError('Radius must be positive and finite')
    t = np.arange(3001) / 100
    # Seventh-degree smoothstep gives zero velocity, acceleration and jerk at both ends.
    phase = np.polynomial.Polynomial([0, 0, 0, 0, 35, -84, 70, -20])
    angle, w, a, j, s = [2*np.pi*phase.deriv(k)(t/30) / 30**k for k in range(5)]
    r = radius * np.exp(1j*angle)
    r[-1] = r[0]
    v = 1j*w*r
    acc = (1j*a - w**2)*r
    jerk = (1j*j - 3*w*a - 1j*w**3)*r
    snap = (1j*s - 4*w*j - 3*a**2 - 6j*w**2*a + w**4)*r

    # ZYX attitude with zero yaw and body Z parallel to acceleration plus gravity.
    g = 9.81
    horizontal = np.hypot(g, acc.real)
    thrust = np.hypot(horizontal, acc.imag)
    roll = np.arctan2(-acc.imag, horizontal)
    pitch = np.arctan2(acc.real, g)
    dr = (acc.imag*acc.real*jerk.real/horizontal - horizontal*jerk.imag)/thrust**2
    dp = g*jerk.real/horizontal**2
    cr, sr = np.cos(roll/2), np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    zero = np.zeros_like(t)
    return np.column_stack([t, r.real-radius, r.imag, zero+1, v.real, v.imag, zero,
                            acc.real, acc.imag, zero, jerk.real, jerk.imag, zero,
                            snap.real, snap.imag, zero, sr*cp, cr*sp, -sr*sp, cr*cp,
                            roll, pitch, zero, dr, dp*np.cos(roll), -dp*np.sin(roll), thrust])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--radius', type=float, default=5., help='Radius in metres')
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args()
    data = circle(args.radius)
    with args.output.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(HEADER)
        for row in data:
            writer.writerow([*(f'{x:.10f}' for x in row), 'reference'])
    print(args.output)
