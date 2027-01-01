"""Compare default 4 s transitions with an endpoint-only minimum-snap baseline."""
import csv
import sys

import numpy as np
from scipy.interpolate import BPoly
from numpy.polynomial.legendre import leggauss

from generate_transition import ROOT, NAMES, approach, attitude


def audit(name):
    data = np.loadtxt(ROOT/'outdoor/with_transition'/f'{name}.csv',
                      delimiter=',', skiprows=1, usecols=range(27))
    start = data[400]
    ramp = approach(np.r_[start[1:13], start[22]], (data[401,22]-start[22])*100, 4.)
    if not np.allclose(ramp[:,:12], data[:401,1:13], atol=1e-8, rtol=0):
        raise ValueError('Expected the default 4 s approach')
    # Degree seven minimizes integrated squared snap with p,v,a,j fixed
    # at both ends and no other constraints. This is a cost benchmark only.
    baseline = BPoly.from_derivatives([0, 4], ramp[[0,-1], :12].reshape(2,4,3))
    nodes, weights = leggauss(4)
    def energy(snap, width):
        return width/2 * (weights @ np.sum(snap**2, axis=1))
    minimum = energy(baseline(2+2*nodes, nu=4), 4.)
    # Snap is cubic on each side of the final 0.75 s correction.
    # Fit from interior samples to avoid choosing a derivative at the break.
    cost = 0.
    for left, right in [(0, 325), (325, 400)]:
        x = np.linspace(-1, 1, right-left+1)[1:-1]
        snap = ramp[left+1:right, 12:15]
        coeffs = np.polyfit(x, snap, 3)
        np.testing.assert_allclose(np.vander(x, 4) @ coeffs, snap, atol=1e-7)
        cost += energy(np.vander(nodes, 4) @ coeffs, (right-left)/100)
    commands = np.column_stack([data[:, 1:13], data[:, 22]])
    paper, _ = attitude(commands, 0.)
    mpc, _ = attitude(commands, 1.)
    gap = np.degrees((paper.inv()*mpc).magnitude())
    return dict(name=name, approach_cost=cost, endpoint_only_min=minimum, ratio=cost/minimum,
                join_snap_jump_mps4=np.linalg.norm(ramp[-1, 12:15]-start[13:16]),
                peak_drag_attitude_gap_deg=gap.max())


if __name__ == '__main__':
    rows = [audit(name) for name in NAMES]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
