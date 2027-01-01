"""Offline checks for hover departure, command continuity and S500 dynamics."""
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid

from csv_reference import Reference, fill
from generate_transition import DRAG, NAMES, ROOT, SOURCE, generate


class TransitionTest(unittest.TestCase):
    def setUp(self):
        config = yaml.safe_load((ROOT / 'config/factor_mpc.yaml').read_text())
        self.params = config['factor_mpc']['ros__parameters']
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)

    def test_all_six(self):
        for name in NAMES:
            with self.subTest(name=name):
                src = SOURCE / f'{name}.csv'
                dest = self.folder / src.name
                generate(src, dest, 4., self.params)
                before, after = Reference(src), Reference(dest)
                np.testing.assert_allclose(np.diff(after.time), .01)
                np.testing.assert_array_equal(after.time[400:], before.time)
                np.testing.assert_allclose(after.values[0, 3:12], 0, atol=1e-9)
                self.assertAlmostEqual(before.hover, after.hover)
                np.testing.assert_array_equal(after.quats[400:], before.quats)
                np.testing.assert_array_equal(after.controls[400:], before.controls)
                np.testing.assert_array_equal(after.values[400:, :13], before.values[:, :13])
                data = np.loadtxt(dest, delimiter=',', skiprows=1, usecols=range(27))[:402]
                # Check the actual serialized attitude independently of the generator.
                rot = Rotation.from_quat(data[:, 16:20])
                z = rot.apply([0., 0., 1.])
                force = z * data[:, 26, None]
                np.testing.assert_allclose(force - DRAG*data[:, 4:7] - [0, 0, 9.81],
                                           data[:, 7:10], atol=3e-9)
                rates = (rot[:-1].inv()*rot[1:]).as_rotvec() / .01
                np.testing.assert_allclose(rates, data[:-1, 23:26], atol=3e-8)
                controls = np.column_stack((data[:-1, 26], rates))
                self.assertTrue(np.all(controls >= self.params['mpc']['control_min']))
                self.assertTrue(np.all(controls <= self.params['mpc']['control_max']))
                self.assertLess(np.degrees(np.arccos(np.clip(z[:, 2], -1., 1.))).max(),
                                self.params['control']['max_tilt_deg'])
                # Check both sides of the analytical ramp up to the join.
                for k in (1, 4, 7):
                    integral = cumulative_trapezoid(data[:401, k+3:k+6], dx=.01, axis=0, initial=0)
                    np.testing.assert_allclose(data[0, k:k+3] + integral, data[:401, k:k+3],
                                               atol=[.0001, .0003, .003][(k-1)//3])

    def test_quaternion_playback(self):
        from types import SimpleNamespace
        cmd = SimpleNamespace(**{k: SimpleNamespace() for k in
                                ('position', 'velocity', 'acceleration', 'jerk', 'orientation', 'body_rates')})
        ref = Reference(SOURCE / 'Tracking_circle.csv')
        ref.quats[0] = [0, 0, 0, 1]
        ref.quats[1] = [0, 0, -1, -1]
        ref.quats[1] /= np.linalg.norm(ref.quats[1])
        fill(cmd, ref.at(.005))
        self.assertTrue(cmd.has_orientation)
        self.assertTrue(cmd.has_control)
        np.testing.assert_allclose([cmd.thrust_per_mass, cmd.body_rates.x,
                                    cmd.body_rates.y, cmd.body_rates.z],
                                   ref.controls[:2].mean(axis=0), atol=1e-12)
        self.assertAlmostEqual(cmd.orientation.z, np.sin(np.pi/8))
        self.assertAlmostEqual(cmd.orientation.w, np.cos(np.pi/8))
        fill(cmd, np.zeros(14))
        self.assertFalse(cmd.has_orientation)
        self.assertFalse(cmd.has_control)
        self.assertEqual(cmd.thrust_per_mass, 0.)

    def test_reject_infeasible(self):
        self.params['control']['max_tilt_deg'] = 1.
        dest = self.folder / 'reject.csv'
        with self.assertRaisesRegex(ValueError, 'exceeds MPC limits'):
            generate(SOURCE / 'Tracking_eight_figure.csv', dest, 4., self.params)
        self.assertFalse(dest.exists())


if __name__ == '__main__':
    unittest.main()
