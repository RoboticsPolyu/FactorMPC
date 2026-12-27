"""Exercise the real ROS parameter parser and MPC command output."""
import subprocess
import sys

exe, config = sys.argv[1:]


def solve(*overrides, valid=True):
    args = [exe, '12', '1.5', '0.1', '--ros-args', '--params-file', config]
    for value in overrides:
        args.extend(['-p', value])
    result = subprocess.run(args, input='0 12 0 0.3 0\n', text=True,
                            capture_output=True, timeout=10)
    if not valid:
        assert result.returncode == 2 and not result.stdout, result
        return
    assert result.returncode == 0, result.stderr
    ax, wz = map(float, result.stdout.split())
    return ax, wz


ax, wz = solve()
limited_ax, limited_wz = solve('limits.acceleration_x_mps2:=0.35',
                               'limits.yaw_rate_z_radps:=0.14')
assert 0 < limited_ax <= .35 < ax
assert 0 < limited_wz <= .14 < wz
assert solve('weights.control_magnitude:=10.0')[0] < ax
for invalid in ('limits.acceleration_x_mps2:=0.0', 'limits.yaw_rate_z_radps:=0.1',
                'weights.pose:=[3.0,2.0]', 'weights.surge:=-1.0'):
    solve(invalid, valid=False)
