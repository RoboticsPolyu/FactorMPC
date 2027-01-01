"""Run after sourcing the installed workspace. All endpoints use a private prefix."""
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from mavros_msgs.msg import State, RCIn, AttitudeTarget
from mavros_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from factor_mpc_ctrl.msg import PositionCommand

pkg = 'factor_mpc_ctrl'
prefix = '/test_factor_' + str(os.getpid())
topics = ['state', 'extended_state', 'rc/in', 'battery', 'imu/data',
          'setpoint_raw/attitude', 'cmd/arming', 'cmd/command', 'set_mode']
names = ['/mavros/' + t for t in topics] + [
    '/vicon/odom', '/takeoff_land', '/position_cmd', '/debugPx4ctrl', '/traj_start_trigger']
args = [str(Path(get_package_prefix(pkg)) / 'lib' / pkg / 'controller'),
        '--ros-args', '--params-file', str(Path(get_package_share_directory(pkg)) / 'config/factor_mpc.yaml')]
limits = yaml.safe_load(Path(args[-1]).read_text())['factor_mpc']['ros__parameters']['mpc']
for name in names:
    args.extend(['-r', name + ':=' + prefix + name])

rclpy.init()
node = rclpy.create_node('mock_vehicle')
state = State(connected=True, mode='MANUAL')
imu = Imu()
imu.linear_acceleration.z = 9.81
odom = Odometry()
odom.pose.pose.orientation.w = 1.0
rc = RCIn(channels=[1500]*4 + [1000]*5)
inputs = [(node.create_publisher(type(m), prefix + t, 5), m) for t, m in [
    ('/mavros/state', state), ('/mavros/imu/data', imu), ('/vicon/odom', odom), ('/mavros/rc/in', rc)]]
cmd = PositionCommand()
cmd.position.z = 0.25
cmd.yaw = 0.2
cmd_pub = node.create_publisher(PositionCommand, prefix + '/position_cmd', 5)
from geometry_msgs.msg import PoseStamped
triggers = []
node.create_subscription(PoseStamped, prefix + '/traj_start_trigger', triggers.append, 5)
out = []
times = []


def record(msg):
    out.append(msg)
    times.append(time.monotonic())


node.create_subscription(AttitudeTarget, prefix + '/mavros/setpoint_raw/attitude', record, 10)


def mode(req, res):
    state.mode = req.custom_mode
    res.mode_sent = True
    return res


node.create_service(SetMode, prefix + '/mavros/set_mode', mode)
proc = subprocess.Popen(args)


def run(seconds, command=False, sensors=True):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        assert proc.poll() is None, proc.returncode
        if sensors:
            # Match the 35–45 ms motor delay used in the original RLS estimator.
            for stamp, target in zip(reversed(times), reversed(out)):
                if time.monotonic() - stamp >= 0.038:
                    imu.linear_acceleration.z = 9.81 * target.thrust / 0.23
                    break
            for pub, msg in inputs:
                pub.publish(msg)
        if command:
            cmd_pub.publish(cmd)
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.003)


try:
    run(1.8)
    assert len(out) > 10 and abs(out[-1].thrust - 0.23) < 0.002, len(out)
    rc.channels[8] = 2000
    run(0.4)
    assert state.mode == 'OFFBOARD'
    rc.channels[5] = 2000
    run(0.2)
    assert triggers, 'CH6 did not produce a trajectory trigger'
    run(0.3, command=True)
    assert out[-1].thrust > 0.235, out[-1]
    assert 0 < out[-1].body_rate.z <= limits['control_max'][3] + 1e-5, out[-1]
    print('Climb thrust', out[-1].thrust)
    # A negative quaternion yaw must override the positive heading after
    # the MPC window has been filled with explicit attitude references.
    cmd.has_orientation = True
    cmd.orientation.z = -0.05
    cmd.orientation.w = (1.0 - cmd.orientation.z**2)**0.5
    run(0.5, command=True)
    assert out[-1].body_rate.z < 0, out[-1]
    print('Quaternion override yaw rate', out[-1].body_rate.z)
    # Keep the state and attitude reference fixed. Only the input prior changes.
    baseline = out[-1]
    cmd.has_control = True
    cmd.thrust_per_mass = 11.0
    cmd.body_rates.z = 0.4
    run(0.5, command=True)
    print('Input prior thrust and yaw rate', out[-1].thrust, out[-1].body_rate.z)
    assert out[-1].body_rate.z > baseline.body_rate.z + 0.01
    assert out[-1].thrust > baseline.thrust + 0.001
    run(0.5)
    print("Recovered hover thrust", out[-1].thrust)
    assert abs(out[-1].thrust - 0.23) < 0.005
    assert all(limits['control_min'][i] - 1e-5 <= getattr(m.body_rate, axis)
               <= limits['control_max'][i] + 1e-5
               for m in out for i, axis in enumerate('xyz', 1))
    assert all(0 <= m.thrust <= 0.60001 and m.type_mask == 128 for m in out)
    run(0.8, sensors=False)
    before = len(out)
    run(0.2, sensors=False)
    assert len(out) == before and state.mode == 'MANUAL'
    print('PASS: hover, command, command timeout, sensor timeout;', before, 'outputs')
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
