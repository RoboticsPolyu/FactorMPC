"""PX4 Gazebo only. Run via sitl.sh on the Jazzy target."""
import os
import json
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix
from mavros_msgs.msg import RCIn, AttitudeTarget
from geometry_msgs.msg import PoseStamped
from factor_mpc_ctrl.msg import PositionCommand
from sitl.guard import verify, shell
from sitl.trial import Monitor

verify()
ref = None
if os.getenv('SITL_CSV'):
    from csv_reference import Reference
    from csv_trial import fly
    ref = Reference(os.environ['SITL_CSV'],float(os.getenv('SITL_SCALE','1')))
    print('CSV',ref.path.name,'h0 low hover scale',ref.h0,ref.hlow,ref.hover,ref.scale)

rclpy.init()
mon = Monitor()
rc_pub = mon.create_publisher(RCIn, '/sitl/rc', 5)
cmd_pub = mon.create_publisher(PositionCommand, '/sitl/cmd', 5)
rc = RCIn(channels=[1500]*4 + [1000]*5)
cmd = PositionCommand()
outputs = []
triggers = []
mon.create_subscription(PoseStamped, '/sitl/traj_start_trigger', triggers.append, 5)

def request_command():
    if mon.state.mode != 'OFFBOARD' or rc.channels[8] <= 1750 or rc.channels[5] >= 1750:
        raise RuntimeError('Expected OFFBOARD hover with CH9 high and CH6 low')
    if any(abs(x-1500)>125 for x in rc.channels[:4]):
        raise RuntimeError('Sticks not centered')
    triggers.clear()
    rc.channels[5] = 2000
    timer = mon.create_timer(.02, lambda: rc_pub.publish(rc))
    try:
        rc_pub.publish(rc)
        mon.wait(lambda: bool(triggers), 2.)
        print('CH6 high, received /sitl/traj_start_trigger',flush=True)
    finally:
        mon.destroy_timer(timer)

mon.create_subscription(AttitudeTarget, '/mavros/setpoint_raw/attitude', outputs.append, 10)
mon.wait(lambda: mon.state.connected and mon.odom and mon.ext.landed_state == 1, 25)
assert not mon.state.armed
proc = None
out = Path(os.environ['IPN_OUTPUT'])
log = (out/'track.csv').open('w', buffering=1)
print('time,phase,x,y,z,thrust,wx,wy,wz,mode', file=log)


def pos():
    p = mon.odom.pose.pose.position
    return np.array([p.x, p.y, p.z])


def run(phase, duration):
    start = time.monotonic()
    samples = []
    count = len(outputs)
    while time.monotonic()-start < duration:
        assert proc.poll() is None
        rc_pub.publish(rc)
        if phase == 'command':
            cmd.header.stamp = mon.get_clock().now().to_msg()
            cmd_pub.publish(cmd)
        until = time.monotonic()+0.02
        mon.wait(lambda: time.monotonic() >= until, 1)
        xyz = pos()
        samples.append(xyz)
        if outputs:
            m = outputs[-1]
            w = m.body_rate
            print(time.time(), phase, *xyz, m.thrust, w.x, w.y, w.z, mon.state.mode, sep=',', file=log)
        if np.linalg.norm(xyz-origin) > 1 or time.monotonic()-mon.last > .3:
            raise RuntimeError('Exited test envelope')
    print(phase, 'Hz', (len(outputs)-count)/(time.monotonic()-start),
          'final displacement', samples[-1]-origin, 'max abs', np.max(np.abs(samples-origin), axis=0))
    return np.array(samples)


try:
    ground = mon.settle()[2]
    if ref:
        (out / ref.path.name).write_bytes(ref.path.read_bytes())
        (out/'source.txt').write_text(ref.path.name)
        # Allow altitude to settle before aligning to a low, level reference.
        takeoff = 2.5 if np.ptp(ref.values[:, 2]) < 1e-6 else ref.hover
        shell(f'param set MIS_TAKEOFF_ALT {takeoff:.8f}')
        time.sleep(.3)
    shell('commander takeoff')
    mon.wait(lambda: mon.state.armed and mon.ext.landed_state == 2, 20)
    mon.wait(lambda: mon.state.mode == 'AUTO.LOITER', 25)
    mon.posctl()
    mon.settle()
    origin = pos()
    pkg = 'factor_mpc_ctrl'
    exe = Path(get_package_prefix(pkg))/'lib'/pkg/'controller'
    config = out/'factor_mpc.yaml'
    mode = yaml.safe_load(config.read_text())['factor_mpc']['ros__parameters']['control']['mode']
    os.environ["FACTOR_MPC_LOG"] = str(out/f"{mode}.csv")
    os.environ["FACTOR_MPC_TRACE"] = str(out/"prediction.csv")
    profile = {'config': config.name}
    if ref:
        profile['reference_attitude'] = 'csv'
    (out/'profile.json').write_text(json.dumps(profile, indent=2))
    print('SITL controller configuration', config)
    proc = subprocess.Popen([exe, '--ros-args', '--params-file', config,
        '-r', '/vicon/odom:=/mavros/local_position/odom', '-r', '/mavros/rc/in:=/sitl/rc',
        '-r', '/traj_start_trigger:=/sitl/traj_start_trigger',
        '-r', '/position_cmd:=/sitl/cmd', '-r', '/takeoff_land:=/sitl/takeoff_land'], stdout=(out/'controller.log').open('w'), stderr=subprocess.STDOUT)
    # Start timing only after DDS discovery and the first setpoint.
    timer = mon.create_timer(0.02, lambda: rc_pub.publish(rc))
    mon.wait(lambda: bool(outputs), 10)
    mon.destroy_timer(timer)
    run('prestream', 3)
    assert len(outputs) > 100
    rc.channels[8] = 2000
    hover = run('hover', 4)
    assert mon.state.mode == 'OFFBOARD'
    if ref:
        request_command()
        origin = fly(ref,ground,mon,pos,rc,rc_pub,cmd,cmd_pub,proc,out)
        run('timeout',1)
        rc.channels[8] = 1000
        run('release',1)
        assert mon.state.mode == 'POSCTL'
    else:
        request_command()
        goal = pos() + [.25, 0, 0]
        cmd.position.x, cmd.position.y, cmd.position.z = map(float, goal)
        cmd.yaw = mon.heading
        np.savetxt(out/'goal.csv', goal, fmt='%.16g')
        print('goal', goal)
        move = run('command', 4)
        hold = run('timeout', 3)
        assert mon.state.mode == 'OFFBOARD'
        rc.channels[8] = 1000
        run('release', 1)
        assert mon.state.mode == 'POSCTL'
        err = np.linalg.norm(move[-40:]-goal, axis=1)
        print('full command RMS (m)', np.sqrt(np.mean(np.sum((move-goal)**2, axis=1))))
        print('final command RMS (m)', np.sqrt(np.mean(err**2)))
        print('timeout peak displacement (m)', np.max(np.linalg.norm(hold-hold[0], axis=1)))
        assert np.mean(err**2) < .1**2
        assert np.max(np.linalg.norm(hold-hold[0], axis=1)) < .2
finally:
    if proc and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
    if mon.state.armed:
        shell('commander land')
        mon.wait(lambda: not mon.state.armed and mon.ext.landed_state == 1, 45)
        print('landed and disarmed')
    log.close()
