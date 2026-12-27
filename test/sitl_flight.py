"""PX4 SIH only. Run via sitl.sh on the Jazzy target."""
import os
import json
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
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
        (out/'source.txt').write_text(ref.path.name)
        shell(f'param set MIS_TAKEOFF_ALT {ref.hover:.8f}')
        time.sleep(.3)
    shell('commander takeoff')
    mon.wait(lambda: mon.state.armed and mon.ext.landed_state == 2, 20)
    mon.wait(lambda: mon.state.mode == 'AUTO.LOITER', 25)
    mon.posctl()
    mon.settle()
    origin = pos()
    pkg = 'factor_mpc_ctrl'
    exe = Path(get_package_prefix(pkg))/'lib'/pkg/'controller'
    config = Path(get_package_share_directory(pkg))/'config/factor_mpc.yaml'
    os.environ["FACTOR_MPC_LOG"] = str(out/"mpc.csv")
    os.environ["FACTOR_MPC_TRACE"] = str(out/"prediction.csv")
    params = {'control.velocity_correction_tau_s': 0.25, 'mpc.linear_drag_per_s': 1.0}
    if ref and ref.path.stem == 'Tracking_eight_figure' and os.getenv('SITL_PROFILE', 'tuned') in ('tuned', 'experimental'):
        params.update(json.loads(Path(__file__).with_name('eight_profile.json').read_text()))
    if 'SITL_TAU' in os.environ:
        params['control.velocity_correction_tau_s'] = float(os.environ['SITL_TAU'])
    if os.getenv('SITL_MPC'):
        keys = ['terminal_position_sigma', 'terminal_velocity_sigma', 'terminal_rotation_sigma',
                'angular_rate_sigma', 'specific_force_sigma']
        values = list(map(float, os.environ['SITL_MPC'].split(',')))
        assert len(values) == len(keys)
        params.update({'mpc.'+key:value for key,value in zip(keys,values)})
    if os.getenv('SITL_PROFILE') == 'dfbc':
        params = {'control.mode': 'dfbc', 'control.velocity_correction_tau_s': 0.2}
    preview = float(params.pop('preview_s', 0.))
    if not 0 <= preview <= .12:
        raise ValueError('Invalid CSV preview interval')
    if ref:
        ref.preview = preview
    extra = [item for key,value in params.items() for item in ('-p',f'{key}:={value}')]
    (out/'overrides.txt').write_text(' '.join(extra))
    (out/'profile.json').write_text(json.dumps(dict(params,preview_s=preview),indent=2))
    print('SITL overrides',params)
    proc = subprocess.Popen([exe, '--ros-args', '--params-file', config,
        '-r', '/vicon/odom:=/ipn/state', '-r', '/mavros/rc/in:=/sitl/rc',
        '-r', '/traj_start_trigger:=/sitl/traj_start_trigger',
        '-r', '/position_cmd:=/sitl/cmd', '-r', '/takeoff_land:=/sitl/takeoff_land',
        '-p', 'control.body_frame_velocity:=true', '-p', 'thrust.hover_fraction:=0.4905',
        '-p', 'thrust.max_fraction:=1.0'] + extra, stdout=(out/'controller.log').open('w'), stderr=subprocess.STDOUT)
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
    if ref:
        shell("param set MIS_TAKEOFF_ALT " + os.environ['PREVIOUS_TAKEOFF_ALT'])
    if proc and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
    if mon.state.armed:
        shell('commander land')
        mon.wait(lambda: not mon.state.armed and mon.ext.landed_state == 1, 45)
        print('landed and disarmed')
    log.close()
