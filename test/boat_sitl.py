"""Run PX4's stock Gazebo Classic boat (airframe 1070) and SE(2) MPC."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack, contextmanager

import numpy as np
from pymavlink.dialects.v20 import common as mav
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[3]
PX4 = Path.home()/'ipn_sitl/px4'
BUILD = PX4/'build/px4_sitl_default'
CLASSIC = Path.home()/'ipn_sitl/gazebo-classic/src'
GZ = Path.home()/'ipn_sitl/gz11'
MODEL = 'gazebo-classic_boat'
OFFBOARD = 6 << 16


@contextmanager
def process(cmd, out, name, env, pipes=False):
    with (out/(name+'.log')).open('w') as log:
        proc = subprocess.Popen(cmd, cwd=out, env=env, start_new_session=True,
                                stdin=subprocess.PIPE if pipes else subprocess.DEVNULL,
                                stdout=subprocess.PIPE if pipes else log, stderr=log, text=True)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def gazebo_env():
    env = dict(os.environ)
    paths = dict(PATH=GZ/'bin', LD_LIBRARY_PATH=GZ/'lib',
                 GAZEBO_MODEL_PATH=CLASSIC/'models',
                 GAZEBO_RESOURCE_PATH=GZ/'share/gazebo-11',
                 GAZEBO_PLUGIN_PATH=CLASSIC.parent/'plugins')
    for key, path in paths.items():
        env[key] = str(path) + (os.pathsep+env[key] if env.get(key) else '')
    # Stock boat lacks the groundtruth plugin. Its magnetometer uses (0, 0).
    env.update(PX4_HOME_LAT='0.01', PX4_HOME_LON='0.01')
    env['OGRE_RESOURCE_PATH'] = str(GZ/'lib/OGRE')
    env.update(GAZEBO_MASTER_URI='http://127.0.0.1:11346', GAZEBO_IP='127.0.0.1',
               GAZEBO_MODEL_DATABASE_URI='')
    return env


def launch(stack, out, view):
    env = gazebo_env()
    world = CLASSIC/'worlds/boat.world'
    template = CLASSIC/'models/boat/boat.sdf.jinja'
    for path in (BUILD/'bin/px4', BUILD/'etc/init.d-posix/airframes/1070_gazebo-classic_boat',
                 GZ/'bin/gzserver', world, template,
                 CLASSIC.parent/'plugins/libgazebo_usv_dynamics_plugin.so'):
        if not path.exists():
            raise FileNotFoundError(path)
    if subprocess.run(['pgrep', '-x', 'px4'], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError('Stop the other PX4 instance first')
    for port, kind in ((4560, socket.SOCK_STREAM), (11346, socket.SOCK_STREAM),
                       (14580, socket.SOCK_DGRAM), (18570, socket.SOCK_DGRAM)):
        with socket.socket(type=kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(('0.0.0.0', port))
    sdf = out/'boat.sdf'
    subprocess.run([sys.executable, CLASSIC/'scripts/jinja_gen.py', template, CLASSIC,
                    '--output-file', sdf], check=True)
    server = stack.enter_context(process([GZ/'bin/gzserver', '--verbose', world], out, 'gazebo', env))
    for _ in range(120):
        if server.poll() is not None:
            raise RuntimeError('Gazebo exited. See gazebo.log')
        try:
            with socket.create_connection(('127.0.0.1', 11346), timeout=.2):
                break
        except OSError:
            time.sleep(.1)
    else:
        raise TimeoutError('Gazebo master did not start')
    subprocess.run([GZ/'bin/gz', 'model', '--spawn-file='+str(sdf), '--model-name=boat',
                    '-x', '1.01', '-y', '.98', '-z', '.83'], env=env, check=True, timeout=30)
    if view:
        client = stack.enter_context(process([GZ/'bin/gzclient'], out, 'gzclient', env))
        time.sleep(3)
        if client.poll() is not None:
            raise RuntimeError('Gazebo client exited. Check your display and gzclient.log')
        stack.enter_context(process([GZ/'bin/gz', 'camera', '-c', 'gzclient_camera',
                                     '-f', 'boat'], out, 'camera', env))
    pxenv = {k: v for k, v in os.environ.items() if not k.startswith('PX4_')}
    pxenv.update(PX4_SIM_MODEL=MODEL, PX4_SIM_HOST_ADDR='127.0.0.1')
    fc = stack.enter_context(process([BUILD/'bin/px4', '-d', BUILD/'etc'], out, 'px4', pxenv))
    return server, fc


class Writer:
    def __init__(self, sock):
        self.write = sock.sendall


def track(sock, ctrl, processes, radius, speed, laps):
    api = mav.MAVLink(Writer(sock), srcSystem=255, srcComponent=190)
    pos = att = hb = start = None
    rows = []
    duration = 2*math.pi*radius*laps/speed
    omega = speed/radius
    # Nominal crab angle from the stock boat's mass and linear sway drag.
    lead = math.atan(227*omega/102.6)
    next_command = 0
    epoch = time.monotonic()
    deadline = epoch + 65 + 3*duration
    last = {}
    next_mode = epoch+18
    while time.monotonic() < deadline:
        if any(p.poll() is not None for p in processes):
            raise RuntimeError('Simulator exited. Check px4.log and gazebo.log')
        try:
            packet = sock.recv(65536)
        except (socket.timeout, ConnectionRefusedError):
            continue
        now = time.monotonic()
        for m in api.parse_buffer(packet) or []:
            if m.get_srcSystem() != 1 or m.get_srcComponent() != 1:
                continue
            kind = m.get_type()
            last[kind] = now
            if kind == 'LOCAL_POSITION_NED':
                pos = m
            elif kind == 'ATTITUDE':
                att = m
            elif kind == 'HEARTBEAT' and m.autopilot == mav.MAV_AUTOPILOT_PX4:
                if m.type != mav.MAV_TYPE_SURFACE_BOAT:
                    raise RuntimeError('Expected the PX4 surface boat')
                hb = m
            elif kind == 'STATUSTEXT':
                print(m.text, flush=True)
        if not hb or not pos or not att or pos.time_boot_ms < next_command:
            continue
        next_command = pos.time_boot_ms + 90
        api.heartbeat_send(6, 8, 0, 0, 4)
        api.manual_control_send(1, 0, 0, 500, 0, 0)
        armed = bool(hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        if now-last['HEARTBEAT'] > 2 or now-last['ATTITUDE'] > .5:
            raise RuntimeError('Stale PX4 telemetry')
        if start is None and now > next_mode:
            next_mode = now+1
            if hb.custom_mode != OFFBOARD:
                api.set_mode_send(1, 1, OFFBOARD)
            elif not armed:
                api.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
        if start is None and armed and hb.custom_mode == OFFBOARD:
            start = pos.time_boot_ms
            # Start with the bow partway into the turn as sway builds up.
            east, north, rotation = pos.y, pos.x, att.yaw+.55*lead
            print('PX4 boat armed OFFBOARD', flush=True)
        forward = lateral = 0.
        if start is not None:
            t = (pos.time_boot_ms-start)/1000
            if t <= duration:
                if not armed or hb.custom_mode != OFFBOARD:
                    raise RuntimeError('Lost arming or OFFBOARD')
                # Rotate EKF2 displacement into the reference circle frame.
                c, s = math.cos(rotation), math.sin(rotation)
                x = radius+c*(pos.y-east)-s*(pos.x-north)
                y = s*(pos.y-east)+c*(pos.x-north)
                yaw = math.pi/2+rotation-att.yaw
                v = pos.vx*math.cos(att.yaw)+pos.vy*math.sin(att.yaw)
                # The Classic hull crabs in a steady turn. Approximate course
                # from heading using its mass and linear sway drag (boat.sdf).
                course = yaw-lead
                ground_speed = math.hypot(pos.vx, pos.vy)
                print(t, x, y, course, ground_speed, file=ctrl.stdin, flush=True)
                ax, wz = map(float, ctrl.stdout.readline().split())
                # v1.16 RoverPositionControl::control_velocity uses the norm
                # for speed and atan2(vy,vx) directly for steering in NED mode.
                target = max(.7*speed, min(1.3*speed, speed+.23*ax))
                sp = target*math.cos(lead)
                # Feed forward steady curvature and damp the measured yaw rate.
                heading_error = math.remainder(math.pi/2+t*omega-course, 2*math.pi)
                turn = (2.4*omega + .12*(wz-omega) + 1.6*heading_error
                        + 2.2*(omega+att.yawspeed))
                steer = max(-.6, min(.6, -turn))
                forward, lateral = sp*math.cos(steer), sp*math.sin(steer)
                a = t*speed/radius
                rows.append([t, radius*math.cos(a), radius*math.sin(a), x, y,
                             yaw, v, -att.yawspeed, ax, wz, pos.time_boot_ms])
            elif t > duration+4:
                if not armed:
                    print('PX4 disarmed', flush=True)
                    return rows
                api.command_long_send(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0)
        api.set_position_target_local_ned_send(pos.time_boot_ms, 1, 1, 1, 0xdc7,
                                               0, 0, 0, forward, lateral, 0, 0, 0, 0, 0, 0)
    raise TimeoutError('PX4 mission timed out. See px4.log and gazebo.log')


DEFAULT_CONFIG = Path(__file__).resolve().parents[1]/'config/boat_mpc.yaml'


def run(radius, speed, laps, view=False, config=DEFAULT_CONFIG):
    if not (math.isfinite(radius) and radius > 0 and 0 < speed <= 2 and laps >= 1):
        raise ValueError('Require positive radius, 0 < speed <= 2, laps >= 1')
    exe = ROOT/'install/factor_mpc_ctrl/lib/factor_mpc_ctrl/boat_mpc'
    command = [exe, str(radius), str(speed), '.1', '--ros-args', '--params-file',
               config.resolve(strict=True)]
    # Validate ROS parameters and circle feasibility before starting PX4.
    subprocess.run(command, stdin=subprocess.DEVNULL, check=True)
    (ROOT/'log').mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='gazebo-classic-boat-', dir=ROOT/'log'))
    print(out, flush=True)
    with ExitStack() as stack:
        sock = stack.enter_context(socket.socket(type=socket.SOCK_DGRAM))
        sock.bind(('127.0.0.1', 14540))
        sock.connect(('127.0.0.1', 14580))
        sock.settimeout(.3)
        processes = launch(stack, out, view)
        ctrl = stack.enter_context(process(command, out,
                                           'boat_mpc', os.environ, pipes=True))
        rows = track(sock, ctrl, processes, radius, speed, laps)
    log = ULog(str(next(out.glob('log/*/*.ulg'))), message_name_filter_list=['actuator_motors'])
    motors = log.get_dataset('actuator_motors').data
    # PX4 represents stopped actuators by NaN in actuator_motors.
    commands = [np.nan_to_num(motors[f'control[{i}]'], nan=0.) for i in range(2)]
    if any(np.ptp(channel) < .001 for channel in commands):
        raise RuntimeError('Missing PX4 motor response')
    for row in rows:
        stamp = row.pop()*1000
        row.extend(float(np.interp(stamp, motors['timestamp'], channel)) for channel in commands)
    with (out/'circle.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow('t_s ref_x ref_y x y yaw surge yaw_rate ax_cmd wz_cmd motor_left motor_right'.split())
        writer.writerows(rows)
    template = Path(__file__).with_name('boat_view.html').read_text()
    (out/'circle.html').write_text(template.replace('__BOAT_ROWS__', json.dumps(rows, allow_nan=False)))
    data = np.asarray(rows)
    err = np.linalg.norm(data[:,1:3]-data[:,3:5], axis=1)
    rms = np.sqrt(np.mean(err**2))
    turns = np.unwrap(np.arctan2(data[:,4], data[:,3]))[-1]/(2*math.pi)
    print(f'{turns:.3f} turns, XY RMSE {rms:.4f} m, peak {err.max():.4f} m, final {err[-1]:.4f} m')
    if not (rms < .3 and err[-1] < .15 and abs(turns-laps) < .05):
        raise SystemExit('Circle tracking failed')
    print('PASS')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--radius', type=float, default=12.)
    parser.add_argument('--speed', type=float, default=1.5)
    parser.add_argument('--laps', type=int, default=1)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG,
                        help='ROS 2 boat_mpc parameter YAML')
    parser.add_argument('--view', action='store_true', help='Open Gazebo Classic client')
    run(**vars(parser.parse_args()))
