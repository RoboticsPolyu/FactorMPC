"""Gazebo Harmonic, display-only ENU overlay for the original 1x CSV runs."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
from csv_reference import Reference

ROOT = Path(__file__).resolve().parent.parent
FILES = {p.stem:p for p in (ROOT/'outdoor/with_history').glob('*.csv')}
HISTORY, REFERENCE, MEASURED = '1 .52 .04', '.04 .78 1', '1 .10 .38'
N = 400
HIDDEN = (0, 0, -50)


def vec(p):
    return ' '.join(f'{v:.8f}' for v in p)


def world(ref):
    # No collisions, actuator plugins or connections to a simulated vehicle.
    points = ref.values[:, :3] + ref.offset
    center = (points.max(0)+points.min(0))/2
    distance = max(5., np.ptp(points[:,0])*1.16, np.ptp(points[:,1])*1.68) + .55
    camera = center + np.array([0, -distance*.72, distance*.694])
    sdf = ['''<sdf version="1.9"><world name="factor_view">
    <physics name="display" type="ignored"><max_step_size>0.02</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene><ambient>0.8 0.8 0.8 1</ambient><background>.18 .24 .33 1</background><grid>false</grid></scene>''']

    def begin(name, xyz=(0,0,0)):
        sdf.append(f'<model name="{name}"><static>true</static><pose>{vec(xyz)} 0 0 0</pose><link name="body">')

    def end():
        sdf.append('</link></model>')

    def shape(name, xyz, geom, color, pitch=0, yaw=0):
        sdf.append(f'<visual name="{name}"><pose>{vec(xyz)} 0 {pitch} {yaw}</pose>'
                   f'<geometry>{geom}</geometry><material><ambient>{color} 1</ambient>'
                   f'<diffuse>{color} 1</diffuse><emissive>{color} 1</emissive></material><cast_shadows>false</cast_shadows></visual>')

    def bead(name, position, radius, color):
        begin(name, position)
        shape('point',(0,0,0),f'<sphere><radius>{radius}</radius></sphere>',color)
        end()

    begin('grid_1m')
    shape('pad',(0,0,-.035),'<box><size>48 48 .06</size></box>','.045 .075 .115')
    for k in range(-20,21):
        for j in range(2):
            shape(f'g{j}_{k}',(k*(1-j),k*j,0),'<box><size>.009 40 .002</size></box>',
                  '.25 .34 .42' if k else '.45 .52 .60',yaw=j*math.pi/2)
    end()
    # Every pair of consecutive CSV samples defines one physical line segment.
    split = int(ref.time.searchsorted(0))
    for start,finish,name,color in [(0,split,'history',HISTORY),
                                    (split,len(points)-1,'reference',REFERENCE)]:
        begin(name)
        for i in range(start,finish):
            a,b = points[i:i+2]
            x,y,z = b-a
            length = np.linalg.norm(b-a)
            if length < 1e-9:
                continue
            pitch = math.atan2(math.hypot(x,y), z)
            shape(f's{i}',(a+b)/2,f'<cylinder><radius>.028</radius><length>{length+.001}</length></cylinder>',
                  color,pitch,math.atan2(y,x))
        end()
    bead('csv_start',points[0],.065,HISTORY)
    bead('zero_seconds',points[split],.075,'.2 1 .42')
    bead('csv_end',points[-1],.065,REFERENCE)
    bead('target',HIDDEN,.085,'1 1 1')
    bead('odometry',HIDDEN,.105,MEASURED)
    for i in range(N):
        bead(f'trace_{i}',HIDDEN,.039,MEASURED)
    sdf.append('</world></sdf>')
    hidden = '''<gz-gui>
      <property key="resizable" type="bool">false</property>
      <property key="width" type="double">5</property>
      <property key="height" type="double">5</property>
      <property key="state" type="string">floating</property>
      <property key="showTitleBar" type="bool">false</property></gz-gui>'''
    gui = f'''<?xml version="1.0"?>
    <window><width>1140</width><height>800</height><dialog_on_exit>false</dialog_on_exit></window>
    <plugin filename="MinimalScene" name="3D View">
    <gz-gui><property type="bool" key="showTitleBar">false</property>
    <property type="string" key="state">docked</property></gz-gui>
    <engine>ogre</engine><scene>scene</scene><camera_pose>{vec(camera)} 0 0.767 1.57079633</camera_pose>
    </plugin>
    <plugin filename="GzSceneManager" name="Scene Manager">{hidden}</plugin>
    <plugin filename="InteractiveViewControl" name="Interactive view control">{hidden}</plugin>'''
    return ''.join(sdf),gui


class Track:
    def __init__(self, folder):
        self.folder = folder
        self.file = None
        self.points = []

    def read(self):
        path = self.folder/'csv_track.csv'
        if not path.exists():
            return
        if self.file is None:
            self.file = path.open()
        while True:
            offset = self.file.tell()
            line = self.file.readline()
            if not line.endswith('\n'):
                self.file.seek(offset)
                return
            row = line.strip().split(',')
            if len(row)!=10 or row[1]!='csv':
                continue
            stamp = float(row[2])
            target = np.array(row[3:6],float)
            actual = np.array(row[6:9],float)
            if not self.points:
                self.origin = np.array([target[0],target[1],float(row[-1])])
                self.start = time.monotonic()
            self.points.append((stamp,target-self.origin,actual-self.origin))


def display(args, ref, process, track, previous):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean
    node = Node()
    def send(items):
        req = Pose_V()
        for name,point in items:
            pose = req.pose.add()
            pose.name = name
            pose.position.x,pose.position.y,pose.position.z = map(float,point)
            pose.orientation.w = 1.
        ok,rep = node.request('/world/factor_view/set_pose_vector',req,Pose_V,Boolean,120)
        return ok and rep.data

    deadline = time.monotonic()+25
    while not send([('target',HIDDEN)]):
        if time.monotonic()>deadline or process.poll() is not None:
            raise RuntimeError('Gazebo pose service unavailable')
        time.sleep(.2)
    ready = os.getenv('FACTOR_GZ_READY')
    if ready:
        Path(ready).touch()
    print('Gazebo ready | amber history, cyan reference, pink odometry, white target | 1 m grid')
    if args.mode=='live':
        print('Waiting for a NEW 1x run of', args.name)
    elif args.mode=='replay':
        track.read()
        if not track.points:
            raise ValueError('No recorded CSV samples')
        time.sleep(2 if not args.server else .1)
    index = count = 0
    last = None
    start = time.monotonic()
    reported = False
    while process.poll() is None:
        if args.mode=='live':
            if track is None and os.getenv('FACTOR_GZ_RUN'):
                track = Track(Path(os.environ['FACTOR_GZ_RUN']))
            if track is None:
                for f in args.logs.glob('sitl-*/source.txt'):
                    if f not in previous and f.read_text().strip()==args.name+'.csv':
                        check_scale(f.parent)
                        track = Track(f.parent)
                        print('Following',f.parent)
                        break
            if track is not None:
                track.read()
            if track is None or not track.points:
                time.sleep(.15)
                continue
        elapsed = time.monotonic()-start
        if args.mode=='preview':
            send([('target',ref.at(elapsed%ref.duration)[:3])])
        else:
            rows = track.points
            until = rows[-1][0] if args.mode=='live' else rows[0][0]+elapsed
            changes = []
            new_index = index
            new_last = last
            added = 0
            while new_index<len(rows) and rows[new_index][0]<=until:
                pos = rows[new_index][2]
                if new_last is None or np.linalg.norm(pos-new_last)>=.062:
                    changes.append((f'trace_{(count+added)%N}',pos))
                    new_last = pos
                    added += 1
                new_index += 1
            if new_index>index:
                _,target,actual = rows[new_index-1]
                if send(changes+[('target',target),('odometry',actual)]):
                    index,last,count = new_index,new_last,count+added
            done = index==len(rows) and (args.mode=='replay' or rows[-1][0]>=ref.time[-1]-1e-6)
            if done and not reported:
                print(f'Shown {index} samples, t={rows[-1][0]:.3f} s, {count} trail markers')
                reported=True
                if args.server:
                    return
        time.sleep(.04)
    if process.returncode:
        raise RuntimeError(f'Gazebo exited with {process.returncode}')


def check_scale(folder):
    path = folder/'flight.log'
    if path.exists():
        first = path.read_text().splitlines()
        if first and 'h0 low hover scale' in first[0] and float(first[0].split()[-1])!=1:
            raise ValueError('Only original 1x trajectories are accepted')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['preview','replay','live'])
    parser.add_argument('name',help='CSV stem for preview/live, or SITL log directory for replay')
    parser.add_argument('--logs',type=Path,default=ROOT.parent.parent/'log')
    args=parser.parse_args()
    args.server=os.getenv('FACTOR_GZ_SERVER')=='1'
    track=None
    if args.mode=='replay':
        folder=Path(args.name)
        check_scale(folder)
        track=Track(folder)
        args.name=Path((folder/'source.txt').read_text().strip()).stem
    if args.name not in FILES:
        parser.error('Choose '+', '.join(sorted(FILES)))
    previous=set(args.logs.glob('sitl-*/source.txt'))
    ref=Reference(FILES[args.name])
    ref.place([0,0],0.)
    print(args.name, 't =',ref.time[0],'to',ref.time[-1],'s | 1:1 ENU')
    sdf,gui=world(ref)
    with tempfile.TemporaryDirectory(prefix='factor_gz_') as d:
        path=Path(d)/'view.sdf'
        path.write_text(sdf)
        config=Path(d)/'gui.config'
        config.write_text(gui)
        opts=['-s'] if args.server else ['--gui-config',str(config),'--render-engine','ogre']
        proc=subprocess.Popen(['gz','sim','-r',*opts,str(path)],start_new_session=True)
        try:
            signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
            display(args,ref,proc,track,previous)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(timeout=5)


if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
