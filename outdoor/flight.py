#!/usr/bin/env python3
"""One trajectory per process. Preview never imports ROS or publishes anything."""
import argparse
import math
import time
from pathlib import Path
import sys
import numpy as np
root = Path(__file__).resolve().parent
sys.path.insert(0, str(root.parent/'test'))
from csv_reference import Reference, blend, fill, MIN_HEIGHT_M

def preview(ref, clearance):
    ref.place([0.,0.],clearance)
    hover = np.zeros(14)
    hover[2],hover[12] = ref.hover+clearance,ref.values[0,12]
    enter,leave,_ = ref.transitions(hover)
    a = np.array([f(t)[:9] for f,d in [(enter,ref.lead),(ref.at,ref.duration),(leave,ref.lead)]
                  for t in np.linspace(0,d,round(d*100)+1)])
    print(f'{ref.path.stem}  scale={ref.scale:g}  CSV={ref.duration:.2f}s  '
          f'hover={hover[2]:.3f}m  h0={ref.h0:.3f}  h_low={ref.hlow:.3f}  t_low={ref.time[ref.low]:.2f}s')
    print('ENU bounds from hover XY and takeoff ground (m)',a[:,:3].min(0).round(3),
          a[:,:3].max(0).round(3),'max radius/speed/acceleration',
          *(round(float(np.linalg.norm(a[:,i:j],axis=1).max()),3) for i,j in [(0,2),(3,6),(6,9)]))
    if a[:,2].min()<MIN_HEIGHT_M:
        raise ValueError('Transition below 0.5 m')

def live(ref,clearance):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from mavros_msgs.msg import State, RCIn, ExtendedState
    from factor_mpc_ctrl.msg import PositionCommand
    rclpy.init()
    node = rclpy.create_node('csv_reference_once')
    last = {}
    def receipt(key):
        def handle(msg):
            last[key] = (time.monotonic(),msg)
        return handle
    for typ,name,key in [(Odometry,'/mavros/local_position/odom','odom'),
                         (State,'/mavros/state','state'),(RCIn,'/mavros/rc/in','rc'),
                         (ExtendedState,'/mavros/extended_state','land'),
                         (PoseStamped,'/traj_start_trigger','trigger')]:
        node.create_subscription(typ,name,receipt(key),qos)
    pub = node.create_publisher(PositionCommand,'/position_cmd',1)
    cmd = PositionCommand()
    cmd.header.frame_id = 'map'
    def fresh(key,limit):
        return key in last and time.monotonic()-last[key][0] < limit
    def pose():
        odom=last['odom'][1]
        p=odom.pose.pose.position
        v=odom.twist.twist.linear
        q=odom.pose.pose.orientation
        return (np.array([p.x,p.y,p.z]),np.linalg.norm([v.x,v.y,v.z]),
                math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    def switches():
        if not (fresh('rc',.4) and fresh('state',2.5) and fresh('odom',.2)):
            return False
        s=last['state'][1]
        ch=last['rc'][1].channels
        return (len(ch)>=9 and s.connected and s.armed and s.mode=='OFFBOARD'
                and ch[8]>1750 and ch[5]>1750)
    try:
        print('Waiting for stationary, connected, disarmed vehicle on ground...',flush=True)
        samples=[]
        start=time.monotonic()
        while len(samples)<60:
            rclpy.spin_once(node,timeout_sec=.05)
            if time.monotonic()-start>60:
                raise RuntimeError('No stable ground reference in 60 s')
            if fresh('state',2.5) and last['state'][1].armed:
                raise RuntimeError('Start this process on ground before arming')
            if not (fresh('odom',.2) and fresh('state',2.5) and last['state'][1].connected
                    and fresh('land',3.) and last['land'][1].landed_state==1):
                samples.clear()
                continue
            p,v,_=pose()
            if not np.isfinite(p).all() or not v<.25:
                samples.clear()
            elif not samples or samples[-1][0]!=last['odom'][0]:
                samples.append((last['odom'][0],p[2]))
        z=np.array([s[1] for s in samples])
        if np.ptp(z)>.2:
            raise RuntimeError('Ground height unstable')
        ground=float(np.median(z))
        target=ground+clearance+ref.hover
        print(f'Ground Z={ground:.3f}. Manually hover at relative {target-ground:.3f} m. '
              'CH9 high, then CH6 rising edge. Waiting for /traj_start_trigger.',flush=True)
        last.pop('trigger',None)
        low=False
        start=time.monotonic()
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            if time.monotonic()-start>300:
                raise RuntimeError('Trigger timed out')
            if fresh('rc',.4):
                ch=last['rc'][1].channels
                if len(ch)>=9 and ch[5]<1750:
                    low=True
            if low and fresh('trigger',.4) and switches():
                break
        if any(abs(ch-1500)>125 for ch in last['rc'][1].channels[:4]):
            raise RuntimeError('Center CH1-4 before triggering')
        p,v,yaw=pose()
        if (not np.isfinite([*p,v,yaw]).all() or abs(p[2]-target)>.2 or v>.35
                or not fresh('land',3.) or last['land'][1].landed_state!=2):
            raise RuntimeError('Not in stable hover at requested height')
        if node.count_publishers(pub.topic_name)!=1 or pub.get_subscription_count()<1:
            raise RuntimeError('Check /position_cmd publishers and subscribers')
        ref.place(p[:2],ground+clearance)
        initial=np.zeros(14)
        initial[:3],initial[12]=p,yaw
        hover=initial.copy()
        hover[2]=target
        hover[12]+=math.remainder(ref.values[0,12]-yaw,2*math.pi)
        enter,leave,stop=ref.transitions(hover)
        path=Path.home()/('flight_'+ref.path.stem+time.strftime('_%Y%m%d_%H%M%S.csv'))
        print('Recording',path,flush=True)
        with path.open('x',buffering=1) as f:
            print('unix,phase,t_s,rx,ry,rz,x,y,z,ground',file=f)
            for name,duration,fun in [('align',3.,blend(initial,hover,3.)),('hover',3.,lambda t:hover),
                                      ('entry',ref.lead,enter),('csv',ref.duration,ref.at),
                                      ('exit',ref.lead,leave),('hold',2.,lambda t:stop)]:
                print(name,flush=True)
                t0=deadline=time.monotonic()
                while True:
                    while time.monotonic()<deadline:
                        rclpy.spin_once(node,timeout_sec=max(0,deadline-time.monotonic()))
                    now=time.monotonic()
                    t=min(now-t0,duration)
                    x=fun(t)
                    p,v,yaw=pose()
                    if (not switches() or now-deadline>.06 or not np.isfinite([*p,v,yaw]).all()
                            or np.linalg.norm(p-x[:3])>1 or p[2]-ground<MIN_HEIGHT_M):
                        raise RuntimeError(f'Playback stopped. Relative Z={p[2]-ground:.3f} m, '
                                           f'3D error={np.linalg.norm(p-x[:3]):.3f} m. Check RC/mode/timing.')
                    fill(cmd,x)
                    cmd.header.stamp=node.get_clock().now().to_msg()
                    pub.publish(cmd)
                    print(time.time(),name,ref.time[0]+t*ref.scale if name=='csv' else t,
                          *x[:3],*p,ground,sep=',',file=f)
                    if t>=duration:
                        break
                    deadline=max(deadline+.01,now+.001)
                if name=='hover' and np.linalg.norm(p-hover[:3])>.3:
                    raise RuntimeError('Hover not settled')
        print('Playback complete. Check AUTO_HOVER and take over manually.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    files={p.stem:p for p in (root/'with_history').glob('*.csv')}
    parser=argparse.ArgumentParser()
    parser.add_argument('trajectory',choices=sorted(files))
    parser.add_argument('--scale',type=float,choices=[1.],default=1.)
    parser.add_argument('--clearance',type=float,default=0.,help='Extra metres above the 1 m reference floor')
    parser.add_argument('--live',action='store_true',help='Wait for airborne RC trigger then publish once')
    args=parser.parse_args()
    if not math.isfinite(args.clearance) or args.clearance<0:
        parser.error('Invalid clearance')
    ref=Reference(files[args.trajectory],args.scale)
    preview(ref,args.clearance)
    if args.live:
        live(ref,args.clearance)
