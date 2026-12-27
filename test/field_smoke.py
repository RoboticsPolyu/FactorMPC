"""Offline companion test. All endpoints remapped away from vehicle topics."""
import os
import subprocess
import sys
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, RCIn, ExtendedState
from nav_msgs.msg import Odometry
from factor_mpc_ctrl.msg import PositionCommand
from csv_reference import Reference

assert os.environ['ROS_DOMAIN_ID']=='166' and os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
rclpy.init()
node = rclpy.create_node('mock_field')
root = Path(__file__).resolve().parent.parent/'outdoor'
name = 'Tracking_half_moon'
ref = Reference(root/'with_history'/(name+'.csv'))
state = State(connected=True,mode='POSCTL')
land = ExtendedState(landed_state=1)
rc = RCIn(channels=[1500]*4+[1000]*5)
odom = Odometry()
odom.pose.pose.orientation.w=1.
odom.pose.pose.position.z=7.
prefix = '/test_field_'+str(os.getpid())
topics = ['/mavros/local_position/odom','/mavros/state','/mavros/rc/in',
          '/mavros/extended_state','/traj_start_trigger','/position_cmd']
inputs=[(node.create_publisher(type(m),prefix+t,5),m) for t,m in zip(topics,[odom,state,rc,land])]
trigger=node.create_publisher(PoseStamped,prefix+topics[4],5)
out=[]
def receive(m):
    out.append(m)
    odom.pose.pose.position=m.position
node.create_subscription(PositionCommand,prefix+topics[-1],receive,5)
# Remap using rclpy.init(args=...) in a private subprocess.
script='''import runpy,sys,rclpy
init=rclpy.init
args=sys.argv[3:]
rclpy.init=lambda:init(args=args)
sys.argv=[sys.argv[1],sys.argv[2],"--live","--scale","1"]
runpy.run_path(sys.argv[0],run_name="__main__")'''
args=[sys.executable,'-c',script,str(root/'flight.py'),name,'--ros-args']
for t in topics:
    args.extend(['-r',t+':='+prefix+t])
proc=subprocess.Popen(args)
def spin(duration):
    end=time.monotonic()+duration
    while time.monotonic()<end and proc.poll() is None:
        for pub,m in inputs:
            pub.publish(m)
        until=time.monotonic()+.01
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=max(0.,until-time.monotonic()))
try:
    spin(4.)
    assert not out
    state.armed=True
    land.landed_state=2
    state.mode='OFFBOARD'
    odom.pose.pose.position.z=7.+ref.hover
    rc.channels[8]=2000
    spin(1.)
    assert not out
    rc.channels[5]=2000
    spin(.1)
    trigger.publish(PoseStamped())
    spin(23.)
    assert proc.poll()==0 and len(out)>1850, (proc.poll(),len(out))
    print('PASS',len(out),'commands, min relative z',min(m.position.z for m in out)-7)
finally:
    if proc.poll() is None:
        proc.terminate()
        proc.wait()
    node.destroy_node()
    rclpy.shutdown()
