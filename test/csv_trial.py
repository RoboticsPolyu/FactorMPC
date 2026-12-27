import os
import time
import numpy as np
from csv_reference import blend, fill, MIN_HEIGHT_M

def fly(ref, ground, mon, pos, rc, rc_pub, cmd, cmd_pub, proc, out):
    log = (out/'csv_track.csv').open('w',buffering=1)
    print('unix,phase,t_s,rx,ry,rz,x,y,z,ground',file=log)
    initial = np.zeros(14)
    initial[:3] = pos()
    initial[12] = mon.heading
    hover = initial.copy()
    hover[2] = ground+ref.hover
    hover[12] = ref.values[0,12]
    ref.place(initial[:2],ground)
    entry,exit_path,stop = ref.transitions(hover)
    # Preview the known command across segment boundaries. The clock,
    # safety checks, plotted reference and scoring remain at the current time.
    def segment(name,duration,fun,following=None):
        start = time.monotonic()
        deadline = start
        while True:
            t = min(time.monotonic()-start,duration)
            x = fun(t)
            xyz = pos()
            if (proc.poll() is not None or mon.state.mode!='OFFBOARD' or
                time.monotonic()-mon.last>.25 or np.linalg.norm(xyz-x[:3])>2 or xyz[2]-ground<MIN_HEIGHT_M):
                print(f'STOP {name} Z={xyz[2]-ground:.3f} m, distance={np.linalg.norm(xyz-x[:3]):.3f} m')
                raise RuntimeError(f'{name} abort {t:.3f} ref={x[:3]} odom={xyz}')
            rc_pub.publish(rc)
            future = t + ref.preview
            desired = x
            if ref.preview and following is not None:
                desired = fun(future) if future <= duration else following(future-duration)
            fill(cmd,desired)
            cmd.header.stamp = mon.get_clock().now().to_msg()
            cmd_pub.publish(cmd)
            ts = ref.time[0]+t*ref.scale if name=='csv' else t
            print(time.time(),name,ts,*x[:3],*xyz,ground,sep=',',file=log)
            if t >= duration:
                break
            deadline = max(deadline+.01, time.monotonic()+.001)
            while time.monotonic()<deadline:
                import rclpy
                rclpy.spin_once(mon,timeout_sec=max(0,deadline-time.monotonic()))
        print(name,duration,'end',pos()-x[:3],flush=True)
    segment('align',3.,blend(initial,hover,3.))
    segment('hover',3.,lambda t:hover,entry)
    if np.linalg.norm(pos()-hover[:3])>.35:
        raise RuntimeError('hover outside tolerance')
    segment('entry',ref.lead,entry,ref.at)
    segment('csv',ref.duration,ref.at,exit_path)
    segment('exit',ref.lead,exit_path,lambda t:stop)
    segment('hold',2.,lambda t:stop)
    log.close()
    rc.channels[5] = 1000
    return pos()
