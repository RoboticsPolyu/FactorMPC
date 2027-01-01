import os
import subprocess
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
    # Move the visual to the same ENU origin without blocking control updates.
    if (out / "default.sdf").exists():
        x, y = initial[:2]
        pose = f'name: "csv_reference", position: {{x: {x}, y: {y}, z: 0}}, orientation: {{w: 1}}'
        env = dict(os.environ, GZ_PARTITION="factor_s500_" + os.environ["IPN_SIM_PID"], GZ_IP="127.0.0.1")
        with (out / "reference_pose.log").open("w") as result:
            subprocess.Popen(["gz", "service", "-s", "/world/default/set_pose",
                              "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                              "--timeout", "3000", "--req", pose], env=env,
                             stdout=result, stderr=subprocess.STDOUT)
    exit_path, stop = ref.exit_transition(hover)
    # Preview the known command across segment boundaries. The clock,
    # safety checks, plotted reference and scoring remain at the current time.
    def segment(name,duration,fun):
        start = time.monotonic()
        deadline = start
        t = 0.0
        while True:
            x = fun(t)
            xyz = pos()
            if (proc.poll() is not None or mon.state.mode!='OFFBOARD' or
                time.monotonic()-mon.last>.25 or np.linalg.norm(xyz-x[:3])>2 or xyz[2]-ground<MIN_HEIGHT_M):
                print(f'STOP {name} Z={xyz[2]-ground:.3f} m, distance={np.linalg.norm(xyz-x[:3]):.3f} m')
                raise RuntimeError(f'{name} abort {t:.3f} ref={x[:3]} odom={xyz}')
            rc_pub.publish(rc)
            fill(cmd,x)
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
            t = min(time.monotonic()-start, duration)
        print(name,duration,'end',pos()-x[:3],flush=True)
    segment('align',3.,blend(initial,hover,3.))
    segment('hover',3.,lambda t:hover)
    if np.linalg.norm(pos()-hover[:3])>.35:
        raise RuntimeError('hover outside tolerance')
    segment('csv',ref.duration,ref.at)
    segment('exit',ref.lead,exit_path)
    segment('hold',2.,lambda t:stop)
    log.close()
    rc.channels[5] = 1000
    return pos()
