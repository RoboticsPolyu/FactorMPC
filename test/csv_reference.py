"""Time-indexed ENU CSV reference. All offsets are fixed before playback."""
import csv
from pathlib import Path
import numpy as np

MIN_HEIGHT_M = 0.5  # relative to sampled takeoff ground during playback

class Reference:
    def __init__(self, path, scale=1., lead=2.5):
        self.path = Path(path)
        self.scale = float(scale)
        self.lead = float(lead)
        if not (0 < scale <= 1 and 2 <= lead <= 10):
            raise ValueError('Expected 0 < scale <= 1 and 2 <= lead <= 10')
        with self.path.open() as f:
            rows = list(csv.DictReader(f))
        fields = 't_s px py pz vx vy vz ax ay az jerkx jerky jerkz yaw'.split()
        a = np.array([[float(r[k]) for k in fields] for r in rows])
        if not np.isfinite(a).all() or not np.all(np.diff(a[:,0])>0):
            raise ValueError('Invalid CSV')
        self.quats = np.array([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
        norms = np.linalg.norm(self.quats, axis=1, keepdims=True)
        if not np.isfinite(norms).all() or np.any(norms < 1e-6):
            raise ValueError('Invalid trajectory quaternion')
        self.quats /= norms
        self.controls = None
        control_fields = ('thrust_per_mass', 'wx', 'wy', 'wz')
        # Time scaling changes the required thrust and rates. Native inputs
        # are valid only at the original playback speed.
        if scale == 1. and any(k in rows[0] for k in control_fields):
            if not all(k in rows[0] for k in control_fields):
                raise ValueError('Incomplete CSV reference control')
            self.controls = np.array([[float(r[k]) for k in control_fields] for r in rows])
            if not np.isfinite(self.controls).all() or np.any(self.controls[:, 0] < 0):
                raise ValueError('Invalid CSV reference control')
        self.time = a[:,0]
        self.duration = (self.time[-1]-self.time[0])/scale
        self.values = a[:,1:].copy()
        self.values[:,3:6] *= scale
        self.values[:,6:9] *= scale**2
        self.values[:,9:12] *= scale**3
        self.values[:,12] = np.unwrap(a[:,13])
        self.values = np.column_stack((self.values,np.gradient(self.values[:,12],self.time)*scale))
        self.low = int(a[:,3].argmin())
        self.h0, self.hlow = a[0,3], a[self.low,3]
        self.hover = 1+self.h0-self.hlow
        self.offset = np.zeros(3)

    def place(self, xy, ground):
        self.offset[:2] = np.asarray(xy)-self.values[0,:2]
        self.floor = ground+1.0
        self.offset[2] = self.floor-self.hlow

    def at(self, seconds):
        t = self.time[0] + seconds*self.scale
        i = np.clip(self.time.searchsorted(t),1,len(self.time)-1)
        s = min(1.,max(0.,(t-self.time[i-1])/(self.time[i]-self.time[i-1])))
        x = self.values[i-1]*(1-s)+self.values[i]*s
        x[:3] += self.offset
        # Shortest-arc SLERP in ROS xyzw order. q and -q represent the same attitude.
        q0, q1 = self.quats[i-1], self.quats[i]
        dot = q0 @ q1
        if dot < 0:
            q1, dot = -q1, -dot
        if dot > .9995:
            q = (1-s)*q0 + s*q1
        else:
            theta = np.arccos(dot)
            q = np.sin((1-s)*theta)*q0 + np.sin(s*theta)*q1
        parts = [x, q / np.linalg.norm(q)]
        if self.controls is not None:
            parts.append((1-s)*self.controls[i-1] + s*self.controls[i])
        return np.concatenate(parts)

    def transitions(self, hover):
        a = self.at(0)
        stationary = hover.copy()
        stationary[12] += 2*np.pi*round((a[12]-stationary[12])/(2*np.pi))
        leave, stop = self.exit_transition(hover)
        return blend(stationary, a, self.lead), leave, stop

    def exit_transition(self, hover):
        b = self.at(self.duration)
        stop = b[:14].copy()
        stop[:2] += b[3:5]*self.lead/2+b[6:8]*self.lead**2/12
        stop[2] = max(b[2],hover[2])
        stop[3:12] = 0
        stop[13] = 0
        # A descending endpoint may already be at the floor. Do not extend
        # its downward velocity into the post-CSV braking segment.
        brake = b.copy()
        if brake[5] < 0 or brake[8] < 0:
            brake[5] = brake[8] = 0.
        return blend(brake, stop, self.lead), stop

def blend(a,b,T):
    # Quintic with specified position, velocity and acceleration at both ends.
    c0,c1,c2 = a[:3],a[3:6]*T,a[6:9]*T*T/2
    c3,c4,c5 = np.linalg.solve([[1,1,1],[3,4,5],[6,12,20]],
        [b[:3]-c0-c1-c2,b[3:6]*T-c1-2*c2,b[6:9]*T*T-2*c2])
    def sample(t):
        u = np.clip(t/T,0.,1.)
        p = c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))))
        v = (c1+u*(2*c2+u*(3*c3+u*(4*c4+5*u*c5))))/T
        acc = (2*c2+u*(6*c3+u*(12*c4+20*u*c5)))/T**2
        j = (6*c3+u*(24*c4+60*u*c5))/T**3
        d = b[12]-a[12]
        yaw = a[12]+d*(3*u*u-2*u**3)+T*u*(1-u)*((1-u)*a[13]-u*b[13])
        rate = d*6*u*(1-u)/T+(1-4*u+3*u*u)*a[13]+(3*u*u-2*u)*b[13]
        return np.r_[p,v,acc,j,yaw,rate]
    return sample

def fill(cmd,x):
    for field,start in zip((cmd.position,cmd.velocity,cmd.acceleration,cmd.jerk),(0,3,6,9)):
        field.x,field.y,field.z = map(float,x[start:start+3])
    cmd.yaw,cmd.yaw_dot = map(float,x[12:14])
    # Synthetic alignment, braking and hold commands have no CSV attitude.
    cmd.has_orientation = len(x) >= 18
    q = cmd.orientation
    if cmd.has_orientation:
        q.x, q.y, q.z, q.w = map(float, x[14:18])
    else:
        q.x, q.y, q.z, q.w = 0., 0., 0., 1.
    cmd.has_control = len(x) == 22
    rates = cmd.body_rates
    if cmd.has_control:
        cmd.thrust_per_mass, rates.x, rates.y, rates.z = map(float, x[18:22])
    else:
        cmd.thrust_per_mass = rates.x = rates.y = rates.z = 0.
