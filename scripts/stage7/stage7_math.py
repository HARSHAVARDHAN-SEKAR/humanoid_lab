"""Pure math helpers for the experimental Stage 7 controller. No ROS or MuJoCo."""
from __future__ import annotations
import math


def clamp(x, low, high):
    if not math.isfinite(x) or low > high:
        raise ValueError('Invalid clamp argument')
    return max(low, min(high, x))


def smoothstep(t):
    """Quintic minimum jerk: zero end velocity and acceleration."""
    s = clamp(float(t), 0.0, 1.0)
    return 10*s**3-15*s**4+6*s**5


def rate_limit(previous, desired, rate, dt):
    if rate <= 0 or dt <= 0:
        raise ValueError('Rate and dt must be positive')
    return float(previous + clamp(desired-previous, -rate*dt, rate*dt))


def polygon_metrics(points, com_xy):
    """2D convex-hull area / signed projected-CoM margin; not a stability proof."""
    coords = sorted({(round(float(p[0]), 7), round(float(p[1]), 7)) for p in points})
    if len(coords) < 3:
        return dict(valid=False, area_m2=0.0, margin_m=None, hull=[])
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower=[]; upper=[]
    for point in coords:
        while len(lower)>=2 and cross(lower[-2],lower[-1],point)<=0: lower.pop()
        lower.append(point)
    for point in reversed(coords):
        while len(upper)>=2 and cross(upper[-2],upper[-1],point)<=0: upper.pop()
        upper.append(point)
    hull=lower[:-1]+upper[:-1]
    if len(hull)<3:
        return dict(valid=False, area_m2=0.0, margin_m=None, hull=hull)
    area=abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(hull,hull[1:]+hull[:1])))/2
    if area <= 1e-7:
        return dict(valid=False, area_m2=area, margin_m=None, hull=hull)
    x,y=map(float,com_xy)
    margins=[]
    for a,b in zip(hull,hull[1:]+hull[:1]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=math.hypot(dx,dy)
        if length>1e-10: margins.append((dx*(y-a[1])-dy*(x-a[0]))/length)
    return dict(valid=True, area_m2=float(area), margin_m=float(min(margins)), hull=hull)


def weighted_cop(contacts):
    """Flat-floor discrete CoP using loaded contact x/y and positive normal."""
    fs=[(c['xyz'][0],c['xyz'][1],c['normal_n']) for c in contacts if c['normal_n']>0]
    total=sum(v[2] for v in fs)
    if total <= 1e-9: return (float('nan'),float('nan'))
    return (sum(x*f for x,y,f in fs)/total, sum(y*f for x,y,f in fs)/total)


def l2_damped_ik(jacobian_2xn, cart_error_2, damping=0.035):
    """Damped least squares for a 2xN Jacobian; NumPy imported lazily."""
    import numpy as np
    j=np.asarray(jacobian_2xn,dtype=float)
    err=np.asarray(cart_error_2,dtype=float)
    if j.ndim!=2 or j.shape[0]!=2 or err.shape!=(2,) or damping<=0:
        raise ValueError('Expected 2xN Jacobian, 2-vector error, positive damping')
    return j.T@np.linalg.solve(j@j.T+(damping**2)*np.eye(2),err)


from dataclasses import dataclass


@dataclass
class LateralRollPI:
    """Bounded lateral CoM PID-like position/velocity feedback.

    Combines proportional CoM error, measured CoM velocity damping and
    conditional integration to remove static CoM tracking error. It commands
    a roll REFERENCE (radians), not actuator torque or guaranteed foot load.
    """
    kp: float = 2.7
    kd: float = 0.42
    ki: float = 2.2
    max_roll: float = 0.20
    max_rate: float = 1.0
    max_integral_term: float = 0.13
    integral: float = 0.0
    output: float = 0.0
    last_desired: float = 0.0
    last_error: float = 0.0
    last_integral_term: float = 0.0
    saturated: bool = False

    def update(self, target_y, com_y, com_vy, dt):
        vals = (target_y, com_y, com_vy, dt)
        if not all(math.isfinite(v) for v in vals) or dt <= 0:
            raise ValueError('Invalid/nonfinite lateral controller input')
        if self.ki < 0 or self.kp < 0 or self.kd < 0 or self.max_roll <= 0 or self.max_rate <= 0 or self.max_integral_term < 0:
            raise ValueError('Invalid lateral controller gains or limits')

        error = float(target_y - com_y)
        candidate = self.integral + error*dt
        if self.ki > 0:
            bound = self.max_integral_term/self.ki
            candidate = clamp(candidate, -bound, bound)
        else:
            candidate = 0.0
        pd = self.kp*error-self.kd*com_vy
        proposed = pd+self.ki*candidate
        # Conditional integration prevents integral windup if the command
        # is already pointing beyond the available roll-position authority.
        if not ((proposed > self.max_roll and error > 0) or
                (proposed < -self.max_roll and error < 0)):
            self.integral = candidate
        raw = pd+self.ki*self.integral
        self.last_desired = clamp(raw, -self.max_roll, self.max_roll)
        self.output = rate_limit(self.output, self.last_desired, self.max_rate, dt)
        self.saturated = abs(raw) > self.max_roll + 1e-9
        self.last_error = error
        self.last_integral_term = self.ki*self.integral
        return float(self.output)
