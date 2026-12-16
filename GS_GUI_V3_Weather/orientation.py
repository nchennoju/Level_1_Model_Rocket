"""Causal display orientation. Angles are roll, nose-up pitch, clockwise yaw."""

import math
from math import sin, cos, atan2, degrees


def quaternion(angles):
    r, p, y = (math.radians(v)/2 for v in angles)
    cr, sr, cp, sp, cy, sy = cos(r), sin(r), cos(p), -sin(p), cos(y), -sin(y)
    return (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)


def euler(q, previous):
    w, x, y, z = q
    s = max(-1., min(1., 2*(x*z - w*y)))
    pitch = degrees(math.asin(s))
    if abs(s) > 1 - 1e-12:
        yaw = previous[2]
        roll = 2*degrees(atan2(x, w)) + s*yaw
    else:
        roll = degrees(atan2(2*(w*x + y*z), 1-2*(x*x+y*y)))
        yaw = -degrees(atan2(2*(w*z + x*y), 1-2*(y*y+z*z)))
    # Use the nearby equivalent Euler branch when the nose crosses vertical.
    def near(a, b):
        return b + (a-b+180) % 360 - 180
    choices = [(roll, pitch, yaw), (roll+180, 180-pitch, yaw+180)]
    angles = min((tuple(map(near, c, previous)) for c in choices),
                 key=lambda a: math.dist(a, previous))
    return ((angles[0]+180) % 360 - 180, (angles[1]+180) % 360 - 180, angles[2] % 360)


def slerp(q, target, gain):
    dot = sum(a*b for a,b in zip(q, target))
    if dot < 0:
        target = tuple(-v for v in target)
    angle = math.acos(min(1., abs(dot)))
    a, b = (sin((1-gain)*angle), sin(gain*angle)) if angle > 1e-6 else (1-gain, gain)
    mixed = tuple(a*x + b*y for x,y in zip(q, target))
    norm = math.hypot(*mixed)
    return tuple(v/norm for v in mixed)


class Orientation:
    def __init__(self, mode):
        self.mode = mode
        self.time = None
        self.source = None

    def step(self, time, angles, source):
        dt = time - self.time if self.time is not None else 0
        q = quaternion(angles)
        if not self.mode or dt <= 0 or dt > 2 or source != self.source:
            self.q, self.angles, self.variance = q, angles, 1.
        else:
            if self.mode == 1:
                gain = -math.expm1(-dt / .32)
            else:
                # Isotropic random-walk Kalman model in local rotation space.
                # Unit observation variance. SLERP applies the gain to the
                # shortest rotation vector without subtracting Euler angles.
                predicted = self.variance + 1.2*dt
                gain = predicted/(predicted+1)
                self.variance = (1-gain)*predicted
            self.q = slerp(self.q, q, gain)
            self.angles = euler(self.q, self.angles)
        self.time, self.source = time, source
        return self.angles


def path_angles(x, y, z):
    return (0, degrees(atan2(z, math.hypot(x, y))), degrees(atan2(x, y)))


def swing(t):
    u = min(1., max(0., t/.43))
    return (15*sin(1.3*t), 90-(9+5*math.exp(-t/3))*sin(1.7*t)*u*u*(3-2*u),
            85+18*sin(.65*t))
