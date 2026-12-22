"""Helpers for the digital twin (plain Python, no ROS).

- parse_status():   status text from the rover -> a dict
- format_status():  the opposite: builds a status line
- routine():        made-up rover movements for the fake rover
"""
import math

# A status line from the rover looks like this:
#   link=wifi pad=1 armed=1 acc=0 L=0.55 R=0.85 base=90.0 elbow=90.0 claw=150.0 ...
DECIMAL_FIELDS = ['L', 'R', 'base', 'elbow', 'claw']   # turn these into floats
WHOLE_FIELDS = ['pad', 'armed', 'acc', 'heap']         # turn these into ints


def parse_status(line):
    """Turn a status line into a dict, or return None if it isn't a status line."""
    if not line:
        return None

    out = {}
    for word in line.split():   # one word at a time, like "L=0.55"
        if '=' not in word:
            continue
        key, value = word.split('=', 1)   # "L=0.55" -> key "L", value "0.55"
        try:
            if key in DECIMAL_FIELDS:
                number = float(value)
                if math.isfinite(number):   # ignore "nan" and "inf"
                    out[key] = number
            elif key in WHOLE_FIELDS:
                out[key] = int(value)
            else:
                out[key] = value            # keep as text
        except ValueError:  # not a real number, skip it
            continue

    # a real status line always has all five of these
    for key in DECIMAL_FIELDS:
        if key not in out:
            return None
    return out

def format_status(link='wifi:192.168.4.1', pad=1, armed=0, acc=0, L=0.0, R=0.0,
                  base=90.0, elbow=90.0, claw=150.0, preset='none', heap=150000, reset='power-on'):
    """Build a status line exactly like the firmware does (used by the fake rover)."""
    return ('link=%s pad=%d armed=%d acc=%d L=%.2f R=%.2f '
            'base=%.1f elbow=%.1f claw=%.1f preset=%s heap=%d reset=%s'
            % (link, pad, armed, acc, L, R, base, elbow, claw, preset, heap, reset))


# ---- Fake rover routine ----
PERIOD_S = 24.0   # the routine repeats every 24 seconds


def routine(t):
    """Rover state at time t (seconds), as format_status() keyword arguments."""
    t = t % PERIOD_S
    s = dict(armed=1, acc=0, L=0.0, R=0.0, base=90.0, elbow=90.0, claw=150.0, preset='none')
    if t < 2:                     # sitting there, not armed
        s['armed'] = 0
    elif t < 8:                   # drive a gentle loop
        s['L'] = 0.55
        s['R'] = 0.85
    elif t < 11.2:                # base side to side (one joint at a time, like the firmware)
        s['base'] = 90 + 60 * math.sin(2 * math.pi * (t - 8) / 3.2)
    elif t < 14:                  # then the elbow up and down
        s['elbow'] = 90 + 40 * math.sin(2 * math.pi * (t - 11.2) / 2.8)
    elif t < 17:                  # claw closes, then opens
        u = (t - 14) / 3.0
        s['claw'] = 150 - 120 * math.sin(math.pi * u)
    elif t < 21:                  # accuracy mode: slow spin in place
        s['acc'] = 1
        s['L'] = -0.3
        s['R'] = 0.3
    else:                         # lift preset raises the elbow
        s['preset'] = 'lift'
        s['elbow'] = 90 + 30 * min((t - 21) / 1.5, 1.0)
    return s

# twin math, used by twin_bridge

class JointMapper:
    """Servo degrees from the rover -> URDF joint angles (radians) and jaw slide (metres)."""

    def __init__(self, base_zero_deg=90.0, base_sign=1.0, base_ratio=0.5,
                 elbow_zero_deg=90.0, elbow_sign=-1.0, elbow_ratio=0.5,
                 claw_open_deg=150.0, claw_closed_deg=30.0, jaw_open=0.018):
        self.base_zero_deg = base_zero_deg     # servo angle when the turntable faces forward
        self.base_sign = base_sign             # -1 flips the direction
        self.base_ratio = base_ratio           # 0.5 = 2:1 gears, joint turns half the servo angle
        self.elbow_zero_deg = elbow_zero_deg   # servo angle when the arm is level
        self.elbow_sign = elbow_sign           # -1: bigger servo angle lifts the arm
        self.elbow_ratio = elbow_ratio
        self.claw_open_deg = claw_open_deg     # same as the firmware's claw_open / claw_closed
        self.claw_closed_deg = claw_closed_deg
        self.jaw_open = jaw_open               # how far each jaw slides out when fully open

    def base(self, deg):
        return self.base_sign * self.base_ratio * math.radians(deg - self.base_zero_deg)

    def elbow(self, deg):
        return self.elbow_sign * self.elbow_ratio * math.radians(deg - self.elbow_zero_deg)

    def jaw(self, deg):
        # 0 = closed, 1 = open, then times jaw_open
        span = self.claw_open_deg - self.claw_closed_deg
        if abs(span) < 1e-6:
            return 0.0
        amount = (deg - self.claw_closed_deg) / span
        if amount < 0.0:
            amount = 0.0
        if amount > 1.0:
            amount = 1.0
        return amount * self.jaw_open


class OdomEstimator:
    """Guesses where the rover should be from its wheel commands (a "ghost", no encoders)."""

    def __init__(self, max_speed_mps=0.8, track_width_m=0.2458, turn_slip=0.7, deadband=0.05):
        self.max_speed_mps = max_speed_mps   # rover speed at full command
        self.track_width_m = track_width_m   # left to right wheel distance
        self.turn_slip = turn_slip           # skid steer turns slower than the wheels suggest
        self.deadband = deadband             # tiny commands don't move the rover
        self.reset()

    def reset(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def wheel_speed(self, cmd):
        # command -1..1 -> wheel speed in m/s
        if cmd > 1.0:
            cmd = 1.0
        if cmd < -1.0:
            cmd = -1.0
        if abs(cmd) < self.deadband:
            return 0.0
        return cmd * self.max_speed_mps

    def step(self, left_cmd, right_cmd, dt):
        vl = self.wheel_speed(left_cmd)
        vr = self.wheel_speed(right_cmd)
        v = (vl + vr) / 2                                       # forward speed
        w = (vr - vl) / self.track_width_m * self.turn_slip     # turning speed (rad/s)
        turn = w * dt                                           # how much we turn this step
        mid = self.yaw + turn / 2                               # heading halfway through the step
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw += turn
        # keep yaw in -pi..pi
        if self.yaw > math.pi:
            self.yaw -= 2 * math.pi
        if self.yaw < -math.pi:
            self.yaw += 2 * math.pi


class JointSmoother:
    """Glides shown joint angles toward the latest ones, so 10 Hz updates don't look jumpy."""

    def __init__(self, time_constant_s=0.08):
        self.tau = time_constant_s   # 0 = no smoothing
        self.values = None

    def step(self, targets, dt):
        if self.values is None or self.tau <= 0:
            self.values = list(targets)   # first time: jump straight there
            return list(self.values)
        blend = 1.0 - math.exp(-dt / self.tau)   # how much of the gap to close this step
        for i in range(len(targets)):
            gap = targets[i] - self.values[i]
            self.values[i] += blend * gap
        return list(self.values)


def yaw_to_quaternion(yaw):
    # rotation about z as (x, y, z, w)
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


# tuner, one line of the dump list

def parse_setting(line):
    # 'max_speed=1.000  [0.10..1.00]  Top speed' -> ('max_speed', 1.0, 0.1, 1.0, 'Top speed')
    if '=' not in line or '[' not in line:
        return None
    name, rest = line.strip().split('=', 1)
    parts = rest.split(None, 2)   # value, [lo..hi], help
    if len(parts) < 2:
        return None
    limits = parts[1].strip('[]').split('..')
    if len(limits) != 2:
        return None
    help_text = ''
    if len(parts) == 3:
        help_text = parts[2]
    try:
        return name, float(parts[0]), float(limits[0]), float(limits[1]), help_text
    except ValueError:
        return None
