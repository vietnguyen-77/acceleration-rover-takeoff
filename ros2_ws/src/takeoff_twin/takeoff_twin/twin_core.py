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