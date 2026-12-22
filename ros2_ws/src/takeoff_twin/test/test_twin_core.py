"""Tests for the twin math, no ROS needed.

Run it with:  python3 -m pytest test/test_twin_core.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))   # so it runs without colcon

from takeoff_twin.twin_core import (  # noqa: E402
    format_status, JointMapper, JointSmoother, OdomEstimator, parse_setting, parse_status,
    routine, yaw_to_quaternion)


# status lines

def test_parse_real_status_line():
    line = ('link=wifi pad=1 armed=1 acc=0 L=0.55 R=-0.20 base=95.0 elbow=80.5 claw=150.0 '
            'preset=lift heap=201234 reset=power-on')
    s = parse_status(line)
    assert s['L'] == 0.55
    assert s['R'] == -0.2
    assert s['armed'] == 1
    assert s['heap'] == 201234
    assert s['preset'] == 'lift'


def test_parse_rejects_junk():
    assert parse_status('') is None
    assert parse_status('saved 41 settings to flash') is None
    assert parse_status('L=0.5 R=0.5') is None             # missing the arm fields
    assert parse_status('L=nan R=0 base=90 elbow=90 claw=30') is None


def test_format_then_parse_round_trip():
    s = parse_status(format_status(armed=1, L=0.3, R=-0.3, base=120.0))
    assert s['armed'] == 1
    assert s['L'] == 0.3
    assert s['base'] == 120.0


def test_routine_always_makes_valid_status():
    t = 0.0
    while t < 30.0:
        assert parse_status(format_status(**routine(t))) is not None
        t += 0.25


# servo degrees -> joints

def test_joint_mapper():
    m = JointMapper()
    assert m.base(90) == 0.0                                 # zero pose
    assert math.isclose(m.base(150), math.radians(30))       # 2:1 gears, half the angle
    assert math.isclose(m.elbow(120), -math.radians(15))     # sign -1
    assert m.jaw(30) == 0.0                                  # closed
    assert math.isclose(m.jaw(150), 0.018)                   # open
    assert math.isclose(m.jaw(90), 0.009)                    # half way
    assert m.jaw(200) == 0.018                               # clamped


# ghost pose

def test_odom_straight_line():
    o = OdomEstimator(max_speed_mps=0.8)
    for _ in range(100):
        o.step(1.0, 1.0, 0.01)                               # full speed for 1 s
    assert math.isclose(o.x, 0.8, abs_tol=1e-9)
    assert abs(o.y) < 1e-9
    assert o.yaw == 0.0


def test_odom_spin_in_place():
    o = OdomEstimator(max_speed_mps=0.8, track_width_m=0.25, turn_slip=1.0)
    o.step(-0.5, 0.5, 0.1)
    assert abs(o.x) < 1e-9
    assert math.isclose(o.yaw, 0.8 / 0.25 * 0.1)            # w = (vr - vl) / track


def test_odom_deadband_and_reset():
    o = OdomEstimator()
    o.step(0.02, 0.02, 1.0)                                  # too small to move
    assert o.x == 0.0
    o.step(1.0, 1.0, 1.0)
    o.reset()
    assert (o.x, o.y, o.yaw) == (0.0, 0.0, 0.0)


# smoothing + quaternion

def test_smoother_glides():
    sm = JointSmoother(0.1)
    assert sm.step([0.0], 0.01) == [0.0]                     # first call jumps
    value = sm.step([1.0], 0.1)[0]
    assert math.isclose(value, 1 - math.exp(-1))             # one time constant = 63%
    assert JointSmoother(0).step([5.0], 0.01) == [5.0]       # 0 = no smoothing


def test_yaw_to_quaternion():
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert (x, y) == (0.0, 0.0)
    assert math.isclose(z, math.sqrt(0.5))
    assert math.isclose(w, math.sqrt(0.5))


# tuner

def test_parse_setting():
    assert parse_setting('max_speed=1.000  [0.10..1.00]  Top speed') == (
        'max_speed', 1.0, 0.1, 1.0, 'Top speed')
    assert parse_setting('base_min=-10.000  [-90.00..0.00]  x')[2] == -90.0
    assert parse_setting('max_speed=0.800') is None          # a confirmation, not a list line
    assert parse_setting('end of list (41 settings)') is None
