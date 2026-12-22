"""Tests for WebLink against fake_web_rover on localhost (real HTTP, no ROS).

Run it with:  python3 -m pytest test/test_web_link.py
"""
from http.server import HTTPServer
import os
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))   # so it runs without colcon

from takeoff_twin.fake_web_rover import Handler  # noqa: E402
from takeoff_twin.twin_core import parse_setting, parse_status  # noqa: E402
from takeoff_twin.web_link import WebLink  # noqa: E402


@pytest.fixture(scope='module')
def rover_url():
    # start the fake rover in the background, port 0 = any free port
    server = HTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield 'http://127.0.0.1:%d' % server.server_port
    server.shutdown()


def test_status_follows_max_speed(rover_url):
    link = WebLink(rover_url)
    link.command('max_speed=0.6')
    s = parse_status(link.status())
    assert s['armed'] == 1
    assert s['L'] == 0.6             # fake rover drives at max_speed
    assert s['R'] == 0.54            # right side at 90%
    assert s['elbow'] == 120.0


def test_set_a_setting(rover_url):
    link = WebLink(rover_url)
    assert link.command('max_speed=0.5') == ['max_speed=0.500']
    assert link.command('max_speed') == ['max_speed=0.500']
    assert link.command('nope=1')[0].startswith('unknown setting')


def test_dump_lines_work_in_the_tuner(rover_url):
    lines = WebLink(rover_url).command('dump')
    assert len(lines) == 3
    for line in lines:
        assert parse_setting(line) is not None   # every line becomes a slider


def test_no_rover_raises():
    with pytest.raises(OSError):
        WebLink('http://127.0.0.1:9', timeout=0.3).status()
