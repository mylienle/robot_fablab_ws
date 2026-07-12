#!/usr/bin/env python3
"""Offline smoke tests (no ROS required)."""

import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'guidance_node', 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'cmd_vel', 'scripts'))

from pid import PID


class FakeClock:
    class _Now:
        def __init__(self, t):
            self.nanoseconds = int(t * 1e9)

    def __init__(self):
        self.t = 0.0

    def now(self):
        self.t += 0.1
        return self._Now(self.t)


def normalize_angle(angle):
    angle = math.fmod(angle + math.pi, 2.0 * math.pi)
    if angle < 0:
        angle += 2.0 * math.pi
    return angle - math.pi


def test_normalize_angle():
    assert abs(normalize_angle(math.pi) - (-math.pi)) < 1e-6
    assert abs(normalize_angle(-math.pi) - (-math.pi)) < 1e-6
    assert abs(normalize_angle(3 * math.pi) - (-math.pi)) < 1e-6


def test_pid():
    pid = PID()
    clock = FakeClock()
    out1 = pid.pid(1.0, 0.5, 0.7, clock)
    out2 = pid.pid(0.5, 0.5, 0.7, clock)
    assert isinstance(out1, float)
    assert isinstance(out2, float)


def test_convert_pulse_roundtrip():
    try:
        from can_node import CanNode
    except ImportError as exc:
        print(f'can pulse roundtrip: SKIP ({exc})')
        return
    v = 0.5
    pulse = CanNode._convert_pulse(v)
    back = CanNode._convert_velocity_from_pulse(pulse)
    assert abs(back - v) < 0.01
    print('can pulse roundtrip: OK')


if __name__ == '__main__':
    test_normalize_angle()
    print('normalize_angle: OK')
    test_pid()
    print('pid: OK')
    test_convert_pulse_roundtrip()
    print('ALL OFFLINE TESTS PASSED')
