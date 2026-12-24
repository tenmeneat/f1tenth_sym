import math

import pytest

from f1tenth_web_bridge.laps import LapTimer


def circle(timer, laps, period=10.0, radius=5.0, t0=0.0, dt=0.01):
    """Drive counter-clockwise from (radius, 0); returns the final time."""
    n = int(round(laps * period / dt))
    for i in range(n + 1):
        a = 2 * math.pi * i * dt / period
        timer.update(t0 + i * dt, radius * math.cos(a), radius * math.sin(a))
    return t0 + n * dt


def make():
    t = LapTimer()
    t.set_line((5.0, 0.0, math.pi / 2))
    return t


def test_counts_laps_with_interpolated_time():
    t = make()
    circle(t, 2.5)
    assert [lap['n'] for lap in t.laps] == [1, 2]
    assert [lap['time'] for lap in t.laps] == pytest.approx([10.0, 10.0], abs=0.002)
    assert t.current == pytest.approx(5.0, abs=0.02)


def test_pause_is_not_counted():
    t = make()
    end = circle(t, 0.5)
    for i in range(1, 501):  # second half, resumed 60 s later
        a = math.pi + math.pi * i / 499
        t.update(end + 60 + i * 0.01, 5 * math.cos(a), 5 * math.sin(a))
    assert t.laps[0]['time'] == pytest.approx(10.0, abs=0.05)


def test_teleport_drops_lap_in_progress():
    t = make()
    circle(t, 0.5)
    assert t.current is not None
    t.update(5.02, 5.0, -0.5)
    assert t.current is None
    t.update(5.03, 5.0, 0.1)  # crosses: a new lap starts, none is completed
    assert t.laps == [] and t.current is not None


def test_reverse_and_far_crossings_ignored():
    t = make()
    for i, y in enumerate([0.2, 0.1, -0.1, -0.2]):
        t.update(i * 0.01, 5.0, y)
    assert t.current is None
    t.abort()
    for i, y in enumerate([-0.1, 0.1]):
        t.update(1 + i * 0.01, -5.0, y)
    assert t.current is None


def test_wobble_on_the_line_is_not_a_lap():
    t = make()
    for i in range(100):
        t.update(i * 0.01, 5.0, 0.05 * (-1) ** i)
    assert t.laps == []


def test_collision_is_counted_once_per_contact():
    t = make()
    circle(t, 0.2)
    assert t.hit(1.0, 2.0)
    assert not t.hit(1.0, 2.0)
    circle(t, 0.3, t0=2.01)
    assert t.hit(3.0, 4.0)
    assert t.collisions == [[1.0, 2.0], [3.0, 4.0]]
