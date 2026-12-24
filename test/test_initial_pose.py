import math
import sys

import numpy as np
import pytest

pytest.importorskip('rclpy')

from f1tenth_sym import cartographer, convert as cv  # noqa: E402
from f1tenth_sym.cartographer import Cartographer, running_config, tracking_frame  # noqa: E402
from f1tenth_sym.scan_match import refine  # noqa: E402

RES = 0.05
ORIGIN = (-1.0, -2.0, 0.3)


def room():
    """An L-shaped room, so that only one pose fits."""
    w = np.zeros((160, 240), dtype=bool)
    w[20, 20:220] = w[20:140, 20] = w[140, 20:121] = w[80:141, 120] = w[80, 120:220] = True
    w[20:81, 219] = True
    return w


def scan_at(walls, pose, n=360):
    lx, ly, lyaw = cv.compose(cv.inverse(ORIGIN), pose)
    out = []
    for a in np.linspace(-2.3, 2.3, n):
        r = 0.0
        while not walls[int((ly + r * math.sin(lyaw + a)) / RES),
                        int((lx + r * math.cos(lyaw + a)) / RES)]:
            r += 0.01
        out.append(r)
    return np.array(out), -2.3, 4.6 / (n - 1)


def test_a_rough_click_becomes_exact():
    walls = room()
    true = cv.compose(ORIGIN, (4.0, 3.0, 0.4))
    r, start, step = scan_at(walls, true)
    r[:30] = np.nan  # no return
    x, y, yaw = refine((true[0] + 0.3, true[1] - 0.25, true[2] + 0.2), r, start, step,
                       walls, RES, ORIGIN)
    assert math.hypot(x - true[0], y - true[1]) < 0.06
    assert abs(yaw - true[2]) < 0.02


def test_nothing_is_made_up_where_the_scan_does_not_fit():
    walls = room()
    r, start, step = scan_at(walls, cv.compose(ORIGIN, (4.0, 3.0, 0.4)))
    far = cv.compose(ORIGIN, (30.0, 30.0, 0.0))
    assert refine(far, r, start, step, walls, RES, ORIGIN) is None
    assert refine(far, np.full(360, np.nan), start, step, walls, RES, ORIGIN) is None


def test_reads_the_tracking_frame(tmp_path):
    f = tmp_path / 'car.lua'
    f.write_text('options = {\n  -- tracking_frame = "old",\n  tracking_frame = "imu_link",\n}\n')
    assert tracking_frame(str(f)) == 'imu_link'
    assert tracking_frame(str(tmp_path / 'none.lua')) is None


class Future:

    def __init__(self, value):
        self.value = value

    def done(self):
        return self.value is not None

    def result(self):
        return self.value


@pytest.mark.skipif('cartographer_ros_msgs' not in sys.modules, reason='needs Cartographer')
def test_ends_the_trajectory_only_after_everything_was_found():
    from cartographer_ros_msgs import srv
    from geometry_msgs.msg import PoseStamped

    calls = []

    def reply(request):
        calls.append(request)
        if isinstance(request, srv.GetTrajectoryStates.Request):
            r = srv.GetTrajectoryStates.Response()
            r.trajectory_states.trajectory_id = [0, 1, 2]
            r.trajectory_states.trajectory_state = bytes([2, 1, 0])  # frozen, finished, active
        elif isinstance(request, srv.TrajectoryQuery.Request):
            r = srv.TrajectoryQuery.Response()
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = 1.0, 2.0
            p.pose.orientation.z = p.pose.orientation.w = math.sqrt(0.5)
            r.trajectory = [p] if has_map else []
        elif isinstance(request, srv.FinishTrajectory.Request):
            r = srv.FinishTrajectory.Response()
        else:
            r = srv.StartTrajectory.Response()
        return Future(r)

    class Client:

        def __init__(self, name):
            self.srv_name = name
            self.call_async = reply

    class Node:
        where = type('W', (), {'frames': type('F', (), {'on_car': lambda self, f: None})()})()

        def get_service_names_and_types(self):
            return [('/car/' + k, [f'cartographer_ros_msgs/srv/{k}']) for k in (
                'StartTrajectory', 'FinishTrajectory', 'GetTrajectoryStates', 'TrajectoryQuery')]

        def create_client(self, kind, name):
            return Client(name)

        def get_logger(self):
            return type('L', (), {'info': lambda self, text: None})()

    has_map = False
    c = Cartographer(Node(), '/etc/car/loc.lua')
    c.set_pose((1.0, 5.0, math.pi))
    with pytest.raises(ValueError):
        for _ in range(9):
            c.poll()
    assert not any(isinstance(r, srv.FinishTrajectory.Request) for r in calls)

    has_map = True
    calls.clear()
    c.set_pose((1.0, 5.0, math.pi))
    with pytest.raises(ValueError):
        c.set_pose((0.0, 0.0, 0.0))  # still busy
    for _ in range(9):
        c.poll()
    assert calls[2].trajectory_id == 2
    start = calls[3]
    assert (start.configuration_directory, start.configuration_basename) == ('/etc/car', 'loc.lua')
    assert start.use_initial_pose and start.relative_to_trajectory_id == 0
    p = start.initial_pose  # 3 m ahead of where the map began, turned left by 90 degrees
    assert (p.position.x, p.position.y) == (pytest.approx(3.0), pytest.approx(0.0))
    assert cv.yaw_of(p.orientation) == pytest.approx(math.pi / 2)


def test_finds_the_config_of_a_cartographer_on_this_computer(monkeypatch, tmp_path):
    files = []
    monkeypatch.setattr(cartographer.glob, 'glob', lambda pattern: files)
    assert running_config() == ''
    for i, args in enumerate((
            ['/bin/cartographer_node', '-configuration_directory', '/a', '-configuration_basename',
             'b.lua', '--ros-args'],
            ['/bin/cartographer_node', '--configuration_directory=/a',
             '--configuration_basename=b.lua'],
            ['/bin/grep', '-configuration_directory', '/c', '-configuration_basename', 'd.lua'],
            ['/bin/cartographer_node', '-configuration_directory', '/c', '-configuration_basename',
             'd.lua'])):
        (tmp_path / str(i)).write_text('\0'.join(args) + '\0')
        files.append(str(tmp_path / str(i)))
        # Two different ones: it cannot know which is meant.
        assert running_config() == ('/a/b.lua' if i < 3 else '')


def test_needs_the_config_when_cartographer_runs_elsewhere(monkeypatch):
    pytest.importorskip('cartographer_ros_msgs')
    monkeypatch.setattr(cartographer, 'running_config', lambda: '')
    with pytest.raises(ValueError, match='cartographer_config'):
        Cartographer(None).set_pose((0.0, 0.0, 0.0))
