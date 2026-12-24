import math
import os

import numpy as np
from PIL import Image
import pytest

from f1tenth_sym.engine.core import LidarParams, Simulator
from f1tenth_sym.engine.maps import list_maps, load_map

MAPS = os.path.join(os.path.dirname(__file__), '..', 'maps')
QUIET = LidarParams(noise_std=0.0)


@pytest.fixture
def room(tmp_path):
    """20 m x 10 m room with 0.5 m walls, lower left corner at (0, 0)."""
    img = np.full((200, 400), 255, np.uint8)
    img[:10], img[-10:], img[:, :10], img[:, -10:] = 0, 0, 0, 0
    Image.fromarray(img).save(tmp_path / 'room.png')
    (tmp_path / 'room.yaml').write_text(
        'image: room.png\nresolution: 0.05\norigin: [0, 0, 0]\nstart_pose: [5, 5, 0]\n')
    return load_map(str(tmp_path / 'room.yaml'))


def test_scan_measures_the_room(room):
    s = Simulator(room, lidar=QUIET)
    ahead = s.scans[0][540]
    assert ahead == pytest.approx(19.5 - 5.275, abs=0.06)
    left = s.scans[0][int(round((math.pi / 2 + 2.35619449) / QUIET.increment))]
    assert left == pytest.approx(4.5, abs=0.06)


def test_reaches_commanded_speed_and_turns_left(room):
    s = Simulator(room, lidar=QUIET)
    s.set_command(0, 2.0, 0.2)
    for _ in range(100):
        s.step()
    assert s.state[0, 3] == pytest.approx(2.0, abs=0.05)
    assert s.pose(0)[1] > 5.0 and s.pose(0)[2] > 0.3
    assert s.time == pytest.approx(1.0)


def test_wall_collision_stops_car_and_keeps_heading(room):
    s = Simulator(room, lidar=QUIET)
    s.place(0, (5.0, 8.0, math.pi / 2))
    s.set_command(0, 3.0, 0.0)
    for _ in range(200):
        s.step()
        if s.collision[0]:
            break
    assert s.collision[0]
    assert s.state[0, 3] == 0.0
    assert s.pose(0)[2] == pytest.approx(math.pi / 2, abs=1e-3)
    assert s.pose(0)[1] < 9.5


def test_lidar_sees_other_car_and_collides_with_it(room):
    s = Simulator(room, 2, lidar=QUIET)
    s.place(0, (5.0, 5.0, 0.0))
    s.place(1, (8.0, 5.0, 0.0))
    rear = 8.0 + (0.15875 - 0.17145) / 2 - 0.29
    assert s.scans[0][540] == pytest.approx(rear - 5.275, abs=0.01)
    s.set_command(0, 3.0, 0.0)
    for _ in range(200):
        s.step()
        if s.collision[0]:
            break
    assert s.collision[0] and s.pose(0)[0] < 8.0


def test_place_rejects_walls_and_outside(room):
    s = Simulator(room, lidar=QUIET)
    for pose in [(0.1, 5.0, 0.0), (-3.0, 5.0, 0.0), (100.0, 5.0, 0.0)]:
        with pytest.raises(ValueError):
            s.place(0, pose)
    assert s.pose(0) == (5.0, 5.0, 0.0)


@pytest.mark.parametrize('name', list_maps(MAPS))
def test_shipped_maps_start_clear(name):
    s = Simulator(load_map(os.path.join(MAPS, name + '.yaml')), 4)
    assert not s.collision.any()
    xy = [s.pose(i)[:2] for i in range(4)]
    assert min(math.dist(a, b) for i, a in enumerate(xy) for b in xy[:i]) >= 1.5
