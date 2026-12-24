import math
import os

import numpy as np
from PIL import Image
import pytest

from f1tenth_sym.engine.core import LidarParams, Simulator
from f1tenth_sym.engine.dynamics import vehicle_dynamics_st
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


def drive(s, steps, speed, steer):
    for _ in range(steps):
        s.set_command(0, speed, steer)
        s.step()


def test_vehicle_model_matches_published_values():
    """Reference derivatives of the CommonRoad single-track model, as used by f1tenth_gym."""
    ft, lb = 0.3048, 4.4482216152605
    params = np.array([1.0489, 21.92 / 1.0489, 21.92 / 1.0489, ft * 3.793293, ft * 4.667707,
                       ft * 2.01355, lb / ft * 74.91452, lb * ft * 1321.416, -1.066, 1.066,
                       -0.4, 0.4, 7.319, 11.5, -13.6, 50.8, 0.0, 0.0])
    x = np.array([2.0233348142065677, 0.0041907137716636, 0.0197545248559617, 15.7216236334290116,
                  0.0025857914776859, 0.0529001056654038, 0.0033012170610298])
    expected = [15.7213512030862397, 0.0925527979719355, 0.15, 5.3536773276413925,
                0.0529001056654038, 0.6435589397748606, 0.0313297971641291]
    got = vehicle_dynamics_st(x, np.array([0.15, 0.63 * 9.81]), params)
    assert got == pytest.approx(expected, abs=1e-9)


def test_steering_settles_on_the_command_and_respects_the_limit(room):
    s = Simulator(room, lidar=QUIET)
    seen = []
    for _ in range(50):
        drive(s, 1, 1.0, 0.1)
        seen.append(s.state[0, 2])
    assert seen[3:] == pytest.approx([0.1] * 47, abs=1e-12)  # 3.2 rad/s: 0.1 rad in 4 steps
    drive(s, 50, 1.0, 9.0)
    assert s.state[0, 2] == s.vehicle.s_max


def test_straight_command_drives_straight(room):
    s = Simulator(room, lidar=QUIET)
    drive(s, 200, 4.0, 0.0)
    assert s.pose(0)[1] == 5.0 and s.pose(0)[2] == 0.0


def test_low_speed_turn_has_the_radius_of_the_steering_angle(room):
    s = Simulator(room, lidar=QUIET)
    drive(s, 100, 0.4, 0.3)
    v = s.vehicle
    assert s.state[0, 5] / s.state[0, 3] == pytest.approx(
        math.tan(0.3) * math.cos(s.state[0, 6]) / (v.lf + v.lr), rel=1e-6)


def test_stopped_car_reports_no_motion(room):
    s = Simulator(room, lidar=QUIET)
    drive(s, 50, 3.0, 0.3)
    drive(s, 300, 0.0, 0.3)
    assert s.state[0, 3] == pytest.approx(0.0, abs=1e-9)
    assert s.state[0, 5] == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize('speed, bumper', [(3.0, 19.5), (-3.0, 0.5)])
def test_no_way_through_a_wall_forwards_or_backwards(room, speed, bumper):
    s = Simulator(room, lidar=QUIET)
    s.place(0, (17.0 if speed > 0 else 3.0, 5.0, 0.0))
    drive(s, 1000, speed, 0.0)
    ends = [p[0] for p in s._body(s.pose(0))]
    assert (max(ends) if speed > 0 else min(ends)) == pytest.approx(bumper, abs=0.005)
    assert s.collision[0]
    drive(s, 100, -speed, 0.0)  # and it can leave again
    assert not s.collision[0] and s.state[0, 3] * speed < 0


def test_side_of_the_car_cannot_cut_a_corner(tmp_path):
    """The LiDAR looks forwards and misses the rear half of the car; collisions must not."""
    img = np.full((200, 200), 255, np.uint8)
    img[100:, 100:] = 0  # lower right quarter: x > 5, y < 5
    Image.fromarray(img).save(tmp_path / 'c.png')
    (tmp_path / 'c.yaml').write_text(
        'image: c.png\nresolution: 0.05\norigin: [0, 0, 0]\nstart_pose: [4.75, 3, 1.5708]\n')
    s = Simulator(load_map(str(tmp_path / 'c.yaml')), lidar=QUIET)
    for _ in range(300):
        drive(s, 1, 1.0, 0.0 if s.pose(0)[1] < 4.7 else -0.4)
        assert not s._in_wall(s._body(s.pose(0)))
        if s.collision[0]:
            break
    assert s.collision[0]


def test_beams_never_cross_a_thin_diagonal_wall(tmp_path):
    img = np.full((400, 400), 255, np.uint8)
    for i in range(400):
        img[i, max(0, i - 1):i + 1] = 0
    Image.fromarray(img).save(tmp_path / 'd.png')
    (tmp_path / 'd.yaml').write_text(
        'image: d.png\nresolution: 0.05\norigin: [0, 0, 0]\nstart_pose: [15, 15, 0]\n')
    s = Simulator(load_map(str(tmp_path / 'd.yaml')), lidar=QUIET)
    for yaw in np.linspace(-3, 3, 40):
        s.place(0, (14.0, 14.0, yaw))
        x, y, a = s.lidar_pose(0)
        r, b = s.scans[0], a + s._angles
        # the wall runs along x + y = 20; every hit is on it, every other beam leaves the map
        hit = r < 30.0
        gap = (x + r * np.cos(b) + y + r * np.sin(b) - 20.0)[hit] / math.sqrt(2)
        assert hit.any() and np.abs(gap).max() < 0.08
        towards = -(np.cos(b) + np.sin(b)) / math.sqrt(2)
        reach = (x + y - 20.0) / math.sqrt(2) / np.maximum(towards, 1e-9)
        ex, ey = x + reach * np.cos(b), y + reach * np.sin(b)
        inside = (towards > 0) & (ex > 0.2) & (ex < 19.8) & (ey > 0.2) & (ey < 19.8)
        assert hit[inside].all()


def test_place_and_reset_never_overlap(room):
    s = Simulator(room, 2, lidar=QUIET)
    with pytest.raises(ValueError, match='free space'):
        s.place(0, (0.6, 5.0, math.pi / 2))  # centre free, side in the wall
    s.place(0, (10.0, 5.0, 0.0))
    with pytest.raises(ValueError, match='a car is there'):
        s.place(1, (10.3, 5.0, 0.0))
    s.reset([(5.0, 5.0, 0.0), (5.1, 5.0, 0.0)])
    assert s.pose(0) == (5.0, 5.0, 0.0) and not s.collision.any()


def test_walls_are_the_occupied_cells_of_the_map():
    for name in list_maps(MAPS):
        g = load_map(os.path.join(MAPS, name + '.yaml'))
        assert ((g.distance == 0) == (g.occupancy == 100)).all()


def test_box_is_seen_and_stops_the_car(room):
    s = Simulator(room, lidar=QUIET)
    s.add_obstacle('a', (8.0, 5.0, 0.0), 0.4, 0.4)
    assert s.scans[0][540] == pytest.approx(7.8 - 5.275, abs=0.01)
    s.set_command(0, 3.0, 0.0)
    for _ in range(200):
        s.step()
    assert s.collision[0]
    front = s.pose(0)[0] + s._body_dx + s.vehicle.length / 2
    assert front == pytest.approx(7.8, abs=0.01)
    s.reset([(8.0, 5.0, 0.0)])  # the box stands there now
    assert not s.collision[0]


def test_box_behind_the_car_across_the_wrap(room):
    s = Simulator(room, lidar=QUIET)
    # From the left to straight behind: its corners are on both sides of +-180 degrees.
    s.add_obstacle('a', (4.2, 5.5, 0.0), 0.6, 1.4)
    exact = (5.0 + 0.275 - 4.5) / math.cos(math.pi - 2.35619449)
    assert s.scans[0][-1] == pytest.approx(exact, abs=0.01)
    assert s.scans[0][0] > 5.0


def test_cars_are_added_and_removed(room):
    s = Simulator(room, lidar=QUIET)
    pose = s.add_car()
    assert s.num_cars == 2 and s.scans.shape[0] == 2 and s.pose(1) == pose
    s.step()
    s.keep_cars(1)
    s.step()
    assert s.num_cars == 1 and s.state.shape[0] == 1
