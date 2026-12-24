"""The simulator: cars, LiDAR and collisions on a map. No ROS and no web imports.

The vehicle model is the one of f1tenth_gym (single-track, RK4). What the gym only
approximates is exact here, so that odd driving is never caused by the simulator: steering
settles on the command, beams hit the first wall cell, and collisions use the outline of the
body on all sides. A collision stops the car where it touches; it can always back out.
"""
from dataclasses import dataclass, fields
import math

import numpy as np

from .dynamics import step_car
from .lidar import bodies_overlap, get_scan, get_vertices, ray_cast, touches_wall

COLLISION_GAP = 0.005  # closer than this counts as touching


@dataclass(frozen=True)
class VehicleParams:
    """F1TENTH car. The first 18 fields are in the order the dynamics model indexes them."""

    mu: float = 1.0489
    C_Sf: float = 4.718
    C_Sr: float = 5.4562
    lf: float = 0.15875
    lr: float = 0.17145
    h: float = 0.074
    m: float = 3.74
    I: float = 0.04712  # noqa: E741
    s_min: float = -0.4189
    s_max: float = 0.4189
    sv_min: float = -3.2
    sv_max: float = 3.2
    v_switch: float = 7.319
    a_max: float = 9.51
    v_min: float = -5.0
    v_max: float = 20.0
    width: float = 0.31
    length: float = 0.58

    def array(self):
        return np.array([getattr(self, f.name) for f in fields(self)], dtype=np.float64)


@dataclass(frozen=True)
class LidarParams:
    num_beams: int = 1080
    angle_min: float = -2.35619449
    angle_max: float = 2.35619449
    range_min: float = 0.0
    range_max: float = 30.0
    noise_std: float = 0.01
    mount: tuple = (0.275, 0.0, 0.0)  # x, y, yaw from base_link

    def __post_init__(self):
        if self.num_beams < 2:
            raise ValueError('lidar: num_beams must be at least 2')
        if not -math.pi <= self.angle_min < self.angle_max <= math.pi:
            raise ValueError('lidar: need -pi <= angle_min < angle_max <= pi (radians)')
        if not 0 <= self.range_min < self.range_max:
            raise ValueError('lidar: need 0 <= range_min < range_max')

    @property
    def increment(self):
        return (self.angle_max - self.angle_min) / (self.num_beams - 1)


class Simulator:

    def __init__(self, grid, num_cars=1, vehicle=VehicleParams(), lidar=LidarParams(),
                 dt=0.01, seed=12345):
        if num_cars < 1:
            raise ValueError('num_cars must be at least 1')
        self.vehicle = vehicle
        self.lidar = lidar
        self.dt = dt
        self.time = 0.0
        self.num_cars = num_cars
        self._params = vehicle.array()
        self._rng = np.random.default_rng(seed)

        self._angles = lidar.angle_min + np.arange(lidar.num_beams) * lidar.increment
        # The state sits at the centre of gravity; the body is centred between the axles.
        self._body_dx = (vehicle.lf + vehicle.lr) / 2 - vehicle.lr

        self.state = np.zeros((num_cars, 7))  # x, y, steer, v, yaw, yaw rate, slip angle
        self.command = np.zeros((num_cars, 2))  # steer, speed
        self.collision = np.zeros(num_cars, dtype=bool)
        self.scans = np.zeros((num_cars, lidar.num_beams))
        self.obstacles = {}  # id -> corners
        self.set_map(grid)

    # ---- setup ----------------------------------------------------------

    def set_map(self, grid):
        """Switch the map, remove the obstacles and put every car on a start position."""
        self.obstacles = {}
        starts = []
        x, y, yaw = grid.start or (*grid.spawn_near(0.0, 0.0), None)
        for i in range(self.num_cars):
            if i:
                x, y = grid.spawn_near(starts[0][0], starts[0][1], [p[:2] for p in starts])
            heading = self._open_heading(grid, x, y, starts[0][2] if i else yaw)
            starts.append((x, y, heading if i or yaw is None else yaw))
        self.grid = grid
        self.starts = starts
        for i, pose in enumerate(starts):
            self._put(i, pose)
        self._sense()

    def _open_heading(self, grid, x, y, near):
        """Direction of the longest free path, within 90 degrees of `near` if given."""
        angles = np.linspace(-np.pi, np.pi, 72, endpoint=False)
        ranges = self._scan(grid, (x, y, 0.0), angles)
        if near is not None:
            diff = (angles - near + np.pi) % (2 * np.pi) - np.pi
            ranges = np.where(np.abs(diff) <= np.pi / 2, ranges, -1.0)
        return float(angles[np.argmax(ranges)])

    def place(self, car, pose):
        """Put one car at pose, standing still. Raises ValueError if it does not fit there."""
        body = self._body(pose)
        if self.grid.clearance(pose[0], pose[1]) <= 0.0 or self._in_wall(body):
            raise ValueError('that position is not on free space')
        if self._in_car(car, body):
            raise ValueError('a car is there')
        if self._in_obstacle(body):
            raise ValueError('an obstacle is there')
        self._put(car, pose)
        self._sense()

    def add_car(self):
        """One more car, standing on the closest free spot to the first one."""
        x, y, yaw = self.pose(0)
        x, y = self._free_spot(x, y, [self.pose(i)[:2] for i in range(self.num_cars)])
        pose = (x, y, self._open_heading(self.grid, x, y, yaw))
        for name in ('state', 'command', 'collision', 'scans'):
            old = getattr(self, name)
            setattr(self, name, np.concatenate([old, np.zeros_like(old[:1])]))
        self.num_cars += 1
        self.starts.append(pose)
        self._put(self.num_cars - 1, pose)
        self._sense()
        return pose

    def keep_cars(self, count):
        """Take all cars after the first `count` off the track."""
        for name in ('state', 'command', 'collision', 'scans', 'starts'):
            setattr(self, name, getattr(self, name)[:count])
        self.num_cars = count
        self._sense()

    def add_obstacle(self, key, pose, length, width):
        """A box the LiDAR sees and cars run into."""
        if self.grid.clearance(pose[0], pose[1]) <= 0.0:
            raise ValueError('that position is not on free space')
        box = get_vertices(np.array(pose, dtype=np.float64), length, width)
        if any(bodies_overlap(box, self._body(self.pose(i), 0.05)) for i in range(self.num_cars)):
            raise ValueError('a car is there')
        self.obstacles[key] = box
        self._sense()

    def remove_obstacles(self, keys):
        for key in keys:
            self.obstacles.pop(key, None)
        self._sense()

    def reset(self, poses):
        """Put every car at its pose. One that would stand in an earlier car or in an obstacle
        moves aside."""
        done = []
        for i, pose in enumerate(poses):
            body = self._body(pose)
            if self._in_obstacle(body) or any(bodies_overlap(body, self._body(p)) for p in done):
                pose = (*self._free_spot(pose[0], pose[1], [p[:2] for p in done]), pose[2])
            done.append(pose)
            self._put(i, pose)
        self._sense()

    def _free_spot(self, x, y, cars):
        # A spot is a circle around the car, so keep the whole obstacle out of it.
        boxes = [(b.mean(axis=0), np.ptp(b, axis=0).max() / 2) for b in self.obstacles.values()]
        return self.grid.spawn_near(x, y, cars, [(*c, r + self.vehicle.length) for c, r in boxes])

    def _put(self, car, pose):
        self.state[car] = 0.0
        self.state[car, [0, 1, 4]] = pose
        self.command[car] = 0.0
        self.collision[car] = False

    def set_command(self, car, speed, steer):
        self.command[car] = (np.clip(steer, self.vehicle.s_min, self.vehicle.s_max), speed)

    # ---- stepping -------------------------------------------------------

    def step(self):
        for i in range(self.num_cars):
            steer, speed = self.command[i]
            old = self.state[i].copy()
            self.state[i] = step_car(old, steer, speed, self.dt, self._params)
            if self._blocked(i, self.pose(i)) and not self._blocked(i, old[[0, 1, 4]]):
                self._stop_at_contact(i, old)
        self._sense()
        self.time += self.dt

    def _stop_at_contact(self, car, old):
        new = self.state[car].copy()
        turn = (new[4] - old[4] + np.pi) % (2 * np.pi) - np.pi
        free, hit = 0.0, 1.0
        for _ in range(10):
            f = (free + hit) / 2
            pose = (old[0] + f * (new[0] - old[0]), old[1] + f * (new[1] - old[1]),
                    old[4] + f * turn)
            if self._blocked(car, pose):
                hit = f
            else:
                free = f
        self.state[car, 0] = old[0] + free * (new[0] - old[0])
        self.state[car, 1] = old[1] + free * (new[1] - old[1])
        self.state[car, 4] = (old[4] + free * turn + np.pi) % (2 * np.pi) - np.pi
        self.state[car, [3, 5, 6]] = 0.0

    # ---- bodies ---------------------------------------------------------

    def _body(self, pose, gap=0.0):
        """Corners of a car whose base_link is at pose."""
        v = self.vehicle
        return get_vertices(np.array(self._offset(pose, (self._body_dx, 0.0, 0.0))),
                            v.length + 2 * gap, v.width + 2 * gap)

    def _in_wall(self, body):
        g = self.grid
        return touches_wall(body, np.array(g.origin), g.resolution, g.distance)

    def _in_car(self, car, body):
        return any(j != car and bodies_overlap(body, self._body(self.pose(j)))
                   for j in range(self.num_cars))

    def _in_obstacle(self, body):
        return any(bodies_overlap(body, box) for box in self.obstacles.values())

    def _blocked(self, car, pose, gap=0.0):
        body = self._body(pose, gap)
        return self._in_wall(body) or self._in_car(car, body) or self._in_obstacle(body)

    def pose(self, car):
        return tuple(self.state[car, [0, 1, 4]].tolist())

    def lidar_pose(self, car):
        return self._offset(self.pose(car), self.lidar.mount)

    @staticmethod
    def _offset(pose, d):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return (pose[0] + d[0] * c - d[1] * s, pose[1] + d[0] * s + d[1] * c, pose[2] + d[2])

    def _scan(self, grid, pose, angles):
        return get_scan(np.array(pose, dtype=np.float64), angles, np.array(grid.origin),
                        grid.resolution, grid.distance, float(self.lidar.range_max))

    def _sense(self):
        """Update scans and collision flags from the current poses."""
        cfg = self.lidar
        bodies = [self._body(self.pose(i)) for i in range(self.num_cars)]
        for i in range(self.num_cars):
            pose = self.lidar_pose(i)
            scan = self._scan(self.grid, pose, self._angles)
            for j in range(self.num_cars):
                if j != i:
                    ray_cast(np.array(pose), scan, self._angles, bodies[j])
            for box in self.obstacles.values():
                ray_cast(np.array(pose), scan, self._angles, box)
            self.collision[i] = self._blocked(i, self.pose(i), COLLISION_GAP)
            if cfg.noise_std > 0:
                seen = scan < cfg.range_max  # a beam that hits nothing stays at range_max
                scan[seen] += self._rng.normal(0.0, cfg.noise_std, int(seen.sum()))
            self.scans[i] = np.clip(scan, cfg.range_min, cfg.range_max)
