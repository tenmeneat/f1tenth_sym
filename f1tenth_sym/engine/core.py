"""The simulator: cars, LiDAR and collisions on a map. No ROS and no web imports.

Behaviour follows F110Simulator of f1tenth_gym (single-track model, RK4, LiDAR based
collision check). Differences: 64 bit state, and a collision keeps the heading of the
car; the original also zeroed the yaw angle.
"""
from dataclasses import dataclass, fields
import math

import numpy as np

from .dynamics import step_car
from .lidar import get_scan, get_vertices, ray_cast

THETA_DIS = 2000      # angular resolution of the ray marching lookup
RAY_EPS = 0.0001
COLLISION_GAP = 0.005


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

        theta = np.linspace(0.0, 2 * np.pi, num=THETA_DIS)
        self._sin, self._cos = np.sin(theta), np.cos(theta)
        self._angles = lidar.angle_min + np.arange(lidar.num_beams) * lidar.increment
        # The state sits at the centre of gravity; the body is centred between the axles.
        self._body_dx = (vehicle.lf + vehicle.lr) / 2 - vehicle.lr
        self._body_edge = self._distance_to_body_edge()

        self.state = np.zeros((num_cars, 7))  # x, y, steer, v, yaw, yaw rate, slip angle
        self.command = np.zeros((num_cars, 2))  # steer, speed
        self.collision = np.zeros(num_cars, dtype=bool)
        self.scans = np.zeros((num_cars, lidar.num_beams))
        self.set_map(grid)

    # ---- setup ----------------------------------------------------------

    def set_map(self, grid):
        """Switch the map and put every car on a start position."""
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
        ranges = self._march(grid, (x, y, 0.0), -np.pi, len(angles), 2 * np.pi / 72)
        if near is not None:
            diff = (angles - near + np.pi) % (2 * np.pi) - np.pi
            ranges = np.where(np.abs(diff) <= np.pi / 2, ranges, -1.0)
        return float(angles[np.argmax(ranges)])

    def place(self, car, pose):
        """Put one car at pose, standing still. Raises ValueError outside free space."""
        if self.grid.clearance(pose[0], pose[1]) <= 0.0:
            raise ValueError('that position is not on free space')
        self._put(car, pose)
        self._sense()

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
            self.state[i] = step_car(self.state[i], steer, speed, self.dt, self._params)
        self._sense()
        for i in np.flatnonzero(self.collision):
            self.state[i, [3, 5, 6]] = 0.0
        self.time += self.dt

    def pose(self, car):
        return tuple(self.state[car, [0, 1, 4]].tolist())

    def lidar_pose(self, car):
        return self._offset(self.pose(car), self.lidar.mount)

    @staticmethod
    def _offset(pose, d):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return (pose[0] + d[0] * c - d[1] * s, pose[1] + d[0] * s + d[1] * c, pose[2] + d[2])

    def _march(self, grid, pose, angle_min, beams, increment):
        o = grid.origin
        return get_scan(
            np.array(pose, dtype=np.float64), THETA_DIS, float(angle_min), beams,
            THETA_DIS * increment / (2.0 * np.pi), self._sin, self._cos, RAY_EPS,
            o[0], o[1], math.cos(o[2]), math.sin(o[2]), grid.height, grid.width,
            grid.resolution, grid.distance, float(self.lidar.range_max))

    def _sense(self):
        """Update scans and collision flags from the current poses."""
        cfg = self.lidar
        bodies = [get_vertices(np.array(self._offset(self.pose(i), (self._body_dx, 0.0, 0.0))),
                               self.vehicle.length, self.vehicle.width)
                  for i in range(self.num_cars)]
        for i in range(self.num_cars):
            pose = self.lidar_pose(i)
            scan = np.clip(self._march(self.grid, pose, cfg.angle_min, cfg.num_beams,
                                       cfg.increment), cfg.range_min, cfg.range_max)
            for j in range(self.num_cars):
                if j != i:
                    ray_cast(np.array(pose), scan, self._angles, bodies[j])
            self.collision[i] = bool(np.any(scan - self._body_edge <= COLLISION_GAP))
            if cfg.noise_std > 0:
                scan = scan + self._rng.normal(0.0, cfg.noise_std, cfg.num_beams)
            self.scans[i] = np.clip(scan, cfg.range_min, cfg.range_max)

    def _distance_to_body_edge(self):
        """Per beam, distance from the LiDAR to the outline of its own car."""
        ox, oy = self.lidar.mount[0] - self._body_dx, self.lidar.mount[1]
        hl, hw = self.vehicle.length / 2, self.vehicle.width / 2
        if abs(ox) > hl or abs(oy) > hw:
            return np.zeros(self.lidar.num_beams)  # mounted outside the body
        a = self._angles + self.lidar.mount[2]
        with np.errstate(divide='ignore'):
            tx = np.where(np.cos(a) > 0, hl - ox, hl + ox) / np.abs(np.cos(a))
            ty = np.where(np.sin(a) > 0, hw - oy, hw + oy) / np.abs(np.sin(a))
        return np.minimum(tx, ty)
