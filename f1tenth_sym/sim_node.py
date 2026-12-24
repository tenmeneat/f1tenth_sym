"""ROS 2 node: runs the simulator and speaks the f1tenth_gym_ros topics."""
import array
import math
import os
import time

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import (PoseStamped, PoseWithCovarianceStamped, TransformStamped,
                               Twist)
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from . import convert as cv
from .engine.core import LidarParams, Simulator, VehicleParams
from .engine.maps import list_maps, load_map
from .web_node import run, WebNode

TELEOP_TIMEOUT_S = 0.4
DISCOVERY_S = 2.0
FOREIGN_SCAN = ('another node publishes /scan. If that is the real car, use watch.launch.py; '
                'otherwise stop it or set another ROS_DOMAIN_ID')
MAX_LAG_S = 0.1  # further behind than this, time is skipped instead of caught up
CMD_VEL_STEER = 0.3  # teleop_twist_keyboard only gives a direction, as in f1tenth_gym_ros


class SimNode(WebNode):

    MODE = 'sim'

    def __init__(self):
        super().__init__()
        started = time.monotonic()
        param = self.param
        self.maps_dir = param('maps_dir', '') or os.path.join(self.share, 'maps')
        localization = param('localization_topic', '')
        ego = param('ego_namespace', 'ego_racecar')
        opp = param('opp_namespace', 'opp_racecar')
        num_agents = param('num_agents', 1)
        default = VehicleParams()
        vehicle = VehicleParams(**{k: float(param('vehicle.' + k, v))
                                   for k, v in vars(default).items()})
        lidar = LidarParams(
            num_beams=param('lidar.num_beams', 1080),
            angle_min=param('lidar.angle_min', -2.35619449),
            angle_max=param('lidar.angle_max', 2.35619449),
            range_min=param('lidar.range_min', 0.0),
            range_max=param('lidar.range_max', 30.0),
            noise_std=param('lidar.noise_std', 0.01),
            mount=tuple(param('lidar.mount', [0.275, 0.0, 0.0])))

        self.paused = False
        self.due = None         # clock time of the next physics step, in ns
        self.teleop = None      # (client, car, deadline)

        # The first opponent keeps the unsuffixed names, then opp_racecar2, 3, ...
        names = [ego] + [opp + ('' if i == 1 else str(i)) for i in range(1, num_agents)]
        self.cars = {n: self.add_car(i, n) for i, n in enumerate(names)}
        self.ego = self.cars[ego]
        for car in self.cars.values():
            car.home = None
            car.source = None  # who gave the last command: 'drive' or 'teleop'
            car.collided = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.get_logger().info('Loading the map and compiling the simulator '
                               '(the first start takes longer)...')
        self.sim = Simulator(self.read_map(param('map', 'levine')), num_agents, vehicle, lidar)
        self.sim.step()  # compile everything before the clock starts
        # Fake scans must never reach a real car, so give discovery time to find one.
        while time.monotonic() - started < DISCOVERY_S:
            if self.count_publishers('scan'):
                break
            time.sleep(0.05)
        if self.count_publishers('scan'):
            raise ValueError(FOREIGN_SCAN)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', latched)
        self.create_topics(ego, latched, localization)
        self.enter_map()

        self.create_timer(self.sim.dt / 2, self.catch_up)
        self.start_timers()

    def create_topics(self, ego, latched, localization):
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        for car in self.cars.values():
            suffix = '' if car.index < 2 else str(car.index)
            mine = car is self.ego
            car.scan_pub = self.create_publisher(
                LaserScan, 'scan' if mine else 'opp_scan' + suffix, 10)
            car.odom_pubs = [self.create_publisher(Odometry, f'{car.name}/odom', 10)]
            car.collision_pub = self.create_publisher(Bool, f'{car.name}/collision', 10)
            if not mine:
                car.odom_pubs.append(
                    self.create_publisher(Odometry, f'{ego}/opp_odom{suffix}', 10))
                self.ego.odom_pubs = getattr(self.ego, 'odom_pubs', []) + [
                    self.create_publisher(Odometry, f'{car.name}/opp_odom', 10)]
            self.create_subscription(
                AckermannDriveStamped, 'drive' if mine else 'opp_drive' + suffix,
                lambda m, c=car: self.on_drive(c, m), 10)
            if mine:
                self.create_subscription(
                    PoseWithCovarianceStamped, '/initialpose',
                    lambda m, c=car: self.on_pose(c, m.pose.pose), 10)
            else:
                self.create_subscription(
                    PoseStamped, '/goal_pose' + suffix,
                    lambda m, c=car: self.on_pose(c, m.pose), 10)
        # True pose in place of a localization node, in the frames such a node would use.
        self.localization_pub = (self.create_publisher(Odometry, localization, 10)
                                 if localization else None)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Bool, '/pause_sim', self.on_pause, 10)

        mount = self.sim.lidar.mount
        self.tf_static_pub.publish(TFMessage(transforms=[
            self.transform(Time().to_msg(), c.name + '/base_link', c.name + '/laser', mount)
            for c in self.cars.values()]))

    def discover(self):
        if self.count_publishers('scan') > 1:  # a car joined after we started
            self.get_logger().fatal(f'Stopping: {FOREIGN_SCAN}')
            rclpy.shutdown()
            return
        super().discover()

    # ---- map ------------------------------------------------------------

    def read_map(self, name):
        """A name from maps_dir, or a path to a yaml file."""
        path = name if os.path.isabs(name) else os.path.join(self.maps_dir, name)
        if not path.endswith(('.yaml', '.yml')):
            path += '.yaml'
        return load_map(path)

    def enter_map(self):
        for car, start in zip(self.cars.values(), self.sim.starts):
            car.home = start
            car.source = None
            car.timer.clear()
        self.set_start_line(self.sim.starts[0])
        g = self.sim.grid
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.now()
        msg.info.resolution = g.resolution
        msg.info.width, msg.info.height = g.width, g.height
        self.fill_pose(msg.info.origin, g.origin)
        msg.data = array.array('b', g.occupancy.tobytes())
        self.map_pub.publish(msg)
        self.get_logger().info(f"Map '{g.name}' ready")

    def send_map(self):
        g = self.sim.grid
        self.publish_map(g.name, list_maps(self.maps_dir), g.occupancy, g.width, g.height,
                         g.resolution, g.origin)

    def vehicle_info(self):
        v = self.sim.vehicle
        return {'length': v.length, 'width': v.width, 'wheelbase': round(v.lf + v.lr, 4),
                'center_offset': round((v.lf - v.lr) / 2, 4),
                'max_steer': v.s_max, 'max_speed': v.v_max}

    # ---- simulation -----------------------------------------------------

    def catch_up(self):
        """Run every step that is due. Steps and stamps are both exactly dt apart, so the
        speed in the messages always matches how far the car moves between them."""
        now, dt = self.get_clock().now().nanoseconds, round(self.sim.dt * 1e9)
        if self.paused:
            self.due = None
            return
        if self.due is None:
            self.due = now
        lag = (now - self.due) / 1e9
        if abs(lag) > MAX_LAG_S:
            self.get_logger().warn(
                f'The simulator fell {lag:.2f} s behind real time and skipped it. Results in '
                'this moment are not reliable: this computer is overloaded or the clock was set.',
                throttle_duration_sec=2.0)
            self.due = now
        while self.due <= now:
            self.step(Time(nanoseconds=self.due).to_msg())
            self.due += dt

    def step(self, stamp):
        self.sim.step()
        laps_changed = False
        for car in self.cars.values():
            x, y, _ = self.sim.pose(car.index)
            laps_changed |= car.timer.update(self.sim.time, x, y)
            car.collided = bool(self.sim.collision[car.index])
            if car.collided:
                laps_changed |= car.timer.hit(x, y)
        if laps_changed:
            self.send_laps()
        self.publish_topics(stamp)

    def now(self):
        return self.get_clock().now().to_msg()

    def publish_topics(self, stamp):
        # Same time as the message stamps, so nodes with and without use_sim_time agree.
        self.clock_pub.publish(Clock(clock=stamp))
        cfg = self.sim.lidar
        transforms = []
        for car in self.cars.values():
            pose = self.sim.pose(car.index)
            transforms.append(self.transform(stamp, 'map', car.name + '/base_link', pose))

            _, _, _, v, _, yaw_rate, slip = self.sim.state[car.index].tolist()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'map'
            odom.child_frame_id = car.name + '/base_link'
            self.fill_pose(odom.pose.pose, pose)
            odom.twist.twist.linear.x = v * math.cos(slip)
            odom.twist.twist.linear.y = v * math.sin(slip)
            odom.twist.twist.angular.z = yaw_rate
            for pub in car.odom_pubs:
                pub.publish(odom)
            if car is self.ego and self.localization_pub:
                odom.child_frame_id = 'base_link'
                self.localization_pub.publish(odom)

            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = car.name + '/laser'
            scan.angle_min, scan.angle_max = cfg.angle_min, cfg.angle_max
            scan.angle_increment = cfg.increment
            scan.scan_time = self.sim.dt
            scan.range_min, scan.range_max = cfg.range_min, cfg.range_max
            scan.ranges = array.array('f', self.sim.scans[car.index].astype('f').tobytes())
            car.scan_pub.publish(scan)
            car.collision_pub.publish(Bool(data=car.collided))
        self.tf_pub.publish(TFMessage(transforms=transforms))

    @staticmethod
    def fill_pose(msg, pose):
        msg.position.x, msg.position.y = pose[0], pose[1]
        msg.orientation.z = math.sin(pose[2] / 2)
        msg.orientation.w = math.cos(pose[2] / 2)

    @staticmethod
    def transform(stamp, parent, child, pose):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y = float(pose[0]), float(pose[1])
        t.transform.rotation.z = math.sin(pose[2] / 2)
        t.transform.rotation.w = math.cos(pose[2] / 2)
        return t

    # ---- incoming topics ------------------------------------------------

    def drive(self, car, speed, steer, source):
        if math.isfinite(speed) and math.isfinite(steer):
            self.sim.set_command(car.index, speed, steer)
            car.source = source

    def on_drive(self, car, msg):
        if self.teleop and self.teleop[1] is car:
            return  # the person at the keyboard wins
        self.drive(car, msg.drive.speed, msg.drive.steering_angle, 'drive')

    def on_cmd_vel(self, msg):
        z = msg.angular.z
        steer = CMD_VEL_STEER if z > 0 else -CMD_VEL_STEER if z < 0 else 0.0
        self.drive(self.ego, msg.linear.x, steer, 'teleop')

    def on_pose(self, car, pose):
        target = cv.pose2d(pose)
        try:
            if not all(map(math.isfinite, target)):
                raise ValueError('that position is not a number')
            self.place(car, target)
        except ValueError as e:
            self.get_logger().warn(f'Cannot place {car.name}: {e}')

    def on_pause(self, msg):
        self.paused = msg.data

    def place(self, car, pose):
        self.sim.place(car.index, pose)
        self.stopped(car)

    @staticmethod
    def stopped(car):
        car.collided = False
        car.source = None
        car.timer.abort()

    # ---- outgoing to the GUI --------------------------------------------

    def send_state(self):
        cars = []
        for car in self.cars.values():
            _, _, steer, v, _, yaw_rate, slip = self.sim.state[car.index].tolist()
            cmd_steer, cmd_speed = self.sim.command[car.index].tolist()
            cars.append({
                'id': car.name, 'pose': cv.pose_out(self.sim.pose(car.index)),
                'speed': cv.num(v), 'steer': cv.num(steer),
                'yaw_rate': cv.num(yaw_rate), 'slip': cv.num(slip),
                'command': {'speed': cv.num(cmd_speed), 'steer': cv.num(cmd_steer),
                            'source': car.source},
                'collision': car.collided,
                'lap': self.lap_info(car.timer),
            })
        cfg = self.sim.lidar
        self.publish_json('state', {
            'type': 'state', 'time': round(self.sim.time, 3), 'paused': self.paused, 'age': None,
            'cars': cars,
            'scan': {'car': self.ego.name, 'pose': cv.pose_out(self.sim.lidar_pose(0)),
                     'angle_min': cv.num(cfg.angle_min, 6),
                     'angle_increment': cv.num(cfg.increment, 8),
                     'ranges_mm': cv.scan_ranges_mm(self.sim.scans[0], cfg.range_min,
                                                    cfg.range_max)},
        }, sticky=False)

    def frame_pose(self, frame_id):
        """Covers the frames the simulator defines."""
        frame = frame_id.lstrip('/')
        if frame == 'map':
            return (0.0, 0.0, 0.0)
        name, _, part = frame.partition('/')
        car = self.cars.get(name)
        if car and part == 'base_link':
            return self.sim.pose(car.index)
        if car and part == 'laser':
            return self.sim.lidar_pose(car.index)
        raise LookupError(f"frame '{frame_id}' is not known; use map, "
                          f'{self.ego.name}/base_link or {self.ego.name}/laser')

    # ---- commands from the GUI ------------------------------------------

    def run_commands(self):
        super().run_commands()
        if self.teleop and time.monotonic() > self.teleop[2]:
            self.stop_teleop()

    def car_arg(self, name):
        car = self.cars.get(str(name))
        if car is None:
            raise ValueError(f'no car {name!r}')
        return car

    def cmd_disconnect(self, msg):
        if self.teleop and self.teleop[0] == msg['client']:
            self.stop_teleop()

    def cmd_pause(self, msg):
        if not isinstance(msg['paused'], bool):
            raise ValueError("'paused' must be true or false")
        self.paused = msg['paused']

    def cmd_place(self, msg):
        car, pose = self.car_arg(msg['car']), self.pose_arg(msg)
        self.place(car, pose)
        car.home = pose

    def cmd_reset(self, msg):
        self.sim.reset([car.home for car in self.cars.values()])
        for car in self.cars.values():
            self.stopped(car)

    def cmd_load_map(self, msg):
        if msg['name'] not in list_maps(self.maps_dir):  # also keeps paths out
            raise ValueError(f"no map {msg['name']!r}")
        self.sim.set_map(self.read_map(msg['name']))
        self.teleop = None
        self.enter_map()
        self.send_map()
        self.send_laps()

    def cmd_teleop(self, msg):
        speed, steer = self.number(msg, 'speed'), self.number(msg, 'steer')
        car = self.car_arg(msg.get('car', self.ego.name))
        if self.teleop and self.teleop[1] is not car:
            self.stop_teleop()
        self.drive(car, speed, steer, 'teleop')
        self.teleop = (msg['client'], car, time.monotonic() + TELEOP_TIMEOUT_S)

    def stop_teleop(self):
        car = self.teleop[1]
        self.teleop = None
        self.drive(car, 0.0, 0.0, 'teleop')


def main():
    run(SimNode)


if __name__ == '__main__':
    main()
