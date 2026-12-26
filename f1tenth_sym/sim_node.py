"""ROS 2 node: runs the simulator and speaks the f1tenth_gym_ros topics."""
import array
from collections import deque
import math
import os
import time

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import (PoseStamped, PoseWithCovarianceStamped, TransformStamped,
                               Twist)
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

from . import convert as cv
from .engine.core import LidarParams, Simulator, VehicleParams
from .engine.maps import list_maps, load_map
from .localization import Localization
from .web_node import run, WebNode

TELEOP_TIMEOUT_S = 0.4
DISCOVERY_S = 2.0
FOREIGN_SCAN = ('another node publishes /scan. If that is the real car, use watch.launch.py; '
                'otherwise stop it or set another ROS_DOMAIN_ID')
MAX_LAG_S = 0.1  # further behind than this, time is skipped instead of caught up
OBSTACLE_M = (0.05, 5.0)
PACE_S = 2.0  # the real time factor and the /drive rate are averages over this
CMD_VEL_STEER = 0.3  # teleop_twist_keyboard only gives a direction, as in f1tenth_gym_ros


class SimNode(WebNode):

    MODE = 'sim'

    def __init__(self):
        super().__init__()
        started = time.monotonic()
        param = self.param
        self.maps_dir = param('maps_dir', '') or os.path.join(self.share, 'maps')
        localization = param('localization_topic', '')
        topics = param('topics', 'gym')
        if topics not in ('gym', 'car'):
            raise ValueError("topics must be 'gym' or 'car'")
        self.like_car = topics == 'car'
        if self.like_car and localization:
            raise ValueError('localization_topic gives away the true position, which '
                             'topics:=car is meant to hide. Use only one of them')
        ego = param('ego_namespace', 'ego_racecar')
        self.opp = param('opp_namespace', 'opp_racecar')
        num_agents = param('num_agents', 1)
        default = VehicleParams()
        vehicle = VehicleParams(**{k: float(param('vehicle.' + k, v))
                                   for k, v in vars(default).items()})
        # base_link: centre of gravity in the gym, rear axle on the car. The engine and the GUI
        # always use the centre of gravity.
        self.base = (-vehicle.lr if self.like_car else 0.0, 0.0, 0.0)
        self.mount = tuple(map(float, param('lidar.mount', [0.275, 0.0, 0.0])))
        self.scan_every = 1 / (0.01 * (param('lidar.rate_hz', 0.0)
                                       or (40.0 if self.like_car else 100.0)))
        lidar = LidarParams(
            num_beams=param('lidar.num_beams', 1080),
            angle_min=param('lidar.angle_min', -2.35619449),
            angle_max=param('lidar.angle_max', 2.35619449),
            range_min=param('lidar.range_min', 0.0),
            range_max=param('lidar.range_max', 30.0),
            noise_std=param('lidar.noise_std', 0.01),
            mount=cv.compose(self.base, self.mount))

        self.paused = False
        self.autostart = param('autostart', False)
        self.hold = not self.autostart  # /drive is ignored until someone presses Start
        self.drives = 0
        self.pace = deque()     # (clock, simulated time, /drive messages)
        self.obstacles = {}     # id -> {'id', 'pose', 'size'}
        self.next_obstacle = 1
        self.own_initial = None
        self.due = None         # clock time of the next physics step, in ns
        self.teleop = None      # (client, car, deadline)

        # The first opponent keeps the unsuffixed names, then opp_racecar2, 3, ...
        names = [ego] + [self.opponent_name(i) for i in range(1, num_agents)]
        self.cars = {n: self.add_car(i, n) for i, n in enumerate(names)}
        self.ego = self.cars[ego]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.get_logger().info('Loading the map and compiling the simulator '
                               '(the first start takes longer)...')
        self.sim = Simulator(self.read_map(param('map', 'ifac_roboracer')), num_agents,
                             vehicle, lidar)
        self.sim.step()  # compile everything before the clock starts
        # Fake scans must never reach a real car, so give discovery time to find one.
        while time.monotonic() - started < DISCOVERY_S:
            if self.count_publishers('scan'):
                break
            time.sleep(0.05)
        if self.count_publishers('scan'):
            raise ValueError(FOREIGN_SCAN)
        # On the car the map comes from map_server or SLAM, so with topics:=car it has to here.
        self.map_pub = (None if self.like_car
                        else self.create_publisher(OccupancyGrid, 'map', latched))
        self.steps = 0
        self.next_scan = 0.0
        self.odom = (0.0, 0.0, 0.0)       # what the wheels say, as in vesc_to_odom
        self.truth = deque(maxlen=300)    # (stamp, true base pose), to judge localization
        self.error = None
        self.create_topics(latched, localization)
        self.enter_map()

        # Only listens. In gym mode /tf is our own, so there only pose topics are looked at.
        self.where = Localization(self, 'base_link', param('pose_frame', 'laser'), self.mount,
                                  '', self.on_estimate, use_tf=self.like_car)
        self.where.speed = lambda: float(self.sim.state[0, 3])

        self.create_timer(self.sim.dt / 2, self.catch_up)
        self.start_timers()

    def opponent_name(self, index):
        return self.opp + ('' if index == 1 else str(index))

    def add_car(self, index, name):
        car = super().add_car(index, name)
        car.home = None
        car.source = None  # who gave the last command: 'drive' or 'teleop'
        car.collided = False
        return car

    def create_topics(self, latched, localization):
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        if self.like_car:
            self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        for car in self.cars.values():
            self.create_car_topics(car)
        # True pose in place of a localization node, in the frames such a node would use.
        self.localization_pub = (self.create_publisher(Odometry, localization, 10)
                                 if localization else None)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Bool, '/pause_sim', self.on_pause, 10)
        self.send_static_tf()

    def create_car_topics(self, car):
        ego, mine = self.ego, car is self.ego
        suffix = '' if car.index < 2 else str(car.index)
        car.scan_pub = self.create_publisher(
            LaserScan, 'scan' if mine else 'opp_scan' + suffix,
            qos_profile_sensor_data if self.like_car else 10)
        car.odom_pubs = [self.create_publisher(Odometry, f'{car.name}/odom', 10)]
        car.collision_pub = self.create_publisher(Bool, f'{car.name}/collision', 10)
        if not mine:
            car.odom_pubs.append(
                self.create_publisher(Odometry, f'{ego.name}/opp_odom{suffix}', 10))
            car.ego_pub = self.create_publisher(Odometry, f'{car.name}/opp_odom', 10)
            ego.odom_pubs.append(car.ego_pub)
        self.listen_drive(car, 'drive' if mine else 'opp_drive' + suffix)
        car.usual_drive = car.drive_sub.topic_name
        car.pose_sub = None
        if not mine:
            car.pose_sub = self.create_subscription(
                PoseStamped, '/goal_pose' + suffix,
                lambda m, c=car: self.on_pose(c, m.pose), 10)
        elif not self.like_car:  # there it only tells localization where the car is
            car.pose_sub = self.create_subscription(
                PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10)

    def destroy_car_topics(self, car):
        self.ego.odom_pubs.remove(car.ego_pub)
        for pub in (*car.odom_pubs, car.ego_pub, car.scan_pub, car.collision_pub):
            self.destroy_publisher(pub)
        for sub in (car.drive_sub, car.pose_sub):
            self.destroy_subscription(sub)

    def send_static_tf(self):
        self.tf_static_pub.publish(TFMessage(transforms=[
            self.transform(Time().to_msg(), self.frame(c, 'base_link'), self.frame(c, 'laser'),
                           self.mount)
            for c in self.cars.values()]))

    def listen_drive(self, car, topic):
        if hasattr(car, 'drive_sub'):
            self.destroy_subscription(car.drive_sub)
        car.drive_sub = self.create_subscription(
            AckermannDriveStamped, topic, lambda m, c=car: self.on_drive(c, m), 10)

    def frame(self, car, part):
        return part if self.like_car and car is self.ego else f'{car.name}/{part}'

    def base_pose(self, index):
        return cv.compose(self.sim.pose(index), self.base)

    def discover(self):
        if self.count_publishers('scan') > 1:  # a car joined after we started
            self.get_logger().fatal(f'Stopping: {FOREIGN_SCAN}')
            rclpy.shutdown()
            return
        super().discover()

    def on_topics(self, topics):
        mine = {t['topic'] for t in self.last_topics if t['nodes'] == [self.get_name()]}
        self.where.discover(topics, skip=mine)
        now = self.ego.drive_sub.topic_name
        found = self.choose(topics, 'ackermann_msgs/msg/AckermannDriveStamped', now,
                            self.ego.usual_drive, {c.usual_drive for c in self.cars.values()})
        if found:
            self.get_logger().info(f'{now} is not published, the car now follows {found}')
            self.listen_drive(self.ego, found)

    def on_estimate(self, stamp, pose, msg):
        """Compare localization with where the car really was at that moment."""
        if not self.truth:
            return
        _, real = min(self.truth, key=lambda t: abs(t[0] - stamp))
        self.error = {'distance': cv.num(math.dist(pose[:2], real[:2]), 3),
                      'angle': cv.num(math.remainder(pose[2] - real[2], math.tau), 3)}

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
        self.get_logger().info(f"Map '{g.name}' ready")
        if self.map_pub is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.now()
        msg.info.resolution = g.resolution
        msg.info.width, msg.info.height = g.width, g.height
        self.fill_pose(msg.info.origin, g.origin)
        msg.data = array.array('b', g.occupancy.tobytes())
        self.map_pub.publish(msg)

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
        self.steps += 1
        scan_due = self.steps >= self.next_scan
        if scan_due:
            self.next_scan = max(self.next_scan + self.scan_every, self.steps)
        transforms = []
        self.truth.append((stamp.sec + stamp.nanosec * 1e-9, self.base_pose(0)))
        if self.like_car:
            transforms += self.wheel_odometry(stamp)
        for car in self.cars.values():
            pose = self.base_pose(car.index)
            if not (self.like_car and car is self.ego):  # the car does not know this
                transforms.append(self.transform(stamp, 'map', car.name + '/base_link', pose))

            _, _, _, v, _, yaw_rate, slip = self.sim.state[car.index].tolist()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'map'
            odom.child_frame_id = car.name + '/base_link'
            self.fill_pose(odom.pose.pose, pose)
            odom.twist.twist.linear.x = v * math.cos(slip)
            odom.twist.twist.linear.y = v * math.sin(slip) + yaw_rate * self.base[0]
            odom.twist.twist.angular.z = yaw_rate
            for pub in car.odom_pubs:
                pub.publish(odom)
            if car is self.ego and self.localization_pub:
                odom.child_frame_id = 'base_link'
                self.localization_pub.publish(odom)

            car.collision_pub.publish(Bool(data=car.collided))
            if scan_due:
                car.scan_pub.publish(self.scan_msg(stamp, car))
        if transforms:
            self.tf_pub.publish(TFMessage(transforms=transforms))

    def scan_msg(self, stamp, car):
        cfg = self.sim.lidar
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.frame(car, 'laser')
        scan.angle_min, scan.angle_max = cfg.angle_min, cfg.angle_max
        scan.angle_increment = cfg.increment
        scan.scan_time = self.sim.dt * self.scan_every
        scan.range_min, scan.range_max = cfg.range_min, cfg.range_max
        scan.ranges = array.array('f', self.sim.scans[car.index].astype('f').tobytes())
        return scan

    def wheel_odometry(self, stamp):
        """Same calculation as vesc_to_odom: motor speed and the commanded steering angle. It
        drifts whenever the tyres slip or the steering lags, just like on the car."""
        _, _, _, v, _, _, slip = self.sim.state[0].tolist()
        p = self.sim.vehicle
        speed = v * math.cos(slip)
        speed = 0.0 if abs(speed) < 0.05 else speed
        yaw_rate = speed * math.tan(self.sim.command[0, 0]) / (p.lf + p.lr)
        x, y, yaw = self.odom
        dt = self.sim.dt
        self.odom = (x + speed * math.cos(yaw) * dt, y + speed * math.sin(yaw) * dt,
                     math.remainder(yaw + yaw_rate * dt, math.tau))
        if self.steps % 2:  # the VESC is read at 50 Hz
            return []
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        self.fill_pose(msg.pose.pose, self.odom)
        msg.twist.twist.linear.x = speed
        msg.twist.twist.angular.z = yaw_rate
        self.odom_pub.publish(msg)
        return [self.transform(stamp, 'odom', 'base_link', self.odom)]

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
        self.drives += car is self.ego
        if self.hold or self.teleop and self.teleop[1] is car:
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

    def on_initial_pose(self, msg):
        if msg.header.stamp != self.own_initial:  # from RViz, not from our own GUI
            self.on_pose(self.ego, msg.pose.pose)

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
                'estimate': self.estimate_out() if car is self.ego else None,
            })
        cfg = self.sim.lidar
        self.publish_json('state', {
            'type': 'state', 'time': round(self.sim.time, 3), 'paused': self.paused,
            'hold': self.hold, 'sim': self.pace_out(), 'age': None,
            'cars': cars,
            'scan': {'car': self.ego.name, 'pose': cv.pose_out(self.sim.lidar_pose(0)),
                     'mount': cv.pose_out(cfg.mount), 'angle_min': cv.num(cfg.angle_min, 6),
                     'angle_increment': cv.num(cfg.increment, 8),
                     'ranges_mm': cv.scan_ranges_mm(self.sim.scans[0], cfg.range_min,
                                                    cfg.range_max)},
            'from': self.sources(),
        }, sticky=False)

    def pace_out(self):
        """Simulated per real second (1.0 is right) and how often /drive arrives."""
        now = time.monotonic()
        if self.paused:
            self.pace.clear()
        else:
            self.pace.append((now, self.sim.time, self.drives))
            while now - self.pace[0][0] > PACE_S:
                self.pace.popleft()
        if not self.pace or now - self.pace[0][0] < PACE_S / 2:
            return {'rate': None, 'drive_hz': None}
        t, sim, drives = self.pace[0]
        return {'rate': round((self.sim.time - sim) / (now - t), 3),
                'drive_hz': round((self.drives - drives) / (now - t))}

    def send_obstacles(self):
        self.publish_json('obstacles', {
            'type': 'obstacles', 'obstacles': list(self.obstacles.values())})

    def attach(self, loop, hub):
        super().attach(loop, hub)
        self.send_obstacles()

    def sources(self):
        """The topics that carry the values in this message, by their real names."""
        truth = self.ego.odom_pubs[0].topic_name
        return {'pose': {'topic': truth, 'frames': []}, 'speed': truth,
                'scan': self.ego.scan_pub.topic_name, 'drive': self.ego.drive_sub.topic_name,
                'map': self.map_pub.topic_name if self.map_pub else None,
                'command': None, 'joystick': None}

    def estimate_out(self):
        """Where the running localization puts the car, or None if there is none."""
        w = self.where
        if w.pose is None:
            return None
        return {'pose': cv.pose_out(cv.compose(w.pose, cv.inverse(self.base))),
                'age': round(time.monotonic() - w.heard, 2), 'from': w.source,
                'error': self.error, 'jumps': w.jump_out()}

    def frame_pose(self, frame_id):
        """Frames as the algorithms see them. With topics:=car that is localization's view."""
        frame = frame_id.lstrip('/')
        if frame == 'map':
            return (0.0, 0.0, 0.0)
        name, _, part = frame.partition('/')
        car = self.cars.get(name)
        if self.like_car and (car is None or car is self.ego):
            return self.where_is(frame_id, self.where, self.where.pose)
        if car and part == 'base_link':
            return self.base_pose(car.index)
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
        self.paused = False
        self.hold = not self.autostart

    def cmd_start(self, msg):
        self.hold = False

    def cmd_initial_pose(self, msg):
        """Put the car there and tell localization, so that both agree."""
        pose = self.pose_arg(msg)
        self.place(self.ego, pose)
        self.own_initial = self.tell_localization(cv.compose(pose, self.base), msg.get('client'))

    def cmd_opponent(self, msg):
        if not isinstance(msg['on'], bool):
            raise ValueError("'on' must be true or false")
        if msg['on'] == (len(self.cars) > 1):
            return
        if msg['on']:
            pose = self.sim.add_car()
            car = self.add_car(1, self.opponent_name(1))
            car.home = pose
            car.timer.set_line(self.start_line)
            self.cars[car.name] = car
            self.create_car_topics(car)
        else:
            if self.teleop and self.teleop[1] is not self.ego:
                self.stop_teleop()
            for car in list(self.cars.values())[1:]:
                self.destroy_car_topics(car)
                del self.cars[car.name]
            self.sim.keep_cars(1)
        self.send_static_tf()
        self.send_laps()
        self.discover()

    def cmd_add_obstacle(self, msg):
        pose, size = self.pose_arg(msg), msg['size']
        if not isinstance(size, list) or len(size) != 3:
            raise ValueError("'size' must be [x, y, z] in metres")
        size = [self.number(dict(size=v), 'size') for v in size]
        low, high = OBSTACLE_M
        if not all(low <= v <= high for v in size):
            raise ValueError(f'size must be between {low} and {high:g} m')
        key = self.next_obstacle
        self.sim.add_obstacle(key, pose, size[0], size[1])
        self.next_obstacle += 1
        self.obstacles[key] = {'id': key, 'pose': cv.pose_out(pose), 'size': size}
        self.send_obstacles()

    def cmd_remove_obstacle(self, msg):
        if self.obstacles.pop(msg['id'], None) is None:
            raise ValueError(f"no obstacle {msg['id']!r}")
        self.sim.remove_obstacles([msg['id']])
        self.send_obstacles()

    def cmd_clear_obstacles(self, msg):
        self.sim.remove_obstacles(list(self.obstacles))
        self.obstacles.clear()
        self.send_obstacles()

    def cmd_load_map(self, msg):
        if msg['name'] not in list_maps(self.maps_dir):  # also keeps paths out
            raise ValueError(f"no map {msg['name']!r}")
        self.sim.set_map(self.read_map(msg['name']))
        self.teleop = None
        self.hold = not self.autostart
        self.obstacles.clear()
        self.enter_map()
        self.send_map()
        self.send_obstacles()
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
