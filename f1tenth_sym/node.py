"""ROS 2 node: runs the simulator, speaks the f1tenth_gym_ros topics, feeds the web GUI.

The simulator and all ROS work live on the executor thread, all web work on the tornado
thread. They only meet in SimNode.command() (web -> ROS queue) and SimNode._send().
"""
import array
import json
import math
import os
import queue
import sys
import threading
import time

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped,
                               PoseWithCovarianceStamped, TransformStamped, Twist)
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
import tornado.ioloop
from visualization_msgs.msg import Marker, MarkerArray

from . import convert as cv
from .engine.core import LidarParams, Simulator, VehicleParams
from .engine.maps import list_maps, load_map
from .laps import LapTimer
from .server import Hub, make_app

PROTOCOL = 1
OVERLAY_TYPES = {
    'nav_msgs/msg/Path': Path,
    'visualization_msgs/msg/Marker': Marker,
    'visualization_msgs/msg/MarkerArray': MarkerArray,
    'geometry_msgs/msg/PoseArray': PoseArray,
    'geometry_msgs/msg/PoseStamped': PoseStamped,
    'geometry_msgs/msg/PointStamped': PointStamped,
}
OVERLAY_PERIOD_S = 0.1
TELEOP_TIMEOUT_S = 0.4
CMD_VEL_STEER = 0.3  # teleop_twist_keyboard only gives a direction, as in f1tenth_gym_ros


class Car:

    def __init__(self, index, name, timer):
        self.index = index
        self.name = name
        self.timer = timer
        self.home = None
        self.source = None     # who gave the last command: 'drive' or 'teleop'
        self.collided = False


class Overlay:

    def __init__(self):
        self.sub = None
        self.data = None
        self.error = None
        self.markers = None
        self.dirty = False


class SimNode(Node):

    def __init__(self):
        super().__init__('f1tenth_sym')

        def param(name, default):
            return self.declare_parameter(name, default).value
        share = get_package_share_directory('f1tenth_sym')
        self.host = param('host', '127.0.0.1')
        self.port = param('port', 8080)
        self.web_dir = param('web_dir', '') or os.path.join(share, 'web')
        self.maps_dir = param('maps_dir', '') or os.path.join(share, 'maps')
        self.rate = param('gui_rate_hz', 30.0)
        localization = param('localization_topic', '')
        self.half_width = param('start_line_half_width', 1.5)
        self.min_lap_m = param('min_lap_m', 5.0)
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

        self.loop = None
        self.hub = None
        self.commands = queue.SimpleQueue()
        self.overlays = {}
        self.wanted = set()
        self.last_topics = None
        self.paused = False
        self.map_version = 0
        self.teleop = None      # (client, car, deadline)
        self.start_line = None

        # The first opponent keeps the unsuffixed names, then opp_racecar2, 3, ...
        names = [ego] + [opp + ('' if i == 1 else str(i)) for i in range(1, num_agents)]
        self.cars = {n: Car(i, n, LapTimer(self.half_width, self.min_lap_m))
                     for i, n in enumerate(names)}
        self.ego = self.cars[ego]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', latched)
        self.get_logger().info('Loading the map and compiling the simulator '
                               '(the first start takes longer)...')
        self.sim = Simulator(self.read_map(param('map', 'levine')), num_agents, vehicle, lidar)
        self.sim.step()  # compile everything before the clock starts
        self.create_topics(ego, latched, localization)
        self.enter_map()

        self.create_timer(self.sim.dt, self.step)
        self.create_timer(0.02, self.guard(self.run_commands))
        self.create_timer(1.0 / self.rate, self.guard(self.send_state))
        self.create_timer(OVERLAY_PERIOD_S, self.guard(self.send_overlays))
        self.create_timer(1.0, self.guard(self.discover))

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

    def guard(self, fn):
        """One malformed message must not take the whole simulator down."""
        def run(*args):
            try:
                fn(*args)
            except Exception as e:  # noqa: BLE001
                if not rclpy.ok():
                    raise
                self.get_logger().error(f'{fn.__name__}: {e!r}', throttle_duration_sec=5.0)
        return run

    # ---- web side -------------------------------------------------------

    def attach(self, loop, hub):
        self.loop = loop
        self.hub = hub
        self.send_map()
        self.send_laps()

    def command(self, msg):
        """Called on the tornado thread."""
        self.commands.put(msg)

    def _send(self, fn, *args):
        self.loop.add_callback(fn, *args)

    def publish_json(self, key, msg, sticky=True):
        self._send(self.hub.publish, key,
                   json.dumps(msg, separators=(',', ':'), allow_nan=False), sticky)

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
        self.start_line = self.sim.starts[0]
        for car in self.cars.values():
            car.timer.set_line(self.start_line)
        g = self.sim.grid
        self.map_version += 1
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
        self._send(self.hub.set_map, cv.grid_png(g.occupancy, g.width, g.height), json.dumps({
            'type': 'map', 'name': g.name, 'available': list_maps(self.maps_dir),
            'url': f'/api/map.png?v={self.map_version}',
            'width': g.width, 'height': g.height, 'resolution': g.resolution,
            'origin': cv.pose_out(g.origin)}))

    # ---- simulation -----------------------------------------------------

    def step(self):
        if self.paused:
            return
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
        self.publish_topics()

    def now(self):
        return self.get_clock().now().to_msg()

    def publish_topics(self):
        stamp = self.now()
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
        car.collided = False
        car.source = None
        car.timer.abort()

    # ---- outgoing to the GUI --------------------------------------------

    def send_state(self):
        cars = []
        for car in self.cars.values():
            _, _, steer, v, _, yaw_rate, slip = self.sim.state[car.index].tolist()
            cmd_steer, cmd_speed = self.sim.command[car.index].tolist()
            tm = car.timer
            cars.append({
                'id': car.name, 'pose': cv.pose_out(self.sim.pose(car.index)),
                'speed': cv.num(v), 'steer': cv.num(steer),
                'yaw_rate': cv.num(yaw_rate), 'slip': cv.num(slip),
                'command': {'speed': cv.num(cmd_speed), 'steer': cv.num(cmd_steer),
                            'source': car.source},
                'collision': car.collided,
                'lap': {'count': len(tm.laps), 'last': tm.last, 'best': tm.best,
                        'current': None if tm.current is None else round(tm.current, 3)},
            })
        cfg = self.sim.lidar
        self.publish_json('state', {
            'type': 'state', 'time': round(self.sim.time, 3), 'paused': self.paused, 'cars': cars,
            'scan': {'car': self.ego.name, 'pose': cv.pose_out(self.sim.lidar_pose(0)),
                     'angle_min': cv.num(cfg.angle_min, 6),
                     'angle_increment': cv.num(cfg.increment, 8),
                     'ranges_mm': cv.scan_ranges_mm(self.sim.scans[0], cfg.range_min,
                                                    cfg.range_max)},
        }, sticky=False)

    def send_laps(self):
        self.publish_json('laps', {
            'type': 'laps',
            'start_line': {'pose': cv.pose_out(self.start_line), 'half_width': self.half_width},
            'cars': [{'id': c.name, 'laps': c.timer.laps, 'collisions': c.timer.collisions}
                     for c in self.cars.values()],
        })

    # ---- overlays -------------------------------------------------------

    def discover(self):
        topics = []
        for name, types in self.get_topic_names_and_types():
            for t in types:
                if t in OVERLAY_TYPES and self.count_publishers(name) > 0:
                    topics.append({'topic': name, 'msg_type': t})
        topics.sort(key=lambda t: t['topic'])
        if topics != self.last_topics:
            self.last_topics = topics
            self.publish_json('topics', {'type': 'topics', 'topics': topics})
        self.sync_overlays()

    def sync_overlays(self):
        types = {t['topic']: t['msg_type'] for t in self.last_topics or []}
        for topic in list(self.overlays):
            if topic not in self.wanted:
                self.destroy_subscription(self.overlays.pop(topic).sub)
                self._send(self.hub.forget, 'overlay:' + topic)
        for topic in self.wanted:
            if topic in self.overlays or topic not in types:
                continue  # an unknown topic is retried on every discovery round
            # Ask only for what every publisher offers, otherwise DDS never connects us.
            offers = [i.qos_profile for i in self.get_publishers_info_by_topic(topic)]
            reliable = all(q.reliability == ReliabilityPolicy.RELIABLE for q in offers)
            latched = all(q.durability == DurabilityPolicy.TRANSIENT_LOCAL for q in offers)
            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE if reliable
                else ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if latched
                else DurabilityPolicy.VOLATILE)
            overlay = Overlay()
            cls = OVERLAY_TYPES[types[topic]]
            overlay.sub = self.create_subscription(
                cls, topic, self.guard(lambda m, o=overlay: self.on_overlay(o, m)), qos)
            self.overlays[topic] = overlay

    def frame_pose(self, frame_id):
        """Pose of a frame in the map. Covers the frames the simulator defines."""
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

    def on_overlay(self, o, msg):
        o.dirty = True
        try:
            if isinstance(msg, (Marker, MarkerArray)):
                o.markers = o.markers or cv.MarkerStore()
                now = time.monotonic()
                for m in msg.markers if isinstance(msg, MarkerArray) else [msg]:
                    frame = (0, 0, 0) if m.action in (2, 3) else self.frame_pose(m.header.frame_id)
                    o.markers.apply(m, frame, now)
            else:
                frame = self.frame_pose(msg.header.frame_id)
                if isinstance(msg, Path):
                    pts = cv.points_out(frame, [p.pose.position for p in msg.poses])
                    o.data = {'kind': 'path', 'points': pts}
                elif isinstance(msg, PoseArray):
                    poses = [cv.pose_out(cv.compose(frame, cv.pose2d(p))) for p in msg.poses]
                    o.data = {'kind': 'poses', 'poses': poses}
                elif isinstance(msg, PoseStamped):
                    pose = cv.pose_out(cv.compose(frame, cv.pose2d(msg.pose)))
                    o.data = {'kind': 'poses', 'poses': [pose]}
                else:
                    o.data = {'kind': 'point', 'point': cv.points_out(frame, [msg.point])[0]}
            o.error = None
        except LookupError as e:
            o.error = str(e)

    def send_overlays(self):
        now = time.monotonic()
        for topic, o in self.overlays.items():
            if o.markers and o.markers.expire(now):
                o.dirty = True
            if not o.dirty:
                continue
            o.dirty = False
            data = ({'kind': 'markers', 'markers': o.markers.items()} if o.markers
                    else o.data or {'kind': None})
            self.publish_json('overlay:' + topic,
                              {'type': 'overlay', 'topic': topic, 'error': o.error, **data})

    # ---- commands from the GUI ------------------------------------------

    def run_commands(self):
        while True:
            try:
                msg = self.commands.get_nowait()
            except queue.Empty:
                break
            handler = getattr(self, 'cmd_' + str(msg.get('type')), None)
            try:
                if handler is None:
                    raise ValueError(f"unknown type {msg.get('type')!r}")
                handler(msg)
            except (KeyError, TypeError, ValueError, OverflowError, OSError) as e:
                text = f'missing field {e}' if isinstance(e, KeyError) else str(e)
                self._send(self.hub.reply, msg.get('client'), json.dumps(
                    {'type': 'error', 'command': str(msg.get('type')), 'message': text}))
        if self.teleop and time.monotonic() > self.teleop[2]:
            self.stop_teleop()

    @staticmethod
    def number(msg, key):
        v = msg[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"'{key}' must be a finite number")
        return float(v)

    def pose_arg(self, msg):
        return tuple(self.number(msg, k) for k in ('x', 'y', 'yaw'))

    def car_arg(self, name):
        car = self.cars.get(str(name))
        if car is None:
            raise ValueError(f'no car {name!r}')
        return car

    def cmd_overlays(self, msg):
        self.wanted = set(msg['topics'])
        self.sync_overlays()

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
        for car in self.cars.values():
            self.place(car, car.home)

    def cmd_load_map(self, msg):
        if msg['name'] not in list_maps(self.maps_dir):  # also keeps paths out
            raise ValueError(f"no map {msg['name']!r}")
        self.sim.set_map(self.read_map(msg['name']))
        self.teleop = None
        self.enter_map()
        self.send_map()
        self.send_laps()

    def cmd_start_line(self, msg):
        self.start_line = self.pose_arg(msg)
        for car in self.cars.values():
            car.timer.set_line(self.start_line)
        self.send_laps()

    def cmd_clear_laps(self, msg):
        for car in self.cars.values():
            car.timer.clear()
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
    rclpy.init()
    try:
        node = SimNode()
    except (OSError, ValueError, KeyError) as e:
        rclpy.logging.get_logger('f1tenth_sym').fatal(f'Cannot start: {e}')
        sys.exit(1)
    loop = tornado.ioloop.IOLoop.current()
    hub = Hub(node.command)
    v = node.sim.vehicle
    hub.sticky['hello'] = json.dumps({
        'type': 'hello', 'protocol': PROTOCOL, 'rate_hz': node.rate, 'ego': node.ego.name,
        'vehicle': {'length': v.length, 'width': v.width, 'wheelbase': round(v.lf + v.lr, 4),
                    'max_steer': v.s_max, 'max_speed': v.v_max}})
    node.attach(loop, hub)
    try:
        make_app(hub, node.web_dir).listen(node.port, address=node.host)
    except OSError as e:
        node.get_logger().fatal(f'Cannot listen on {node.host}:{node.port}: {e}. '
                                'Choose another port with port:=<n>.')
        sys.exit(1)
    node.get_logger().info(f'GUI: http://localhost:{node.port}  WebSocket: '
                           f'ws://localhost:{node.port}/ws')

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        finally:
            loop.add_callback(loop.stop)
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        loop.start()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
    thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
