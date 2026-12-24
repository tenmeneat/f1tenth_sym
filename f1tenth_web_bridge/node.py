"""ROS 2 side: reads the topics f1tenth_gym_ros already has and drives it through them.

All ROS work happens on the executor thread, all web work on the tornado thread.
They only meet in WebBridge.command() (web -> ROS queue) and WebBridge._send().
"""
import json
import math
import os
import queue
import re
import sys
import threading
import time

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped,
                               PoseWithCovarianceStamped, Twist)
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
import tornado.ioloop
from visualization_msgs.msg import Marker, MarkerArray

from . import convert as cv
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
TELEOP_STEER = 0.3  # f1tenth_gym_ros applies exactly this angle for any non-zero cmd_vel turn


class Car:

    def __init__(self, name, suffix, timer):
        self.name = name
        self.suffix = suffix  # '' for ego and the first opponent, then '2', '3', ...
        self.timer = timer
        self.pose = None
        self.home = None
        self.vel = (0.0, 0.0, 0.0)
        self.cmd = None  # (speed, steer, source)
        self.collision = False
        self.seen = 0.0


class Overlay:

    def __init__(self, sub):
        self.sub = sub
        self.data = None
        self.error = None
        self.markers = None
        self.dirty = False


class WebBridge(Node):

    def __init__(self):
        super().__init__('web_bridge')

        def param(name, default):
            return self.declare_parameter(name, default).value
        self.host = param('host', '127.0.0.1')
        self.port = param('port', 8080)
        self.web_dir = param('web_dir', '') or os.path.join(
            get_package_share_directory('f1tenth_web_bridge'), 'web')
        self.rate = param('rate_hz', 30.0)
        self.ego_ns = param('ego_namespace', 'ego_racecar')
        self.opp_ns = param('opp_namespace', 'opp_racecar')
        self.odom_topic = param('odom_topic', 'odom')
        self.scan_topic = param('scan_topic', 'scan')
        self.drive_topic = param('drive_topic', 'drive')
        self.opp_drive_topic = param('opp_drive_topic', 'opp_drive')
        self.half_width = param('start_line_half_width', 1.5)
        self.min_lap_m = param('min_lap_m', 5.0)
        self.laser = (0.275, 0.0, 0.0)  # replaced by the value on /tf as soon as it is seen

        self.loop = None
        self.hub = None
        self.commands = queue.SimpleQueue()
        self.cars = {}
        self.overlays = {}
        self.wanted = set()
        self.start_line = None
        self.paused = False
        self.scan_raw = None
        self.map_version = 0
        self.placing = None     # {'targets': {name: pose}, 'due': t, 'until': t}
        self.teleop = None      # (client, deadline)
        self.last_topics = None

        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.goal_pubs = {}
        self.pause_pub = self.create_publisher(Bool, '/pause_sim', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Bool, '/pause_sim', self.on_pause, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        # Raw: the sim publishes scans at 250 Hz, only the frames we send get decoded.
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 1, raw=True)
        self.tf_sub = self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        self.add_car(self.ego_ns, '', self.drive_topic)

        self.create_timer(0.02, self.guard(self.run_commands))
        self.create_timer(1.0 / self.rate, self.guard(self.send_state))
        self.create_timer(OVERLAY_PERIOD_S, self.guard(self.send_overlays))
        self.create_timer(1.0, self.guard(self.discover))

    def guard(self, fn):
        """One malformed message must not take the whole backend down."""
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

    def command(self, msg):
        """Called on the tornado thread."""
        self.commands.put(msg)

    def _send(self, fn, *args):
        self.loop.add_callback(fn, *args)

    def publish_json(self, key, msg, sticky=True):
        self._send(self.hub.publish, key,
                   json.dumps(msg, separators=(',', ':'), allow_nan=False), sticky)

    # ---- cars -----------------------------------------------------------

    def add_car(self, name, suffix, drive_topic):
        car = Car(name, suffix, LapTimer(self.half_width, self.min_lap_m))
        car.timer.set_line(self.start_line)
        self.cars[name] = car
        self.create_subscription(Odometry, f'{name}/{self.odom_topic}',
                                 self.guard(lambda m: self.on_odom(car, m)), 10)
        self.create_subscription(Bool, f'{name}/collision',
                                 self.guard(lambda m: self.on_collision(car, m)), 10)
        self.create_subscription(AckermannDriveStamped, drive_topic,
                                 lambda m: self.on_drive(car, m), 10)
        if name != self.ego_ns:
            self.goal_pubs[name] = self.create_publisher(PoseStamped, '/goal_pose' + suffix, 10)

    def on_odom(self, car, msg):
        pose = cv.pose2d(msg.pose.pose)
        if not all(map(math.isfinite, pose)):
            return
        t = msg.twist.twist
        car.vel = (t.linear.x, t.linear.y, t.angular.z)
        car.pose = pose
        car.seen = time.monotonic()
        if car.home is None:
            car.home = pose
            if car.name == self.ego_ns and self.start_line is None:
                self.set_start_line(pose)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if car.timer.update(stamp, pose[0], pose[1]):
            self.send_laps()

    def on_collision(self, car, msg):
        car.collision = msg.data
        if msg.data and car.pose and car.timer.hit(car.pose[0], car.pose[1]):
            self.send_laps()

    def on_drive(self, car, msg):
        car.cmd = (msg.drive.speed, msg.drive.steering_angle, 'drive')

    def on_cmd_vel(self, msg):
        z = msg.angular.z
        steer = TELEOP_STEER if z > 0 else -TELEOP_STEER if z < 0 else 0.0
        self.cars[self.ego_ns].cmd = (msg.linear.x, steer, 'cmd_vel')

    def on_scan(self, raw):
        self.scan_raw = raw

    def on_pause(self, msg):
        self.paused = msg.data

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id.lstrip('/') == self.ego_ns + '/laser':
                tr = t.transform
                self.laser = (tr.translation.x, tr.translation.y, cv.yaw_of(tr.rotation))
                self.destroy_subscription(self.tf_sub)  # fixed mount, once is enough
                return

    def on_map(self, msg):
        i = msg.info
        self.map_version += 1
        meta = {
            'type': 'map', 'url': f'/api/map.png?v={self.map_version}',
            'width': i.width, 'height': i.height, 'resolution': i.resolution,
            'origin': cv.pose_out(cv.pose2d(i.origin)),
        }
        self._send(self.hub.set_map, cv.grid_png(msg.data, i.width, i.height), json.dumps(meta))

    # ---- outgoing -------------------------------------------------------

    def send_state(self):
        now = time.monotonic()
        cars = []
        for car in self.cars.values():
            if car.pose is None:
                continue
            tm = car.timer
            cars.append({
                'id': car.name, 'pose': cv.pose_out(car.pose),
                'speed': cv.num(car.vel[0]), 'speed_lateral': cv.num(car.vel[1]),
                'yaw_rate': cv.num(car.vel[2]),
                'command': car.cmd and {'speed': cv.num(car.cmd[0]), 'steer': cv.num(car.cmd[1]),
                                        'source': car.cmd[2]},
                'collision': car.collision,
                'age': round(now - car.seen, 3),
                'lap': {'count': len(tm.laps), 'last': tm.last, 'best': tm.best,
                        'current': None if tm.current is None else round(tm.current, 3)},
            })
        self.publish_json('state', {
            'type': 'state', 'paused': self.paused,
            'can_pause': self.count_subscribers('/pause_sim') > 1,  # our own is one of them
            'can_teleop': self.count_subscribers('/cmd_vel') > 1,
            'cars': cars, 'scan': self.scan_out(),
        }, sticky=False)

    def scan_out(self):
        ego = self.cars[self.ego_ns]
        if self.scan_raw is None or ego.pose is None:
            return None
        s = deserialize_message(self.scan_raw, LaserScan)
        return {
            'car': ego.name, 'pose': cv.pose_out(cv.compose(ego.pose, self.laser)),
            'angle_min': cv.num(s.angle_min, 6), 'angle_increment': cv.num(s.angle_increment, 8),
            'ranges_mm': cv.scan_ranges_mm(s.ranges, s.range_min, s.range_max),
        }

    def send_laps(self):
        self.publish_json('laps', {
            'type': 'laps',
            'start_line': self.start_line and {'pose': cv.pose_out(self.start_line),
                                               'half_width': self.half_width},
            'cars': [{'id': c.name, 'laps': c.timer.laps, 'collisions': c.timer.collisions}
                     for c in self.cars.values()],
        })

    # ---- overlays -------------------------------------------------------

    def discover(self):
        topics = []
        opp = re.compile(rf'^/{re.escape(self.opp_ns)}(\d*)/{re.escape(self.odom_topic)}$')
        for name, types in self.get_topic_names_and_types():
            if name.startswith('/goal_pose'):
                continue  # our own reset topics, not something to draw
            m = opp.match(name)
            if m and self.opp_ns + m[1] not in self.cars:
                self.add_car(self.opp_ns + m[1], m[1], self.opp_drive_topic + m[1])
                self.send_laps()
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
            overlay = Overlay(None)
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
        if car and car.pose and part == 'base_link':
            return car.pose
        if car and car.pose and part == 'laser':
            return cv.compose(car.pose, self.laser)
        raise LookupError(f"frame '{frame_id}' is not known; use map, "
                          f'{self.ego_ns}/base_link or {self.ego_ns}/laser')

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
            except (KeyError, TypeError, ValueError, OverflowError) as e:
                text = f'missing field {e}' if isinstance(e, KeyError) else str(e)
                self.publish_error(msg, text)
        self.step_placing()
        if self.teleop and time.monotonic() > self.teleop[1]:
            self.stop_teleop()

    def publish_error(self, msg, text):
        self._send(self.hub.reply, msg.get('client'),
                   json.dumps({'type': 'error', 'command': str(msg.get('type')), 'message': text}))

    @staticmethod
    def number(msg, key):
        v = msg[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"'{key}' must be a finite number")
        return float(v)

    def pose_arg(self, msg):
        return tuple(self.number(msg, k) for k in ('x', 'y', 'yaw'))

    def cmd_overlays(self, msg):
        self.wanted = set(msg['topics'])
        self.sync_overlays()

    def cmd_disconnect(self, msg):
        if self.teleop and self.teleop[0] == msg['client']:
            self.stop_teleop()

    def cmd_pause(self, msg):
        if not isinstance(msg['paused'], bool):
            raise ValueError("'paused' must be true or false")
        if self.count_subscribers('/pause_sim') < 2:
            raise ValueError('this simulator version cannot be paused')
        self.paused = msg['paused']
        self.pause_pub.publish(Bool(data=self.paused))

    def cmd_place(self, msg):
        car = self.cars.get(str(msg['car']))
        if car is None:
            raise ValueError(f"no car {msg['car']!r}")
        pose = self.pose_arg(msg)
        car.home = pose
        self.place({car.name: pose})

    def cmd_reset(self, msg):
        self.place({c.name: c.home for c in self.cars.values() if c.home})

    def cmd_start_line(self, msg):
        self.set_start_line(self.pose_arg(msg))

    def cmd_clear_laps(self, msg):
        for car in self.cars.values():
            car.timer.clear()
        self.send_laps()

    def cmd_teleop(self, msg):
        speed, steer = self.number(msg, 'speed'), self.number(msg, 'steer')
        if self.count_subscribers('/cmd_vel') < 2:
            raise ValueError('the simulator is not listening to /cmd_vel; set kb_teleop: True')
        self.send_cmd_vel(speed, steer)
        self.teleop = (msg['client'], time.monotonic() + TELEOP_TIMEOUT_S)

    def stop_teleop(self):
        self.teleop = None
        self.send_cmd_vel(0.0, 0.0)

    def send_cmd_vel(self, speed, steer):
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = steer
        self.cmd_vel_pub.publish(msg)

    def set_start_line(self, line):
        self.start_line = line
        for car in self.cars.values():
            car.timer.set_line(line)
        self.send_laps()

    def place(self, targets):
        """Move cars. The sim ignores poses while paused, so resume just long enough."""
        # Merge with a move still in progress, or its pause state would be lost.
        old = self.placing or {'targets': {}, 'repause': self.paused}
        now = time.monotonic()
        self.placing = {'targets': {**old['targets'], **targets}, 'repause': old['repause'],
                        'sent': False, 'due': now + (0.1 if old['repause'] else 0.0),
                        'until': now + 1.0}
        if self.paused:
            self.paused = False
            self.pause_pub.publish(Bool(data=False))

    def step_placing(self):
        p = self.placing
        now = time.monotonic()
        if p is None or now < p['due']:
            return
        if not p['sent']:
            p['sent'] = True
            p['sent_at'] = now
            for name, pose in p['targets'].items():
                self.send_pose(self.cars[name], pose)
            if not p['repause']:
                self.placing = None
            return
        arrived = all(self.cars[n].seen > p['sent_at']
                      and math.dist(self.cars[n].pose[:2], t[:2]) < 0.5
                      for n, t in p['targets'].items())
        if arrived or now > p['until']:
            self.placing = None
            self.paused = True
            self.pause_pub.publish(Bool(data=True))

    def send_pose(self, car, pose):
        car.timer.abort()
        if car.name == self.ego_ns:
            msg = PoseWithCovarianceStamped()
            target, pub = msg.pose.pose, self.initialpose_pub
        else:
            msg = PoseStamped()
            target, pub = msg.pose, self.goal_pubs[car.name]
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        target.position.x, target.position.y = pose[0], pose[1]
        target.orientation.z = math.sin(pose[2] / 2)
        target.orientation.w = math.cos(pose[2] / 2)
        pub.publish(msg)


def main():
    rclpy.init()
    node = WebBridge()
    loop = tornado.ioloop.IOLoop.current()
    hub = Hub(node.command)
    hub.sticky['hello'] = json.dumps({'type': 'hello', 'protocol': PROTOCOL,
                                      'rate_hz': node.rate, 'ego': node.ego_ns})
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
