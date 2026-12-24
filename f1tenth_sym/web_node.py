"""What the simulator and the watch node share: everything between ROS and the web GUI.

All ROS work lives on the executor thread, all web work on the tornado thread. They only
meet in WebNode.command() (web -> ROS queue) and WebNode._send().
"""
import json
import math
import os
import queue
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped,
                               PoseWithCovarianceStamped)
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan, PointCloud2
import tornado.ioloop
from visualization_msgs.msg import Marker, MarkerArray

from . import convert as cv
from .cartographer import Cartographer
from .laps import LapTimer
from .server import Hub, INTERNAL as HUB_INTERNAL, make_app

INTERNAL = set(HUB_INTERNAL)
PROTOCOL = 1
OVERLAY_TYPES = {
    'nav_msgs/msg/OccupancyGrid': OccupancyGrid,
    'nav_msgs/msg/Path': Path,
    'visualization_msgs/msg/Marker': Marker,
    'visualization_msgs/msg/MarkerArray': MarkerArray,
    'geometry_msgs/msg/PoseArray': PoseArray,
    'geometry_msgs/msg/PoseStamped': PoseStamped,
    'geometry_msgs/msg/PointStamped': PointStamped,
    'sensor_msgs/msg/LaserScan': LaserScan,
    'sensor_msgs/msg/PointCloud2': PointCloud2,
}
OVERLAY_PERIOD_S = 0.1
VALUE_PERIOD_S = 0.2
HIDDEN_TOPICS = {'/rosout', '/parameter_events'}


class Car:

    def __init__(self, index, name, timer):
        self.index = index
        self.name = name
        self.timer = timer


class Overlay:

    def __init__(self):
        self.sub = None
        self.data = None
        self.error = None
        self.raw = None      # newest message of a type that is shown as text
        self.markers = None
        self.dirty = False
        self.sent = 0.0


class WebNode(Node):
    """Subclasses set up self.cars and self.ego, then implement the methods below."""

    MODE = ''

    def __init__(self, **kwargs):
        super().__init__('f1tenth_sym', **kwargs)
        self.share = get_package_share_directory('f1tenth_sym')
        self.host = self.param('host', '127.0.0.1')
        self.port = self.param('port', 8080)
        self.web_dir = self.param('web_dir', '') or os.path.join(self.share, 'web')
        self.rate = self.param('gui_rate_hz', 30.0)
        self.half_width = self.param('start_line_half_width', 1.5)
        self.min_lap_m = self.param('min_lap_m', 5.0)

        self.loop = None
        self.hub = None
        self.commands = queue.SimpleQueue()
        self.overlays = {}
        self.wanted = set()
        self.last_topics = None
        self.map_version = 0
        self.start_line = None
        # Only used when someone sets the initial pose in the GUI. It exists from the start
        # because a new publisher needs a moment until the others have found it.
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cartographer = Cartographer(self, self.param('cartographer_config', ''))
        self.asked_by = None    # the browser that set the initial pose

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def add_car(self, index, name):
        return Car(index, name, LapTimer(self.half_width, self.min_lap_m))

    def start_timers(self):
        self.create_timer(0.02, self.guard(self.run_commands))
        self.create_timer(1.0 / self.rate, self.guard(self.send_state))
        self.create_timer(OVERLAY_PERIOD_S, self.guard(self.send_overlays))
        self.create_timer(1.0, self.guard(self.discover))

    def vehicle_info(self):
        raise NotImplementedError

    def send_map(self):
        raise NotImplementedError

    def send_state(self):
        raise NotImplementedError

    def frame_pose(self, frame_id):
        """Pose of a frame in the map; LookupError if it is not known."""
        raise NotImplementedError

    def guard(self, fn):
        """One malformed message must not take the whole node down."""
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
        hub.sticky['hello'] = json.dumps({
            'type': 'hello', 'protocol': PROTOCOL, 'mode': self.MODE, 'rate_hz': self.rate,
            'ego': self.ego.name, 'vehicle': self.vehicle_info(),
            'commands': sorted({m[4:] for m in dir(self) if m.startswith('cmd_')} - INTERNAL
                               | {'subscribe', 'unsubscribe'})})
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

    def publish_map(self, name, available, data, width, height, resolution, origin):
        self.map_version += 1
        self._send(self.hub.set_map, cv.grid_png(data, width, height), json.dumps({
            'type': 'map', 'name': name, 'available': available,
            'url': f'/api/map.png?v={self.map_version}',
            'width': width, 'height': height, 'resolution': round(resolution, 7),
            'origin': cv.pose_out(origin)}))

    # ---- laps -----------------------------------------------------------

    @staticmethod
    def lap_info(timer):
        return {'count': len(timer.laps), 'last': timer.last, 'best': timer.best,
                'current': None if timer.current is None else round(timer.current, 3)}

    def set_start_line(self, pose):
        self.start_line = pose
        for car in self.cars.values():
            car.timer.set_line(pose)

    def send_laps(self):
        if self.hub is None:
            return
        self.publish_json('laps', {
            'type': 'laps',
            'start_line': None if self.start_line is None else {
                'pose': cv.pose_out(self.start_line), 'half_width': self.half_width},
            'cars': [{'id': c.name, 'laps': c.timer.laps, 'collisions': c.timer.collisions}
                     for c in self.cars.values()],
        })

    # ---- overlays -------------------------------------------------------

    def discover(self):
        """List what is really published right now, under its real name."""
        topics = []
        for name, types in sorted(self.get_topic_names_and_types()):
            if name in HIDDEN_TOPICS:
                continue
            nodes = sorted({i.node_name for i in self.get_publishers_info_by_topic(name)})
            if name == '/initialpose' and nodes == [self.get_name()]:
                continue  # nothing is sent on it
            if nodes:  # a topic someone only waits for is not published
                topics.append({'topic': name, 'msg_type': types[0], 'nodes': nodes})
        if topics != self.last_topics:
            self.last_topics = topics
            self.publish_json('topics', {'type': 'topics', 'topics': topics})
        self.on_topics({t['topic']: t['msg_type'] for t in topics})
        self.sync_overlays()

    @staticmethod
    def choose(topics, kind, current, default, taken):
        """The published topic to use for one input: the current one while it is alive, else
        the usual name, else the only one of that type. None if there is nothing to change."""
        if current in topics:
            return None
        if default in topics:
            return default
        same = [n for n, k in topics.items() if k == kind and n not in taken]
        return same[0] if len(same) == 1 else None

    def on_topics(self, topics):
        """Called every second with {name: type} of the published topics."""

    def tell_localization(self, pose, client=None):
        """Give localization the base pose: on /initialpose for MCL, like the RViz button, and
        through its services for Cartographer. Returns the stamp of the message."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2)
        for i, v in ((0, 0.25), (7, 0.25), (35, 0.0685)):  # what RViz sends
            msg.pose.covariance[i] = v
        self.initial_pub.publish(msg)
        if self.cartographer.running():
            self.asked_by = client
            self.cartographer.set_pose(self.refined(pose))
        return msg.header.stamp

    def refined(self, pose):
        """A pose clicked on the map, made exact where the sensors allow it."""
        return pose

    def sensor_frame(self, frame_id):
        """(pose of a sensor frame, True if that is relative to the car and not to the map)."""
        return self.frame_pose(frame_id), False

    @staticmethod
    def where_is(frame_id, localization, pose):
        """Map pose of a frame as the running localization sees it, like RViz would."""
        frame = frame_id.lstrip('/')
        if frame == 'map':
            return (0.0, 0.0, 0.0)
        on_car = localization.frames.on_car(frame)
        if on_car is None and frame == 'laser':
            on_car = localization.default_mount
        if on_car is not None:
            if pose is None:
                raise LookupError('the car has no position yet')
            return cv.compose(pose, on_car)
        found = localization.frames.to_map(frame)
        if found is None:
            raise LookupError(f"frame '{frame_id}' is not connected to map on /tf")
        return found[0]

    def sync_overlays(self):
        types = {t['topic']: t['msg_type'] for t in self.last_topics or []}
        for topic in list(self.overlays):
            if topic not in self.wanted:
                gone = self.overlays.pop(topic)
                if gone.sub:
                    self.destroy_subscription(gone.sub)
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
            self.overlays[topic] = overlay
            handler = self.on_overlay
            cls = OVERLAY_TYPES.get(types[topic])
            if cls is None:
                handler = self.on_value
                try:
                    cls = get_message(types[topic])
                except (AttributeError, ImportError, ValueError):
                    overlay.error = f'{types[topic]} is not installed on this computer'
                    overlay.dirty = True
                    continue
            overlay.sub = self.create_subscription(
                cls, topic, self.guard(lambda m, o=overlay, h=handler: h(o, m)), qos)

    def on_value(self, o, msg):
        o.raw = msg  # converted only when it is sent
        o.dirty = True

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
                local = False
                if isinstance(msg, (LaserScan, PointCloud2)):
                    frame, local = self.sensor_frame(msg.header.frame_id)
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
                elif isinstance(msg, OccupancyGrid):
                    o.data = {'kind': 'points', 'points': cv.wall_points(frame, msg)}
                elif isinstance(msg, LaserScan):
                    o.data = {'kind': 'points', 'points': cv.scan_points(frame, msg)}
                elif isinstance(msg, PointCloud2):
                    o.data = {'kind': 'points', 'points': cv.cloud_points(frame, msg)}
                else:
                    o.data = {'kind': 'point', 'point': cv.points_out(frame, [msg.point])[0]}
                if local:
                    o.data['local'] = True
            o.error = None
        except (LookupError, ValueError) as e:
            o.error = str(e)

    def send_overlays(self):
        now = time.monotonic()
        for topic, o in self.overlays.items():
            if o.markers and o.markers.expire(now):
                o.dirty = True
            if not o.dirty:
                continue
            if o.raw is not None and now - o.sent < VALUE_PERIOD_S:
                continue
            o.dirty, o.sent = False, now
            if o.raw is not None:
                data = {'kind': 'values', 'values': cv.values_out(o.raw)}
            elif o.markers:
                data = {'kind': 'markers', 'markers': o.markers.items()}
            else:
                data = o.data or {'kind': None}
            self.publish_json('overlay:' + topic,
                              {'type': 'overlay', 'topic': topic, 'error': o.error, **data})

    # ---- commands from the GUI ------------------------------------------

    def reply_error(self, client, command, text):
        self._send(self.hub.reply, client, json.dumps(
            {'type': 'error', 'command': command, 'message': text}))

    def run_commands(self):
        try:
            self.cartographer.poll()
        except ValueError as e:
            self.reply_error(self.asked_by, 'initial_pose', str(e))
        while True:
            try:
                msg = self.commands.get_nowait()
            except queue.Empty:
                break
            handler = getattr(self, 'cmd_' + str(msg.get('type')), None)
            try:
                if handler is None:
                    raise ValueError(f"{msg.get('type')!r} is not available in {self.MODE} mode")
                handler(msg)
            except (KeyError, TypeError, ValueError, OverflowError, OSError) as e:
                text = f'missing field {e}' if isinstance(e, KeyError) else str(e)
                self.reply_error(msg.get('client'), str(msg.get('type')), text)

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

    def cmd_start_line(self, msg):
        self.set_start_line(self.pose_arg(msg))
        self.send_laps()

    def cmd_clear_laps(self, msg):
        for car in self.cars.values():
            car.timer.clear()
        self.send_laps()


def run(node_class):
    rclpy.init()
    try:
        node = node_class()
    except (OSError, ValueError, KeyError) as e:
        rclpy.logging.get_logger('f1tenth_sym').fatal(f'Cannot start: {e}')
        sys.exit(1)
    loop = tornado.ioloop.IOLoop.current()
    hub = Hub(node.command)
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

