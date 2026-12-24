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
from geometry_msgs.msg import PointStamped, PoseArray, PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tornado.ioloop
from visualization_msgs.msg import Marker, MarkerArray

from . import convert as cv
from .laps import LapTimer
from .server import Hub, INTERNAL as HUB_INTERNAL, make_app

INTERNAL = set(HUB_INTERNAL)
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
        self.markers = None
        self.dirty = False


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
                    raise ValueError(f"{msg.get('type')!r} is not available in {self.MODE} mode")
                handler(msg)
            except (KeyError, TypeError, ValueError, OverflowError, OSError) as e:
                text = f'missing field {e}' if isinstance(e, KeyError) else str(e)
                self._send(self.hub.reply, msg.get('client'), json.dumps(
                    {'type': 'error', 'command': str(msg.get('type')), 'message': text}))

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

