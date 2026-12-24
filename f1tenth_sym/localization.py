"""Where the car believes it is, from whatever localization the team runs.

Cartographer, AMCL, slam_toolbox and EKFs only share one thing: a map -> ... -> base_link
chain on /tf. That comes first. Nodes that only publish a pose message are found by type.
"""
from collections import deque
import math
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from . import convert as cv

ODOMETRY = 'nav_msgs/msg/Odometry'
WITH_COVARIANCE = 'geometry_msgs/msg/PoseWithCovarianceStamped'
POSE_TYPES = {ODOMETRY: Odometry, WITH_COVARIANCE: PoseWithCovarianceStamped,
              'geometry_msgs/msg/PoseStamped': PoseStamped}
TF_HOLD_S = 1.0     # as long as /tf was heard this recently, pose messages are ignored
JUMP_M = 0.25       # a step this much longer than the car can drive is a jump
JUMP_RAD = 0.35
TURN_RAD_S = 8.0


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Frames:
    """The part of tf2 needed here. No ROS objects, 2D only."""

    def __init__(self, base):
        self.base = base
        self.moving = {}  # child -> (parent, pose, stamp, heard)
        self.fixed = {}   # child -> (parent, pose)

    def set_fixed(self, parent, child, pose):
        self.fixed[child] = (parent, pose)

    def set_moving(self, parent, child, pose, stamp, heard):
        self.moving[child] = (parent, pose, stamp, heard)

    def on_car(self, frame):
        """Pose of a frame bolted to the car relative to base, or None."""
        pose = (0.0, 0.0, 0.0)
        for _ in range(20):  # a broken tree could contain a loop
            if frame == self.base:
                return pose
            if frame not in self.fixed:
                return None
            frame, step = self.fixed[frame]
            pose = cv.compose(step, pose)
        return None

    def to_map(self, frame):
        """(pose in map, frame names from map down, stamp, heard), or None.

        stamp belongs to the link next to the car. heard is the oldest link: when map -> odom
        stops, the position is stale however fast the wheel odometry keeps coming."""
        pose, names, stamp, heard = (0.0, 0.0, 0.0), [frame], None, math.inf
        for _ in range(20):
            if frame == 'map':
                return pose, names[::-1], stamp, heard
            if frame in self.moving:
                frame, step, t, h = self.moving[frame]
                stamp, heard = t if stamp is None else stamp, min(heard, h)
            elif frame in self.fixed:
                frame, step = self.fixed[frame]
            else:
                return None
            names.append(frame)
            pose = cv.compose(step, pose)
        return None

    def locate(self, default_mount):
        """Like to_map for base, also when localization moves the laser frame instead
        (particle_filter publishes map -> laser)."""
        found = self.to_map(self.base)
        if found and found[2] is not None:
            return found
        for frame in list(self.moving):
            mount = self.on_car(frame)
            if mount is None and frame == 'laser':
                mount = default_mount
            if mount is None or frame == self.base:
                continue
            found = self.to_map(frame)
            if found:
                return (cv.compose(found[0], cv.inverse(mount)),) + found[1:]
        return None


class Localization:
    """Follows one source and calls on_pose(stamp, base pose, message or None)."""

    def __init__(self, node, base, pose_frame, default_mount, topic, on_pose, use_tf=True):
        self.node = node
        self.frames = Frames(base)
        self.pose_frame = pose_frame
        self.default_mount = default_mount
        self.topic = topic          # '' finds one
        self.on_pose = on_pose
        self.on_other = lambda topic: None  # told about Odometry that is not in the map
        self.speed = lambda: None   # best known speed, for judging jumps
        self.subs = {}
        self.chosen = topic
        self.pose = None
        self.last = None            # (stamp, pose)
        self.heard = None           # when, on the monotonic clock
        self.tf_heard = -math.inf
        self.source = None          # {'topic': ..., 'frames': [...]}
        self.jumps = 0
        self.jump_size = None
        self.jump_at = None
        self.recent = deque(maxlen=5)
        if use_tf:
            fast = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(TFMessage, '/tf', node.guard(self.on_tf), fast)
        node.create_subscription(
            TFMessage, '/tf_static', node.guard(self.on_static_tf),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.BEST_EFFORT))

    @staticmethod
    def links(msg):
        for t in msg.transforms:
            p = t.transform.translation
            pose = (p.x, p.y, cv.yaw_of(t.transform.rotation))
            if all(map(math.isfinite, pose)):
                yield (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'), pose,
                       seconds(t.header.stamp))

    def on_static_tf(self, msg):
        for parent, child, pose, _ in self.links(msg):
            self.frames.set_fixed(parent, child, pose)

    def on_tf(self, msg):
        now = time.monotonic()
        for parent, child, pose, stamp in self.links(msg):
            self.frames.set_moving(parent, child, pose, stamp, now)
        if self.topic:
            return
        found = self.frames.locate(self.default_mount)
        if found:
            pose, names, stamp, heard = found
            self.tf_heard = heard
            self.accept(stamp, pose, None, heard, {'topic': '/tf', 'frames': names})

    def on_message(self, topic, msg):
        in_map = msg.header.frame_id.lstrip('/') == 'map'
        if isinstance(msg, Odometry) and not in_map and self.topic != topic:
            self.on_other(topic)
        if self.topic != topic and (
                time.monotonic() - self.tf_heard < TF_HOLD_S or self.chosen not in ('', topic)
                or not in_map):
            return
        self.chosen = topic
        inner = msg.pose if isinstance(msg, PoseStamped) else msg.pose.pose
        pose = cv.pose2d(inner)
        if not all(map(math.isfinite, pose)):
            return
        child = getattr(msg, 'child_frame_id', '') or self.pose_frame
        self.accept(seconds(msg.header.stamp), cv.compose(pose, cv.inverse(self.mount(child))),
                    msg, time.monotonic(), {'topic': topic, 'frames': []})

    def accept(self, stamp, pose, msg, heard, source):
        if self.last:
            dt = stamp - self.last[0]
            if -1.0 < dt <= 0:
                self.heard = heard
                return
            self.check_jump(dt, pose)
        self.last, self.pose, self.heard, self.source = (stamp, pose), pose, heard, source
        self.on_pose(stamp, pose, msg)

    def check_jump(self, dt, pose):
        if not 0 < dt < 1.0:
            return
        before, v = self.last[1], self.speed()
        step = math.dist(pose[:2], before[:2])
        turn = abs(math.remainder(pose[2] - before[2], math.tau))
        reach = (10.0 if v is None else abs(v) + 2.0) * dt
        if step > reach + JUMP_M or turn > TURN_RAD_S * dt + JUMP_RAD:
            self.jumps += 1
            self.jump_size = step
            self.jump_at = time.monotonic()

    def jump_out(self):
        return {'count': self.jumps,
                'size': None if self.jump_size is None else cv.num(self.jump_size, 3),
                'ago': None if self.jump_at is None else round(
                    time.monotonic() - self.jump_at, 1)}

    def mount(self, frame_id):
        """Pose on the car of a frame named by a localization node or a LiDAR driver."""
        frame = frame_id.lstrip('/')
        pose = self.frames.on_car(frame) or self.frames.on_car(frame.rsplit('/', 1)[-1])
        if pose is None:
            pose = self.default_mount
            if frame != 'laser':
                self.node.get_logger().warning(
                    f"no /tf_static for '{frame_id}', using lidar_mount {pose}",
                    throttle_duration_sec=60.0)
        return pose

    def discover(self, topics, skip):
        """topics: {name: type} published now. Listen to everything that could be a pose."""
        for name, kind in topics.items():
            wanted = name == self.topic if self.topic else (
                kind in (ODOMETRY, WITH_COVARIANCE) and name not in skip)
            if name in self.subs or not wanted or kind not in POSE_TYPES:
                continue
            self.subs[name] = self.node.create_subscription(
                POSE_TYPES[kind], name,
                self.node.guard(lambda m, n=name: self.on_message(n, m)),
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        if self.chosen and not self.topic and self.chosen not in topics:
            self.chosen = ''  # it is gone, another one may take over
