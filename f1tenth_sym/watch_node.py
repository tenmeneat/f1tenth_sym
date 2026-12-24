"""ROS 2 node: shows a real car (or a rosbag) in the GUI. It never sends commands.

The only thing it tells the car is an initial pose, when someone sets one in the GUI.
"""
from collections import deque
import math
import time

import numpy as np
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # only needed for battery and motor faults
    VescStateStamped = None

from . import convert as cv
from .localization import Localization, seconds
from .scan_match import refine
from .web_node import run, WebNode

JUMP_M = 1.0       # more than this between two poses, and faster than JUMP_MPS,
JUMP_MPS = 25.0    # is localization correcting itself, not driving
GAP_S = 1.0        # the start line may have been crossed unseen in a longer gap
STALE_S = 0.5      # a value this much older than the newest one is no longer the car's state
JOYSTICK_S = 0.2   # how long ackermann_mux lets the joystick block /drive (mux.yaml)
YAW_RATE_S = 0.2   # yaw rate is the turn of the localized pose over this long

SCAN = 'sensor_msgs/msg/LaserScan'
DRIVE = 'ackermann_msgs/msg/AckermannDriveStamped'
ROLE_KEY = {'speed': 'odom'}  # role -> key in self.seen where they differ
GRID = 'nav_msgs/msg/OccupancyGrid'


class WatchNode(WebNode):

    MODE = 'watch'

    def __init__(self):
        super().__init__(enable_rosout=False, start_parameter_services=False)
        param = self.param
        self.base_frame = param('base_frame', 'base_link').lstrip('/')
        self.where = Localization(
            self, self.base_frame, param('pose_frame', 'laser'),
            tuple(param('lidar_mount', [0.27, 0.0, 0.0])), param('pose_topic', ''), self.moved)
        self.where.speed = self.speed
        self.where.on_other = self.on_other_odometry
        self.vehicle = {k: param('vehicle.' + k, v) for k, v in {
            'length': 0.58, 'width': 0.31, 'wheelbase': 0.33, 'center_offset': 0.165,
            'max_steer': 0.41, 'max_speed': 10.0}.items()}
        line = self.declare_parameter(
            'start_line', None, ParameterDescriptor(dynamic_typing=True)).value

        self.ego = self.add_car(0, param('car_name', 'ego_racecar'))
        self.cars = {self.ego.name: self.ego}
        self.auto_line = line is None
        if line is not None:
            if len(line) != 3:
                raise ValueError('start_line must be [x, y, yaw]')
            self.set_start_line(tuple(map(float, line)))

        self.grid = None
        self.pose_speed = None
        self.wheels = None
        self.vesc = None
        self.poses = deque(maxlen=100)  # (stamp, base pose), to place a scan where it was taken
        self.turn = deque(maxlen=100)   # the same without jumps, for the yaw rate
        self.first_stamp = None
        self.began = time.monotonic()   # runs until the first position gives the car's clock
        self.scan = None
        self.sent = None                # what reached the motor controller
        self.wish = None                # what the algorithm asks for
        self.seen = dict.fromkeys(('pose', 'odom', 'scan', 'command', 'drive', 'joystick', 'vesc'))

        # role -> (message type, topic, callback). Names are the f1tenth_system defaults; if
        # nobody publishes one but there is exactly one topic of that type, that one is used.
        sensor = qos_profile_sensor_data  # best effort connects to every publisher
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.roles = {
            'speed': (Odometry, param('odom_topic', '/odom'), self.on_odom, sensor),
            'scan': (LaserScan, param('scan_topic', '/scan'), self.on_scan, sensor),
            'map': (OccupancyGrid, param('map_topic', '/map'), self.on_map, latched),
            'drive': (AckermannDriveStamped, param('drive_topic', '/drive'), self.on_drive,
                      sensor),
            'command': (AckermannDriveStamped, param('command_topic', '/ackermann_cmd'),
                        self.on_command, sensor),
            'joystick': (AckermannDriveStamped, param('joystick_topic', '/teleop'),
                         self.on_joystick, sensor),
        }
        if VescStateStamped:
            self.roles['vesc'] = (VescStateStamped, param('vesc_topic', '/sensors/core'),
                                  self.on_vesc, sensor)
        else:
            self.get_logger().warning('vesc_msgs is not installed here, so the GUI cannot show '
                                      'battery voltage and motor faults')
        self.usual = {role: r[1] for role, r in self.roles.items()}
        self.subs = {}
        for role in self.roles:
            self.listen(role)
        self.start_timers()

    # ---- incoming topics ------------------------------------------------

    def listen(self, role):
        cls, topic, callback, qos = self.roles[role]
        if role in self.subs:
            self.destroy_subscription(self.subs[role])
        self.subs[role] = self.create_subscription(cls, topic, self.guard(callback), qos)

    def on_topics(self, topics):
        taken = {r[1] for r in self.roles.values()} | {self.where.chosen}
        for role, kind in (('scan', SCAN), ('map', GRID), ('drive', DRIVE)):
            found = self.choose(topics, kind, self.roles[role][1], self.usual[role], taken)
            if found:
                self.use(role, found)
        self.where.discover(topics, skip={self.roles['speed'][1]})

    def use(self, role, topic):
        cls, old, callback, qos = self.roles[role]
        self.get_logger().info(f'{old} is not published, using {topic} instead')
        self.roles[role] = (cls, topic, callback, qos)
        self.listen(role)

    def on_other_odometry(self, topic):
        """An Odometry outside the map frame is wheel odometry, whatever its name."""
        if self.count_publishers(self.roles['speed'][1]) == 0:
            self.use('speed', topic)

    def on_pose(self, msg):
        """A pose message handed over directly, as the only source."""
        self.where.on_message(self.where.topic or '/pose', msg)

    def moved(self, stamp, pose, msg):
        timer = self.ego.timer
        moved_line = False
        if self.poses:
            before, last = self.poses[-1]
            dt = stamp - before
            step = math.dist(pose[:2], last[:2])
            restarted = dt < -1.0  # a bag started over, or the car's clock was set
            if dt <= 0 and not restarted:
                return
            if restarted:
                self.poses.clear()
                self.first_stamp = None
            jumped = step > JUMP_M and step > JUMP_MPS * dt
            if restarted or jumped:
                self.turn.clear()
            if restarted or jumped or dt > GAP_S:
                timer.abort()
            moved_line = jumped and not timer.laps  # the first position was a wrong guess
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.pose_speed = msg.twist.twist.linear.x if isinstance(msg, Odometry) else None
        self.poses.append((stamp, pose))
        self.turn.append((stamp, pose[2]))
        while stamp - self.turn[0][0] > YAW_RATE_S + 1e-6:
            self.turn.popleft()
        if self.auto_line and (self.start_line is None or moved_line):
            self.set_start_line(pose)
            self.send_laps()
        if timer.update(stamp, pose[0], pose[1]):
            self.send_laps()

    def on_scan(self, msg):
        self.scan = msg
        self.seen['scan'] = time.monotonic()

    def on_drive(self, msg):
        self.wish = msg.drive
        self.seen['drive'] = time.monotonic()

    def on_command(self, msg):
        self.sent = msg.drive
        self.seen['command'] = time.monotonic()

    def on_joystick(self, msg):
        self.seen['joystick'] = time.monotonic()

    def on_odom(self, msg):
        self.wheels = msg.twist.twist.linear.x
        self.seen['odom'] = time.monotonic()

    def on_vesc(self, msg):
        self.vesc = msg.state
        self.seen['vesc'] = time.monotonic()

    def on_map(self, msg):
        old, new = self.grid and self.grid.info, msg.info
        if old and (old.width, old.height, old.resolution, old.origin) == (
                new.width, new.height, new.resolution, new.origin) and self.grid.data == msg.data:
            return  # sent again, maybe with a new load time
        self.grid = msg
        self.send_map()

    # ---- frames ---------------------------------------------------------

    def frame_pose(self, frame_id):
        return self.where_is(frame_id, self.where, self.where.pose)

    def sensor_frame(self, frame_id):
        if self.where.pose is not None:
            return self.frame_pose(frame_id), False
        found = self.where.frames.to_map(frame_id.lstrip('/'))
        if found:
            return found[0], False
        return self.where.mount(frame_id), True

    def cmd_initial_pose(self, msg):
        pose = self.pose_arg(msg)
        if self.count_subscribers('/initialpose') == 0 and not self.cartographer.running():
            raise ValueError('no localization that takes an initial pose is running')
        self.tell_localization(pose, msg.get('client'))

    def refined(self, pose):
        """The pose near the clicked one where the LiDAR fits the map. MCL does this by itself, but
        Cartographer keeps the pose it was given while the car stands still."""
        s, g = self.scan, self.grid
        if s is None or g is None or not self.fresh('scan'):
            return pose
        i = g.info
        walls = np.asarray(g.data, dtype=np.int8).reshape(i.height, i.width) >= 65
        mount = self.where.mount(s.header.frame_id)
        found = refine(cv.compose(pose, mount), cv.scan_ranges(s), s.angle_min, s.angle_increment,
                       walls, i.resolution, cv.pose2d(i.origin))
        return cv.compose(found, cv.inverse(mount)) if found else pose

    # ---- commands from the GUI ------------------------------------------

    def cmd_start_line(self, msg):
        super().cmd_start_line(msg)
        self.auto_line = False

    # ---- outgoing to the GUI --------------------------------------------

    def vehicle_info(self):
        return self.vehicle

    def send_map(self):
        if self.grid is None or self.hub is None:
            return
        i = self.grid.info
        self.publish_map(None, [], self.grid.data, i.width, i.height, i.resolution,
                         cv.pose2d(i.origin))

    def scan_out(self):
        s = self.scan if self.fresh('scan') else None
        if s is None:
            return None
        # Without localization nobody knows where the car is, but the LiDAR still sees what it
        # sees: then everything is relative to the car, x ahead and y left.
        pose = (0.0, 0.0, 0.0)
        if self.poses:
            stamp = seconds(s.header.stamp)
            pose = min(self.poses, key=lambda p: abs(p[0] - stamp))[1]
        mount = self.where.mount(s.header.frame_id)
        return {'car': self.ego.name, 'local': not self.poses,
                'pose': cv.pose_out(cv.compose(pose, mount)),
                'mount': cv.pose_out(mount),
                'angle_min': cv.num(s.angle_min, 6),
                'angle_increment': cv.num(s.angle_increment, 8),
                'ranges_mm': cv.scan_ranges_mm(s.ranges, s.range_min, s.range_max)}

    def fresh(self, key):
        """False once this topic stopped while others go on. When all of them stop, as in a
        paused bag, the last picture stays and `age` tells how old it is."""
        self.seen['pose'] = self.where.heard
        newest = max((t for t in self.seen.values() if t is not None), default=0.0)
        return self.seen[key] is not None and newest - self.seen[key] <= STALE_S

    def speed(self):
        """Wheel speed measured by the motor controller. The pose topic only repeats it."""
        if self.seen['odom'] is not None:
            return cv.num(self.wheels) if self.fresh('odom') else None
        known = self.pose_speed is not None and self.fresh('pose')
        return cv.num(self.pose_speed) if known else None

    def yaw_rate(self):
        """/odom has this too, but only calculated from the steering command."""
        if not self.fresh('pose') or len(self.turn) < 2:
            return None
        (t0, a0), (t1, a1) = self.turn[0], self.turn[-1]
        return cv.num(math.remainder(a1 - a0, math.tau) / (t1 - t0)) if t1 - t0 > 0.05 else None

    def command_out(self):
        applied = self.seen['command'] is not None
        cmd = (self.sent if self.fresh('command') else None) if applied else (
            self.wish if self.fresh('drive') else None)
        if cmd is None:
            return {'speed': None, 'steer': None, 'source': None, 'applied': applied}
        joystick = (self.seen['joystick'] is not None
                    and self.seen['command'] is not None
                    and self.seen['command'] - self.seen['joystick'] <= JOYSTICK_S)
        return {'speed': cv.num(cmd.speed), 'steer': cv.num(cmd.steering_angle),
                'source': 'joystick' if joystick else 'drive', 'applied': applied}

    def vesc_out(self):
        if not self.fresh('vesc'):
            return None
        return {'voltage': cv.num(self.vesc.voltage_input, 2), 'fault': self.vesc.fault_code}

    def sources(self):
        """The topics behind the values in this message, by the names they really have."""
        heard = {role: topic for role, (_, topic, _, _) in self.roles.items()
                 if (self.grid if role == 'map' else self.seen[ROLE_KEY.get(role, role)])
                 is not None}
        return {**dict.fromkeys(self.roles), **heard, 'pose': self.where.source}

    def send_state(self):
        now = time.monotonic()
        self.seen['pose'] = self.where.heard
        self.publish_json('state', {
            'type': 'state',
            'time': round(self.poses[-1][0] - self.first_stamp, 3) if self.poses
            else round(now - self.began, 3),
            'paused': False,
            'age': {k: None if t is None else round(now - t, 2) for k, t in self.seen.items()},
            'cars': [{
                'id': self.ego.name,
                'pose': cv.pose_out(self.poses[-1][1]) if self.poses else None,
                'speed': self.speed(),
                'steer': None,  # the car does not measure these
                'yaw_rate': self.yaw_rate(),
                'slip': None,
                'command': self.command_out(),
                'collision': None,
                'vesc': self.vesc_out(),
                'jumps': self.where.jump_out(),
                'lap': self.lap_info(self.ego.timer),
            }],
            'scan': self.scan_out(),
            'from': self.sources(),
        }, sticky=False)


def main():
    run(WatchNode)


if __name__ == '__main__':
    main()
