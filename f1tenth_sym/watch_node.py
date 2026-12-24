"""ROS 2 node: shows a real car (or a rosbag) in the GUI. It only listens.

There is deliberately no publisher here, so this node cannot influence the car.
"""
from collections import deque
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # only needed for battery and motor faults
    VescStateStamped = None

from . import convert as cv
from .web_node import run, WebNode

JUMP_M = 1.0       # more than this between two poses, and faster than JUMP_MPS,
JUMP_MPS = 25.0    # is localization correcting itself, not driving
GAP_S = 1.0        # the start line may have been crossed unseen in a longer gap
STALE_S = 0.5      # a value this much older than the newest one is no longer the car's state
JOYSTICK_S = 0.2   # how long ackermann_mux lets the joystick block /drive (mux.yaml)
YAW_RATE_S = 0.2   # yaw rate is the turn of the localized pose over this long


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class WatchNode(WebNode):

    MODE = 'watch'

    def __init__(self):
        super().__init__(enable_rosout=False, start_parameter_services=False)
        param = self.param
        self.base_frame = param('base_frame', 'base_link').lstrip('/')
        self.pose_frame = param('pose_frame', 'laser').lstrip('/')
        self.default_mount = tuple(param('lidar_mount', [0.27, 0.0, 0.0]))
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
        self.scan = None
        self.sent = None                # what reached the motor controller
        self.wish = None                # what the algorithm asks for
        self.seen = dict.fromkeys(('pose', 'odom', 'scan', 'command', 'drive', 'joystick', 'vesc'))
        self.static_tf = {}             # child frame -> (parent frame, pose)

        # Best effort connects to every publisher and never makes the car resend anything.
        def listen(cls, topic, callback, qos=qos_profile_sensor_data):
            self.create_subscription(cls, topic, self.guard(callback), qos)
        listen(Odometry, param('pose_topic', '/pf/pose/odom'), self.on_pose)
        listen(LaserScan, param('scan_topic', '/scan'), self.on_scan)
        listen(Odometry, param('odom_topic', '/odom'), self.on_odom)
        listen(AckermannDriveStamped, param('drive_topic', '/drive'), self.on_drive)
        listen(AckermannDriveStamped, param('command_topic', '/ackermann_cmd'), self.on_command)
        listen(AckermannDriveStamped, param('joystick_topic', '/teleop'), self.on_joystick)
        vesc_topic = param('vesc_topic', '/sensors/core')
        if VescStateStamped:
            listen(VescStateStamped, vesc_topic, self.on_vesc)
        else:
            self.get_logger().warning('vesc_msgs is not installed here, so the GUI cannot show '
                                      'battery voltage and motor faults')
        listen(OccupancyGrid, param('map_topic', '/map'), self.on_map,
               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        listen(TFMessage, '/tf_static', self.on_static_tf,
               QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.start_timers()

    # ---- incoming topics ------------------------------------------------

    def on_pose(self, msg):
        pose = cv.pose2d(msg.pose.pose)
        if not all(map(math.isfinite, pose)):
            return
        pose = cv.compose(pose, cv.inverse(self.mount(msg.child_frame_id or self.pose_frame)))
        stamp = seconds(msg.header.stamp)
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
        self.pose_speed = msg.twist.twist.linear.x
        self.poses.append((stamp, pose))
        self.turn.append((stamp, pose[2]))
        while stamp - self.turn[0][0] > YAW_RATE_S + 1e-6:
            self.turn.popleft()
        self.seen['pose'] = time.monotonic()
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
        if self.grid and self.grid.info == msg.info and self.grid.data == msg.data:
            return
        self.grid = msg
        self.send_map()

    def on_static_tf(self, msg):
        for t in msg.transforms:
            p, q = t.transform.translation, t.transform.rotation
            self.static_tf[t.child_frame_id.lstrip('/')] = (
                t.header.frame_id.lstrip('/'), (p.x, p.y, cv.yaw_of(q)))

    # ---- frames ---------------------------------------------------------

    def in_base(self, frame):
        """Pose of a frame on the car relative to base_frame, or None."""
        pose = (0.0, 0.0, 0.0)
        for _ in range(20):  # a broken tree could contain a loop
            if frame == self.base_frame:
                return pose
            if frame not in self.static_tf:
                return None
            frame, step = self.static_tf[frame]
            pose = cv.compose(step, pose)
        return None

    def mount(self, frame_id):
        """Like in_base, for the frames a localization node or a LiDAR driver may name."""
        frame = frame_id.lstrip('/')
        pose = self.in_base(frame) or self.in_base(frame.rsplit('/', 1)[-1])
        if pose is None:
            pose = self.default_mount
            if frame != 'laser':
                self.get_logger().warning(
                    f"no /tf_static for '{frame_id}', using lidar_mount {pose}",
                    throttle_duration_sec=60.0)
        return pose

    def frame_pose(self, frame_id):
        frame = frame_id.lstrip('/')
        if frame == 'map':
            return (0.0, 0.0, 0.0)
        offset = self.in_base(frame)
        if offset is None and self.scan and frame == self.scan.header.frame_id.lstrip('/'):
            offset = self.default_mount
        if offset is None:
            raise LookupError(f"frame '{frame_id}' is not known; use map or a frame fixed to "
                              f'{self.base_frame}')
        if not self.poses:
            raise LookupError('the car has no position yet')
        return cv.compose(self.poses[-1][1], offset)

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
        if s is None or not self.poses:
            return None
        stamp = seconds(s.header.stamp)
        pose = min(self.poses, key=lambda p: abs(p[0] - stamp))[1]
        mount = self.mount(s.header.frame_id)
        return {'car': self.ego.name, 'pose': cv.pose_out(cv.compose(pose, mount)),
                'angle_min': cv.num(s.angle_min, 6),
                'angle_increment': cv.num(s.angle_increment, 8),
                'ranges_mm': cv.scan_ranges_mm(s.ranges, s.range_min, s.range_max)}

    def fresh(self, key):
        """False once this topic stopped while others go on. When all of them stop, as in a
        paused bag, the last picture stays and `age` tells how old it is."""
        newest = max((t for t in self.seen.values() if t is not None), default=0.0)
        return self.seen[key] is not None and newest - self.seen[key] <= STALE_S

    def speed(self):
        """Wheel speed measured by the motor controller. The pose topic only repeats it."""
        if self.seen['odom'] is not None:
            return cv.num(self.wheels) if self.fresh('odom') else None
        return cv.num(self.pose_speed) if self.fresh('pose') else None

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

    def send_state(self):
        now = time.monotonic()
        self.publish_json('state', {
            'type': 'state',
            'time': round(self.poses[-1][0] - self.first_stamp, 3) if self.poses else 0.0,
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
                'lap': self.lap_info(self.ego.timer),
            }],
            'scan': self.scan_out(),
        }, sticky=False)


def main():
    run(WatchNode)


if __name__ == '__main__':
    main()
