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

from . import convert as cv
from .web_node import run, WebNode

JUMP_M = 1.0       # more than this between two poses, and faster than JUMP_MPS,
JUMP_MPS = 25.0    # is localization correcting itself, not driving
GAP_S = 1.0        # the start line may have been crossed unseen in a longer gap


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class WatchNode(WebNode):

    MODE = 'watch'

    def __init__(self):
        super().__init__(enable_rosout=False, start_parameter_services=False)
        param = self.param
        self.base_frame = param('base_frame', 'base_link').lstrip('/')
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
        self.odom = None
        self.poses = deque(maxlen=100)  # (stamp, pose), to place a scan where it was taken
        self.first_stamp = None
        self.scan = None
        self.command_msg = None
        self.seen = {'pose': None, 'scan': None, 'command': None}
        self.static_tf = {}             # child frame -> (parent frame, pose)

        # Best effort connects to every publisher and never makes the car resend anything.
        def listen(cls, topic, callback, qos=qos_profile_sensor_data):
            self.create_subscription(cls, topic, self.guard(callback), qos)
        listen(Odometry, param('pose_topic', '/pf/pose/odom'), self.on_pose)
        listen(LaserScan, param('scan_topic', '/scan'), self.on_scan)
        listen(AckermannDriveStamped, param('drive_topic', '/drive'), self.on_drive)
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
            if restarted or jumped or dt > GAP_S:
                timer.abort()
            moved_line = jumped and not timer.laps  # the first position was a wrong guess
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.odom = msg
        self.poses.append((stamp, pose))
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
        self.command_msg = msg.drive
        self.seen['command'] = time.monotonic()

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
        s = self.scan
        if s is None or not self.poses:
            return None
        stamp = seconds(s.header.stamp)
        pose = min(self.poses, key=lambda p: abs(p[0] - stamp))[1]
        mount = self.in_base(s.header.frame_id.lstrip('/')) or self.default_mount
        return {'car': self.ego.name, 'pose': cv.pose_out(cv.compose(pose, mount)),
                'angle_min': cv.num(s.angle_min, 6),
                'angle_increment': cv.num(s.angle_increment, 8),
                'ranges_mm': cv.scan_ranges_mm(s.ranges, s.range_min, s.range_max)}

    def send_state(self):
        now = time.monotonic()
        twist = self.odom.twist.twist if self.odom else None
        cmd = self.command_msg
        self.publish_json('state', {
            'type': 'state',
            'time': round(self.poses[-1][0] - self.first_stamp, 3) if self.poses else 0.0,
            'paused': False,
            'age': {k: None if t is None else round(now - t, 2) for k, t in self.seen.items()},
            'cars': [{
                'id': self.ego.name,
                'pose': cv.pose_out(self.poses[-1][1]) if self.poses else None,
                'speed': cv.num(twist.linear.x) if twist else None,
                'steer': None,  # the car does not measure these
                'yaw_rate': cv.num(twist.angular.z) if twist else None,
                'slip': None,
                'command': {'speed': cv.num(cmd.speed) if cmd else None,
                            'steer': cv.num(cmd.steering_angle) if cmd else None,
                            'source': 'drive' if cmd else None},
                'collision': None,
                'lap': self.lap_info(self.ego.timer),
            }],
            'scan': self.scan_out(),
        }, sticky=False)


def main():
    run(WatchNode)


if __name__ == '__main__':
    main()
