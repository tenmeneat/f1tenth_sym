import json
import math

import pytest

rclpy = pytest.importorskip('rclpy')

from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from f1tenth_sym.watch_node import WatchNode  # noqa: E402


class FakeHub:

    def __init__(self):
        self.sticky = {}
        self.replies = []

    def publish(self, key, text, sticky=True):
        self.sticky[key] = text

    def set_map(self, png, text):
        self.publish('map', text)

    def reply(self, client, text):
        self.replies.append(json.loads(text))


class FakeLoop:

    def add_callback(self, fn, *args):
        fn(*args)


@pytest.fixture
def node():
    rclpy.init()
    n = WatchNode()
    n.attach(FakeLoop(), FakeHub())
    yield n
    n.destroy_node()
    rclpy.shutdown()


def sent(node, key):
    return json.loads(node.hub.sticky[key])


def state(node):
    node.send_state()
    return sent(node, 'state')


def stamped(msg, t):
    msg.header.stamp.sec = int(t)
    msg.header.stamp.nanosec = int(round((t - int(t)) * 1e9))
    return msg


def odom(t, x, y=0.0, yaw=0.0, v=0.0, frame='base_link'):
    m = stamped(Odometry(), t)
    m.header.frame_id, m.child_frame_id = 'map', frame
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z = math.sin(yaw / 2)
    m.pose.pose.orientation.w = math.cos(yaw / 2)
    m.twist.twist.linear.x = v
    return m


def circle(node, t0, laps, period=10.0, radius=5.0):
    """Drive circles that start on the start line, heading along +y at (radius, 0)."""
    for i in range(int(laps * period / 0.05)):
        a = 2 * math.pi * i * 0.05 / period
        node.on_pose(odom(t0 + i * 0.05, radius * math.cos(a), radius * math.sin(a),
                          a + math.pi / 2))


def test_publishes_only_the_initial_pose_button(node):
    topics = {name for name, _ in node.get_publisher_names_and_types_by_node(
        node.get_name(), node.get_namespace())}
    assert topics <= {'/parameter_events', '/initialpose'}


def test_state_before_any_data(node):
    s = state(node)
    assert s['cars'][0]['pose'] is None and s['scan'] is None
    assert set(s['age'].values()) == {None}
    assert s['cars'][0]['command']['source'] is None and s['cars'][0]['vesc'] is None
    assert sent(node, 'laps')['start_line'] is None
    assert 'map' not in node.hub.sticky


def test_hello_offers_only_harmless_commands(node):
    hello = sent(node, 'hello')
    assert hello['mode'] == 'watch'
    assert hello['commands'] == [
        'clear_laps', 'initial_pose', 'start_line', 'subscribe', 'unsubscribe']
    node.command({'type': 'teleop', 'speed': 1.0, 'steer': 0.0, 'client': 1})
    node.run_commands()
    assert 'watch mode' in node.hub.replies[0]['message']


def test_scan_is_placed_where_it_was_taken(node):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = 'base_link', 'laser'
    t.transform.translation.x = 0.3
    t.transform.rotation.w = 1.0
    node.where.on_static_tf(TFMessage(transforms=[t]))
    for i in range(5):
        node.on_pose(odom(100 + i * 0.025, i * 0.2, v=8.0))
    scan = stamped(LaserScan(), 100.05)
    scan.header.frame_id = 'laser'
    scan.range_max = 10.0
    scan.ranges = [1.0, 20.0, math.inf]
    node.on_scan(scan)
    cmd = AckermannDriveStamped()
    cmd.drive.speed = 7.5
    node.on_drive(cmd)
    s = state(node)
    assert s['scan']['pose'] == [0.7, 0.0, 0.0]
    assert s['scan']['ranges_mm'] == [1000, None, None]
    assert s['cars'][0]['speed'] == 8.0 and s['cars'][0]['command']['speed'] == 7.5
    assert s['time'] == 0.1 and s['age']['pose'] < 1


def test_map(node):
    m = OccupancyGrid()
    m.info.width, m.info.height, m.info.resolution = 2, 1, 0.05
    m.data = [0, 100]
    node.on_map(m)
    node.on_map(m)  # the same map again must not make the GUI reload it
    out = sent(node, 'map')
    assert (out['url'], out['resolution'], out['available']) == ('/api/map.png?v=1', 0.05, [])


def test_laps_from_message_time(node):
    circle(node, 1000.0, 3.1)
    laps = sent(node, 'laps')['cars'][0]['laps']
    assert [lap['time'] for lap in laps] == pytest.approx([10.0] * 3, abs=0.06)


def test_gap_and_bag_restart_drop_the_lap(node):
    circle(node, 1000.0, 2.5)
    n = len(node.ego.timer.laps)
    node.on_pose(odom(1030.0, 0.0, -5.0))   # 5 s without data
    assert node.ego.timer.current is None
    node.on_pose(odom(1030.05, 5.0, -0.01))
    circle(node, 1000.0, 0.5)               # the bag starts over
    assert len(node.ego.timer.laps) == n
    assert state(node)['time'] == pytest.approx(4.95)


def test_start_line_follows_the_first_correction_only(node):
    node.on_pose(odom(1.0, 0.0))
    node.on_pose(odom(1.05, 30.0))  # the operator set the initial pose
    assert sent(node, 'laps')['start_line']['pose'][0] == 30.0
    node.command({'type': 'start_line', 'x': 1, 'y': 2, 'yaw': 0, 'client': 1})
    node.run_commands()
    node.on_pose(odom(1.10, 0.0))
    assert sent(node, 'laps')['start_line']['pose'] == [1.0, 2.0, 0.0]


def drive(speed):
    m = AckermannDriveStamped()
    m.drive.speed = speed
    return m


def quiet(node, key, seconds=1.0):
    """Pretend this topic was last heard `seconds` ago."""
    if key == 'pose':
        node.where.heard -= seconds
    else:
        node.seen[key] -= seconds


def test_particle_filter_pose_is_the_laser(node):
    """It sends the LiDAR position without a child_frame_id; the car must not be drawn there."""
    node.on_pose(odom(100.0, 2.0, 3.27, yaw=math.pi / 2, frame=''))
    scan = stamped(LaserScan(), 100.0)
    scan.header.frame_id = 'laser'
    node.on_scan(scan)
    s = state(node)
    assert s['cars'][0]['pose'][:2] == pytest.approx([2.0, 3.0])
    assert s['scan']['pose'][:2] == pytest.approx([2.0, 3.27])


def test_yaw_rate_is_measured_from_the_pose(node):
    for i in range(41):  # through the +-pi wrap; the message itself claims 0
        node.on_pose(odom(100 + i * 0.025, 0.0, yaw=2.8 + 0.8 * i * 0.025))
    assert state(node)['cars'][0]['yaw_rate'] == pytest.approx(0.8, abs=1e-3)
    node.on_pose(odom(101.025, 30.0, yaw=0.0))  # localization corrected itself
    assert state(node)['cars'][0]['yaw_rate'] is None


def test_speed_comes_from_the_wheels(node):
    node.on_pose(odom(100.0, 0.0, v=9.0))
    assert state(node)['cars'][0]['speed'] == 9.0
    node.on_odom(odom(100.0, 0.0, v=3.0))
    assert state(node)['cars'][0]['speed'] == 3.0
    quiet(node, 'odom')
    assert state(node)['cars'][0]['speed'] is None


def test_shows_the_command_the_car_got(node):
    node.on_drive(drive(5.0))
    assert state(node)['cars'][0]['command'] == {
        'speed': 5.0, 'steer': 0.0, 'source': 'drive', 'applied': False}
    node.on_joystick(drive(0.0))
    node.on_command(drive(0.0))
    assert state(node)['cars'][0]['command'] == {
        'speed': 0.0, 'steer': 0.0, 'source': 'joystick', 'applied': True}
    quiet(node, 'joystick')
    node.on_command(drive(5.0))
    assert state(node)['cars'][0]['command']['source'] == 'drive'
    quiet(node, 'command')
    node.on_drive(drive(5.0))  # the mux died: asking for 5 m/s does not mean the car gets it
    assert state(node)['cars'][0]['command']['speed'] is None


def test_dead_sensor_disappears_but_a_paused_bag_stays(node):
    node.on_pose(odom(100.0, 1.0))
    scan = stamped(LaserScan(), 100.0)
    scan.header.frame_id = 'laser'
    node.on_scan(scan)
    quiet(node, 'scan')
    assert state(node)['scan'] is None
    quiet(node, 'pose')
    s = state(node)
    assert s['scan'] is not None and s['age']['scan'] >= 1.0


def test_battery_and_fault(node):
    msgs = pytest.importorskip('vesc_msgs.msg')
    m = msgs.VescStateStamped()
    m.state.voltage_input = 11.84
    m.state.fault_code = 2
    node.on_vesc(m)
    assert state(node)['cars'][0]['vesc'] == {'voltage': 11.84, 'fault': 2}


def tf(t, parent, child, x, y=0.0, yaw=0.0):
    m = TransformStamped()
    stamped(m, t)
    m.header.frame_id, m.child_frame_id = parent, child
    m.transform.translation.x, m.transform.translation.y = float(x), float(y)
    m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def moving(node, *links):
    node.where.on_tf(TFMessage(transforms=list(links)))


def test_position_from_tf_alone(node):
    """Cartographer publishes no pose message: map -> odom is its, odom -> base_link the wheels'."""
    moving(node, tf(100.0, 'odom', 'base_link', 1.0))
    assert state(node)['cars'][0]['pose'] is None
    moving(node, tf(100.0, 'map', 'odom', 5.0, 5.0, math.pi / 2))
    moving(node, tf(100.02, 'odom', 'base_link', 2.0))
    s = state(node)
    assert s['cars'][0]['pose'] == pytest.approx([5.0, 7.0, math.pi / 2], abs=1e-3)
    assert s['from']['pose'] == {'topic': '/tf', 'frames': ['map', 'odom', 'base_link']}
    node.on_pose(odom(100.03, 50.0))  # a pose message next to it changes nothing
    assert state(node)['cars'][0]['pose'][0] == 5.0


def test_tf_of_the_laser_frame(node):
    """particle_filter moves the laser frame, while the wheels give base_link another parent."""
    node.where.on_static_tf(TFMessage(transforms=[tf(0, 'base_link', 'laser', 0.27)]))
    moving(node, tf(100.0, 'odom', 'base_link', 9.0), tf(100.0, '/map', '/laser', 3.27))
    assert state(node)['cars'][0]['pose'] == pytest.approx([3.0, 0.0, 0.0])


def test_dead_localization_shows_although_the_wheels_go_on(node):
    moving(node, tf(100.0, 'map', 'odom', 0.0), tf(100.0, 'odom', 'base_link', 0.0))
    parent, pose, stamp, heard = node.where.frames.moving['odom']
    node.where.frames.moving['odom'] = (parent, pose, stamp, heard - 3.0)
    moving(node, tf(100.02, 'odom', 'base_link', 0.1))
    assert state(node)['age']['pose'] >= 3.0


def test_jumps_are_counted(node):
    node.on_odom(odom(100.0, 0.0, v=4.0))
    for i in range(20):
        node.on_pose(odom(100 + i * 0.025, i * 0.1))
    assert state(node)['cars'][0]['jumps']['count'] == 0
    node.on_pose(odom(100.5, 1.9, y=0.8))
    j = state(node)['cars'][0]['jumps']
    assert j['count'] == 1 and j['size'] == pytest.approx(0.8)


def test_other_topic_names_are_found(node):
    node.on_topics({'/lidar/points_2d': 'sensor_msgs/msg/LaserScan',
                    '/my_slam/pose': 'nav_msgs/msg/Odometry'})
    assert node.roles['scan'][1] == '/lidar/points_2d'
    assert '/my_slam/pose' in node.where.subs
    node.on_topics({'/scan': 'sensor_msgs/msg/LaserScan'})
    assert node.roles['drive'][1] == '/drive'


def test_inputs_follow_what_is_published(node):
    kind = 'ackermann_msgs/msg/AckermannDriveStamped'
    assert node.choose({'/drive': kind, '/my_drive': kind}, kind, '/drive', '/drive', set()) is None
    assert node.choose({'/my_drive': kind}, kind, '/drive', '/drive', {'/drive'}) == '/my_drive'
    assert node.choose({'/drive': kind}, kind, '/my_drive', '/drive', {'/drive'}) == '/drive'
    assert node.choose({'/a': kind, '/b': kind}, kind, '/drive', '/drive', set()) is None


def test_lidar_alone_is_shown_around_the_car(node):
    """Only the LiDAR driver runs: no position, no map, and a frame nobody describes."""
    scan = stamped(LaserScan(), 100.0)
    scan.header.frame_id = 'laser_frame'
    scan.angle_min, scan.angle_increment = -0.1, 0.1
    scan.range_max = 25.0
    scan.ranges = [1.0, 0.0, 3.0]
    node.on_scan(scan)
    s = state(node)
    assert s['cars'][0]['pose'] is None and s['from']['pose'] is None
    assert s['scan']['local'] and s['scan']['pose'] == [0.27, 0.0, 0.0]
    assert s['scan']['ranges_mm'] == [1000, None, 3000]
    node.on_pose(odom(100.0, 5.0))
    assert not state(node)['scan']['local']


def test_initial_pose_needs_a_listener(node):
    with pytest.raises(ValueError):
        node.cmd_initial_pose({'x': 0, 'y': 0, 'yaw': 0})
