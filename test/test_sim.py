"""The simulator as a real car: only what the drivers send, never the true position."""
import json
import math

from PIL import Image
import pytest

rclpy = pytest.importorskip('rclpy')

from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from f1tenth_sym import sim_node, web_node  # noqa: E402
from f1tenth_sym.sim_node import SimNode  # noqa: E402

from .test_watch import FakeHub, FakeLoop  # noqa: E402


class Catch:

    def __init__(self, pub):
        self.topic_name = pub.topic_name
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


@pytest.fixture
def make(monkeypatch):
    nodes = []
    monkeypatch.setattr(sim_node, 'DISCOVERY_S', 0.0)

    def build(**params):
        rclpy.init(args=['--ros-args', '-p', 'map:=ifac_roboracer'] + [
            a for k, v in params.items() for a in ('-p', f'{k}:={v}')])
        monkeypatch.setattr(web_node, 'get_package_share_directory', lambda _: '.')
        node = SimNode()
        nodes.append(node)
        node.attach(FakeLoop(), FakeHub())
        node.tf_pub = Catch(node.tf_pub)
        node.ego.scan_pub = Catch(node.ego.scan_pub)
        if node.like_car:
            node.odom_pub = Catch(node.odom_pub)
        return node
    yield build
    for n in nodes:
        n.destroy_node()
        rclpy.shutdown()


def run(node, seconds, start=100.0):
    for i in range(round(seconds * 100)):
        ns = round((start + i * 0.01) * 1e9)
        node.step(rclpy.time.Time(nanoseconds=ns).to_msg())


def links(node):
    return {(t.header.frame_id, t.child_frame_id) for m in node.tf_pub.sent for t in m.transforms}


def state(node):
    node.send_state()
    return json.loads(node.hub.sticky['state'])


def test_gym_mode_gives_the_true_position(make):
    node = make()
    run(node, 0.2)
    assert links(node) == {('map', 'ego_racecar/base_link')}
    assert len(node.ego.scan_pub.sent) == 20
    assert state(node)['cars'][0]['estimate'] is None


def test_car_mode_never_tells_the_position(make):
    node = make(topics='car')
    node.sim.place(0, (0.0, 0.0, 0.0))
    node.sim.set_command(0, 3.0, 0.0)
    run(node, 1.0)
    assert links(node) == {('odom', 'base_link')}
    assert node.map_pub is None
    assert {s.header.frame_id for s in node.ego.scan_pub.sent} == {'laser'}
    assert len(node.ego.scan_pub.sent) in (40, 41) and len(node.odom_pub.sent) == 50
    assert node.odom_pub.sent[-1].pose.pose.position.x == pytest.approx(
        node.sim.state[0, 0], abs=0.06)
    s = state(node)
    assert s['from']['map'] is None and s['from']['scan'] == '/scan'
    # LiDAR 0.275 m ahead of the rear axle, which is 0.17145 m behind the centre of gravity
    assert s['scan']['pose'][0] - s['cars'][0]['pose'][0] == pytest.approx(0.1036, abs=1e-3)


def test_wheel_odometry_drifts_in_corners(make, tmp_path):
    Image.new('L', (800, 800), 255).save(tmp_path / 'open.png')
    (tmp_path / 'open.yaml').write_text(
        'image: open.png\nresolution: 0.05\norigin: [-20, -20, 0]\n')
    node = make(topics='car', map=tmp_path / 'open.yaml')
    node.sim.set_command(0, 6.0, 0.15)
    run(node, 4.0)
    x, y, yaw = node.sim.starts[0]
    base = sim_node.cv.compose(sim_node.cv.inverse(
        sim_node.cv.compose((x, y, yaw), node.base)), node.base_pose(0))
    assert math.dist(base[:2], node.odom[:2]) > 0.3


def test_broken_localization_is_measured(make):
    node = make(topics='car')
    node.sim.place(0, (0.0, 0.0, 0.0))
    run(node, 0.1)
    good = node.base_pose(0)

    def carto(stamp, dx, dyaw):
        t = TransformStamped()
        t.header.stamp = rclpy.time.Time(nanoseconds=round(stamp * 1e9)).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = good[0] + dx, good[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(dyaw / 2), math.cos(dyaw / 2)
        node.where.on_tf(TFMessage(transforms=[t]))
    carto(100.05, 0.0, 0.0)
    e = state(node)['cars'][0]['estimate']
    assert e['error'] == {'distance': 0.0, 'angle': 0.0} and e['jumps']['count'] == 0
    assert e['pose'] == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)
    carto(100.07, 2.0, 0.5)
    e = state(node)['cars'][0]['estimate']
    assert e['error'] == {'distance': 2.0, 'angle': 0.5}
    assert e['jumps']['count'] == 1 and e['from']['topic'] == '/tf'


def test_true_position_cannot_be_mixed_into_car_mode(make):
    with pytest.raises(ValueError):
        make(topics='car', localization_topic='/pf/pose/odom')
    rclpy.shutdown()


def drive(node, speed):
    m = AckermannDriveStamped()
    m.drive.speed = speed
    node.on_drive(node.ego, m)


def test_waits_for_start_and_after_reset(make):
    node = make()
    drive(node, 3.0)
    run(node, 0.5)
    assert state(node)['hold'] and node.sim.state[0, 3] == 0.0
    node.cmd_start({})
    drive(node, 3.0)
    run(node, 0.5)
    assert not state(node)['hold'] and node.sim.state[0, 3] > 1.0
    node.cmd_reset({})
    drive(node, 3.0)
    assert node.hold and node.sim.command[0, 1] == 0.0


def test_autostart_needs_no_gui(make):
    node = make(autostart='true')
    drive(node, 3.0)
    assert node.sim.command[0, 1] == 3.0


def test_opponent_comes_and_goes(make):
    node = make()
    node.cmd_opponent({'on': True})
    run(node, 0.1)
    s = state(node)
    assert [c['id'] for c in s['cars']] == ['ego_racecar', 'opp_racecar']
    assert ('map', 'opp_racecar/base_link') in links(node)
    assert math.dist(s['cars'][0]['pose'][:2], s['cars'][1]['pose'][:2]) >= 1.5
    node.cmd_opponent({'on': False})
    run(node, 0.1)
    assert len(state(node)['cars']) == 1
    assert not [n for n, _ in node.get_publisher_names_and_types_by_node('f1tenth_sym', '')
                if 'opp' in n]
    node.cmd_opponent({'on': True})  # and once more
    run(node, 0.1)


def test_obstacles_from_the_gui(make):
    node = make()
    node.cmd_place({'car': 'ego_racecar', 'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    box = {'x': 3.0, 'y': 0.0, 'yaw': 0.0, 'size': [0.4, 0.4, 0.3]}
    node.cmd_add_obstacle(box)
    assert json.loads(node.hub.sticky['obstacles'])['obstacles'] == [
        {'id': 1, 'pose': [3.0, 0.0, 0.0], 'size': [0.4, 0.4, 0.3]}]
    assert node.sim.scans[0][540] == pytest.approx(3.0 - 0.2 - 0.275, abs=0.06)
    for bad in ({**box, 'x': 0.0}, {**box, 'size': [9, 1, 1]}, {**box, 'size': 'big'}):
        with pytest.raises((ValueError, TypeError)):
            node.cmd_add_obstacle(bad)
    with pytest.raises(ValueError):
        node.cmd_initial_pose({'x': 3.0, 'y': 0.0, 'yaw': 0.0})
    node.cmd_remove_obstacle({'id': 1})
    assert node.sim.scans[0][540] > 3.5


def test_initial_pose_moves_the_car_and_tells_localization(make):
    node = make(topics='car')
    node.initial_pub = Catch(node.initial_pub)
    node.cmd_initial_pose({'x': 1.0, 'y': 0.0, 'yaw': 0.0})
    assert node.sim.pose(0) == (1.0, 0.0, 0.0)
    told = node.initial_pub.sent[0]
    assert told.header.frame_id == 'map'
    assert told.pose.pose.position.x == pytest.approx(1.0 - 0.17145)
