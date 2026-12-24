"""Give Cartographer an initial pose.

Cartographer does not listen to /initialpose. Its way is to finish the running trajectory and to
start a new one at a given pose, through the services of cartographer_node.
"""
import glob
import math
import os
import re
import time

from geometry_msgs.msg import Pose
try:
    from cartographer_ros_msgs.msg import TrajectoryStates
    from cartographer_ros_msgs.srv import (FinishTrajectory, GetTrajectoryStates, StartTrajectory,
                                           TrajectoryQuery)
except ImportError:  # only needed with Cartographer
    StartTrajectory = None

from . import convert as cv

TIMEOUT_S = 5.0


def running_config():
    """The .lua file of the cartographer_node on this computer, or ''."""
    found = set()
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            with open(path, 'rb') as f:
                args = f.read().decode(errors='replace').split('\0')
        except OSError:  # it has just ended, or belongs to someone else
            continue
        if os.path.basename(args[0]) != 'cartographer_node':
            continue
        given = {}
        for i, arg in enumerate(args):
            m = re.match(r'--?(configuration_(?:directory|basename))(?:=(.*))?$', arg)
            if m:
                given[m[1]] = m[2] if m[2] is not None else ''.join(args[i + 1:i + 2])
        if len(given) == 2:
            found.add(os.path.join(given['configuration_directory'],
                                   given['configuration_basename']))
    return found.pop() if len(found) == 1 else ''


def tracking_frame(config):
    """The frame whose pose Cartographer works with, or None if the file is not readable here."""
    try:
        with open(config) as f:
            m = re.search(r'^\s*(?:options\.)?tracking_frame\s*=\s*["\']([^"\']+)', f.read(), re.M)
    except (OSError, UnicodeDecodeError):
        m = None
    return m[1] if m else None


class Cartographer:

    def __init__(self, node, config=''):
        self.node = node
        self.config = config
        self.clients = {}
        self.job = None      # what is being waited for: (future, what to do next, deadline)

    def running(self):
        want = 'cartographer_ros_msgs/srv/StartTrajectory'
        return any(want in types for _, types in self.node.get_service_names_and_types())

    def service(self, kind):
        """Name of the running service of this type, wherever its namespace is."""
        want = f'cartographer_ros_msgs/srv/{kind.__name__}'
        for name, types in self.node.get_service_names_and_types():
            if want in types:
                return name
        raise ValueError(f'Cartographer does not offer {kind.__name__}')

    def set_pose(self, pose):
        """Restart localization with the base at this map pose. Raises ValueError if it cannot."""
        if StartTrajectory is None:
            raise ValueError('cartographer_ros_msgs is not installed on this computer')
        if self.job:
            raise ValueError('Cartographer is still taking the last initial pose')
        config = self.config or running_config()
        if not config:
            raise ValueError('Cartographer runs on another computer. Start with '
                             'cartographer_config:=<path of its .lua file there>')
        on_car = self.node.where.frames.on_car(tracking_frame(config) or '') or (0.0, 0.0, 0.0)
        target = cv.compose(pose, on_car)
        # Everything is looked up before the running trajectory is ended, so that a failure
        # leaves localization as it was.
        for kind in (GetTrajectoryStates, TrajectoryQuery, FinishTrajectory, StartTrajectory):
            name = self.service(kind)
            old = self.clients.get(kind)
            if old is None or old.srv_name != name:
                if old:
                    self.node.destroy_client(old)
                self.clients[kind] = self.node.create_client(kind, name)
        self.call(GetTrajectoryStates.Request(), lambda r: self.on_states(r, target, config))

    def on_states(self, reply, target, config):
        s = reply.trajectory_states
        states = dict(zip(s.trajectory_id, s.trajectory_state))
        active = [i for i, v in states.items() if v == TrajectoryStates.ACTIVE]
        # The new pose is given relative to where another trajectory began: the saved map's if
        # there is one, else the one that has drawn the map so far.
        known = sorted(i for i, v in states.items() if v == TrajectoryStates.FROZEN) or sorted(
            i for i, v in states.items() if v != TrajectoryStates.DELETED)
        if not known:
            raise ValueError('Cartographer has no map yet')
        self.call(TrajectoryQuery.Request(trajectory_id=known[0]),
                  lambda r: self.on_origin(r, known[0], active, target, config))

    def on_origin(self, reply, reference, active, target, config):
        if not reply.trajectory:
            raise ValueError('Cartographer has no map yet')
        origin = cv.pose2d(reply.trajectory[0].pose)
        x, y, yaw = cv.compose(cv.inverse(origin), target)
        start = StartTrajectory.Request(
            configuration_directory=os.path.dirname(config),
            configuration_basename=os.path.basename(config),
            use_initial_pose=True, relative_to_trajectory_id=reference, initial_pose=Pose())
        start.initial_pose.position.x, start.initial_pose.position.y = x, y
        start.initial_pose.orientation.z = math.sin(yaw / 2)
        start.initial_pose.orientation.w = math.cos(yaw / 2)
        self.finish(active, start)

    def finish(self, active, start):
        if active:
            self.call(FinishTrajectory.Request(trajectory_id=active[0]),
                      lambda r: self.finish(active[1:], start))
        else:
            self.call(start, lambda r: self.node.get_logger().info(
                f'Cartographer starts trajectory {r.trajectory_id} at the initial pose'))

    def call(self, request, then):
        client = next(c for kind, c in self.clients.items() if isinstance(request, kind.Request))
        self.job = (client.call_async(request), then, time.monotonic() + TIMEOUT_S)

    def poll(self):
        """Go on once the reply is there. Raises ValueError when something went wrong."""
        if self.job is None:
            return
        future, then, deadline = self.job
        if not future.done():
            if time.monotonic() > deadline:
                self.job = None
                raise ValueError('Cartographer does not answer')
            return
        self.job = None
        reply = future.result()
        if reply.status.code != 0:
            raise ValueError(f'Cartographer: {reply.status.message}')
        then(reply)
