# Copyright 2026 Alexandros Filotheou
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Shared machinery for the node level tests.

Builds synthetic scans of a rectangular room and wraps the node's topics and
services in something a test can drive a few lines at a time.

The scans carry a noise of 1 cm. Without any noise, a laser that moves exactly
along the longer walls sees more than half of its ranges unchanged to the last
digit. The matcher takes its limit on a range difference from their median, so
the limit is then zero and the matcher reports no motion.
"""

import math
import random
import time
import unittest

from geometry_msgs.msg import (
    PoseStamped,
    PoseWithCovarianceStamped,
    TransformStamped,
)
from launch.substitutions import PathJoinSubstitution
import launch_ros.actions
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

NODE_NAME = 'chord_localisation'
SENSOR_FRAME = 'base_laser_link'
OWN_FRAME = NODE_NAME + '/sensor'

ON_THE_BOUND = 'lies on the bound around the start of its match'
CUT_AT_THE_BOUND = (ON_THE_BOUND + ' (%s), so the match was cut there and the '
                    'pose may be wrong')

UPSIDE_DOWN_SENSOR_FRAME = 'upside_down_laser_link'
UPSIDE_DOWN = math.pi

SCAN_SIZE = 360
LEAST_RAYS = 130
SCAN_PERIOD = 0.1
RANGE_MAX = 100.0
RANGE_NOISE = 0.01
ROUNDING = 1e-6
STEP_TOLERANCE = 0.01
TURN_TOLERANCE = 0.01
NARROW_RAYS = 271
NARROW_FIELD_OF_VIEW = 2.0 * math.pi * (NARROW_RAYS - 1) / SCAN_SIZE
NARROW_FIRST_ANGLE = -NARROW_FIELD_OF_VIEW / 2.0
SETTLE = 1.5
SERVICE_TIMEOUT = 20.0
SHIPPED_START = {'keyframe_distance': 0.50, 'keyframe_angle': 0.0873,
                 'start_from_previous_motion': True}

FIRST_STAMP = (1700000000, 0)
SECOND_STAMP = (1700000000, 100000000)
THIRD_STAMP = (1700000000, 200000000)
FOURTH_STAMP = (1700000000, 300000000)
BEFORE_ZERO_STAMP = (-1, 0)

COVARIANCE_SIZE = 6
PLANAR_ROWS = (0, 1, 5)
POSE_VARIANCE_INDICES = tuple(row * (COVARIANCE_SIZE + 1)
                              for row in PLANAR_ROWS)


def interface_node(parameters, name=NODE_NAME):
    """Return the launch action of the node under test."""
    return launch_ros.actions.Node(
        package='chord_localisation',
        executable='chord_localisation_interface_node',
        name=name,
        output='screen',
        parameters=[parameters],
    )


def shipped_parameters(file_name):
    """Return where the package installs one of its parameter files."""
    return PathJoinSubstitution([
        FindPackageShare('chord_localisation'), 'config', file_name])


def stamp_of(index):
    """Return the stamp of the scan with this index, SCAN_PERIOD apart."""
    nanoseconds = round(index * SCAN_PERIOD * 1e9)
    return (FIRST_STAMP[0] + nanoseconds // 1000000000,
            nanoseconds % 1000000000)


def wrap(angle):
    """Return angle folded into [-pi, pi]."""
    return math.remainder(angle, 2.0 * math.pi)


def compose(a, b):
    """Return b expressed in the frame a is expressed in."""
    return (a[0] + math.cos(a[2]) * b[0] - math.sin(a[2]) * b[1],
            a[1] + math.sin(a[2]) * b[0] + math.cos(a[2]) * b[1],
            wrap(a[2] + b[2]))


def relative(a, b):
    """Return b, given in the frame a is given in, as a sees it."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (math.cos(a[2]) * dx + math.sin(a[2]) * dy,
            -math.sin(a[2]) * dx + math.cos(a[2]) * dy,
            wrap(b[2] - a[2]))


def yaw_of(orientation):
    """Return the heading a quaternion carries, about z."""
    return wrap(2.0 * math.atan2(orientation.z, orientation.w))


def pose_of(message):
    """Return a geometry_msgs Pose as x, y and heading."""
    return (message.position.x, message.position.y,
            yaw_of(message.orientation))


def diagonal(variances):
    """Return a covariance of a pose with these variances and no other."""
    covariance = [0.0] * COVARIANCE_SIZE ** 2
    for index, variance in zip(POSE_VARIANCE_INDICES, variances):
        covariance[index] = variance
    return covariance


def distance_to_box(x, y, angle, box):
    """
    Return how far a ray from outside an axis aligned box travels to reach it.

    The box is given as its lowest x, lowest y, highest x and highest y. Along
    each axis the ray is within the box's extent between two distances. It is
    inside the box where those two stretches overlap, and it reaches the box
    where the overlap begins. A ray that misses the box travels forever.
    """
    near = 0.0
    far = float('inf')
    for origin, direction, low, high in ((x, math.cos(angle), box[0], box[2]),
                                         (y, math.sin(angle), box[1], box[3])):
        if direction == 0.0:
            if not low <= origin <= high:
                return float('inf')
            continue
        enter = (low - origin) / direction
        leave = (high - origin) / direction
        near = max(near, min(enter, leave))
        far = min(far, max(enter, leave))
    return near if near <= far else float('inf')


def room_scan(x, y, theta, width=8.0, height=5.0, size=SCAN_SIZE,
              pillar=None, first_angle=-math.pi):
    """
    Return the ranges seen from a pose inside an axis aligned rectangle.

    A pillar, a box given the way distance_to_box takes one, stands in the
    room and hides whatever is behind it. The scan is a whole turn whose first
    ray lies first_angle from theta.
    """
    ranges = []
    for i in range(size):
        angle = i * 2.0 * math.pi / size + theta + first_angle
        best = float('inf')
        for distance, normal in ((x, (-1.0, 0.0)), (width - x, (1.0, 0.0)),
                                 (y, (0.0, -1.0)), (height - y, (0.0, 1.0))):
            projection = (math.cos(angle) * normal[0]
                          + math.sin(angle) * normal[1])
            if projection > 1e-9:
                best = min(best, distance / projection)
        if pillar is not None:
            best = min(best, distance_to_box(x, y, angle, pillar))
        ranges.append(best if best != float('inf') else 0.0)
    return ranges


def noisy(ranges, seed, deviation=RANGE_NOISE):
    """Return the ranges with Gaussian noise, the same for the same seed."""
    generator = random.Random(seed)
    return [distance + generator.gauss(0.0, deviation) for distance in ranges]


def scan_message(stamp, ranges, size=SCAN_SIZE, first_angle=-math.pi,
                 frame_id=SENSOR_FRAME):
    """
    Return a LaserScan of these ranges, stamped as asked.

    Rays lie a turn divided by size apart, so fewer ranges than size are a
    laser that sees less than a turn.
    """
    increment = 2.0 * math.pi / size

    scan = LaserScan()
    scan.header.stamp.sec, scan.header.stamp.nanosec = stamp
    scan.header.frame_id = frame_id
    scan.angle_min = first_angle
    scan.angle_max = first_angle + (len(ranges) - 1) * increment
    scan.angle_increment = increment
    scan.time_increment = 0.0
    scan.scan_time = SCAN_PERIOD
    scan.range_min = 0.0
    scan.range_max = RANGE_MAX
    scan.ranges = ranges
    scan.intensities = []
    return scan


def scans_with_unusable_angles(stamp):
    """
    Return scans whose rays have no usable angles or times, each with a name.

    Each name is the field of the scan at fault. The values are what a driver
    that fills the wrong field, or none, may send.
    """
    angles = (('angle_increment', 0.0, 1e-12, SCAN_SIZE),
              ('angle_increment', 0.0, 0.0, SCAN_SIZE),
              ('angle_increment', 0.0, 15.0, 1),
              ('angle_increment', 0.0, float('nan'), SCAN_SIZE),
              ('angle_min', 3e20, 2.0 * math.pi / SCAN_SIZE, SCAN_SIZE),
              ('angle_min', float('nan'), 2.0 * math.pi / SCAN_SIZE,
               SCAN_SIZE))
    scans = []
    for name, first_angle, increment, rays in angles:
        scan = scan_message(stamp, [2.0] * rays)
        scan.angle_min = first_angle
        scan.angle_increment = increment
        scans.append((name, scan))
    for time_increment in (float('inf'), float('nan')):
        scan = scan_message(stamp, [2.0] * SCAN_SIZE)
        scan.time_increment = time_increment
        scans.append(('time_increment', scan))
    return scans


def build_scan(stamp, pose, size=SCAN_SIZE, pillar=None):
    """
    Return a noisy LaserScan of a rectangular room, stamped as asked.

    The noise differs from scan to scan, and it is the same in every run.
    """
    ranges = noisy(room_scan(*pose, size=size, pillar=pillar),
                   seed=str((stamp, pose)))
    return scan_message(stamp, ranges, size)


def narrow_room_scan(pose, field_of_view, pillar=None):
    """
    Return the ranges that a laser with a field of view sees in the room.

    The field of view is centred on the heading, and a ray lies at each of its
    two ends.
    """
    rays = round(field_of_view * SCAN_SIZE / (2.0 * math.pi)) + 1
    return room_scan(*pose, pillar=pillar,
                     first_angle=-field_of_view / 2.0)[:rays]


def build_narrow_scan(stamp, pose, field_of_view, pillar=None):
    """
    Return a noisy LaserScan of a laser with a field of view in the room.

    The noise differs from scan to scan, and it is the same in every run.
    """
    ranges = noisy(narrow_room_scan(pose, field_of_view, pillar),
                   seed=str((stamp, pose)))
    return scan_message(stamp, ranges, first_angle=-field_of_view / 2.0)


def upside_down(ranges, first_angle=-math.pi):
    """
    Return a whole turn scan as the same laser reports it mounted upside down.

    Rolled half a turn about its forward axis, the laser's ray at angle a
    points where an upright laser's ray at -a points, so each ray is looked up
    by its angle. For a scan that begins at minus pi, ray i lies at minus pi
    plus i increments and its mirror is ray size - i, ray 0 being its own. The
    list is not simply reversed: that pairs ray i with ray size - 1 - i, the
    mirror turned by one ray, because a scan that begins at minus pi ends one
    ray short of pi and so is not symmetric about nought. For a scan that is
    symmetric about nought, reversing the list is the mirror.
    """
    size = len(ranges)
    increment = 2.0 * math.pi / size
    return [ranges[round((-2.0 * first_angle - ray * increment) / increment)
                   % size]
            for ray in range(size)]


def planar_transform(parent, child, pose, roll=0.0, stamp=(0, 0)):
    """
    Return where a frame lies in its parent, as one transform of the tree.

    A roll turns the frame about its own forward axis before the pose's
    heading turns it about the vertical. Half a turn of roll is a laser
    mounted upside down.

    The cosine of half the roll is taken as the sine of a quarter turn less
    half the roll. The two are equal, but at half a turn of roll the cosine
    comes to 6e-17 and the sine to exactly nought. Left at 6e-17, the
    rotation's z and w would still carry the heading in their ratio, so a node
    that took the heading from those two alone could not be told apart from
    one that reads the whole rotation.
    """
    half_yaw = pose[2] / 2.0
    half_roll = roll / 2.0
    cos_half_roll = math.sin(math.pi / 2.0 - half_roll)

    message = TransformStamped()
    message.header.stamp.sec, message.header.stamp.nanosec = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = pose[0]
    message.transform.translation.y = pose[1]
    message.transform.rotation.x = math.cos(half_yaw) * math.sin(half_roll)
    message.transform.rotation.y = math.sin(half_yaw) * math.sin(half_roll)
    message.transform.rotation.z = math.sin(half_yaw) * cos_half_roll
    message.transform.rotation.w = math.cos(half_yaw) * cos_half_roll
    return message


class NodeHarness(Node):
    """Calls the services of a node under test and reads its parameters."""

    def __init__(self, node_name, services):
        super().__init__(node_name + '_harness')

        self.service_clients = {
            name: self.create_client(Trigger, '/%s/%s' % (node_name, name))
            for name in services
        }
        self.parameter_client = AsyncParameterClient(self, node_name)

    def call(self, name, timeout=SERVICE_TIMEOUT):
        """Call one of the node's services and return its response."""
        client = self.service_clients[name]
        assert client.wait_for_service(timeout_sec=timeout), \
            'service %s never appeared' % name
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        assert future.result() is not None, 'service %s did not respond' % name
        return future.result()

    def read_parameters(self, names, timeout=SERVICE_TIMEOUT):
        """Return the values the running node gives for these parameters."""
        assert self.parameter_client.wait_for_services(timeout_sec=timeout), \
            'the parameter services never appeared'
        future = self.parameter_client.get_parameters(names)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        assert future.result() is not None, 'no parameter was returned'
        return dict(zip(names, map(parameter_value_to_python,
                                   future.result().values)))

    def spin(self, seconds=SETTLE):
        """Process callbacks for a while."""
        self.spin_until(lambda: False, seconds)

    def spin_until(self, condition, timeout):
        """Process callbacks until a condition holds, and say whether it did."""
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
        return condition()

    def wait_for_peers(self, publishers, timeout=20.0):
        """
        Block until these publishers and every subscription have a peer.

        A message that goes out before the other side is matched is lost, in
        either direction.
        """
        assert self.spin_until(
            lambda: all(publisher.get_subscription_count() > 0
                        for publisher in publishers)
            and all(subscription.get_publisher_count() > 0
                    for subscription in self.subscriptions), timeout), \
            'the node and its driver never found each other'

    def wait_for_subscriber(self, publisher, node_name, timeout=20.0):
        """
        Block until a node receives what a publisher sends.

        Other nodes may read the same topic, so a peer of the publisher can be
        one of them. The node has to be among the subscribers of the topic, and
        the publisher has to have found all of them.
        """
        def is_heard():
            names = [subscriber.node_name for subscriber in
                     self.get_subscriptions_info_by_topic(
                         publisher.topic_name)]
            return (node_name in names
                    and publisher.get_subscription_count() >= len(names))

        assert self.spin_until(is_heard, timeout), \
            '%s never subscribed to %s' % (node_name, publisher.topic_name)


class Harness(NodeHarness):
    """Drives a node in odometry mode and collects everything it publishes."""

    def __init__(self, node_name=NODE_NAME, scan_topic='/base_scan'):
        super().__init__(node_name, ('start', 'stop',
                                     'clear_estimated_trajectory',
                                     'set_initial_pose'))
        self.node_name = node_name

        self.odometry = []
        self.poses = []
        self.paths = []
        self.transforms = []

        qos = QoSProfile(depth=50)
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.create_subscription(Odometry, '/%s/lo' % node_name,
                                 self.odometry.append, qos)
        self.create_subscription(PoseStamped, '/%s/pose_estimate' % node_name,
                                 self.poses.append, qos)
        self.create_subscription(Path, '/%s/path_estimate' % node_name,
                                 self.paths.append, qos)
        self.create_subscription(TFMessage, '/tf', self.transforms.append, qos)

        self.scan_publisher = self.create_publisher(LaserScan, scan_topic, 1)
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/%s/initial_pose' % node_name, 1)

    def clear(self):
        """Forget everything collected so far."""
        self.odometry.clear()
        self.poses.clear()
        self.paths.clear()
        self.transforms.clear()

    def publish(self, scan):
        """Send one scan to the node."""
        self.scan_publisher.publish(scan)

    def step_after(self, scan, timeout=SERVICE_TIMEOUT):
        """
        Send one scan and return the odometry message it leads to.

        It is None when the node does not publish the odometry, the pose and
        the path within the timeout.
        """
        outputs = (self.odometry, self.poses, self.paths)
        received = [len(output) for output in outputs]
        self.publish(scan)
        answered = self.spin_until(
            lambda: all(len(output) > count
                        for output, count in zip(outputs, received)), timeout)
        return self.odometry[-1] if answered else None

    def wait_for_connection(self):
        """Block until scans reach the node and its answers come back."""
        self.wait_for_subscriber(self.scan_publisher, self.node_name)
        self.wait_for_peers([self.scan_publisher])


class NodeCase(unittest.TestCase):
    """Runs rclpy for the cases of a class, and compares poses."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def assert_pose(self, found, expected, position_tolerance,
                    heading_tolerance, message=None):
        """Require a pose, or a step, to be the expected one."""
        for axis in range(2):
            self.assertAlmostEqual(found[axis], expected[axis],
                                   delta=position_tolerance, msg=message)
        self.assertAlmostEqual(wrap(found[2] - expected[2]), 0.0,
                               delta=heading_tolerance, msg=message)

    def assert_silent(self, proc_output, text, process):
        """Require that a node does not write a text within a second."""
        with self.assertRaises(AssertionError):
            proc_output.assertWaitFor(text, process=process, timeout=1,
                                      stream='stderr')
