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
Shared machinery for the node level tests of the correcting mode.

The room is the one chord_localisation_test_support already draws scans of, an
eight by five metre rectangle, so a scan can be computed in closed form here
and the same room handed to the node as an occupancy grid. A grid does not say
where in an occupied cell the surface lies, and the node takes the middle of
the cell. The occupied cells of the outer ring are therefore centred on the
walls, so the grid is the room rather than an approximation of it.
"""

import math

from chord_localisation_test_support import (
    compose,
    diagonal,
    FIRST_STAMP,
    NODE_NAME,
    NodeHarness,
    noisy,
    planar_transform,
    room_scan,
    scan_message,
    SCAN_SIZE,
    SECOND_STAMP,
    SENSOR_FRAME,
    wrap,
)
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ROOM_WIDTH = 8.0
ROOM_HEIGHT = 5.0
RESOLUTION = 0.05
POSITION_TOLERANCE = 2.0 * RESOLUTION

GRID_WIDTH = round(ROOM_WIDTH / RESOLUTION) + 1
GRID_HEIGHT = round(ROOM_HEIGHT / RESOLUTION) + 1
GRID_ORIGIN = (-0.5 * RESOLUTION, -0.5 * RESOLUTION)

SENSOR_ON_ROBOT = (0.20, 0.05, 0.10)

TRUE_ROBOT_POSE = (3.10, 2.30, 0.35)

ESTIMATE_VARIANCES = (0.25, 0.36, 0.09)

ROBOT_FRAME = 'base_footprint'
GLOBAL_FRAME = 'map'


def true_sensor_pose():
    """Where the laser really is, given where the robot really is."""
    return compose(TRUE_ROBOT_POSE, SENSOR_ON_ROBOT)


def displaced(displacement):
    """Return the true robot pose pushed off by a known amount."""
    return (TRUE_ROBOT_POSE[0] + displacement[0],
            TRUE_ROBOT_POSE[1] + displacement[1],
            wrap(TRUE_ROBOT_POSE[2] + displacement[2]))


def blocked_cells(box):
    """
    Return the cells of the grid that stand for a box of the room.

    The box is given the way distance_to_box takes one, with its edges on the
    middles of cells. The cells along its edges are centred on them, so the
    grid draws the very box a scan is computed against.
    """
    columns = [round(x / RESOLUTION) for x in (box[0], box[2])]
    rows = [round(y / RESOLUTION) for y in (box[1], box[3])]
    return [(column, row)
            for column in range(columns[0], columns[1] + 1)
            for row in range(rows[0], rows[1] + 1)]


def build_map(stamp, blocked_interior=()):
    """
    Return the room as an occupancy grid.

    Every cell of the outer ring is blocked and everything inside it is free.
    The middles of the ring's cells lie on the rectangle room_scan draws. Cells
    named in blocked_interior are blocked as well, which is how a test puts an
    obstacle where it wants one.
    """
    message = OccupancyGrid()
    message.header.stamp.sec, message.header.stamp.nanosec = stamp
    message.header.frame_id = GLOBAL_FRAME
    message.info.resolution = RESOLUTION
    message.info.width = GRID_WIDTH
    message.info.height = GRID_HEIGHT
    message.info.origin.position.x = GRID_ORIGIN[0]
    message.info.origin.position.y = GRID_ORIGIN[1]
    message.info.origin.orientation.w = 1.0

    cells = [0] * (GRID_WIDTH * GRID_HEIGHT)

    for column in range(GRID_WIDTH):
        cells[column] = 100
        cells[(GRID_HEIGHT - 1) * GRID_WIDTH + column] = 100

    for row in range(GRID_HEIGHT):
        cells[row * GRID_WIDTH] = 100
        cells[row * GRID_WIDTH + GRID_WIDTH - 1] = 100

    for column, row in blocked_interior:
        cells[row * GRID_WIDTH + column] = 100

    message.data = cells
    return message


def build_estimate(stamp, pose, frame_id=GLOBAL_FRAME):
    """Return a pose estimate of the robot, stamped as asked."""
    message = PoseWithCovarianceStamped()
    message.header.stamp.sec, message.header.stamp.nanosec = stamp
    message.header.frame_id = frame_id
    message.pose.pose.position.x = float(pose[0])
    message.pose.pose.position.y = float(pose[1])
    message.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
    message.pose.pose.orientation.w = math.cos(pose[2] / 2.0)

    message.pose.covariance = diagonal(ESTIMATE_VARIANCES)
    return message


def heading_tolerance(ranges):
    """
    Return the heading that POSITION_TOLERANCE allows on these ranges.

    A heading wrong by dt moves what the sensor would see at range r sideways
    by r * dt, so the heading is held to the position bound seen at the mean of
    the ranges the scan carries.
    """
    usable = [r for r in ranges if 0.0 < r < 1e3]
    mean = sum(usable) / len(usable)
    return math.atan(POSITION_TOLERANCE / mean)


class AmeliorationHarness(NodeHarness):
    """
    Drives a node in the correcting mode and collects what it publishes.

    A test with several nodes can give each topics of its own. A message that
    is still on its way then cannot reach the node that the test starts next.
    """

    def __init__(self, node_name=NODE_NAME, estimate_topic='/amcl_pose',
                 scan_topic='/base_scan'):
        super().__init__(node_name, ('start', 'stop', 'correct_once'))

        self.corrected = []
        self.map_scans = []
        self.transforms = []

        qos = QoSProfile(depth=50)
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.create_subscription(PoseWithCovarianceStamped,
                                 '/%s/pose_estimate' % node_name,
                                 self.corrected.append, qos)
        self.create_subscription(LaserScan, '/%s/map_scan' % node_name,
                                 self.map_scans.append, qos)
        self.create_subscription(TFMessage, '/tf', self.transforms.append, qos)

        latched = QoSProfile(depth=1)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.map_publisher = self.create_publisher(
            OccupancyGrid, '/map', latched)
        self.scan_publisher = self.create_publisher(LaserScan, scan_topic, 1)
        self.estimate_publisher = self.create_publisher(
            PoseWithCovarianceStamped, estimate_topic, 1)
        self.static_transform_publisher = self.create_publisher(
            TFMessage, '/tf_static', latched)

    def clear(self):
        """Forget everything collected so far."""
        self.corrected.clear()
        self.map_scans.clear()
        self.transforms.clear()

    def correct(self, displacement, stamp, scan_stamp, ranges=None):
        """
        Push the estimate off by displacement and return what came back.

        The wait goes on for a while after the first corrected pose, so that a
        second one would be seen.
        """
        self.call('start')
        self.clear()
        self.publish_scan(scan_stamp, ranges=ranges)
        self.spin(0.5)
        self.publish_estimate(stamp, displaced(displacement))
        self.spin_until(lambda: self.corrected, 5.0)
        self.spin(0.5)
        return self.corrected

    def publish_estimate(self, stamp, pose, frame_id=GLOBAL_FRAME):
        """Send one pose estimate to the node."""
        self.estimate_publisher.publish(build_estimate(stamp, pose, frame_id))

    def publish_map(self, stamp, blocked_interior=()):
        """Send one map to the node."""
        self.map_publisher.publish(build_map(stamp, blocked_interior))

    def publish_scan(self, stamp, size=SCAN_SIZE, ranges=None,
                     frame_id=SENSOR_FRAME, first_angle=-math.pi):
        """
        Send one scan to the node, seen from where the laser really is.

        Rays lie a turn divided by size apart, so fewer ranges than size are
        a laser that sees less than a turn.
        """
        if ranges is None:
            ranges = noisy(room_scan(*true_sensor_pose(), width=ROOM_WIDTH,
                                     height=ROOM_HEIGHT, size=size,
                                     first_angle=first_angle),
                           seed=str(stamp))
        self.scan_publisher.publish(
            scan_message(stamp, ranges, size, first_angle, frame_id))

    def publish_sensor_placement(self, placement=SENSOR_ON_ROBOT,
                                 mountings=((SENSOR_FRAME, 0.0),)):
        """
        Put where the laser sits on the robot into the transform tree.

        Each mounting is a frame and a roll, and each frame is put at the same
        placement turned by its own roll. They go out in one message because
        the topic keeps one message for whoever subscribes next, and a second
        message would hide the first from them.
        """
        self.static_transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ROBOT_FRAME, frame_id, placement, roll)
            for frame_id, roll in mountings]))

    def wait_for_connection(self):
        """Block until all input reaches the node and its answers come back."""
        self.wait_for_peers([self.scan_publisher, self.map_publisher,
                             self.estimate_publisher])


def corrections_by(node_name, displacement, ranges=None):
    """
    Return what one of several nodes answers to a displaced estimate.

    The node gets the map, the placement of the laser, a scan and the estimate,
    and it is stopped again after its answer. The scan is that of publish_scan
    unless its ranges are given.
    """
    harness = AmeliorationHarness(node_name)
    harness.wait_for_connection()
    harness.publish_sensor_placement()
    harness.publish_map(FIRST_STAMP)
    harness.spin(1.0)

    corrected = harness.correct(displacement, SECOND_STAMP, FIRST_STAMP,
                                ranges)
    harness.call('stop')
    harness.destroy_node()
    return corrected
