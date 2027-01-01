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
The covariance a node gives with its answers, in either mode.

In odometry mode the step on lo_topic carries the covariance of its match. In
amelioration mode the setting covariance_source chooses between the covariance
of the incoming estimate and that of the match. When a match has no covariance,
the squares of the bounds on the estimate stand on the diagonal.

A match has no covariance when three rays or fewer lie within its limit, so a
scan of three rays is what leads to the bounds here.

A covariance belongs to a point and to the axes it is given along. In a long
hall the variance along the hall is the larger one, whichever way the laser
faces and whichever way it faced at the keyframe. The covariance of a robot
differs from that of its laser by the arm between the two.
"""

import math
import unittest

from chord_amelioration_test_support import (
    AmeliorationHarness,
    corrections_by,
    ESTIMATE_VARIANCES,
    ROBOT_FRAME,
    TRUE_ROBOT_POSE,
    true_sensor_pose,
)
from chord_localisation_test_support import (
    build_scan,
    compose,
    COVARIANCE_SIZE,
    diagonal,
    FIRST_STAMP,
    Harness,
    interface_node,
    NodeCase,
    noisy,
    PLANAR_ROWS,
    planar_transform,
    pose_of,
    POSE_VARIANCE_INDICES,
    relative,
    room_scan,
    scan_message,
    SCAN_SIZE,
    SECOND_STAMP,
    stamp_of,
    THIRD_STAMP,
)
import launch
import launch_testing
import launch_testing.actions
import pytest
from tf2_msgs.msg import TFMessage

ODOMETRY_NODE = 'chord_localisation_odometry'
KEPT_KEYFRAME_NODE = 'chord_localisation_kept_keyframe'
NEW_KEYFRAME_NODE = 'chord_localisation_new_keyframe'
UNSET_NODE = 'chord_localisation_unset'
ESTIMATE_NODE = 'chord_localisation_estimate'
MATCH_NODE = 'chord_localisation_match'

XY_BOUND = 0.15
T_BOUND = 0.6
BOUND_VARIANCES = (XY_BOUND ** 2, XY_BOUND ** 2, T_BOUND ** 2)
BOUNDS = {'xy_bound': XY_BOUND, 't_bound': T_BOUND}

RAYS_OF_A_POOR_SCAN = (0, SCAN_SIZE // 3, 2 * SCAN_SIZE // 3)
PUSH = (0.10, -0.08, 0.05)

HALL_LENGTH = 30.0
HALL_WIDTH = 4.0
TURN = math.pi / 8.0
TURNS = 5
KEYFRAME_ANGLES = {KEPT_KEYFRAME_NODE: 10.0, NEW_KEYFRAME_NODE: 2.5 * TURN}
LEAST_RATIO_OF_VARIANCES = 10.0
LARGEST_CORRELATION = 0.5

LASER_ON_ROBOT = (0.0, 0.0, 0.0)
LASER_ON_ARM = (3.0, -2.0, 0.4)
ODOM_FRAME = 'odom'
WAY = (0.5, -1.5, 0.3)
WHEEL_STAMPS = (stamp_of(50), stamp_of(51))
COVARIANCE_TOLERANCE = 0.01


@pytest.mark.launch_test
def generate_test_description():
    nodes = {
        ODOMETRY_NODE: interface_node({'mode': 'odometry', **BOUNDS},
                                      ODOMETRY_NODE),
        **{name: interface_node({'mode': 'odometry',
                                 'keyframe_distance': 10.0,
                                 'keyframe_angle': angle,
                                 'start_from_previous_motion': True}, name)
           for name, angle in KEYFRAME_ANGLES.items()},
        UNSET_NODE: interface_node({'mode': 'amelioration', **BOUNDS},
                                   UNSET_NODE),
        ESTIMATE_NODE: interface_node({'mode': 'amelioration', **BOUNDS,
                                       'covariance_source': 'estimate'},
                                      ESTIMATE_NODE),
        MATCH_NODE: interface_node({'mode': 'amelioration', **BOUNDS,
                                    'covariance_source': 'match'},
                                   MATCH_NODE),
    }
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


def poor_scan(ranges):
    """Return the ranges with all but three of them missing."""
    return [distance if ray in RAYS_OF_A_POOR_SCAN else float('inf')
            for ray, distance in enumerate(ranges)]


class CovarianceCase(NodeCase):

    def assert_covariance(self, found, expected):
        """Require a covariance to be the expected one, entry for entry."""
        for index, (entry, wanted) in enumerate(zip(found, expected)):
            self.assertAlmostEqual(entry, wanted, msg='entry %d' % index)

    def assert_carried(self, first, second, start):
        """
        Require the covariance of the second pose to be that of the first one.

        It is carried from the place of the start to that of the second pose.
        """
        end = pose_of(second.pose)
        jacobian = ((1.0, 0.0, start[1] - end[1]),
                    (0.0, 1.0, end[0] - start[0]),
                    (0.0, 0.0, 1.0))
        of_start, of_end = (
            [[pose.covariance[row * COVARIANCE_SIZE + column]
              for column in PLANAR_ROWS] for row in PLANAR_ROWS]
            for pose in (first, second))
        expected = [
            [sum(jacobian[row][i] * of_start[i][j] * jacobian[column][j]
                 for i in range(3) for j in range(3))
             for column in range(3)] for row in range(3)]
        self.assertGreater(expected[0][0], 1.1 * of_start[0][0],
                           'the way adds too little to show')

        for row in range(3):
            for column in range(3):
                scale = math.sqrt(expected[row][row]
                                  * expected[column][column])
                self.assertAlmostEqual(
                    of_end[row][column], expected[row][column],
                    delta=COVARIANCE_TOLERANCE * scale,
                    msg='entry %d, %d' % (row, column))

    def assert_from_a_match(self, covariance):
        """
        Require a covariance that only a match can have given.

        Its variances in x, y and yaw are above zero and below the squares of
        the bounds. It is symmetric, and it holds nothing on the other rows.
        """
        for index, bound in zip(POSE_VARIANCE_INDICES, BOUND_VARIANCES):
            self.assertGreater(covariance[index], 0.0)
            self.assertLess(covariance[index], bound)

        for row in range(COVARIANCE_SIZE):
            for column in range(COVARIANCE_SIZE):
                entry = covariance[row * COVARIANCE_SIZE + column]
                mirrored = covariance[column * COVARIANCE_SIZE + row]
                self.assertAlmostEqual(entry, mirrored, places=12)
                if not {row, column} <= set(PLANAR_ROWS):
                    self.assertEqual(entry, 0.0)


class TestStepCovariance(CovarianceCase):

    def setUp(self):
        self.harness = Harness(ODOMETRY_NODE)
        self.harness.wait_for_connection()
        self.harness.call('start')

    def tearDown(self):
        self.harness.call('stop')
        self.harness.destroy_node()

    def test_1_the_step_carries_the_covariance_of_its_match(self):
        """Give the step a covariance in x, y and yaw, and its twist none."""
        for stamp, pose in ((FIRST_STAMP, (3.0, 2.5, 0.0)),
                            (SECOND_STAMP, (3.05, 2.48, 0.03))):
            self.harness.publish(build_scan(stamp, pose))
            self.harness.spin()

        self.assertEqual(len(self.harness.odometry), 1)
        message = self.harness.odometry[0]
        self.assert_from_a_match(message.pose.covariance)
        self.assertEqual(list(message.twist.covariance), diagonal(()))

    def test_2_a_match_without_a_covariance_carries_the_bounds(self):
        """Put the squares of the bounds in a step that has no covariance."""
        message = self.harness.step_after(scan_message(
            THIRD_STAMP, poor_scan(room_scan(3.05, 2.48, 0.03))))

        self.assertIsNotNone(message, 'the poor scan led to no odometry')
        self.assert_covariance(message.pose.covariance,
                               diagonal(BOUND_VARIANCES))


class TestStepCovarianceAxes(CovarianceCase):

    def covariances(self, node_name):
        """
        Return the covariance of each step of a laser that turns in a hall.

        The laser stands in the middle of a long hall and turns on the spot,
        from facing along the hall to facing beyond its side.
        """
        harness = Harness(node_name)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.call('start')

        steps = []
        for index in range(TURNS + 1):
            ranges = noisy(room_scan(0.5 * HALL_LENGTH, 0.5 * HALL_WIDTH,
                                     index * TURN, HALL_LENGTH, HALL_WIDTH),
                           seed=index)
            scan = scan_message(stamp_of(index), ranges)
            if index == 0:
                harness.publish(scan)
                harness.spin()
            else:
                steps.append(harness.step_after(scan))
        harness.call('stop')

        for step in steps:
            self.assertIsNotNone(step, 'a turn led to no odometry')
        return [step.pose.covariance for step in steps]

    def assert_along_the_hall(self, node_name):
        """
        Require the larger variance of every step to lie along the hall.

        A step is given along the axes of the laser at the scan before it. The
        hall lies there at minus the heading of the laser at that scan. The
        hall fixes the position along it worst, because few rays meet its ends.
        """
        x, y = PLANAR_ROWS[:2]
        for index, covariance in enumerate(self.covariances(node_name)):
            with self.subTest(step=index):
                cosine = math.cos(-index * TURN)
                sine = math.sin(-index * TURN)
                xx, xy, yy = (
                    covariance[row * COVARIANCE_SIZE + column]
                    for row, column in ((x, x), (x, y), (y, y)))
                along = (cosine * cosine * xx + 2.0 * cosine * sine * xy
                         + sine * sine * yy)
                across = (sine * sine * xx - 2.0 * cosine * sine * xy
                          + cosine * cosine * yy)
                both = (cosine * sine * (yy - xx)
                        + (cosine * cosine - sine * sine) * xy)

                self.assertGreater(along, LEAST_RATIO_OF_VARIANCES * across)
                self.assertLess(abs(both) / math.sqrt(along * across),
                                LARGEST_CORRELATION)

    def test_the_covariance_lies_along_the_axes_of_the_step(self):
        """Match every scan against the first one, which faces the hall."""
        self.assert_along_the_hall(KEPT_KEYFRAME_NODE)

    def test_a_turned_keyframe_does_not_turn_the_covariance(self):
        """Match the last scans against a keyframe that faces elsewhere."""
        self.assert_along_the_hall(NEW_KEYFRAME_NODE)


class TestCorrectedCovariance(CovarianceCase):

    def corrected_covariance(self, node_name, ranges=None):
        """Return the covariance a node gives with the pose it corrects."""
        corrected = corrections_by(node_name, PUSH, ranges)
        self.assertEqual(len(corrected), 1)
        return corrected[0].pose.covariance

    def test_an_unset_source_copies_that_of_the_estimate(self):
        """Copy the covariance of the estimate when no source is set."""
        self.assert_covariance(self.corrected_covariance(UNSET_NODE),
                               diagonal(ESTIMATE_VARIANCES))

    def test_the_source_estimate_copies_that_of_the_estimate(self):
        """Copy the covariance of the estimate when the setting asks for it."""
        self.assert_covariance(self.corrected_covariance(ESTIMATE_NODE),
                               diagonal(ESTIMATE_VARIANCES))

    def test_the_source_match_gives_that_of_the_match(self):
        """Give the covariance of the match when the setting asks for it."""
        self.assert_from_a_match(self.corrected_covariance(MATCH_NODE))

    def test_the_covariance_of_the_match_is_that_of_the_robot(self):
        """
        Carry the covariance of the laser to the robot along the arm.

        The same scan is corrected twice from the same place of the laser, once
        with the laser at the centre of the robot and once at the end of a long
        arm. The first answer gives the covariance of the laser itself. A turn
        of the robot by a small angle moves its centre sideways by that angle
        times the arm, which gives the expected covariance of the second.
        """
        harness = AmeliorationHarness(MATCH_NODE)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.publish_map(FIRST_STAMP)
        mountings = {'laser_on_robot': LASER_ON_ROBOT,
                     'laser_on_arm': LASER_ON_ARM}
        harness.static_transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ROBOT_FRAME, frame_id, placement)
            for frame_id, placement in mountings.items()]))
        harness.spin(1.0)
        harness.call('start')

        found = {}
        for frame_id, placement in mountings.items():
            harness.clear()
            harness.publish_scan(FIRST_STAMP, frame_id=frame_id)
            harness.spin(0.5)
            harness.publish_estimate(SECOND_STAMP, compose(
                compose(true_sensor_pose(), PUSH),
                relative(placement, LASER_ON_ROBOT)))
            harness.spin_until(lambda: harness.corrected, 5.0)
            self.assertEqual(len(harness.corrected), 1)
            found[frame_id] = harness.corrected[0].pose
        harness.call('stop')

        robot = pose_of(found['laser_on_arm'].pose)
        self.assert_carried(found['laser_on_robot'], found['laser_on_arm'],
                            compose(robot, LASER_ON_ARM))

    def test_the_covariance_is_carried_to_the_stamp_of_the_estimate(self):
        """
        Carry the covariance of the robot along its way after the scan.

        The same scan is corrected twice from the same place of the laser, by
        an estimate at its stamp and by one that comes later. A turn of the
        robot at the scan moves its place at the later stamp sideways by that
        angle times the way, which gives the expected second covariance.
        """
        harness = AmeliorationHarness(MATCH_NODE)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.publish_map(FIRST_STAMP)
        harness.publish_sensor_placement()
        transform_publisher = harness.create_publisher(TFMessage, '/tf', 10)
        harness.spin(1.0)
        places = {WHEEL_STAMPS[0]: LASER_ON_ROBOT, WHEEL_STAMPS[1]: WAY}
        transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ODOM_FRAME, ROBOT_FRAME, place, stamp=stamp)
            for stamp, place in places.items()]))
        harness.publish_scan(WHEEL_STAMPS[0])
        harness.spin(0.5)
        harness.call('start')

        found = []
        for stamp, place in places.items():
            harness.clear()
            harness.publish_estimate(
                stamp, compose(compose(TRUE_ROBOT_POSE, PUSH), place))
            harness.spin_until(lambda: harness.corrected, 5.0)
            self.assertEqual(len(harness.corrected), 1)
            found.append(harness.corrected[0].pose)
        harness.call('stop')

        self.assert_carried(*found, pose_of(found[0].pose))

    def test_a_match_without_a_covariance_gives_the_bounds(self):
        """Give the squares of the bounds when the match has no covariance."""
        self.assert_covariance(
            self.corrected_covariance(
                MATCH_NODE, poor_scan(room_scan(*true_sensor_pose()))),
            diagonal(BOUND_VARIANCES))


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
