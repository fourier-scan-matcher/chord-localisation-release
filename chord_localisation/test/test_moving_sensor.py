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
Scans that a laser takes while it moves.

A scanner takes its rays one after the other, and a laser that moves takes each
of them from another place. Every ray here is therefore cast from where the
laser is at the time of that ray. As LaserScan has it, the stamp is the time of
the first ray and time_increment is the time from one ray to the next. The pose
that a node publishes has to be the one at the stamp.

**Odometry.** The laser stands still at first, because the first keyframe
cannot be corrected. It speeds up slowly and then drives round a circle at a
steady speed. Each node follows the same drive on its own. Only the scans
differ, or the setting corrects_sweep.

**Amelioration.** The robot drives past the pose of the other correcting mode
files at the same speed. The transform tree holds the wheel odometry from one
period before the stamp to two periods after it. Its frame lies elsewhere than
that of the map, so only a motion can be read from it.

**The bounds.** In half a turn of the scanner the laser moves by 50 mm and
0.025 rad, and that is about how far off a scan puts it that is not corrected.
The errors measured when this was written are given with each case, in
millimetres and milliradians. For the drive they are the largest ones. Scans
taken at rest gave 3.9 and 1.0. The bounds, 15 and 6, lie between the largest
errors with the correction, 8.6 and 3.0, and the smallest ones without it, 24.8
and 18.4.
"""

import copy
import math
import time
import unittest

from chord_amelioration_test_support import (
    AmeliorationHarness,
    ROBOT_FRAME,
    SENSOR_ON_ROBOT,
    TRUE_ROBOT_POSE,
)
from chord_localisation_test_support import (
    compose,
    FIRST_STAMP,
    Harness,
    interface_node,
    NARROW_FIRST_ANGLE,
    NARROW_RAYS,
    NODE_NAME,
    NodeCase,
    noisy,
    planar_transform,
    pose_of,
    relative,
    room_scan,
    scan_message,
    SCAN_PERIOD,
    SCAN_SIZE,
    SENSOR_FRAME,
    shipped_parameters,
    SHIPPED_START,
    stamp_of,
    THIRD_STAMP,
    UPSIDE_DOWN,
    UPSIDE_DOWN_SENSOR_FRAME,
)
import launch
import launch_testing
import launch_testing.actions
import pytest
from tf2_msgs.msg import TFMessage

STILL_NODE = 'chord_localisation_still'
UNCORRECTED_NODE = 'chord_localisation_uncorrected'
UNTIMED_NODE = 'chord_localisation_untimed'
AHEAD_NODE = 'chord_localisation_ahead'
CLOCKWISE_NODE = 'chord_localisation_clockwise'
WHEEL_NODE = 'chord_localisation_wheel'
ROLLING_NODE = 'chord_localisation_rolling'
REPLAYED_NODE = 'chord_localisation_replayed'
HALVED_NODE = 'chord_localisation_halved'
MILLISECONDS_NODE = 'chord_localisation_milliseconds'
UNEVEN_NODE = 'chord_localisation_uneven'
OVERLONG_NODE = 'chord_localisation_overlong'
EARLY_NODE = 'chord_localisation_early'
REFUSED_NODE = 'chord_localisation_refused'

AMELIORATION_NODE = 'chord_localisation_amelioration'
UNCORRECTED_AMELIORATION_NODE = 'chord_localisation_uncorrected_amelioration'
NO_WHEELS_NODE = 'chord_localisation_no_wheels'
ZERO_NODE = 'chord_localisation_zero'

SPEED = 1.0
TURN_RATE = 0.5
ACCELERATION = 0.25
TIME_INCREMENT = SCAN_PERIOD / SCAN_SIZE
MILLISECONDS_PER_SECOND = 1000.0
TOO_LONG = 2.5
TAKES_TOO_LONG = 'by its time_increment, but it came'

POSITION_BOUND = 0.015
HEADING_BOUND = 0.006
SPEED_BOUND = 0.2
WHEEL_XY_BOUND = 0.05

DRIVE_START = (4.0, 0.5, 0.0)
REST = 0.3
SCANS_BEFORE_THE_JUMP = 5
UNEVEN_STAMPS = (FIRST_STAMP, (FIRST_STAMP[0], 140000000), THIRD_STAMP)
STAMPS_NEAR_ZERO = ((0, 40000000), (0, 140000000))
SCANS_OF_THE_DRIVE = round(
    (REST + 0.5 * SPEED / ACCELERATION + 2.0 * math.pi / TURN_RATE)
    / SCAN_PERIOD)

ODOM_FRAME = 'odom'
WHEEL_SENSOR_FRAME = 'wheel_laser'
ABSENT_FRAME = 'absent_odom'
ODOM_IN_MAP = (-2.0, 1.0, 0.7)
PUSH = (0.10, -0.08, 0.12)
DELAYS = (-0.05, 0.05, 0.20)
DELAY_WITHOUT_WHEELS = 1.0
TURNED_ON_ROBOT = (0.40, -0.30, 2.5)
TURNED_FRAME = 'turned_laser'
TURNED_UPSIDE_DOWN_FRAME = 'turned_upside_down_laser'
MAP_SCAN_BOUND = 0.01
TIMEOUT = 1.0
ANSWER_BOUND = 0.5 * TIMEOUT


def topics_of(node_name):
    """
    Return the topic of the scans and that of the estimates of a node.

    Each node has topics of its own, because a message that is still on its way
    must not reach the node that a test starts next. The two nodes with the
    shipped parameters keep the topics that these parameters name.
    """
    if node_name in (NODE_NAME, AMELIORATION_NODE):
        return '/base_scan', '/amcl_pose'
    return '/%s/scan' % node_name, '/%s/estimate' % node_name


def node_on_own_topics(parameters, name):
    """Return the launch action of a node that reads the topics of its name."""
    scan_topic, estimate_topic = topics_of(name)
    return interface_node({**parameters, 'scan_topic': scan_topic,
                           'pose_estimate_input_topic': estimate_topic}, name)


def harness_of(node_name):
    """Return the harness of a node in odometry mode."""
    scan_topic, _ = topics_of(node_name)
    return Harness(node_name, scan_topic)


def amelioration_harness_of(node_name):
    """Return the harness of a node in amelioration mode."""
    scan_topic, estimate_topic = topics_of(node_name)
    return AmeliorationHarness(node_name, estimate_topic, scan_topic)


@pytest.mark.launch_test
def generate_test_description():
    odometry = {'mode': 'odometry', **SHIPPED_START}
    amelioration = {'mode': 'amelioration', 'odom_frame_id': ODOM_FRAME}
    nodes = {
        NODE_NAME: interface_node(shipped_parameters('params_odometry.yaml')),
        UNCORRECTED_NODE: node_on_own_topics(
            {**odometry, 'corrects_sweep': False}, UNCORRECTED_NODE),
        **{name: node_on_own_topics(odometry, name)
           for name in (STILL_NODE, UNTIMED_NODE, AHEAD_NODE,
                        CLOCKWISE_NODE, ROLLING_NODE, REPLAYED_NODE,
                        MILLISECONDS_NODE, UNEVEN_NODE, OVERLONG_NODE,
                        EARLY_NODE)},
        HALVED_NODE: node_on_own_topics(
            {**odometry, 'size_scan': SCAN_SIZE // 2}, HALVED_NODE),
        REFUSED_NODE: node_on_own_topics(
            {**odometry, 'max_speed': 2.0 * SPEED}, REFUSED_NODE),
        WHEEL_NODE: node_on_own_topics(
            {**odometry, 'start_from_previous_motion': False,
             'start_from_wheel_odometry': True,
             'odom_frame_id': ODOM_FRAME, 'xy_bound': WHEEL_XY_BOUND},
            WHEEL_NODE),
        AMELIORATION_NODE: interface_node(
            shipped_parameters('params_amelioration.yaml'),
            AMELIORATION_NODE),
        UNCORRECTED_AMELIORATION_NODE: node_on_own_topics(
            {**amelioration, 'corrects_sweep': False},
            UNCORRECTED_AMELIORATION_NODE),
        NO_WHEELS_NODE: node_on_own_topics(
            {**amelioration, 'odom_frame_id': ABSENT_FRAME,
             'tf_lookup_timeout': TIMEOUT}, NO_WHEELS_NODE),
        ZERO_NODE: node_on_own_topics(amelioration, ZERO_NODE),
    }
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


def driven(start, seconds):
    """Return the pose after some time at the steady speed and turn."""
    turn = TURN_RATE * seconds
    radius = SPEED / TURN_RATE
    return compose(start, (radius * math.sin(turn),
                           radius * (1.0 - math.cos(turn)), turn))


def laser_on_the_drive(seconds):
    """Return the pose of the laser at a time of the drive."""
    moving = max(0.0, seconds - REST)
    speeding_up = min(moving, SPEED / ACCELERATION)
    distance = (SPEED * (moving - speeding_up)
                + 0.5 * ACCELERATION * speeding_up ** 2)
    return driven(DRIVE_START, distance / SPEED)


def rolling_laser(seconds):
    """Return the pose of a laser at the steady speed from the start on."""
    return driven(DRIVE_START, seconds)


def laser_on_the_robot(seconds):
    """Return the pose of the laser, some time after the stamp."""
    return compose(driven(TRUE_ROBOT_POSE, seconds), SENSOR_ON_ROBOT)


def turned_laser_on_the_robot(seconds):
    """Return the pose of the laser that is turned far on the robot."""
    return compose(driven(TRUE_ROBOT_POSE, seconds), TURNED_ON_ROBOT)


def scan_while_moving(laser_at, index, first_angle=-math.pi, turning=1,
                      time_increment=TIME_INCREMENT, rays=SCAN_SIZE):
    """
    Return the scan of a laser whose pose is known at every time.

    The scan has its first ray at the stamp of this index. Its rays run
    clockwise, seen from above, when turning is -1. With a time_increment of 0
    the laser stands still while it takes the scan.
    """
    increment = turning * 2.0 * math.pi / SCAN_SIZE
    ranges = [room_scan(*laser_at(index * SCAN_PERIOD + ray * time_increment),
                        size=1, first_angle=first_angle + ray * increment)[0]
              for ray in range(rays)]
    scan = scan_message(stamp_of(index), noisy(ranges, seed=index),
                        first_angle=first_angle)
    scan.angle_increment = increment
    scan.angle_max = first_angle + (rays - 1) * increment
    scan.time_increment = time_increment
    return scan


def stamped(scan, stamp):
    """Return a scan with another stamp."""
    restamped = copy.deepcopy(scan)
    restamped.header.stamp.sec, restamped.header.stamp.nanosec = stamp
    return restamped


def without_times(scan):
    """Return a scan that does not say when its rays were taken."""
    untimed = copy.deepcopy(scan)
    untimed.time_increment = 0.0
    return untimed


def mistimed(scan, factor):
    """Return a scan whose time_increment is too large by a factor."""
    slower = copy.deepcopy(scan)
    slower.time_increment *= factor
    return slower


def on_the_wheels(scan):
    """Return a scan of the laser that the wheel odometry places."""
    return from_frame(scan, WHEEL_SENSOR_FRAME)


def from_frame(scan, frame_id):
    """Return a scan that names another frame."""
    renamed = copy.deepcopy(scan)
    renamed.header.frame_id = frame_id
    return renamed


def from_upside_down(scan):
    """
    Return a scan as the same laser reports it mounted upside down.

    The ray that lies at an angle seen from above lies at minus that angle for
    such a laser.
    """
    reported = copy.deepcopy(scan)
    reported.header.frame_id = UPSIDE_DOWN_SENSOR_FRAME
    reported.angle_min = -scan.angle_min
    reported.angle_max = -scan.angle_max
    reported.angle_increment = -scan.angle_increment
    return reported


def error_of(found, expected):
    """Return how far a pose lies from another, in position and heading."""
    apart = relative(expected, found)
    return math.hypot(apart[0], apart[1]), abs(apart[2])


class MovingLaserCase(NodeCase):

    def assert_right(self, errors, label):
        """Require a position and a heading error to be within the bounds."""
        for error, bound, unit in zip(errors, (POSITION_BOUND, HEADING_BOUND),
                                      ('m', 'rad')):
            self.assertLess(error, bound, '%s, the pose is %.4f %s off, '
                            'against a bound of %.4f'
                            % (label, error, unit, bound))

    def assert_off(self, errors, label):
        """Require a position and a heading error to be beyond the bounds."""
        for error, bound, unit in zip(errors, (POSITION_BOUND, HEADING_BOUND),
                                      ('m', 'rad')):
            self.assertGreater(error, bound, '%s, the pose is only %.4f %s '
                               'off' % (label, error, unit))


class TestOdometryOfAMovingLaser(MovingLaserCase):

    @classmethod
    def setUpClass(cls):
        super().setUpClass()

        def scans(**options):
            return [scan_while_moving(laser_on_the_drive, index, **options)
                    for index in range(SCANS_OF_THE_DRIVE)]

        swept = scans()
        ahead = scans(first_angle=0.0)
        results = {
            name: cls.results_of(name, drive) for name, drive in (
                (NODE_NAME, swept),
                (UNCORRECTED_NODE, swept),
                (UNTIMED_NODE, [without_times(scan) for scan in swept]),
                (STILL_NODE, scans(time_increment=0.0)),
                (AHEAD_NODE, ahead),
                (HALVED_NODE, ahead),
                (CLOCKWISE_NODE, scans(first_angle=math.pi, turning=-1)),
                (MILLISECONDS_NODE, [mistimed(scan, MILLISECONDS_PER_SECOND)
                                     for scan in swept]))}
        results[WHEEL_NODE] = cls.results_of(
            WHEEL_NODE, [on_the_wheels(scan) for scan in ahead],
            has_wheels=True)
        cls.poses = {name: poses for name, (poses, _) in results.items()}
        cls.velocities = {
            name: velocities for name, (_, velocities) in results.items()}

    @staticmethod
    def results_of(node_name, scans, has_wheels=False):
        """
        Return the poses and the velocities that a node publishes.

        There is one of each for every scan but the first. With wheels, the
        transform tree gets the pose of the laser at the stamp of each scan
        before the scan is sent.
        """
        harness = harness_of(node_name)
        transform_publisher = harness.create_publisher(TFMessage, '/tf', 10)
        harness.wait_for_connection()
        harness.call('start')

        def place_laser(index):
            if has_wheels:
                transform_publisher.publish(TFMessage(transforms=[
                    planar_transform(
                        ODOM_FRAME, WHEEL_SENSOR_FRAME,
                        relative(ODOM_IN_MAP,
                                 laser_on_the_drive(index * SCAN_PERIOD)),
                        stamp=stamp_of(index))]))

        place_laser(0)
        harness.spin()
        harness.publish(scans[0])
        harness.spin()
        for index, scan in enumerate(scans[1:], start=1):
            place_laser(index)
            harness.step_after(scan)
        harness.call('stop')
        poses = [pose_of(message.pose) for message in harness.poses]
        velocities = [message.twist.twist for message in harness.odometry]
        harness.destroy_node()
        return poses, velocities

    def largest_errors(self, node_name):
        """Return the largest position and heading error over the drive."""
        poses = self.poses[node_name]
        self.assertEqual(len(poses), SCANS_OF_THE_DRIVE - 1)

        start = laser_on_the_drive(0.0)
        errors = [
            error_of(pose, relative(start,
                                    laser_on_the_drive(index * SCAN_PERIOD)))
            for index, pose in enumerate(poses, start=1)]
        return tuple(max(column) for column in zip(*errors))

    def test_1_the_pose_is_that_at_the_stamp(self):
        """
        Follow the drive as well as with scans that are taken at rest.

        The errors are 4.5 and 2.0.
        """
        self.assert_right(self.largest_errors(STILL_NODE),
                          'with every scan taken at rest')
        self.assert_right(self.largest_errors(NODE_NAME),
                          'with the scans of a moving laser')

    def test_2_without_the_correction_the_pose_is_off(self):
        """
        Follow the same scans far worse when corrects_sweep is false.

        The errors are 50.0 and 25.0.
        """
        self.assert_off(self.largest_errors(UNCORRECTED_NODE),
                        'without the correction')

    def test_3_the_pose_does_not_depend_on_where_the_scan_starts(self):
        """
        Follow the drive with scans that start straight ahead.

        The errors are 6.5 and 1.8, and 58.6 and 25.3 without the correction.
        """
        self.assert_right(self.largest_errors(AHEAD_NODE),
                          'with scans that start straight ahead')

    def test_4_the_pose_does_not_depend_on_the_way_the_scanner_turns(self):
        """
        Follow the drive with a scanner that turns clockwise.

        The errors are 8.6 and 3.0, and 152.5 and 76.2 without the correction.
        """
        self.assert_right(self.largest_errors(CLOCKWISE_NODE),
                          'with a scanner that turns clockwise')

    def test_5_scans_without_times_are_matched_as_they_come(self):
        """Publish the very poses of a node that corrects no scan."""
        self.assertEqual(self.poses[UNTIMED_NODE],
                         self.poses[UNCORRECTED_NODE])

    def test_6_a_wheel_start_does_not_depend_on_where_the_scan_starts(self):
        """
        Follow the drive from the motion of the wheels, within a small bound.

        The scans start straight ahead. The bound is half of the way from one
        scan to the next, so a start on the wrong side is out of reach. The
        node starts from no other motion, so it needs the pose of the wheels.
        The errors are 6.1 and 2.4.
        """
        self.assert_right(self.largest_errors(WHEEL_NODE),
                          'with a start from the wheels')

    def test_7_the_first_speed_is_that_of_a_laser_that_already_moves(self):
        """
        Give the true speed at the second scan.

        The first pose holds in the middle of its scan, and the speed is 0.99
        m/s of 1. With that pose timed at the stamp of the scan it was 0.66.
        """
        harness = harness_of(ROLLING_NODE)
        harness.wait_for_connection()
        harness.call('start')
        harness.publish(scan_while_moving(rolling_laser, 0))
        harness.spin()
        message = harness.step_after(scan_while_moving(rolling_laser, 1))
        harness.call('stop')
        harness.destroy_node()

        self.assertIsNotNone(message, 'the second scan led to no odometry')
        self.assertAlmostEqual(message.twist.twist.linear.x, SPEED,
                               delta=SPEED_BOUND)

    def test_8_a_lower_size_scan_keeps_the_times_of_the_rays(self):
        """
        Follow the drive when half of the rays are laid out.

        The errors are 5.0 and 1.6. The scans start straight ahead, where right
        and wrong times lie furthest apart. With scans that start behind, the
        position is 15.5 off, and 23.8 with times that are not scaled.
        """
        self.assert_right(self.largest_errors(HALVED_NODE),
                          'with a size_scan of half the rays')

    def test_9_the_speed_after_a_stamp_that_jumps_back_is_the_true_one(self):
        """
        Give the true speed at the scan after the one whose stamp jumps back.

        The pose of that scan holds in its middle, and the speed is 0.98 m/s of
        1. With that pose timed at the stamp of the scan it was 0.65.
        """
        scans = [scan_while_moving(rolling_laser, index)
                 for index in range(SCANS_BEFORE_THE_JUMP + 2)]
        replayed = [stamped(scan, stamp_of(index)) for index, scan
                    in enumerate(scans[SCANS_BEFORE_THE_JUMP:])]

        _, velocities = self.results_of(
            REPLAYED_NODE, scans[:SCANS_BEFORE_THE_JUMP] + replayed)

        self.assertEqual(len(velocities), len(scans) - 1)
        self.assertAlmostEqual(velocities[-1].linear.x, SPEED,
                               delta=SPEED_BOUND)

    def test_10_a_right_scan_after_an_uneven_stamp_gives_no_warning(
            self, proc_output, chord_localisation_uneven):
        """
        Take the times of a scan for right 0.6 of a period after another scan.

        The second stamp is late by 0.4 of a period.
        """
        poses, _ = self.results_of(UNEVEN_NODE, [
            stamped(scan_while_moving(rolling_laser, index), stamp)
            for index, stamp in enumerate(UNEVEN_STAMPS)])

        self.assertEqual(len(poses), len(UNEVEN_STAMPS) - 1)
        self.assert_silent(proc_output, TAKES_TOO_LONG,
                           chord_localisation_uneven)

    def test_11_scans_that_take_two_and_a_half_periods_give_a_warning(
            self, proc_output, chord_localisation_overlong):
        """Warn of a time_increment that is 2.5 times too large."""
        self.results_of(OVERLONG_NODE, [
            mistimed(scan_while_moving(rolling_laser, index), TOO_LONG)
            for index in range(2)])

        proc_output.assertWaitFor(TAKES_TOO_LONG,
                                  process=chord_localisation_overlong,
                                  timeout=10, stream='stderr')

    def test_12_the_first_scan_is_compared_with_no_other(
            self, proc_output, chord_localisation_early):
        """Give no warning when the first stamp is 0.04 s after zero."""
        poses, _ = self.results_of(EARLY_NODE, [
            stamped(scan_while_moving(rolling_laser, index), stamp)
            for index, stamp in enumerate(STAMPS_NEAR_ZERO)])

        self.assertEqual(len(poses), len(STAMPS_NEAR_ZERO) - 1)
        self.assert_silent(proc_output, TAKES_TOO_LONG,
                           chord_localisation_early)

    def test_13_scans_with_times_in_milliseconds_are_matched_as_they_come(
            self, proc_output, chord_localisation_milliseconds):
        """
        Publish what a node that corrects no scan does, and name both times.

        The times are those of the rays and those between two scans.
        """
        self.assertEqual(self.poses[MILLISECONDS_NODE],
                         self.poses[UNCORRECTED_NODE])
        self.assertEqual(self.velocities[MILLISECONDS_NODE],
                         self.velocities[UNCORRECTED_NODE])

        sweep = (SCAN_SIZE - 1) * TIME_INCREMENT * MILLISECONDS_PER_SECOND
        proc_output.assertWaitFor(
            'takes %.3f s by its time_increment, but it came %.3f s after'
            % (sweep, SCAN_PERIOD),
            process=chord_localisation_milliseconds, timeout=10,
            stream='stderr')

    def test_14_wrong_times_after_a_refused_scan_keep_the_speed(
            self, proc_output, chord_localisation_refused):
        """
        Time a scan with wrong times from the last pose, two periods before it.

        The scan between them is refused by max_speed, because it was taken two
        periods further on. The pose of a scan that is matched as it came holds
        in its middle, so the laser moved for 2.5 periods since the last pose,
        and the speed is 1.25 m/s. Timed from the refused scan it was 2.5.
        """
        harness = harness_of(REFUSED_NODE)
        harness.wait_for_connection()
        harness.call('start')
        harness.publish(scan_while_moving(rolling_laser, 0))
        harness.spin()
        harness.step_after(scan_while_moving(rolling_laser, 1))
        harness.publish(
            stamped(scan_while_moving(rolling_laser, 4), stamp_of(2)))
        proc_output.assertWaitFor('max_speed',
                                  process=chord_localisation_refused,
                                  timeout=10, stream='stderr')
        harness.step_after(mistimed(scan_while_moving(rolling_laser, 3),
                                    MILLISECONDS_PER_SECOND))
        harness.call('stop')
        speeds = [message.twist.twist.linear.x for message in harness.odometry]
        harness.destroy_node()

        self.assertEqual(len(speeds), 2)
        self.assertAlmostEqual(speeds[-1], 2.5 / 2.0 * SPEED,
                               delta=SPEED_BOUND)


class TestAmeliorationOfAMovingLaser(MovingLaserCase):

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.harnesses = {name: amelioration_harness_of(name) for name in (
            AMELIORATION_NODE, UNCORRECTED_AMELIORATION_NODE, NO_WHEELS_NODE,
            ZERO_NODE)}
        for harness in cls.harnesses.values():
            harness.wait_for_connection()

        harness = cls.harnesses[AMELIORATION_NODE]
        transform_publisher = harness.create_publisher(TFMessage, '/tf', 10)
        harness.static_transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ROBOT_FRAME, frame_id, placement, roll)
            for frame_id, placement, roll in (
                (SENSOR_FRAME, SENSOR_ON_ROBOT, 0.0),
                (UPSIDE_DOWN_SENSOR_FRAME, SENSOR_ON_ROBOT, UPSIDE_DOWN),
                (TURNED_FRAME, TURNED_ON_ROBOT, 0.0),
                (TURNED_UPSIDE_DOWN_FRAME, TURNED_ON_ROBOT, UPSIDE_DOWN))]))
        harness.publish_map(stamp_of(0))
        harness.spin(1.0)
        transform_publisher.publish(TFMessage(transforms=[
            planar_transform(
                ODOM_FRAME, ROBOT_FRAME,
                relative(ODOM_IN_MAP,
                         driven(TRUE_ROBOT_POSE, index * SCAN_PERIOD)),
                stamp=stamp_of(index))
            for index in range(-1, 3)]))
        harness.spin(0.5)

        cls.upright = scan_while_moving(laser_on_the_robot, 0)
        cls.upside_down = from_upside_down(scan_while_moving(
            laser_on_the_robot, 0, first_angle=math.pi, turning=-1))

    @classmethod
    def tearDownClass(cls):
        for harness in cls.harnesses.values():
            harness.destroy_node()
        super().tearDownClass()

    def correct(self, node_name, scan, delay=0.0, moves=True):
        """
        Give a node a scan, and an estimate that is off by PUSH at its stamp.

        The stamp of the estimate comes after that of the scan by the delay,
        and the robot moves meanwhile unless told otherwise. Return the pose
        that the node publishes, and how long it took.
        """
        moved = driven(TRUE_ROBOT_POSE, delay if moves else 0.0)
        harness = self.harnesses[node_name]
        harness.call('start')
        harness.clear()
        harness.scan_publisher.publish(scan)
        harness.spin(0.5)

        sent = time.monotonic()
        harness.publish_estimate(
            stamp_of(delay / SCAN_PERIOD),
            tuple(map(sum, zip(moved, PUSH))))
        harness.spin_until(lambda: harness.corrected, 3.0 * TIMEOUT)
        waited = time.monotonic() - sent

        harness.call('stop')
        self.assertEqual(len(harness.corrected), 1,
                         'the estimate did not lead to exactly one '
                         'corrected pose')
        return pose_of(harness.corrected[0].pose.pose), waited

    def assert_corrected_by_the_wheels(self, scan):
        """Require the true pose at the stamp, and not without correction."""
        corrected, _ = self.correct(AMELIORATION_NODE, scan)
        self.assert_right(error_of(corrected, TRUE_ROBOT_POSE),
                          'with the scan of a moving laser')

        uncorrected, _ = self.correct(UNCORRECTED_AMELIORATION_NODE, scan)
        self.assert_off(error_of(uncorrected, TRUE_ROBOT_POSE),
                        'without the correction')

    def test_1_the_corrected_pose_is_that_at_the_stamp(self):
        """
        Put the robot where it was at the first ray of the scan.

        The errors are 1.7 and 0.8, and 51.5 and 21.1 without the correction.
        """
        self.assert_corrected_by_the_wheels(self.upright)

    def test_2_so_is_that_of_a_laser_mounted_upside_down(self):
        """
        Put the robot there from a scan that runs clockwise from above.

        The errors are 0.8 and 0.0, and 46.0 and 28.4 without the correction.
        """
        self.assert_corrected_by_the_wheels(self.upside_down)

    def test_3_so_is_that_of_a_laser_that_sees_less_than_a_turn(self):
        """
        Put the robot there from a scan of three quarters of a turn.

        The errors are 2.1 and 0.2, and 24.8 and 18.4 without the correction.
        """
        self.assert_corrected_by_the_wheels(scan_while_moving(
            laser_on_the_robot, 0, first_angle=NARROW_FIRST_ANGLE,
            rays=NARROW_RAYS))

    def test_4_without_wheel_odometry_the_node_corrects_without_waiting(
            self, proc_output, chord_localisation_no_wheels):
        """
        Match the scan as it came, and say so, when nothing places the wheels.

        The bound is half the lookup timeout, which a node that waits for the
        transform cannot meet.
        """
        expected, _ = self.correct(UNCORRECTED_AMELIORATION_NODE,
                                   self.upright)

        for _ in range(3):
            found, waited = self.correct(NO_WHEELS_NODE, self.upright)
            self.assertEqual(found, expected)
            self.assertLess(waited, ANSWER_BOUND)

        proc_output.assertWaitFor('matched as it came',
                                  process=chord_localisation_no_wheels,
                                  timeout=10, stream='stderr')

    def test_5_a_scan_without_times_is_matched_as_it_comes(self):
        """Publish the very pose of a node that corrects no scan."""
        untimed = without_times(self.upright)

        self.assertEqual(
            self.correct(AMELIORATION_NODE, untimed)[0],
            self.correct(UNCORRECTED_AMELIORATION_NODE, self.upright)[0])

    def test_6_the_corrected_pose_is_that_at_the_stamp_of_the_estimate(self):
        """
        Put the robot where it was at the stamp of its estimate.

        The last delay takes the robot further than xy_bound allows, together
        with the error of the estimate. The turned lasers tell the frame of
        the laser from that of the robot. The largest errors are 2.3 and 0.7.
        """
        at_rest = scan_while_moving(laser_on_the_robot, 0, time_increment=0.0)
        turned = from_frame(
            scan_while_moving(turned_laser_on_the_robot, 0), TURNED_FRAME)
        turned_upside_down = from_frame(from_upside_down(scan_while_moving(
            turned_laser_on_the_robot, 0, first_angle=math.pi, turning=-1)),
            TURNED_UPSIDE_DOWN_FRAME)
        for scan, label in ((self.upright, 'a moving laser'),
                            (self.upside_down, 'one mounted upside down'),
                            (turned, 'one turned on the robot'),
                            (turned_upside_down, 'one turned upside down'),
                            (at_rest, 'one that takes all rays at once')):
            for delay in DELAYS:
                with self.subTest(scan=label, delay=delay):
                    corrected, _ = self.correct(AMELIORATION_NODE, scan, delay)
                    self.assert_right(
                        error_of(corrected, driven(TRUE_ROBOT_POSE, delay)),
                        'with the scan of %s and an estimate %.2f s after it'
                        % (label, delay))

    def test_7_the_map_scan_is_that_of_the_corrected_pose(self):
        """Cast the map from where the robot was at the stamp of the cast."""
        delay = DELAYS[-1]
        corrected, _ = self.correct(AMELIORATION_NODE, self.upright, delay)
        harness = self.harnesses[AMELIORATION_NODE]
        harness.spin_until(lambda: harness.map_scans, TIMEOUT)

        map_scan, = harness.map_scans
        self.assertEqual(
            (map_scan.header.stamp.sec, map_scan.header.stamp.nanosec),
            stamp_of(delay / SCAN_PERIOD))
        seen = room_scan(*compose(corrected, SENSOR_ON_ROBOT))
        self.assertLess(
            max(abs(cast - true) for cast, true in zip(map_scan.ranges, seen)),
            MAP_SCAN_BOUND)

    def test_8_a_scan_stamped_zero_gets_no_motion(
            self, proc_output, chord_localisation_zero):
        """
        Publish the pose of the scan and say why no motion is known.

        A stamp of zero is no time of the scan, and the tree answers it with
        the newest place. The estimate gives the place at the scan.
        """
        corrected, _ = self.correct(
            ZERO_NODE,
            stamped(scan_while_moving(laser_on_the_robot, 0,
                                      time_increment=0.0), (0, 0)),
            DELAYS[0], moves=False)

        self.assert_right(error_of(corrected, TRUE_ROBOT_POSE),
                          'with a scan that is stamped zero')
        proc_output.assertWaitFor('the stamp is zero',
                                  process=chord_localisation_zero,
                                  timeout=10, stream='stderr')

    def test_9_without_wheels_at_the_estimate_the_pose_stays_at_the_scan(
            self, proc_output, chord_localisation_amelioration):
        """
        Publish the pose at the stamp of the scan, and say so.

        The tree places the wheels at the scan and not at the estimate. The
        estimate gives the place at the scan, so that the match can reach it.
        """
        corrected, _ = self.correct(AMELIORATION_NODE, self.upright,
                                    DELAY_WITHOUT_WHEELS, moves=False)

        self.assert_right(error_of(corrected, TRUE_ROBOT_POSE),
                          'without the wheels at the stamp of the estimate')
        proc_output.assertWaitFor(
            'the corrected pose is the one at the stamp of the scan',
            process=chord_localisation_amelioration, timeout=10,
            stream='stderr')


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
