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
Odometry over simulated drives whose poses are known.

One node runs with the shipped odometry file. It follows a drive through the
room of the other tests, with one pillar in it. The laser speeds up to 0.26 m
from one scan to the next and slows down again. The estimate of a match stays
within 0.2 m of its start along x and y, so a node that starts each match at
the keyframe, or at the last pose, cannot follow this drive.

The other nodes each have one setting that the shipped file leaves off. Every
node reads the same scan topic, and only a started node matches, so each case
starts its own node and stops it again.
"""

import math
import unittest

from chord_localisation_test_support import (
    build_scan,
    compose,
    CUT_AT_THE_BOUND,
    Harness,
    interface_node,
    LEAST_RAYS,
    NODE_NAME,
    NodeCase,
    noisy,
    ON_THE_BOUND,
    planar_transform,
    pose_of,
    relative,
    room_scan,
    ROUNDING,
    scan_message,
    SCAN_PERIOD,
    SCAN_SIZE,
    SENSOR_FRAME,
    shipped_parameters,
    stamp_of,
    STEP_TOLERANCE,
    TURN_TOLERANCE,
    UPSIDE_DOWN,
    upside_down,
    UPSIDE_DOWN_SENSOR_FRAME,
)
import launch
import launch_testing
import launch_testing.actions
import pytest
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

LIMITED_NODE = 'chord_localisation_limited'
NARROW_NODE = 'chord_localisation_narrow'
PAUSED_NODE = 'chord_localisation_paused'
BEST_EFFORT_NODE = 'chord_localisation_best_effort'
BOUNDED_NODE = 'chord_localisation_bounded'
FIXED_NODE = 'chord_localisation_fixed'
WHEEL_NODE = 'chord_localisation_wheel'
JUMPING_WHEEL_NODE = 'chord_localisation_jumping_wheel'
UPSIDE_DOWN_WHEEL_NODE = 'chord_localisation_upside_down_wheel'

ODOM_FRAME = 'odom'
JUMPING_FRAME = 'jumping_laser_link'
WHEEL_JUMP = 20.0

PILLAR = (4.80, 1.10, 5.20, 1.50)

DRIVE_START = (1.20, 1.80, 0.10)
LONGEST_STEP = 0.26
STEP_CHANGE = 0.02
STEADY_STEPS = 6
LARGEST_TURN = 0.05
TURN_PERIOD = 16
DRIVE_POSITION_TOLERANCE = 0.03
DRIVE_HEADING_TOLERANCE = 0.01

MAX_SPEED = 1.0
MAX_TURN_RATE = 1.0
REST = (3.0, 2.5, 0.0)

RAYS_OF_A_THIRD = SCAN_SIZE // 3
SMALL_TURN = 0.05
SHIPPED_START = {'keyframe_distance': 0.50, 'keyframe_angle': 0.0873,
                 'start_from_previous_motion': True}
STEP = 0.1
SCANS_BEFORE_PAUSE = 5
SCANS_IN_PAUSE = 10


@pytest.mark.launch_test
def generate_test_description():
    nodes = {
        NODE_NAME: interface_node(shipped_parameters('params_odometry.yaml')),
        LIMITED_NODE: interface_node({'mode': 'odometry',
                                      'max_speed': MAX_SPEED,
                                      'max_turn_rate': MAX_TURN_RATE},
                                     LIMITED_NODE),
        NARROW_NODE: interface_node({'mode': 'odometry',
                                     't_bound': SMALL_TURN}, NARROW_NODE),
        PAUSED_NODE: interface_node({'mode': 'odometry', **SHIPPED_START},
                                    PAUSED_NODE),
        BOUNDED_NODE: interface_node({'mode': 'odometry'}, BOUNDED_NODE),
        FIXED_NODE: interface_node({'mode': 'odometry', 'xy_bound': 0.0},
                                   FIXED_NODE),
        BEST_EFFORT_NODE: interface_node(
            {'mode': 'odometry', 'scan_qos_reliability': 'best_effort'},
            BEST_EFFORT_NODE),
        **{name: interface_node({'mode': 'odometry',
                                 'start_from_wheel_odometry': True,
                                 'odom_frame_id': ODOM_FRAME}, name)
           for name in (WHEEL_NODE, JUMPING_WHEEL_NODE,
                        UPSIDE_DOWN_WHEEL_NODE)},
    }
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


def drive_poses():
    """Return the pose of the laser at each scan of the drive."""
    speeding_up = [STEP_CHANGE * i
                   for i in range(1, round(LONGEST_STEP / STEP_CHANGE) + 1)]
    steps = speeding_up + [LONGEST_STEP] * STEADY_STEPS + speeding_up[::-1]

    poses = [DRIVE_START]
    for index, step in enumerate(steps):
        turn = LARGEST_TURN * math.sin(2.0 * math.pi * index / TURN_PERIOD)
        poses.append(compose(poses[-1], (step, 0.0, turn)))
    return poses


class OdometryCase(NodeCase):
    """Runs one node for the cases of a class."""

    node_name = NODE_NAME

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.harness = Harness(cls.node_name)
        cls.harness.wait_for_connection()
        cls.harness.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.harness.call('stop')
        cls.harness.destroy_node()
        super().tearDownClass()

    def assert_silent(self, proc_output, text, process):
        """Require that a node does not write a text within a second."""
        with self.assertRaises(AssertionError):
            proc_output.assertWaitFor(text, process=process, timeout=1,
                                      stream='stderr')


class TestShippedDrive(OdometryCase):

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.poses = drive_poses()
        for index, pose in enumerate(cls.poses):
            scan = build_scan(stamp_of(index), pose, pillar=PILLAR)
            if index == 0:
                cls.harness.publish(scan)
                cls.harness.spin()
            else:
                cls.harness.step_after(scan)
        cls.harness.spin()

    def test_the_accumulated_pose_follows_the_drive(self):
        """Publish at every scan the pose of the laser since the first scan."""
        self.assertEqual(
            [(message.header.stamp.sec, message.header.stamp.nanosec)
             for message in self.harness.poses],
            [stamp_of(index) for index in range(1, len(self.poses))])

        for index, message in enumerate(self.harness.poses, start=1):
            self.assert_pose(pose_of(message.pose),
                             relative(self.poses[0], self.poses[index]),
                             DRIVE_POSITION_TOLERANCE, DRIVE_HEADING_TOLERANCE,
                             'at scan %d of the drive' % index)

    def test_the_steps_add_up_to_the_accumulated_pose(self):
        """Publish steps that lead from the first scan to the last pose."""
        self.assertEqual(len(self.harness.odometry), len(self.poses) - 1)

        total = (0.0, 0.0, 0.0)
        for message in self.harness.odometry:
            total = compose(total, pose_of(message.pose.pose))

        self.assert_pose(total, pose_of(self.harness.poses[-1].pose),
                         ROUNDING, ROUNDING)

    def test_the_path_holds_every_accumulated_pose(self):
        """Publish a path of all the poses published so far."""
        self.assertEqual(
            [pose_of(stamped.pose)
             for stamped in self.harness.paths[-1].poses],
            [pose_of(message.pose) for message in self.harness.poses])


class TestMotionLimits(OdometryCase):

    node_name = LIMITED_NODE

    def send(self, index, pose, timeout=1.5):
        """Send the scan at a pose and return the step it leads to, or None."""
        message = self.harness.step_after(
            build_scan(stamp_of(index), pose), timeout)
        return None if message is None else pose_of(message.pose.pose)

    def test_1_a_scan_with_too_few_rays_does_not_stop_the_node(
            self, proc_output, chord_localisation_limited):
        """Warn of a first scan of 129 rays, and match the later ones."""
        self.harness.publish(build_scan(stamp_of(0), REST, LEAST_RAYS - 1))
        self.harness.spin()
        self.assertEqual(self.harness.odometry, [])
        proc_output.assertWaitFor('fewer', process=chord_localisation_limited,
                                  timeout=10, stream='stderr')

        self.send(1, REST)
        self.assertIsNotNone(self.send(2, REST))

    def test_2_a_match_faster_than_the_speed_limit_is_refused(
            self, proc_output, chord_localisation_limited):
        """
        Refuse 1.5 m/s and match the next scan as if that one never came.

        The velocity of the next step is taken over the two periods since the
        scan before the refused one, because the step begins there.
        """
        fast, slow = (3.15, 2.5, 0.0), (3.18, 2.5, 0.0)

        self.assertIsNone(self.send(3, fast))
        proc_output.assertWaitFor('max_speed',
                                  process=chord_localisation_limited,
                                  timeout=10, stream='stderr')

        step = self.send(4, slow)
        self.assertIsNotNone(step, 'the scan at 0.9 m/s led to no odometry')
        self.assert_pose(step, relative(REST, slow),
                         STEP_TOLERANCE, TURN_TOLERANCE)

        elapsed = 2.0 * SCAN_PERIOD
        self.assertAlmostEqual(self.harness.odometry[-1].twist.twist.linear.x,
                               (slow[0] - REST[0]) / elapsed,
                               delta=STEP_TOLERANCE / elapsed)

    def test_3_a_match_that_turns_faster_than_the_limit_is_refused(self):
        """Refuse a turn at 2 rad/s and accept the same turn at 0.67 rad/s."""
        turned = (3.18, 2.5, 0.2)

        self.assertIsNone(self.send(5, turned))

        step = self.send(7, turned)
        self.assertIsNotNone(step, 'the slower turn led to no odometry')
        self.assert_pose(step, (0.0, 0.0, 0.2), STEP_TOLERANCE, TURN_TOLERANCE)


class TestScansThatSeeTooLittle(OdometryCase):
    """
    Scans that see part of a turn, in a node that keeps every scan it can.

    The end-points of a scan of a third of a turn, and the line that closes
    them, do not go around the laser. No later scan could be matched against
    such a scan, so it must not be kept.
    """

    node_name = NARROW_NODE

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.next_index = 0

    def send(self, seen=lambda ray: True, timeout=3.0):
        """
        Send the scan at the next pose, and return the step it leads to.

        A ray that is not seen is missing.
        """
        index = self.next_index
        type(self).next_index += 1
        ranges = noisy(room_scan(REST[0] + 0.02 * index, *REST[1:]),
                       seed=index)
        return self.harness.step_after(scan_message(stamp_of(index), [
            distance if seen(ray) else float('inf')
            for ray, distance in enumerate(ranges)]), timeout)

    @staticmethod
    def in_the_first_third(ray):
        """Return whether a ray lies in the first third of the turn."""
        return ray < RAYS_OF_A_THIRD

    def test_1_whole_scans_are_matched_after_a_first_third_of_a_turn(
            self, proc_output, chord_localisation_narrow):
        """Warn of a first scan of a third of a turn, and match from then."""
        self.assertIsNone(self.send(self.in_the_first_third, 1.5))
        proc_output.assertWaitFor('too little of a turn',
                                  process=chord_localisation_narrow,
                                  timeout=10, stream='stderr')

        self.assertIsNone(self.send(timeout=1.5))
        self.assertIsNotNone(self.send(), 'no odometry came after that scan')

    def test_2_whole_scans_are_matched_after_a_third_in_the_middle(self):
        """Match a third of a turn in a drive, and the scans after it."""
        self.assertIsNotNone(self.send(self.in_the_first_third),
                             'the third of a turn led to no odometry')

        for _ in range(3):
            self.assertIsNotNone(self.send(),
                                 'no odometry came after that scan')

    def test_3_a_match_without_a_result_gives_a_warning_and_no_output(
            self, proc_output, chord_localisation_narrow):
        """
        Warn when no ray of a scan has a wall to be compared with.

        The scan that is kept misses the quarter of a turn behind the laser,
        and the next one sees only the middle of that quarter.
        """
        self.assertIsNotNone(self.send(
            lambda ray: SCAN_SIZE // 8 < ray < SCAN_SIZE * 7 // 8))

        self.assertIsNone(self.send(
            lambda ray: min(ray, SCAN_SIZE - ray) < SCAN_SIZE // 12, 1.5))
        proc_output.assertWaitFor('no result',
                                  process=chord_localisation_narrow,
                                  timeout=10, stream='stderr')
        self.assertIsNotNone(self.send(), 'no odometry came after that scan')


class TestPausedDrive(OdometryCase):

    node_name = PAUSED_NODE

    def test_a_start_after_a_stop_does_not_continue_the_motion(self):
        """
        Measure the short way that the laser went while the node was stopped.

        The laser drives, the node is stopped and started again, and the next
        scan comes a second later from one step further on. A node that went
        on with the motion from before the stop would start that match ten
        steps further on, out of reach of the right pose.
        """
        def pose(steps):
            return (1.5 + STEP * steps, 2.5, 0.0)

        self.harness.publish(build_scan(stamp_of(0), pose(0)))
        self.harness.spin()
        for index in range(1, SCANS_BEFORE_PAUSE + 1):
            self.assertIsNotNone(self.harness.step_after(
                build_scan(stamp_of(index), pose(index))))

        self.harness.call('stop')
        self.harness.call('start')
        message = self.harness.step_after(build_scan(
            stamp_of(SCANS_BEFORE_PAUSE + SCANS_IN_PAUSE),
            pose(SCANS_BEFORE_PAUSE + 1)))

        self.assertIsNotNone(message, 'no odometry came after the start')
        self.assert_pose(pose_of(message.pose.pose), (STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)


class TestResultOnTheBound(OdometryCase):

    node_name = BOUNDED_NODE

    def test_a_step_beyond_the_bound_gives_a_warning(
            self, proc_output, chord_localisation_bounded):
        """
        Warn when a step ends on xy_bound, and not when it ends within it.

        The bound is 0.2 m, and each match of this node starts at the scan
        before. The laser moves 0.15 m and then 0.25 m.
        """
        bound, within, beyond = 0.20, 0.15, 0.25

        self.harness.publish(build_scan(stamp_of(0), REST))
        self.harness.spin()
        near = compose(REST, (within, 0.0, 0.0))
        self.assertIsNotNone(
            self.harness.step_after(build_scan(stamp_of(1), near)))
        self.assert_silent(proc_output, ON_THE_BOUND,
                           chord_localisation_bounded)

        message = self.harness.step_after(
            build_scan(stamp_of(2), compose(near, (beyond, 0.0, 0.0))))
        self.assertIsNotNone(message, 'the long step led to no odometry')
        self.assertAlmostEqual(message.pose.pose.position.x, bound,
                               delta=STEP_TOLERANCE)
        proc_output.assertWaitFor(CUT_AT_THE_BOUND % 'xy_bound',
                                  process=chord_localisation_bounded,
                                  timeout=10, stream='stderr')


class TestPositionHeldAtTheStart(OdometryCase):

    node_name = FIXED_NODE

    def test_a_bound_of_zero_gives_no_warning(
            self, proc_output, chord_localisation_fixed):
        """
        Measure a turn on the spot with a position that may not move.

        Every result lies on a bound of 0, so it says nothing about the pose.
        """
        turn = 0.1

        self.harness.publish(build_scan(stamp_of(0), REST))
        self.harness.spin()
        message = self.harness.step_after(
            build_scan(stamp_of(1), compose(REST, (0.0, 0.0, turn))))

        self.assertIsNotNone(message, 'the turn led to no odometry')
        self.assert_pose(pose_of(message.pose.pose), (0.0, 0.0, turn),
                         ROUNDING, TURN_TOLERANCE)
        self.assert_silent(proc_output, ON_THE_BOUND,
                           chord_localisation_fixed)


class TestBestEffortScans(OdometryCase):

    node_name = BEST_EFFORT_NODE

    def test_scans_of_a_best_effort_publisher_are_received(self):
        """Match scans whose publisher does not promise their delivery."""
        publisher = self.harness.create_publisher(
            LaserScan, '/base_scan', qos_profile_sensor_data)
        self.harness.wait_for_peers([publisher])
        publisher.publish(build_scan(stamp_of(0), REST))
        self.harness.spin()

        publisher.publish(build_scan(stamp_of(1), REST))
        self.assertTrue(self.harness.spin_until(
            lambda: self.harness.odometry, 5.0),
            'the scans of the best effort publisher led to no odometry')


class WheelStartCase(OdometryCase):
    """
    One step of 0.35 m and 0.25 m, too long to be reached from the last pose.

    The transform tree holds the pose of the laser at each scan's stamp. Every
    node hears the whole tree, so each mounting of the laser has a frame of its
    own.
    """

    sensor_frame = SENSOR_FRAME
    roll = 0.0
    step = (0.35, 0.25, 0.2)

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf', 10)

    def send(self, index, pose, wheel_error=0.0):
        """
        Send the laser's transform, then its scan, and return the answer.

        The wheels put the laser further along x by their error.
        """
        wheel_pose = (pose[0] + wheel_error, *pose[1:])
        self.transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ODOM_FRAME, self.sensor_frame, wheel_pose,
                             self.roll, stamp_of(index))]))
        self.harness.spin(0.5)

        ranges = noisy(room_scan(*pose, pillar=PILLAR), seed=index)
        return self.harness.step_after(
            scan_message(stamp_of(index),
                         upside_down(ranges) if self.roll else ranges,
                         frame_id=self.sensor_frame),
            timeout=3.0)

    def measured_step(self):
        """Send two scans, the step apart, and return what the node made."""
        self.send(0, REST)
        message = self.send(1, compose(REST, self.step))
        self.assertIsNotNone(message, 'the step led to no odometry')
        return pose_of(message.pose.pose)


class TestWheelStart(WheelStartCase):

    node_name = WHEEL_NODE

    def test_a_match_starts_from_the_motion_of_the_wheels(self):
        """Measure a step that only the wheel odometry brings into reach."""
        self.assert_pose(self.measured_step(), self.step,
                         STEP_TOLERANCE, TURN_TOLERANCE)


class TestWheelsThatJump(WheelStartCase):

    node_name = JUMPING_WHEEL_NODE
    sensor_frame = JUMPING_FRAME

    def test_the_odometry_goes_on_when_the_wheels_begin_anew_elsewhere(
            self, proc_output, chord_localisation_jumping_wheel):
        """
        Match the scan at the jump from the last pose, and warn.

        The wheels put that scan outside the room. Its result lies far from
        where they put it, but well within the bounds around the last pose, so
        the warning about the bounds must not come. The next step is again too
        long to be reached without the wheels.
        """
        near = compose(REST, (STEP, 0.0, 0.0))
        self.send(0, REST)

        message = self.send(1, near, WHEEL_JUMP)
        self.assertIsNotNone(message, 'the jump led to no odometry')
        self.assert_pose(pose_of(message.pose.pose), (STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        proc_output.assertWaitFor('matched from the last pose instead',
                                  process=chord_localisation_jumping_wheel,
                                  timeout=10, stream='stderr')
        self.assert_silent(proc_output, ON_THE_BOUND,
                           chord_localisation_jumping_wheel)

        message = self.send(2, compose(near, self.step), WHEEL_JUMP)
        self.assertIsNotNone(message, 'no odometry came after the jump')
        self.assert_pose(pose_of(message.pose.pose), self.step,
                         STEP_TOLERANCE, TURN_TOLERANCE)


class TestUpsideDownWheelStart(WheelStartCase):

    node_name = UPSIDE_DOWN_WHEEL_NODE
    sensor_frame = UPSIDE_DOWN_SENSOR_FRAME
    roll = UPSIDE_DOWN

    def test_a_laser_mounted_upside_down_starts_from_the_wheels_too(self):
        """
        Measure the step of a laser upside down, in the laser's own frame.

        Left of the robot is right of this laser, and it sees the robot turn
        the other way.
        """
        self.assert_pose(self.measured_step(),
                         (self.step[0], -self.step[1], -self.step[2]),
                         STEP_TOLERANCE, TURN_TOLERANCE)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
