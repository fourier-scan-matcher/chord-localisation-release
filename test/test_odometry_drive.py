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

Three nodes follow a laser that sees part of a turn, with the keyframes and
the start of a match of the shipped file. Each of the other nodes runs with one
setting that the shipped file leaves off, or with the defaults. Every node
reads the same scan topic, and only a started node matches, so each case starts
its own node and stops it again.
"""

import math
import unittest

from chord_localisation_test_support import (
    build_narrow_scan,
    build_scan,
    compose,
    CUT_AT_THE_BOUND,
    Harness,
    interface_node,
    LEAST_RAYS,
    NARROW_FIELD_OF_VIEW,
    NARROW_FIRST_ANGLE,
    narrow_room_scan,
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
    SETTLE,
    shipped_parameters,
    SHIPPED_START,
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
NO_WALL_NODE = 'chord_localisation_no_wall'
LOW_SHARE_NODE = 'chord_localisation_low_share'
LOW_REPLACEMENT_NODE = 'chord_localisation_low_replacement'
HALF_TURN_NODE = 'chord_localisation_half_turn'
THIRD_OF_A_TURN_NODE = 'chord_localisation_third_of_a_turn'
BACKING_NODE = 'chord_localisation_backing'
OVERLAP_NODE = 'chord_localisation_overlap'
PAUSED_NODE = 'chord_localisation_paused'
NARROW_PAUSED_NODE = 'chord_localisation_narrow_paused'
BEST_EFFORT_NODE = 'chord_localisation_best_effort'
BOUNDED_NODE = 'chord_localisation_bounded'
FIXED_NODE = 'chord_localisation_fixed'
WHEEL_NODE = 'chord_localisation_wheel'
JUMPING_WHEEL_NODE = 'chord_localisation_jumping_wheel'
NARROW_JUMPING_WHEEL_NODE = 'chord_localisation_narrow_jumping_wheel'
NARROW_WHEEL_NODE = 'chord_localisation_narrow_wheel'
BEHIND_WALL_NODE = 'chord_localisation_behind_wall'
UPSIDE_DOWN_WHEEL_NODE = 'chord_localisation_upside_down_wheel'

ODOM_FRAME = 'odom'
JUMPING_FRAME = 'jumping_laser_link'
NARROW_JUMPING_FRAME = 'narrow_jumping_laser_link'
NARROW_FRAME = 'narrow_laser_link'
BEHIND_WALL_FRAME = 'behind_wall_laser_link'
WHEEL_JUMP = (20.0, 0.0)
BACKWARD_WHEEL_JUMP = (-5.0, 0.0)
SHORT_BACKWARD_WHEEL_JUMP = (-1.0, 0.0)

LAST_POSE_INSTEAD = 'matched from the last pose instead'
FROM_PREVIOUS_MOTION = 'The match that started from the previous motion'
FEW_RAYS_COUNT = 'Fewer than half of the rays'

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

HALF_TURN = math.radians(180.0)
THIRD_OF_A_TURN = math.radians(120.0)
BACKING_FIELD_OF_VIEW = math.radians(200.0)
BACKING_START = (6.0, 1.0, 0.0)
BACKING_STEPS = 15

NEVER_REACHED = 100.0
MOST_OVERLAP_OF_A_KEYFRAME = 0.9
TURN = math.radians(20.0)
TURNS = 3

RAYS_OF_A_THIRD = SCAN_SIZE // 3
SHARE_BELOW_A_THIRD = 0.3
SMALL_TURN = 0.05
# The most scans that a best effort publisher sends.
LOSSY_SCANS = 10
SHORT_STEP = 0.02
STEP = 0.1
SCANS_BEFORE_PAUSE = 5
SCANS_IN_PAUSE = 10
SCANS_IN_LONG_PAUSE = 49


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
        NO_WALL_NODE: interface_node({'mode': 'odometry'}, NO_WALL_NODE),
        LOW_SHARE_NODE: interface_node(
            {'mode': 'odometry',
             'keyframe_seen_share': SHARE_BELOW_A_THIRD}, LOW_SHARE_NODE),
        LOW_REPLACEMENT_NODE: interface_node(
            {'mode': 'odometry', 't_bound': SMALL_TURN,
             'keyframe_replacement_share': SHARE_BELOW_A_THIRD},
            LOW_REPLACEMENT_NODE),
        **{name: interface_node({'mode': 'odometry', **SHIPPED_START}, name)
           for name in (HALF_TURN_NODE, THIRD_OF_A_TURN_NODE, BACKING_NODE,
                        PAUSED_NODE, NARROW_PAUSED_NODE)},
        OVERLAP_NODE: interface_node(
            {'mode': 'odometry', 'keyframe_distance': NEVER_REACHED,
             'keyframe_angle': NEVER_REACHED,
             'keyframe_overlap': MOST_OVERLAP_OF_A_KEYFRAME}, OVERLAP_NODE),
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
                        NARROW_JUMPING_WHEEL_NODE, NARROW_WHEEL_NODE,
                        BEHIND_WALL_NODE, UPSIDE_DOWN_WHEEL_NODE)},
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


class NarrowDriveCase(OdometryCase):
    """
    A drive over several keyframes with a laser that sees part of a turn.

    The information of a scan grows with the number of its rays, so the
    deviation of a pose grows about as the square root of a turn over the field
    of view. The tolerances of the same drive with a whole turn grow by that
    factor.
    """

    field_of_view = 2.0 * math.pi

    def assert_followed(self, poses, pillar=None):
        """Require a pose for each scan after the first, and a true last one."""
        def scan(index):
            return build_narrow_scan(stamp_of(index), poses[index],
                                     self.field_of_view, pillar)

        self.harness.publish(scan(0))
        self.harness.spin()
        for index in range(1, len(poses)):
            self.assertIsNotNone(
                self.harness.step_after(scan(index)),
                'scan %d of the drive led to no odometry' % index)

        growth = math.sqrt(2.0 * math.pi / self.field_of_view)
        self.assert_pose(pose_of(self.harness.poses[-1].pose),
                         relative(poses[0], poses[-1]),
                         growth * DRIVE_POSITION_TOLERANCE,
                         growth * DRIVE_HEADING_TOLERANCE,
                         'at the end of the drive')


class TestDriveWithHalfATurn(NarrowDriveCase):

    node_name = HALF_TURN_NODE
    field_of_view = HALF_TURN

    def test_a_laser_that_sees_half_a_turn_is_followed(self):
        """Follow the drive of the shipped file with 180 degrees."""
        self.assert_followed(drive_poses(), PILLAR)


class TestDriveWithAThirdOfATurn(NarrowDriveCase):

    node_name = THIRD_OF_A_TURN_NODE
    field_of_view = THIRD_OF_A_TURN

    def test_a_laser_that_sees_a_third_of_a_turn_is_followed(self):
        """Follow the drive of the shipped file with 120 degrees."""
        self.assert_followed(drive_poses(), PILLAR)


class TestDriveBackwards(NarrowDriveCase):

    node_name = BACKING_NODE
    field_of_view = BACKING_FIELD_OF_VIEW

    def distance_to_the_line(self, pose):
        """
        Return how far behind the laser its first and last end-point join.

        It is the bisector, up to the line, of the triangle of the laser and
        the two end-points.
        """
        ranges = narrow_room_scan(pose, self.field_of_view)
        first, last = ranges[0], ranges[-1]
        half_blind_sector = math.pi - self.field_of_view / 2.0
        return (2.0 * first * last * math.cos(half_blind_sector)
                / (first + last))

    def test_a_laser_that_backs_up_past_its_end_points_is_followed(self):
        """
        Follow a laser of 200 degrees that drives backwards.

        The line between the first and the last end-point of a keyframe passes
        behind the laser, nearer than the distance to the next keyframe. The
        laser therefore crosses that line before a new keyframe comes.
        """
        self.assertLess(self.distance_to_the_line(BACKING_START) + STEP,
                        SHIPPED_START['keyframe_distance'])

        self.assert_followed([compose(BACKING_START, (-STEP * step, 0.0, 0.0))
                              for step in range(BACKING_STEPS + 1)])


class TestKeyframeByOverlap(NarrowDriveCase):

    node_name = OVERLAP_NODE
    field_of_view = THIRD_OF_A_TURN

    def test_a_scan_with_a_low_overlap_becomes_the_keyframe(self):
        """
        Follow a laser of 120 degrees that turns on the spot past t_bound.

        No distance and no angle makes a keyframe here, and each match starts
        at the keyframe. At each turn of 20 degrees, a sixth of the rays look
        past what the keyframe saw. A node that kept its first keyframe would
        need a match of 60 degrees at the last scan, and t_bound allows 45.
        """
        self.assert_followed([compose(REST, (0.0, 0.0, TURN * step))
                              for step in range(TURNS + 1)])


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


class TestScansThatSeePartOfATurn(OdometryCase):
    """
    Scans that see part of a turn, in a node that keeps every scan it can.

    The scan of a laser that sees a third of a turn is kept as the first scan.
    A scan of a third of a turn does not replace a whole one of a laser that
    sees the whole turn, because something seems to cover the laser.
    """

    node_name = NARROW_NODE

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.next_index = 0

    def send(self, seen=lambda ray: True, timeout=3.0, rays=SCAN_SIZE):
        """
        Send the scan at the next pose, and return the step it leads to.

        A ray that is not seen is missing. The laser has the given number of
        rays, from the one straight behind it.
        """
        index = self.next_index
        type(self).next_index += 1
        ranges = noisy(room_scan(REST[0] + SHORT_STEP * index, *REST[1:]),
                       seed=index)
        return self.harness.step_after(scan_message(stamp_of(index), [
            distance if seen(ray) else float('inf')
            for ray, distance in enumerate(ranges[:rays])]), timeout)

    @staticmethod
    def in_the_first_third(ray):
        """Return whether a ray lies in the first third of the turn."""
        return ray < RAYS_OF_A_THIRD

    @staticmethod
    def opposite_the_first_third(ray):
        """Return whether a ray lies in the third across from the first."""
        return SCAN_SIZE // 2 <= ray < SCAN_SIZE // 2 + RAYS_OF_A_THIRD

    def test_1_a_match_without_a_result_gives_a_warning_and_no_output(
            self, proc_output, chord_localisation_narrow):
        """
        Warn when no ray of a scan has a wall to be compared with.

        The first scan is of a laser that sees a third of a turn, and the next
        one sees only the third across from it.
        """
        self.assertIsNone(self.send(timeout=1.5, rays=RAYS_OF_A_THIRD))

        self.assertIsNone(self.send(self.opposite_the_first_third, 1.5))
        proc_output.assertWaitFor('no result, because it started outside the '
                                  'scan that it is matched against or because '
                                  'no ray had both a range and a wall to be '
                                  'compared with',
                                  process=chord_localisation_narrow,
                                  timeout=10, stream='stderr')

    def test_2_a_first_scan_of_a_third_of_a_turn_starts_the_odometry(
            self, proc_output, chord_localisation_narrow):
        """
        Match a whole scan against a first scan of a third of a turn, and warn.

        Two thirds of the rays of the whole scan have no wall to be compared
        with. The scan between the two got no pose, so the step is two steps
        long.
        """
        message = self.send()

        self.assertIsNotNone(message, 'no odometry came after that scan')
        self.assert_pose(pose_of(message.pose.pose),
                         (2.0 * SHORT_STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        proc_output.assertWaitFor(FEW_RAYS_COUNT,
                                  process=chord_localisation_narrow,
                                  timeout=10, stream='stderr')

    def test_3_a_third_of_a_turn_does_not_replace_a_whole_scan(self):
        """
        Match a third of a turn in a drive, and the third across from it.

        Both are matched against the whole scan before them. A node that kept
        the first of the two would have no result for the second.
        """
        self.assertIsNotNone(self.send(self.in_the_first_third),
                             'the third of a turn led to no odometry')

        self.assertIsNotNone(self.send(self.opposite_the_first_third),
                             'the opposite third led to no odometry')
        self.assertIsNotNone(self.send(), 'no odometry came after that scan')


def scan_covered_but_for_a_third(first_ray=0):
    """Return the ranges of a whole turn of which only a third is seen."""
    seen = range(first_ray, first_ray + RAYS_OF_A_THIRD)
    return [distance if ray in seen else float('inf')
            for ray, distance in enumerate(room_scan(*REST))]


class TestFirstScanThatCannotBeTheKeyframe(OdometryCase):

    node_name = NO_WALL_NODE

    def test_a_first_scan_that_sees_too_little_does_not_start_the_odometry(
            self, proc_output, chord_localisation_no_wall):
        """
        Warn of first scans that see too little, and start at a whole scan.

        A wall joins the end-points of two neighbouring rays. One scan has a
        single ray with a range, and one has none. The third one is of a laser
        that sees a whole turn and is covered but for a third of it.
        """
        single_ray = [distance if ray == 0 else float('inf')
                      for ray, distance in enumerate(room_scan(*REST))]
        no_ray = [float('inf')] * SCAN_SIZE

        for index, ranges in enumerate(
                (single_ray, no_ray, scan_covered_but_for_a_third())):
            self.assertIsNone(self.harness.step_after(
                scan_message(stamp_of(index), ranges), 1.5))
        proc_output.assertWaitFor('The first scan',
                                  process=chord_localisation_no_wall,
                                  timeout=10, stream='stderr')

        self.assertIsNone(self.harness.step_after(
            build_scan(stamp_of(3), REST), 1.5))
        self.assertIsNotNone(
            self.harness.step_after(build_scan(stamp_of(4), REST)),
            'the whole scan did not start the odometry')


class TestLowerSeenShare(OdometryCase):

    node_name = LOW_SHARE_NODE

    def test_a_covered_first_scan_starts_the_odometry(self):
        """Start at a third of the rays when the setting asks for less."""
        self.assertIsNone(self.harness.step_after(
            scan_message(stamp_of(0), scan_covered_but_for_a_third()), 1.5))

        self.assertIsNotNone(
            self.harness.step_after(build_scan(stamp_of(1), REST)),
            'the covered scan did not start the odometry')


class TestLowerReplacementShare(OdometryCase):

    node_name = LOW_REPLACEMENT_NODE

    def test_a_covered_scan_replaces_the_keyframe(self):
        """
        Take a third of the rays as the keyframe when the setting allows it.

        The last scan sees only the third across from that keyframe, so none of
        its rays has a wall to be compared with.
        """
        self.assertIsNone(self.harness.step_after(
            build_scan(stamp_of(0), REST), 1.5))
        self.assertIsNotNone(
            self.harness.step_after(
                scan_message(stamp_of(1), scan_covered_but_for_a_third())),
            'the covered scan led to no odometry')

        self.assertIsNone(self.harness.step_after(
            scan_message(stamp_of(2),
                         scan_covered_but_for_a_third(SCAN_SIZE // 2)), 1.5))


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


class TestNarrowLaserThatStopsInAPause(OdometryCase):

    node_name = NARROW_PAUSED_NODE

    def test_a_motion_that_did_not_go_on_is_left_out(
            self, proc_output, chord_localisation_narrow_paused):
        """
        Match the scan after a pause from the last pose, and say so.

        A laser of 270 degrees drives one step backwards and then stands still
        while scans go missing. The previous motion puts the next scan 4.9 m
        further back, in the sector that the keyframe did not see. The match
        from there has a result too, near its start.
        """
        rest = compose(REST, (-STEP, 0.0, 0.0))
        poses = ((0, REST), (1, rest), (1 + SCANS_IN_LONG_PAUSE, rest))
        first, second, third = (
            build_narrow_scan(stamp_of(index), pose, NARROW_FIELD_OF_VIEW)
            for index, pose in poses)
        self.harness.publish(first)
        self.harness.spin()
        self.assertIsNotNone(self.harness.step_after(second))
        self.assert_silent(proc_output, LAST_POSE_INSTEAD,
                           chord_localisation_narrow_paused)

        message = self.harness.step_after(third)

        self.assertIsNotNone(message, 'no odometry came after the pause')
        self.assert_pose(pose_of(message.pose.pose), (0.0, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        for text in (FROM_PREVIOUS_MOTION, LAST_POSE_INSTEAD):
            proc_output.assertWaitFor(text,
                                      process=chord_localisation_narrow_paused,
                                      timeout=10, stream='stderr')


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
        """
        Match scans whose publisher does not promise their delivery.

        The first scans can be lost while the node still looks for the new
        publisher, so the publisher goes on until odometry arrives.
        """
        publisher = self.harness.create_publisher(
            LaserScan, '/base_scan', qos_profile_sensor_data)
        self.harness.wait_for_peers([publisher])
        for index in range(LOSSY_SCANS):
            publisher.publish(build_scan(stamp_of(index), REST))
            if self.harness.spin_until(lambda: self.harness.odometry, SETTLE):
                return
        self.fail('the scans of the best effort publisher led to no odometry')


class WheelStartCase(OdometryCase):
    """
    One step of 0.35 m and 0.25 m, too long to be reached from the last pose.

    The transform tree holds the pose of the laser at each scan's stamp. Every
    node hears the whole tree, so each mounting of the laser has a frame of its
    own.
    """

    sensor_frame = SENSOR_FRAME
    roll = 0.0
    first_angle = -math.pi
    step = (0.35, 0.25, 0.2)

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf', 10)
        cls.harness.wait_for_subscriber(cls.transform_publisher,
                                        cls.node_name)

    def ranges_at(self, pose):
        """Return the ranges that the laser sees from a pose, without noise."""
        return room_scan(*pose, pillar=PILLAR)

    def send(self, index, pose, wheel_error=(0.0, 0.0)):
        """
        Send the laser's transform, then its scan, and return the answer.

        The wheels put the laser further along x and y by their error.
        """
        wheel_pose = (pose[0] + wheel_error[0], pose[1] + wheel_error[1],
                      pose[2])
        self.transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ODOM_FRAME, self.sensor_frame, wheel_pose,
                             self.roll, stamp_of(index))]))
        self.harness.spin(0.5)

        ranges = noisy(self.ranges_at(pose), seed=index)
        return self.harness.step_after(
            scan_message(stamp_of(index),
                         upside_down(ranges) if self.roll else ranges,
                         first_angle=self.first_angle,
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
        proc_output.assertWaitFor(LAST_POSE_INSTEAD,
                                  process=chord_localisation_jumping_wheel,
                                  timeout=10, stream='stderr')
        self.assert_silent(proc_output, ON_THE_BOUND,
                           chord_localisation_jumping_wheel)

        message = self.send(2, compose(near, self.step), WHEEL_JUMP)
        self.assertIsNotNone(message, 'no odometry came after the jump')
        self.assert_pose(pose_of(message.pose.pose), self.step,
                         STEP_TOLERANCE, TURN_TOLERANCE)


class NarrowWheelStartCase(WheelStartCase):
    """A laser of 270 degrees, which does not see the wall behind it."""

    first_angle = NARROW_FIRST_ANGLE

    def ranges_at(self, pose):
        """Return the ranges that the laser sees from a pose, without noise."""
        return narrow_room_scan(pose, NARROW_FIELD_OF_VIEW, PILLAR)


class TestNarrowLaserWithWheelsThatJump(NarrowWheelStartCase):

    node_name = NARROW_JUMPING_WHEEL_NODE
    sensor_frame = NARROW_JUMPING_FRAME

    def test_1_a_jump_into_the_unseen_part_leaves_the_wheels_out(
            self, proc_output, chord_localisation_narrow_jumping_wheel):
        """
        Match the scan at the jump from the last pose, and warn.

        The wheels put that scan 5 m behind the laser. From there the rays pass
        through the sector that the keyframe did not see and meet the walls
        ahead, so the match from the wheels has a result too, near its start.
        The result that is kept lies well within the bounds around the last
        pose, so the warning about the bounds must not come.
        """
        self.send(0, REST)

        message = self.send(1, compose(REST, (STEP, 0.0, 0.0)),
                            BACKWARD_WHEEL_JUMP)

        self.assertIsNotNone(message, 'the jump led to no odometry')
        self.assert_pose(pose_of(message.pose.pose), (STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        proc_output.assertWaitFor(
            LAST_POSE_INSTEAD,
            process=chord_localisation_narrow_jumping_wheel,
            timeout=10, stream='stderr')
        self.assert_silent(proc_output, ON_THE_BOUND,
                           chord_localisation_narrow_jumping_wheel)

    def test_2_a_short_jump_into_the_unseen_part_leaves_them_out_too(self):
        """
        Match the scan at a jump of 1 m backwards from the last pose.

        The wheels put that scan behind the laser, but nearer than the line
        between the first and the last end-point of the keyframe.
        """
        near = compose(REST, (STEP, 0.0, 0.0))
        jump = [sum(errors) for errors in
                zip(BACKWARD_WHEEL_JUMP, SHORT_BACKWARD_WHEEL_JUMP)]

        message = self.send(2, compose(near, (STEP, 0.0, 0.0)), jump)

        self.assertIsNotNone(message, 'the short jump led to no odometry')
        self.assert_pose(pose_of(message.pose.pose), (STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)


class TestWheelsThatJumpBehindAWall(NarrowWheelStartCase):

    node_name = BEHIND_WALL_NODE
    sensor_frame = BEHIND_WALL_FRAME
    beside_wall = (1.5, 2.5, 1.2)
    jump = (-3.80, 0.72)

    def test_a_match_of_one_ray_does_not_win(
            self, proc_output, chord_localisation_behind_wall):
        """
        Keep the match that all rays fit over one that a single ray fits.

        The wheels put the scan 2.3 m behind the wall at x = 0. In the match
        from there one ray of 271 meets a wall that the keyframe saw, and a
        match can fit one ray exactly, whatever its noise.
        """
        self.send(0, self.beside_wall)

        message = self.send(
            1, compose(self.beside_wall, (STEP, 0.0, 0.0)), self.jump)

        self.assertIsNotNone(message, 'the jump led to no odometry')
        self.assert_pose(pose_of(message.pose.pose), (STEP, 0.0, 0.0),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        self.assert_silent(proc_output, FEW_RAYS_COUNT,
                           chord_localisation_behind_wall)


class TestNarrowLaserThatBacksUpFar(NarrowWheelStartCase):

    node_name = NARROW_WHEEL_NODE
    sensor_frame = NARROW_FRAME
    step = (-2.75, 0.0, 0.0)

    def test_a_true_start_outside_what_the_keyframe_saw_is_kept(
            self, proc_output, chord_localisation_narrow_wheel):
        """
        Measure a long step backwards that the wheels tell rightly.

        It ends 0.25 m from the wall behind the laser, in the sector that the
        keyframe did not see. The match from the last pose is cut at xy_bound,
        and neither that nor the last pose may be warned of.
        """
        self.assert_pose(self.measured_step(), self.step,
                         STEP_TOLERANCE, TURN_TOLERANCE)
        for text in (LAST_POSE_INSTEAD, ON_THE_BOUND):
            self.assert_silent(proc_output, text,
                               chord_localisation_narrow_wheel)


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
