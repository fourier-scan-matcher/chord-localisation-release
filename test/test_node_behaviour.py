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
Behaviour of the running node, independent of whether its numbers are right.

Whether the matcher finds the right pose is settled in the tests of the
library. What is checked here is the surface the node presents: that the
services do what they say, that frames and stamps come out as documented, and
that malformed input is refused rather than crashing. One case does hold a step
to the truth, because only the step shows that a narrower scan is read by its
angles.

Every case shares one node, so each begins by putting it into a known state.
The properties that only a never started node can show live in the startup
test, which gets a node of its own.
"""

import math
import time
import unittest

from chord_localisation_test_support import (
    BEFORE_ZERO_STAMP,
    build_scan,
    FIRST_STAMP,
    FOURTH_STAMP,
    Harness,
    interface_node,
    LEAST_RAYS,
    NARROW_FIRST_ANGLE,
    NARROW_RAYS,
    NODE_NAME,
    NodeCase,
    noisy,
    OWN_FRAME,
    pose_of,
    relative,
    room_scan,
    ROUNDING,
    scan_message,
    SCAN_SIZE,
    scans_with_unusable_angles,
    SECOND_STAMP,
    STEP_TOLERANCE,
    THIRD_STAMP,
    TURN_TOLERANCE,
)
import launch
import launch_testing
import launch_testing.actions
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import ReliabilityPolicy


@pytest.mark.launch_test
def generate_test_description():
    node = interface_node({'mode': 'odometry'})
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {NODE_NAME: node},
    )


class TestNodeBehaviour(NodeCase):

    def setUp(self):
        self.harness = Harness()
        self.harness.wait_for_connection()
        self.harness.spin(0.5)

        self.harness.call('stop')
        self.harness.call('clear_estimated_trajectory')
        self.harness.clear()

    def tearDown(self):
        self.harness.destroy_node()

    def drive(self, poses, stamps):
        """Send the scan at each pose, and give the node time after each."""
        for stamp, pose in zip(stamps, poses):
            self.harness.publish(build_scan(stamp, pose))
            self.harness.spin()

    def test_a_stopped_node_ignores_scans(self):
        """Publish nothing while the node is stopped."""
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertEqual(self.harness.odometry, [])
        self.assertEqual(self.harness.poses, [])

    def test_starting_resumes_output_and_stopping_halts_it_again(self):
        """Follow the start and the stop service, more than once."""
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])
        self.assertGreater(len(self.harness.odometry), 0)

        response = self.harness.call('stop')
        self.assertTrue(response.success)
        self.assertTrue(response.message)

        self.harness.clear()
        self.harness.publish(build_scan(THIRD_STAMP, (3.04, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(self.harness.odometry, [])

        self.assertTrue(self.harness.call('start').success,
                        'the node did not survive being stopped')

    def test_a_scan_stamped_before_zero_is_ignored_and_the_next_matched(self):
        """
        Ignore a scan stamped before zero and match the scan after it.

        A ROS time holds no time before zero, and building one throws. A throw
        that escaped the callback would stop the node, so the case sends a
        scan after that one as well and requires the odometry it produces.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.01, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, BEFORE_ZERO_STAMP, SECOND_STAMP])

        stamps = [(message.header.stamp.sec, message.header.stamp.nanosec)
                  for message in self.harness.odometry]

        self.assertTrue(set(stamps) <= {FIRST_STAMP, SECOND_STAMP},
                        'odometry was published stamped %s, where only the two '
                        'scans stamped at or after zero may produce any'
                        % sorted(set(stamps) - {FIRST_STAMP, SECOND_STAMP}))
        self.assertIn(SECOND_STAMP, stamps,
                      'no odometry came from the scan after the one stamped '
                      'before zero')

    def test_clear_estimated_trajectory_empties_the_path(self):
        """Begin the path and the pose anew after a clearing."""
        self.harness.call('start')
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0), (3.04, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP, THIRD_STAMP])
        self.assertGreater(len(self.harness.paths[-1].poses), 1)

        response = self.harness.call('clear_estimated_trajectory')
        self.assertTrue(response.success)
        self.assertTrue(response.message)

        self.harness.clear()
        self.harness.publish(build_scan(FOURTH_STAMP, (3.06, 2.5, 0.0)))
        self.harness.spin()

        self.assertEqual(len(self.harness.paths[-1].poses), 1,
                         'the path was not emptied')
        self.assert_pose(pose_of(self.harness.poses[-1].pose),
                         pose_of(self.harness.odometry[-1].pose.pose),
                         ROUNDING, ROUNDING,
                         'the accumulated pose did not begin at the origin')

    def test_output_is_stamped_from_the_scan_that_produced_it(self):
        """Stamp the step and the pose with the time of the scan."""
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertGreater(len(self.harness.odometry), 0)

        stamp = self.harness.odometry[-1].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), SECOND_STAMP)

        stamp = self.harness.poses[-1].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), SECOND_STAMP)

    def test_frames_are_as_configured_and_carry_no_leading_slash(self):
        """
        Name the frames of the step, the pose and the transform.

        The step names the frame of its scan, which no setting holds, so that
        whoever reads it finds the laser in the tree of the robot. The
        transform names the frame of the node's own, because the frame of the
        laser already has a parent in that tree.
        """
        scan_frame = 'front_laser_link'
        self.harness.call('start')
        self.harness.clear()
        for stamp, x in ((FIRST_STAMP, 3.0), (SECOND_STAMP, 3.02)):
            scan = build_scan(stamp, (x, 2.5, 0.0))
            scan.header.frame_id = scan_frame
            self.harness.publish(scan)
            self.harness.spin()

        odometry = self.harness.odometry[-1]
        self.assertEqual(odometry.header.frame_id, 'lo')
        self.assertEqual(odometry.child_frame_id, scan_frame)
        self.assertEqual(self.harness.poses[-1].header.frame_id, 'map')

        transform = self.harness.transforms[-1].transforms[0]
        self.assertEqual(transform.header.frame_id, 'lo')
        self.assertEqual(transform.child_frame_id, OWN_FRAME)

        for name in (odometry.header.frame_id, odometry.child_frame_id,
                     self.harness.poses[-1].header.frame_id):
            self.assertFalse(name.startswith('/'), name)

    def test_a_scan_of_a_different_length_is_matched_rather_than_dropped(self):
        """
        Match a scan with half the rays, and the full scan after it.

        A driver that occasionally drops rays should cost one coarser match,
        not a gap in the odometry.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.harness.clear()

        self.harness.publish(
            build_scan(SECOND_STAMP, (3.02, 2.5, 0.0), size=SCAN_SIZE // 2))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 1,
                         'a scan of a different length produced no output')

        self.harness.publish(build_scan(THIRD_STAMP, (3.04, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 2,
                         'the node did not carry on afterwards')

    def test_the_first_scan_settles_the_size_for_the_later_ones(
            self, proc_output, chord_localisation):
        """
        Match a later scan with twice the rays at the size of the first one.

        The warning about a match that takes longer than the time between two
        scans names that size. No machine matches a scan in the microsecond
        between these two.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()

        self.assertIsNotNone(self.harness.step_after(build_scan(
            (FIRST_STAMP[0], FIRST_STAMP[1] + 1000), (3.02, 2.5, 0.0),
            size=2 * SCAN_SIZE)))
        proc_output.assertWaitFor('Matching is at %d rays' % SCAN_SIZE,
                                  process=chord_localisation, timeout=10,
                                  stream='stderr')

    def test_a_later_scan_with_too_few_rays_is_ignored(self):
        """Ignore a scan of 129 rays and match the one after it."""
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()

        self.assertIsNone(self.harness.step_after(build_scan(
            SECOND_STAMP, (3.02, 2.5, 0.0), size=LEAST_RAYS - 1), 1.5))
        self.assertIsNotNone(self.harness.step_after(
            build_scan(THIRD_STAMP, (3.04, 2.5, 0.0))))

    def test_scans_with_unusable_angles_are_ignored(
            self, proc_output, chord_localisation):
        """Warn of scans whose rays cannot be laid out, and live on."""
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()

        for name, scan in scans_with_unusable_angles(SECOND_STAMP):
            with self.subTest(field=name):
                self.assertIsNone(self.harness.step_after(scan, 1.0))

        self.assertIsNotNone(
            self.harness.step_after(
                build_scan(THIRD_STAMP, (3.04, 2.5, 0.0))),
            'no odometry came from the scan after those')
        proc_output.assertWaitFor('Ignoring this scan',
                                  process=chord_localisation, timeout=10,
                                  stream='stderr')

    def test_a_parameter_cannot_be_set_while_the_node_runs(self):
        """
        Refuse a new value for a parameter of a running node.

        The node reads its parameters once, at start, so a value that was
        accepted later would have no effect.
        """
        client = self.harness.create_client(
            SetParameters, '/%s/set_parameters' % NODE_NAME)
        self.assertTrue(client.wait_for_service(timeout_sec=20.0))
        future = client.call_async(SetParameters.Request(parameters=[
            Parameter('max_speed', value=1.0).to_parameter_msg()]))
        rclpy.spin_until_future_complete(self.harness, future,
                                         timeout_sec=20.0)

        self.assertFalse(future.result().results[0].successful)

    def test_parameters_take_their_documented_defaults(self):
        """Give each parameter that was not set its documented default."""
        expected = {
            'scan_topic': '/base_scan',
            'global_frame_id': 'map',
            'base_frame_id': OWN_FRAME,
            'lo_frame_id': 'lo',
            'scan_qos_reliability': 'reliable',
            'scan_qos_depth': 1,
            'size_scan': 0,
            'xy_bound': 0.2,
            't_bound': 0.786,
            'max_recoveries': 10,
            'rng_seed': 0,
            'range_noise': 0.0,
            'map_noise': 0.0,
            'covariance_source': 'estimate',
            'jump_edges': 'unseen',
            'keyframe_distance': 0.0,
            'keyframe_angle': 0.0,
            'start_from_previous_motion': False,
            'start_from_wheel_odometry': False,
            'odom_frame_id': 'odom',
            'max_speed': 0.0,
            'max_turn_rate': 0.0,
            'schedule': [8, 12, 16, 24, 32, 48, 64],
            'steps_per_stage': 6,
            'damping_start': 1e-3,
            'damping_up': 100.0,
            'damping_down': 5.0,
            'damping_tries': 2,
            'ridge': 1e-12,
            'step_epsilon_xy': 1e-3,
            'step_epsilon_heading': 1e-4,
            'limit_deviations': 4.0,
            'far_rays_below_harmonic': 16,
            'widest_bridge': 0.09,
            'bridges_below_harmonic': 32,
            'last_stage_steps': 10,
            'last_stage_tries': 4,
            'last_stage_tolerance': 0.1,
            'acceptance_deviations': 4.0,
            'acceptance_offset': 0.001,
        }

        found = self.harness.read_parameters(list(expected))
        found['schedule'] = list(found['schedule'] or [])
        self.assertEqual(found, expected)

    def test_a_narrower_scan_is_matched_by_the_angles_of_its_rays(self):
        """Measure the right step with a laser that sees 270 degrees."""
        first, second = (3.0, 2.5, 0.0), (3.12, 2.42, 0.1)
        scans = [
            scan_message(
                stamp,
                noisy(room_scan(*pose, first_angle=NARROW_FIRST_ANGLE)
                      [:NARROW_RAYS], seed=str(stamp)),
                first_angle=NARROW_FIRST_ANGLE)
            for stamp, pose in ((FIRST_STAMP, first), (SECOND_STAMP, second))]

        self.harness.call('start')
        self.harness.publish(scans[0])
        self.harness.spin()
        self.harness.clear()

        step = self.harness.step_after(scans[1])
        self.assertIsNotNone(step, 'the narrower scan led to no odometry')
        self.assert_pose(pose_of(step.pose.pose), relative(first, second),
                         STEP_TOLERANCE, TURN_TOLERANCE)

    def test_the_scan_subscription_is_reliable_by_default(self):
        """Ask for reliable delivery of the scans."""
        deadline = time.monotonic() + 20.0
        subscription = None

        while subscription is None and time.monotonic() < deadline:
            found = self.harness.get_subscriptions_info_by_topic('/base_scan')
            if found:
                subscription = found[0]
            rclpy.spin_once(self.harness, timeout_sec=0.1)

        self.assertIsNotNone(subscription,
                             'the node does not appear among the subscribers')
        self.assertEqual(subscription.qos_profile.reliability,
                         ReliabilityPolicy.RELIABLE)

    def test_two_scans_sharing_a_stamp_report_no_velocity(self):
        """
        Report the step of a repeated stamp, with a velocity of zero.

        A replayed recording is free to carry the same stamp twice, and a
        driver that stamps on publication rather than on acquisition can emit
        two inside one clock tick. The displacement between the pair is still
        measured and is still published. The velocity is not, because there is
        no elapsed time to divide it by.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.harness.clear()

        self.drive([(3.02, 2.5, 0.0), (3.04, 2.5, 0.0)],
                   [SECOND_STAMP, SECOND_STAMP])

        self.assertEqual(len(self.harness.odometry), 2,
                         'the two scans did not both produce odometry')

        moving = self.harness.odometry[0].twist.twist
        self.assertNotEqual(
            (moving.linear.x, moving.linear.y, moving.angular.z),
            (0.0, 0.0, 0.0),
            'the pair with time between them reported no velocity either, so '
            'this case would prove nothing about the pair without')

        odometry = self.harness.odometry[-1]
        twist = odometry.twist.twist

        for name, value in (('linear.x', twist.linear.x),
                            ('linear.y', twist.linear.y),
                            ('angular.z', twist.angular.z)):
            self.assertTrue(math.isfinite(value),
                            'twist %s came out as %r' % (name, value))
            self.assertEqual(value, 0.0, name)

        position = odometry.pose.pose.position
        self.assertTrue(math.isfinite(position.x),
                        'the measured displacement was dropped as well')
        self.assertTrue(math.isfinite(position.y),
                        'the measured displacement was dropped as well')


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
