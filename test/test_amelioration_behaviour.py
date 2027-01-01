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
A running node in the correcting mode: what it recovers, and what it refuses.

The room is handed to the node as an occupancy grid whose occupied cells are
centred on the walls the scans are computed from. A pose estimate is then
pushed off the truth by a known amount and the node is required to put it back.

**What the answer is held to.** Two cells of position, and in heading that same
distance seen at the ranges the scan carries.

**The laser is not at the robot's centre and is turned with respect to it**, so
a node that confused the two poses, or dropped the placement altogether, would
fail every case here rather than pass by coincidence.
"""

import math

from chord_amelioration_test_support import (
    AmeliorationHarness,
    build_estimate,
    displaced,
    GLOBAL_FRAME,
    heading_tolerance,
    POSITION_TOLERANCE,
    TRUE_ROBOT_POSE,
    true_sensor_pose,
)
from chord_localisation_test_support import (
    compose,
    CUT_AT_THE_BOUND,
    interface_node,
    LEAST_RAYS,
    NODE_NAME,
    NodeCase,
    pose_of,
    RANGE_MAX,
    room_scan,
    ROUNDING,
    SCAN_SIZE,
    scans_with_unusable_angles,
    yaw_of,
)
import launch
import launch_testing.actions
import pytest
from std_srvs.srv import Trigger

ESTIMATE_FRAME = NODE_NAME + '/estimate'
CORRECTION_FRAME = NODE_NAME + '/corrected'

FIRST = (1700000000, 0)
SECOND = (1700000000, 200000000)
THIRD = (1700000000, 400000000)
FOURTH = (1700000000, 600000000)
BEFORE_ZERO = (-1, 0)

ROUNDS_AT_ONCE = 10
CALLS_AT_ONCE = 4


@pytest.mark.launch_test
def generate_test_description():
    node = interface_node({'mode': 'amelioration'})
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {NODE_NAME: node},
    )


class TestAmeliorationBehaviour(NodeCase):

    def setUp(self):
        self.harness = AmeliorationHarness()
        self.harness.wait_for_connection()
        self.harness.publish_sensor_placement()
        self.harness.publish_map(FIRST)
        self.harness.spin(1.0)

    def tearDown(self):
        self.harness.call('stop')
        self.harness.destroy_node()

    def correct(self, displacement, stamp=SECOND):
        """Push the estimate off by displacement and return what came back."""
        return self.harness.correct(displacement, stamp, FIRST)

    def refusal(self, stamp=SECOND, pose=displaced((0.10, 0.0, 0.0)),
                frame_id=GLOBAL_FRAME, **scan):
        """
        Send a scan and an estimate, and return why the node refuses them.

        The estimate may lead to no corrected pose. The reason is the message
        of the service that corrects it once more.
        """
        self.harness.call('start')
        self.harness.publish_scan(FIRST, **scan)
        self.harness.spin(0.5)
        self.harness.clear()
        self.harness.publish_estimate(stamp, pose, frame_id)
        self.harness.spin(2.0)

        self.assertEqual(self.harness.corrected, [])

        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        return response.message

    def assert_recovered(self, corrected, ranges):
        """Require one corrected pose, where the robot really is."""
        self.assertEqual(len(corrected), 1,
                         'expected exactly one corrected pose, got %d'
                         % len(corrected))

        self.assert_pose(pose_of(corrected[0].pose.pose), TRUE_ROBOT_POSE,
                         POSITION_TOLERANCE, heading_tolerance(ranges))

    def test_an_estimate_displaced_in_position_is_put_back(self):
        """Put back an estimate that is off in x and y."""
        ranges = room_scan(*true_sensor_pose())
        self.assert_recovered(self.correct((0.12, -0.09, 0.0)), ranges)

    def test_an_estimate_displaced_in_heading_is_put_back(self):
        """Put back an estimate that is off in heading."""
        ranges = room_scan(*true_sensor_pose())
        self.assert_recovered(self.correct((0.0, 0.0, 0.15)), ranges)

    def test_an_estimate_displaced_in_both_is_put_back(self):
        """Put back an estimate that is off in x, y and heading."""
        ranges = room_scan(*true_sensor_pose())
        self.assert_recovered(self.correct((0.10, -0.08, 0.12)), ranges)

    def test_the_correct_once_service_corrects_the_estimate_it_holds(self):
        """Correct the estimate already held when the service is called."""
        self.harness.call('start')
        self.harness.publish_scan(FIRST)
        self.harness.publish_estimate(SECOND, displaced((0.11, 0.09, -0.10)))
        self.harness.spin(3.0)
        self.harness.clear()

        response = self.harness.call('correct_once')
        self.harness.spin(3.0)

        self.assertTrue(response.success, response.message)
        self.assert_recovered(self.harness.corrected,
                              room_scan(*true_sensor_pose()))

    def test_a_correction_that_ends_on_a_bound_says_so(
            self, proc_output, chord_localisation):
        """
        Say which bound the published pose lies on, in both places.

        The first estimate is a little further off than xy_bound along x, and
        the second one is turned a little further than t_bound. A result whose
        estimate is much further off can also end at a wrong pose within the
        bounds.
        """
        for displacement, setting in (((0.25, 0.0, 0.0), 'xy_bound'),
                                      ((0.0, 0.0, 0.9), 't_bound')):
            with self.subTest(setting=setting):
                self.assertEqual(len(self.correct(displacement)), 1)
                response = self.harness.call('correct_once')
                self.assertTrue(response.success, response.message)
                self.assertIn(CUT_AT_THE_BOUND % setting, response.message)

        proc_output.assertWaitFor(CUT_AT_THE_BOUND % 'xy_bound',
                                  process=chord_localisation, timeout=10,
                                  stream='stderr')

    def test_nothing_is_published_before_start(self):
        """Publish neither a pose nor a cast before the start."""
        self.harness.clear()
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)
        self.harness.publish_estimate(SECOND, displaced((0.10, 0.0, 0.0)))
        self.harness.spin(2.0)

        self.assertEqual(self.harness.corrected, [])
        self.assertEqual(self.harness.map_scans, [])

    def test_the_output_carries_the_stamp_of_the_estimate_that_caused_it(self):
        """Stamp the corrected pose as the estimate, in the map frame."""
        corrected = self.correct((0.10, -0.08, 0.0), stamp=THIRD)

        self.assertEqual(len(corrected), 1)
        self.assertEqual(
            (corrected[0].header.stamp.sec, corrected[0].header.stamp.nanosec),
            THIRD)
        self.assertEqual(corrected[0].header.frame_id, GLOBAL_FRAME)

    def test_both_transforms_are_broadcast_to_the_frames_named(self):
        """Broadcast map to estimate and estimate to corrected."""
        self.correct((0.10, -0.08, 0.05))

        pairs = {(t.header.frame_id, t.child_frame_id)
                 for message in self.harness.transforms
                 for t in message.transforms}

        self.assertIn((GLOBAL_FRAME, ESTIMATE_FRAME), pairs)
        self.assertIn((ESTIMATE_FRAME, CORRECTION_FRAME), pairs)

    def test_composing_the_two_transforms_gives_the_corrected_pose(self):
        """
        Compose the two broadcast transforms into the corrected pose.

        They are only useful if they chain, which is the whole reason there are
        two of them rather than one.
        """
        corrected = self.correct((0.10, -0.08, 0.05))
        self.assertEqual(len(corrected), 1)

        chain = {}
        for message in self.harness.transforms:
            for t in message.transforms:
                chain[(t.header.frame_id, t.child_frame_id)] = t.transform

        composed = compose(*(
            (moved.translation.x, moved.translation.y, yaw_of(moved.rotation))
            for moved in (chain[(GLOBAL_FRAME, ESTIMATE_FRAME)],
                          chain[(ESTIMATE_FRAME, CORRECTION_FRAME)])))

        pose = pose_of(corrected[0].pose.pose)
        self.assert_pose(composed, pose, ROUNDING, ROUNDING)

    def test_the_inspection_scan_is_published_alongside_the_pose(self):
        """Publish one cast with the rays of the scan."""
        self.correct((0.10, -0.08, 0.0))

        self.assertEqual(len(self.harness.map_scans), 1)

        published = self.harness.map_scans[0]
        self.assertEqual(len(published.ranges), SCAN_SIZE)
        self.assertAlmostEqual(published.angle_min, -math.pi, places=6)
        self.assertAlmostEqual(published.range_max, RANGE_MAX, places=6)

    def test_an_estimate_outside_the_map_is_refused(self):
        """Refuse an estimate outside the map, which no wheels have moved."""
        reason = self.refusal(pose=(-20.0, -20.0, 0.0))
        self.assertIn('outside', reason)
        self.assertNotIn('at the stamp of the scan', reason)

    def test_an_estimate_in_another_frame_is_refused(self):
        """Refuse an estimate in a frame other than that of the map."""
        self.assertIn('odom', self.refusal(frame_id='odom'))

    def test_an_estimate_without_a_heading_is_refused(self):
        """Refuse an estimate whose orientation is four zeros."""
        estimate = build_estimate(SECOND, displaced((0.10, 0.0, 0.0)))
        estimate.pose.pose.orientation.w = 0.0
        estimate.pose.pose.orientation.z = 0.0
        self.harness.call('start')
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)
        self.harness.clear()
        self.harness.estimate_publisher.publish(estimate)
        self.harness.spin(1.0)

        self.assertEqual(self.harness.corrected, [])
        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        self.assertIn('no heading', response.message)

    def test_an_estimate_stamped_before_zero_is_refused_and_the_next_served(
            self):
        """
        Refuse an estimate stamped before zero and correct the one after it.

        A ROS time holds no time before zero, and building one throws. A throw
        that escaped the correction would stop the node, so the case asks it
        for the estimate after that one as well.
        """
        self.assertIn('before zero', self.refusal(stamp=BEFORE_ZERO))

        self.harness.publish_estimate(SECOND, displaced((0.10, -0.08, 0.05)))
        self.harness.spin(3.0)

        self.assert_recovered(self.harness.corrected,
                              room_scan(*true_sensor_pose()))

    def test_a_scan_stamped_before_zero_is_refused_and_the_next_served(self):
        """
        Refuse a scan stamped before zero and correct the estimate after it.

        A throw that escaped the correction would stop the node.
        """
        self.harness.call('start')
        self.harness.publish_scan(BEFORE_ZERO)
        self.harness.spin(0.5)
        self.harness.clear()
        self.harness.publish_estimate(SECOND, displaced((0.10, -0.08, 0.05)))
        self.harness.spin(1.0)
        self.assertEqual(self.harness.corrected, [])
        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        self.assertIn('scan is stamped before zero', response.message)

        self.assert_recovered(self.correct((0.10, -0.08, 0.05)),
                              room_scan(*true_sensor_pose()))

    def test_a_scan_with_no_usable_range_is_refused(self):
        """Refuse a scan on which every ray is missing."""
        self.assertIn('range', self.refusal(ranges=[0.0] * SCAN_SIZE))

    def test_a_scan_of_more_than_a_turn_is_refused(self):
        """Refuse a scan whose rays span a turn and a half."""
        rays = SCAN_SIZE * 3 // 2
        self.assertIn('turn', self.refusal(ranges=[2.0] * rays,
                                           first_angle=-1.5 * math.pi))

    def test_a_scan_not_centred_on_the_heading_is_refused(self):
        """Refuse a whole turn that begins along the heading of the laser."""
        self.assertIn('centred', self.refusal(first_angle=0.0))

    def test_scans_with_unusable_angles_are_refused(self):
        """Refuse scans whose rays cannot be laid out, and live on."""
        for name, scan in scans_with_unusable_angles(FIRST):
            with self.subTest(field=name):
                self.harness.call('start')
                self.harness.clear()
                self.harness.scan_publisher.publish(scan)
                self.harness.spin(0.5)
                self.harness.publish_estimate(SECOND,
                                              displaced((0.10, 0.0, 0.0)))
                self.harness.spin(0.5)

                response = self.harness.call('correct_once')
                self.assertFalse(response.success)
                self.assertIn(name, response.message)
                self.assertEqual(self.harness.corrected, [])

    def test_a_scan_from_a_frame_that_is_not_in_the_tree_is_refused(self):
        """Refuse a scan whose sensor has no placement on the robot."""
        self.harness.call('start')
        self.harness.publish_scan(FIRST, frame_id='unplaced_laser_link')
        self.harness.spin(0.5)
        self.harness.clear()
        self.harness.publish_estimate(SECOND, displaced((0.10, 0.0, 0.0)))
        self.harness.spin(1.0)

        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        self.assertIn('transform tree', response.message)
        self.assertEqual(self.harness.corrected, [])

    def test_a_scan_with_fewer_rays_than_the_schedule_needs_is_refused(self):
        """Refuse a whole turn of 129 rays, one below the least number."""
        self.assertIn('fewer', self.refusal(size=LEAST_RAYS - 1))

    def test_every_correction_settles_its_own_number_of_rays(self):
        """
        Correct scans of 360 and 720 rays, and refuse one of 129 between them.

        A node that kept the 360 rays of the first scan would lay the scan of
        129 rays out at them and correct it.
        """
        self.harness.call('start')
        ranges = room_scan(*true_sensor_pose())

        for size, is_corrected in ((SCAN_SIZE, True), (LEAST_RAYS - 1, False),
                                   (2 * SCAN_SIZE, True)):
            with self.subTest(rays=size):
                self.harness.publish_scan(FIRST, size=size)
                self.harness.spin(0.5)
                self.harness.clear()
                self.harness.publish_estimate(SECOND,
                                              displaced((0.10, -0.08, 0.05)))
                self.harness.spin(2.0)

                if is_corrected:
                    self.assert_recovered(self.harness.corrected, ranges)
                else:
                    self.assertEqual(self.harness.corrected, [])

    def test_corrections_asked_for_at_once_do_not_disturb_each_other(self):
        """
        Answer several calls at once, each with the right pose.

        The services run on several threads, and an estimator belongs to one.
        The number of rays changes from round to round, so that estimators are
        also made and destroyed while other calls wait.
        """
        self.harness.call('start')
        self.harness.publish_estimate(SECOND, displaced((0.10, -0.08, 0.05)))
        self.harness.spin(0.5)
        self.harness.clear()

        client = self.harness.service_clients['correct_once']
        answers = []
        for index in range(ROUNDS_AT_ONCE):
            size = SCAN_SIZE * (1 + index % 2)
            self.harness.publish_scan(FIRST, size=size)
            calls = [client.call_async(Trigger.Request())
                     for _ in range(CALLS_AT_ONCE)]
            self.assertTrue(self.harness.spin_until(
                lambda: all(call.done() for call in calls), 10.0),
                'the node did not answer %d calls at once' % CALLS_AT_ONCE)
            answers += [call.result() for call in calls]
        self.harness.spin(0.5)

        self.assertEqual([answer.message for answer in answers],
                         ['corrected'] * ROUNDS_AT_ONCE * CALLS_AT_ONCE)
        self.assertEqual(len(self.harness.corrected), len(answers))
        for corrected in self.harness.corrected:
            self.assert_recovered([corrected], room_scan(*true_sensor_pose()))

    def test_the_node_serves_the_next_estimate_after_every_refusal(self):
        """
        Refuse two estimates in a row and still answer the next.

        This is the point of every refusal above gathered into one case: a node
        that refused and then stopped answering would pass each of them.
        """
        self.harness.call('start')
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)

        for stamp, pose in ((SECOND, (-20.0, -20.0, 0.0)),
                            (THIRD, (float('nan'), 0.0, 0.0))):
            self.harness.publish_estimate(stamp, pose)
            self.harness.spin(1.0)

        self.harness.clear()
        self.harness.publish_estimate(FOURTH, displaced((0.10, -0.08, 0.05)))
        self.harness.spin(3.0)

        self.assert_recovered(self.harness.corrected,
                              room_scan(*true_sensor_pose()))

    def test_a_correction_slower_than_the_estimates_is_reported(
            self, proc_output, chord_localisation):
        """
        Report a correction that outlasts the gap between the estimates.

        The interval the node compares against is the gap between the stamps
        the estimates carry, not the gap between their arrivals. The stamps
        lie a microsecond apart, and no machine corrects an estimate in that
        time.
        """
        self.harness.call('start')
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)

        for nanosec in range(0, 5000, 1000):
            self.harness.publish_estimate((1700000001, nanosec),
                                          displaced((0.10, -0.08, 0.0)))
            self.harness.spin(0.6)

        proc_output.assertWaitFor('size_scan', process=chord_localisation,
                                  timeout=20, stream='stderr')
