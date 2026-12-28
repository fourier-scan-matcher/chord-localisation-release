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
A laser mounted upside down, which only the transform tree says it is.

A laser hung beneath a plate is rolled half a turn about its forward axis.
Forward stays forward and left becomes right, so the ray such a laser calls a
points where an upright one would call -a, and the scan it reports is the
mirror image of the scan an upright laser in its place would report. Nothing
in the scan says so and no setting of this node does. The rotation of the
laser's frame in the transform tree is the only place it is written, so a
node that keeps the heading of that rotation and drops the rest takes the
laser for an upright one and corrects against the mirror image of what was
seen.

**One scan, two mountings.** The room is scanned once from where the laser
really is. That scan is handed in as an upright laser reports it, in a frame
mounted upright, and then as the same laser reports it upside down, in a
frame mounted with the same translation and heading and half a turn of roll.
The robot stands in the same place and the estimate is pushed off it by the
same amount both times, so both answers are held to the same pose and to each
other. The upright case is the control. Without it a failure of the other
could be the fixture's and not the mounting's.

**The placement is the one every correcting mode file uses.** It is shifted
forward and turned, so a node that lost the heading of the rolled frame alone
would answer a tenth of a radian off, and one that lost its translation alone
would answer a fifth of a metre off.

**Why a mirrored scan cannot pass here by luck.** The room is the rectangle
of the other correcting mode files with one pillar added. A rectangle is its
own mirror image about either of its axes, but the pillar stands on neither,
so the mirror image of the room is a different room. The pillar stands to the
laser's right and nothing stands where its mirror image would, to the left.

**Two layouts of the same turn.** The first scan begins at minus pi and ends
a ray short of pi. It is not symmetric about nought, so reversing its ranges
is not its mirror image but the mirror turned by one ray. The second begins
half a ray later and is symmetric about nought, so there reversing its ranges
is the mirror, and pairing ray i with ray size - i, the first scan's mirror,
is one ray out. A mirror that is exact for one layout alone fails the other.

**The map scan of the laser mounted upside down is the upright one
mirrored.** With each answer the node publishes a cast from the map in the
scan's own frame, one ray along each ray of the scan. For the laser mounted
upside down its rays have to run the way that laser's do, or it is drawn as
the mirror image of what the laser saw.

**A laser that sees less than a turn.** A third pair reports 271 of the
turn's rays, from 135 degrees right of the heading to 135 degrees left of it,
the way a real laser reports a narrower scan. The map scan of each has to lie
over the scan sent, ray for ray.
"""

import math

from chord_amelioration_test_support import (
    AmeliorationHarness,
    blocked_cells,
    displaced,
    heading_tolerance,
    POSITION_TOLERANCE,
    RESOLUTION,
    SENSOR_ON_ROBOT,
    TRUE_ROBOT_POSE,
    true_sensor_pose,
)
from chord_localisation_test_support import (
    interface_node,
    NARROW_FIRST_ANGLE,
    NARROW_RAYS,
    NODE_NAME,
    NodeCase,
    noisy,
    pose_of,
    room_scan,
    SCAN_SIZE,
    SENSOR_FRAME,
    UPSIDE_DOWN,
    upside_down,
    UPSIDE_DOWN_SENSOR_FRAME,
    wrap,
)
import launch
import launch_testing.actions
import pytest

MIRROR_TOLERANCE = 0.01 * RESOLUTION
OVERLAY_TOLERANCE = 0.7 * RESOLUTION

PILLAR = (4.80, 1.10, 5.20, 1.50)
PUSH = (0.10, -0.08, 0.12)
SYMMETRIC_HEADING_BOUND = math.radians(0.25)

SYMMETRIC_FIRST_ANGLE = -math.pi + math.pi / SCAN_SIZE


FIRST = (1700000000, 0)
SECOND = (1700000000, 200000000)


@pytest.mark.launch_test
def generate_test_description():
    node = interface_node({'mode': 'amelioration'})
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {NODE_NAME: node},
    )


def mean_gap(ranges, reference):
    """Return how far apart two scans are, ray for ray, on average."""
    return (sum(abs(cast - expected)
                for cast, expected in zip(ranges, reference))
            / len(reference))


class TestUpsideDownSensor(NodeCase):

    @classmethod
    def setUpClass(cls):
        super().setUpClass()

        cls.ranges, cls.symmetric_ranges, narrow_turn = (
            noisy(room_scan(*true_sensor_pose(), pillar=PILLAR,
                            first_angle=first_angle), seed=first_angle)
            for first_angle in (-math.pi, SYMMETRIC_FIRST_ANGLE,
                                NARROW_FIRST_ANGLE))
        cls.narrow_ranges = narrow_turn[:NARROW_RAYS]
        cls.narrow_upside_down_ranges = upside_down(
            narrow_turn, NARROW_FIRST_ANGLE)[:NARROW_RAYS]

        cls.harness = AmeliorationHarness()
        cls.harness.wait_for_connection()
        cls.harness.publish_sensor_placement(
            mountings=((SENSOR_FRAME, 0.0),
                       (UPSIDE_DOWN_SENSOR_FRAME, UPSIDE_DOWN)))
        cls.harness.publish_map(FIRST, blocked_cells(PILLAR))
        cls.harness.spin(1.0)

        cls.outcomes = {
            'upright': cls.correct(cls.ranges, SENSOR_FRAME),
            'upside down': cls.correct(upside_down(cls.ranges),
                                       UPSIDE_DOWN_SENSOR_FRAME),
            'upright, symmetric': cls.correct(
                cls.symmetric_ranges, SENSOR_FRAME, SYMMETRIC_FIRST_ANGLE),
            'upside down, symmetric': cls.correct(
                upside_down(cls.symmetric_ranges, SYMMETRIC_FIRST_ANGLE),
                UPSIDE_DOWN_SENSOR_FRAME, SYMMETRIC_FIRST_ANGLE),
            'upright, narrow': cls.correct(
                cls.narrow_ranges, SENSOR_FRAME, NARROW_FIRST_ANGLE),
            'upside down, narrow': cls.correct(
                cls.narrow_upside_down_ranges, UPSIDE_DOWN_SENSOR_FRAME,
                NARROW_FIRST_ANGLE),
        }

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        super().tearDownClass()

    @classmethod
    def correct(cls, ranges, frame_id, first_angle=-math.pi):
        """
        Correct the pushed estimate once and return what the node answered.

        That is the response, the poses published and the map scans published.

        The scan and the estimate reach the node while it is stopped, so it
        holds them and corrects nothing until asked. Started, it is asked once
        and stopped again, so each mounting is corrected exactly once.
        """
        cls.harness.clear()
        cls.harness.publish_scan(FIRST, ranges=ranges, frame_id=frame_id,
                                 first_angle=first_angle)
        cls.harness.spin(0.5)
        cls.harness.publish_estimate(SECOND, displaced(PUSH))
        cls.harness.spin(0.5)

        cls.harness.call('start')
        response = cls.harness.call('correct_once')
        cls.harness.spin(1.0)
        cls.harness.call('stop')

        return (response, list(cls.harness.corrected),
                list(cls.harness.map_scans))

    def answer(self, mounting):
        """Return the robot pose corrected for a mounting, as x, y, yaw."""
        response, corrected, _ = self.outcomes[mounting]

        self.assertTrue(response.success, response.message)
        self.assertEqual(len(corrected), 1,
                         'the call published %d poses where one was asked for'
                         % len(corrected))

        return pose_of(corrected[0].pose.pose)

    def assert_laid_over(self, mounting, measured):
        """Require the map scan for a mounting to lie over the scan sent."""
        response, _, casts = self.outcomes[mounting]

        self.assertTrue(response.success, response.message)
        self.assertEqual(len(casts), 1,
                         'the call for "%s" published %d map scans where one '
                         'was asked for' % (mounting, len(casts)))

        published = casts[0]
        overlay = mean_gap(published.ranges, measured)

        message = (
            'the map scan for "%s" carries %d rays and the scan sent carries '
            '%d. Ray for ray the two disagree by %.4f m on average, against a '
            'bound of %.4f m'
            % (mounting, len(published.ranges), len(measured), overlay,
               OVERLAY_TOLERANCE))

        self.assertEqual(len(published.ranges), len(measured), message)
        self.assertLessEqual(overlay, OVERLAY_TOLERANCE, message)

    def assert_put_where_the_upright_one_is(self, upright_mounting,
                                            inverted_mounting, layout):
        """
        Hold one answer to another within half a ray.

        That is half a ray of heading, and in position half of what turning the
        robot about the laser by one ray moves it. A mirror that is one ray out
        answers a whole ray away.
        """
        upright = self.answer(upright_mounting)
        inverted = self.answer(inverted_mounting)

        heading_bound = math.pi / len(self.ranges)
        position_bound = (math.hypot(SENSOR_ON_ROBOT[0], SENSOR_ON_ROBOT[1])
                          * heading_bound)

        position_difference = math.hypot(inverted[0] - upright[0],
                                         inverted[1] - upright[1])
        heading_difference = abs(wrap(inverted[2] - upright[2]))

        message = (
            'on the scan %s the laser mounted upside down put the robot at '
            '(%.4f, %.4f, %.4f) and the one mounted upright at (%.4f, %.4f, '
            '%.4f), %.4f m and %.3f degrees apart. The robot stands at (%.4f, '
            '%.4f, %.4f). The bound is %.4f m and %.3f degrees, half of what '
            'turning the robot about the laser by one ray moves it'
            % ((layout,) + inverted + upright
               + (position_difference, math.degrees(heading_difference))
               + TRUE_ROBOT_POSE
               + (position_bound, math.degrees(heading_bound))))

        self.assertLessEqual(position_difference, position_bound, message)
        self.assertLessEqual(heading_difference, heading_bound, message)

    def test_1_a_sensor_mounted_upright_is_put_back(self):
        """
        Put the robot back where it stands.

        The bound is the one the other correcting mode files hold an answer
        to.
        """
        found = self.answer('upright')
        heading_bound = heading_tolerance(self.ranges)

        message = (
            'a laser mounted upright put the robot at (%.4f, %.4f, %.4f) where '
            'it stands at (%.4f, %.4f, %.4f). The bound is %g m on each axis '
            'and %.2f degrees'
            % (found + TRUE_ROBOT_POSE
               + (POSITION_TOLERANCE, math.degrees(heading_bound))))

        self.assert_pose(found, TRUE_ROBOT_POSE, POSITION_TOLERANCE,
                         heading_bound, message)

    def test_2_a_sensor_mounted_upside_down_is_put_where_the_upright_one_is(
            self):
        """Put the robot where the same scan of an upright laser puts it."""
        self.assert_put_where_the_upright_one_is(
            'upright', 'upside down', 'beginning at minus pi')

    def test_3_the_map_scan_upside_down_is_the_upright_one_mirrored(self):
        """
        Lay the upside down cast over its scan and over the upright one.

        Laid over the scan sent, the cast has to be the room seen from the
        answer. Laid over the upright cast mirrored, its rays have to run the
        way the rolled laser's do. A fault common to both mountings, such as a
        cast turned by a single ray, leaves the two casts mirror images of each
        other, so it is the scan sent that catches it.
        """
        response, _, casts = self.outcomes['upside down']
        _, _, upright_casts = self.outcomes['upright']

        self.assertTrue(response.success, response.message)
        for mounting, published in (('upright', upright_casts),
                                    ('upside down', casts)):
            self.assertEqual(len(published), 1,
                             'the call for the laser mounted %s published %d '
                             'map scans where one was asked for'
                             % (mounting, len(published)))

        published = casts[0]
        mirrored = upside_down(upright_casts[0].ranges)
        overlay = mean_gap(published.ranges, upside_down(self.ranges))
        disagreement = mean_gap(published.ranges, mirrored)

        message = (
            'the map scan of the laser mounted upside down carries %d rays in '
            '"%s", and the upright one mirrored carries %d. Ray for ray it '
            'disagrees with the scan sent by %.4f m on average, against a '
            'bound of %.4f m, and with the upright one mirrored by %.6f m, '
            'against a bound of %.6f m'
            % (len(published.ranges), published.header.frame_id,
               len(mirrored), overlay, OVERLAY_TOLERANCE, disagreement,
               MIRROR_TOLERANCE))

        self.assertEqual(published.header.frame_id, UPSIDE_DOWN_SENSOR_FRAME,
                         message)
        self.assertEqual(len(published.ranges), len(mirrored), message)
        self.assertLessEqual(overlay, OVERLAY_TOLERANCE, message)
        self.assertLessEqual(disagreement, MIRROR_TOLERANCE, message)

    def test_4_a_scan_symmetric_about_nought_is_put_where_the_upright_one_is(
            self):
        """
        Hold the two answers to each other on a scan symmetric about nought.

        A mirror that is exact for a scan that begins at minus pi alone is one
        ray out here.
        """
        self.assert_put_where_the_upright_one_is(
            'upright, symmetric', 'upside down, symmetric',
            'symmetric about nought')

    def test_5_the_map_scan_of_a_narrower_sensor_lies_over_its_scan(self):
        """Lay the cast over the scan of a laser that sees less than a turn."""
        self.assert_laid_over('upright, narrow', self.narrow_ranges)

    def test_6_the_map_scan_of_a_narrower_sensor_upside_down_lies_over_it(
            self):
        """
        Lay the cast over the scan of a narrower laser mounted upside down.

        This layout is symmetric about nought, so the mirror of a scan is its
        reversal, and the cast reversed is also held to the upright cast.
        """
        self.assert_laid_over('upside down, narrow',
                              self.narrow_upside_down_ranges)

        _, _, upright_casts = self.outcomes['upright, narrow']
        _, _, casts = self.outcomes['upside down, narrow']

        self.assertEqual(len(upright_casts), 1,
                         'the call for "upright, narrow" published %d map '
                         'scans where one was asked for' % len(upright_casts))

        disagreement = mean_gap(casts[0].ranges,
                                list(reversed(upright_casts[0].ranges)))

        self.assertLessEqual(
            disagreement, MIRROR_TOLERANCE,
            'the map scan for "upside down, narrow" disagrees with the one for '
            '"upright, narrow" reversed by %.6f m a ray on average, against a '
            'bound of %.6f m' % (disagreement, MIRROR_TOLERANCE))

    def test_7_a_scan_symmetric_about_nought_is_put_where_the_robot_stands(
            self):
        """
        Hold the upright answer on a scan symmetric about nought to the truth.

        This scan begins half a ray after the one of the first case. The bound
        is a quarter of a ray, so a node that takes each ray for its neighbour
        in a turn that begins at minus pi fails.
        """
        found = self.answer('upright, symmetric')

        heading_difference = abs(wrap(found[2] - TRUE_ROBOT_POSE[2]))

        message = (
            'on the scan symmetric about nought a laser mounted upright put '
            'the robot at (%.4f, %.4f, %.4f) where it stands at (%.4f, %.4f, '
            '%.4f), %.3f degrees of heading away. The bound is %.3f degrees'
            % (found + TRUE_ROBOT_POSE
               + (math.degrees(heading_difference),
                  math.degrees(SYMMETRIC_HEADING_BOUND))))

        self.assertLessEqual(heading_difference, SYMMETRIC_HEADING_BOUND,
                             message)
