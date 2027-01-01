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
The noise of the ranges, which the node works without and works with.

Each mode runs in two nodes. One is told nothing about the noise, so its
matches have no acceptance test. The other is told the noise that the scans
here carry.

The other nodes are told a noise far below the one the scans carry, so that no
match can pass its test. Every match then starts again as often as it may, and
the node publishes the pose that fits best and says that it fails the test.
"""

import unittest

from chord_amelioration_test_support import (
    AmeliorationHarness,
    corrections_by,
    heading_tolerance,
    POSITION_TOLERANCE,
    TRUE_ROBOT_POSE,
    true_sensor_pose,
)
from chord_localisation_test_support import (
    build_scan,
    FIRST_STAMP,
    Harness,
    interface_node,
    NodeCase,
    pose_of,
    RANGE_NOISE,
    relative,
    room_scan,
    SECOND_STAMP,
    STEP_TOLERANCE,
    TURN_TOLERANCE,
)
import launch
import launch_testing
import launch_testing.actions
import pytest

MAP_NOISE = 0.01
NOISES = {'unset': {}, 'set': {'range_noise': RANGE_NOISE}}

TOO_SMALL_NOISE = 0.01 * RANGE_NOISE
RESTARTS = 3
STRICT = {'range_noise': TOO_SMALL_NOISE, 'max_recoveries': RESTARTS}
STRICT_ODOMETRY_NODE = 'chord_localisation_odometry_strict'
STRICT_NODE = 'chord_localisation_strict'
NO_RESTART_NODE = 'chord_localisation_no_restart'
NOISY_MAP_NODE = 'chord_localisation_noisy_map'
SEEDS = {'chord_localisation_seed_7': 7, 'chord_localisation_seed_7_too': 7,
         'chord_localisation_seed_8': 8}
MOST_RESTARTS = 20
FAILS = 'fails the acceptance test after %d restarts'

POSES = ((3.0, 2.5, 0.0), (3.08, 2.46, 0.05))
PUSH = (0.10, -0.08, 0.12)


def odometry_node(noise):
    """Return the name of the odometry node with this noise."""
    return 'chord_localisation_odometry_noise_' + noise


def amelioration_node(noise):
    """Return the name of the amelioration node with this noise."""
    return 'chord_localisation_amelioration_noise_' + noise


@pytest.mark.launch_test
def generate_test_description():
    nodes = {}
    for noise, setting in NOISES.items():
        nodes[odometry_node(noise)] = interface_node(
            {'mode': 'odometry', **setting}, odometry_node(noise))
        map_setting = {'map_noise': MAP_NOISE} if setting else {}
        nodes[amelioration_node(noise)] = interface_node(
            {'mode': 'amelioration', **setting, **map_setting},
            amelioration_node(noise))

    nodes[STRICT_ODOMETRY_NODE] = interface_node(
        {'mode': 'odometry', **STRICT}, STRICT_ODOMETRY_NODE)
    for name, setting in {
            STRICT_NODE: {},
            NO_RESTART_NODE: {'max_recoveries': 0},
            NOISY_MAP_NODE: {'map_noise': RANGE_NOISE},
            **{name: {'rng_seed': seed, 'max_recoveries': MOST_RESTARTS}
               for name, seed in SEEDS.items()}}.items():
        nodes[name] = interface_node(
            {'mode': 'amelioration', **STRICT, **setting}, name)
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


class TestRangeNoise(NodeCase):

    def step(self, node_name):
        """Return the step an odometry node measures between the two poses."""
        harness = Harness(node_name)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.call('start')

        first, second = map(build_scan, (FIRST_STAMP, SECOND_STAMP), POSES)
        harness.publish(first)
        harness.spin()
        message = harness.step_after(second)
        harness.call('stop')

        self.assertIsNotNone(message, 'the second scan led to no odometry')
        return pose_of(message.pose.pose)

    def test_odometry_matches_without_the_noise_and_with_it(self):
        """Measure the same step with range_noise unset and with it set."""
        for noise in NOISES:
            with self.subTest(range_noise=noise):
                self.assert_pose(self.step(odometry_node(noise)),
                                 relative(*POSES),
                                 STEP_TOLERANCE, TURN_TOLERANCE)

    def test_amelioration_matches_without_the_noise_and_with_it(self):
        """Correct the same estimate with the noises unset and with them set."""
        for noise in NOISES:
            with self.subTest(range_noise=noise):
                corrected = corrections_by(amelioration_node(noise), PUSH)
                self.assertEqual(len(corrected), 1)
                self.assert_pose(pose_of(corrected[0].pose.pose),
                                 TRUE_ROBOT_POSE, POSITION_TOLERANCE,
                                 heading_tolerance(
                                     room_scan(*true_sensor_pose())))


class TestAcceptance(NodeCase):

    def answer(self, node_name):
        """Return the pose and the message of one correction by a node."""
        corrected = corrections_by(node_name, PUSH)
        self.assertEqual(len(corrected), 1)

        harness = AmeliorationHarness(node_name)
        self.addCleanup(harness.destroy_node)
        harness.call('start')
        response = harness.call('correct_once')
        harness.call('stop')
        self.assertTrue(response.success, response.message)
        return pose_of(corrected[0].pose.pose), response.message

    def test_a_step_that_fails_its_test_is_published_with_a_warning(
            self, proc_output, chord_localisation_odometry_strict):
        """Publish the right step and say that it fails the test."""
        harness = Harness(STRICT_ODOMETRY_NODE)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.call('start')
        first, second = map(build_scan, (FIRST_STAMP, SECOND_STAMP), POSES)
        harness.publish(first)
        harness.spin()
        message = harness.step_after(second)

        self.assertIsNotNone(message)
        self.assert_pose(pose_of(message.pose.pose), relative(*POSES),
                         STEP_TOLERANCE, TURN_TOLERANCE)
        proc_output.assertWaitFor(FAILS % RESTARTS,
                                  process=chord_localisation_odometry_strict,
                                  timeout=10, stream='stderr')

    def test_a_correction_that_fails_its_test_says_so(
            self, proc_output, chord_localisation_strict):
        """Publish the right pose, and say in both places that it fails."""
        pose, answer = self.answer(STRICT_NODE)

        self.assert_pose(pose, TRUE_ROBOT_POSE, POSITION_TOLERANCE,
                         heading_tolerance(room_scan(*true_sensor_pose())))
        self.assertIn(FAILS % RESTARTS, answer)
        proc_output.assertWaitFor(FAILS % RESTARTS,
                                  process=chord_localisation_strict,
                                  timeout=10, stream='stderr')

    def test_a_correction_without_restarts_says_so_too(
            self, proc_output, chord_localisation_no_restart):
        """Say that a pose fails its test when no restart is allowed."""
        _, answer = self.answer(NO_RESTART_NODE)

        self.assertIn(FAILS % 0, answer)
        proc_output.assertWaitFor(FAILS % 0,
                                  process=chord_localisation_no_restart,
                                  timeout=10, stream='stderr')

    def test_the_noise_of_the_map_counts_in_the_test(self):
        """Accept a pose when the map alone explains the differences."""
        _, answer = self.answer(NOISY_MAP_NODE)

        self.assertEqual(answer, 'corrected')

    def test_a_seed_repeats_the_restarts(self):
        """
        Give the same pose for the same seed, to the last digit.

        Another seed starts the restarts elsewhere, which moves the pose by a
        fraction of its deviation.
        """
        same, same_too, other = (self.answer(name)[0] for name in SEEDS)

        self.assertEqual(same, same_too)
        self.assertNotEqual(same, other)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
