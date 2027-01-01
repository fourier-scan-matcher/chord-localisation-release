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
The contract a freshly started node honours, once.

These properties are about a node that has never been started and has never seen
a scan, so they need an untouched node and cannot share one with the other
behaviour tests. They live in their own launch for that reason. The node runs
with the shipped odometry file. One case drives the node and the other only
reads its parameters, so the node is still untouched when it is driven.
"""

import unittest

from chord_localisation_test_support import (
    build_scan,
    FIRST_STAMP,
    Harness,
    interface_node,
    NODE_NAME,
    NodeCase,
    SECOND_STAMP,
    shipped_parameters,
)
import launch
import launch_testing
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    node = interface_node(shipped_parameters('params_odometry.yaml'))
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {NODE_NAME: node},
    )


class TestStartupContract(NodeCase):

    def setUp(self):
        self.harness = Harness()
        self.harness.wait_for_connection()
        self.harness.spin(0.5)

    def tearDown(self):
        self.harness.destroy_node()

    def test_the_startup_contract(self):
        """Give no output before the start, nor for the first scan after it."""
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.harness.publish(build_scan(SECOND_STAMP, (3.02, 2.5, 0.0)))
        self.harness.spin()

        self.assertEqual(self.harness.odometry, [],
                         'the node produced output before it was started')

        self.harness.call('start')
        self.harness.clear()

        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 0,
                         'the first scan has nothing to be matched against, '
                         'so it must produce nothing')

        self.harness.publish(build_scan(SECOND_STAMP, (3.02, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 1)
        self.assertEqual(len(self.harness.poses), 1)
        self.assertEqual(len(self.harness.paths), 1)
        self.assertEqual(len(self.harness.transforms), 1)

    def test_the_shipped_odometry_settings(self):
        """Run with the keyframes, the start and the limits of the file."""
        expected = {
            'keyframe_distance': 0.50,
            'keyframe_angle': 0.0873,
            'keyframe_overlap': 0.0,
            'keyframe_seen_share': 0.5,
            'keyframe_replacement_share': 0.518,
            'start_from_previous_motion': True,
            'max_speed': 0.0,
            'max_turn_rate': 0.0,
        }

        self.assertEqual(self.harness.read_parameters(list(expected)),
                         expected)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
