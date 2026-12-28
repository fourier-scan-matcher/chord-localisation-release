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
What a node in the correcting mode does before it has been given anything.

These cases need a node that has never received a map and never received a
scan, and neither state can be recovered once one has arrived: the node holds
the newest of each for the rest of its life. So they launch their own node
rather than sharing the one the behaviour cases drive, which is the same reason
the initial pose cases launch their own. The node runs with the shipped
amelioration file.

The order the cases run in is therefore load bearing and is written into their
names, since the map case leaves a node that has a map and the scan case leaves
one that has a scan. The fourth case starts a second node, after the map went
out. The fifth case has a node of its own that waits long for a transform.
"""

from chord_amelioration_test_support import AmeliorationHarness, displaced
from chord_localisation_test_support import (
    interface_node,
    NodeCase,
    shipped_parameters,
)
import launch
import launch_testing.actions
from launch_testing.tools import launch_process
import pytest

AMELIORATION_NODE = 'chord_localisation_amelioration'
LATE_NODE = 'chord_localisation_late'
WAITING_NODE = 'chord_localisation_waiting'

LATE_FRAME = 'late_laser_link'
TIMEOUT = 2.0

FIRST = (1700000000, 0)
SECOND = (1700000000, 200000000)
THIRD = (1700000000, 400000000)


@pytest.mark.launch_test
def generate_test_description():
    node = interface_node(shipped_parameters('params_amelioration.yaml'),
                          AMELIORATION_NODE)
    waiting = interface_node({'mode': 'amelioration',
                              'tf_lookup_timeout': TIMEOUT}, WAITING_NODE)
    return (
        launch.LaunchDescription(
            [node, waiting, launch_testing.actions.ReadyToTest()]),
        {AMELIORATION_NODE: node, WAITING_NODE: waiting},
    )


class TestAmeliorationStartup(NodeCase):

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.harness = AmeliorationHarness(AMELIORATION_NODE)
        cls.harness.wait_for_connection()
        cls.harness.publish_sensor_placement()
        cls.harness.spin(1.0)
        cls.harness.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.harness.call('stop')
        cls.harness.destroy_node()
        super().tearDownClass()

    def test_1_an_estimate_before_any_map_is_refused(self):
        """Refuse an estimate and name the map topic that gave no map."""
        self.harness.clear()
        self.harness.publish_estimate(FIRST, displaced((0.10, 0.0, 0.0)))
        self.harness.spin(2.0)

        self.assertEqual(self.harness.corrected, [])

        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        self.assertIn('no map', response.message)
        self.assertIn('/map', response.message)

    def test_2_an_estimate_before_any_scan_is_refused(self):
        """Refuse an estimate and name the scan topic that gave no scan."""
        self.harness.publish_map(FIRST)
        self.harness.spin(1.0)
        self.harness.clear()

        self.harness.publish_estimate(SECOND, displaced((0.10, 0.0, 0.0)))
        self.harness.spin(2.0)

        self.assertEqual(self.harness.corrected, [])

        response = self.harness.call('correct_once')
        self.assertFalse(response.success)
        self.assertIn('no scan', response.message)
        self.assertIn('/base_scan', response.message)

    def test_3_with_both_in_hand_the_node_corrects(self):
        """
        Correct as soon as both a map and a scan are in hand.

        This is the other half of the two cases above: what they assert is
        missing is genuinely all that was missing, so the same node answers as
        soon as it has both.
        """
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)
        self.harness.clear()

        self.harness.publish_estimate(THIRD, displaced((0.10, -0.08, 0.0)))
        self.harness.spin(3.0)

        self.assertEqual(len(self.harness.corrected), 1)

    def test_4_a_map_from_before_the_start_of_a_node_is_used(
            self, launch_service, proc_info, proc_output):
        """
        Correct in a node that starts after the map was published.

        Only a latched map reaches such a node, and no map goes out again.
        """
        late = interface_node({'mode': 'amelioration'}, LATE_NODE)
        with launch_process(launch_service, late, proc_info, proc_output):
            harness = AmeliorationHarness(LATE_NODE)
            self.addCleanup(harness.destroy_node)
            harness.wait_for_connection()
            harness.spin(1.0)

            corrected = harness.correct((0.10, -0.08, 0.0), THIRD, FIRST)
            self.assertEqual(len(corrected), 1)

    def test_5_a_stop_holds_for_a_correction_that_waits(self):
        """
        Publish nothing for an estimate whose transform comes after a stop.

        The estimate was taken before the stop, and the correction waits for
        the placement of the laser. The same estimate is corrected after the
        next start, so nothing but the stop held it back.
        """
        harness = AmeliorationHarness(WAITING_NODE)
        self.addCleanup(harness.destroy_node)
        harness.wait_for_connection()
        harness.spin(1.0)
        harness.call('start')
        harness.publish_scan(FIRST, frame_id=LATE_FRAME)
        harness.spin(0.5)
        harness.publish_estimate(THIRD, displaced((0.10, -0.08, 0.0)))
        harness.spin(0.3)

        self.assertTrue(harness.call('stop').success)
        harness.publish_sensor_placement(mountings=((LATE_FRAME, 0.0),))
        harness.spin(TIMEOUT + 0.5)
        self.assertEqual(harness.corrected, [],
                         'the node published a pose after it was stopped')

        harness.call('start')
        harness.publish_estimate(THIRD, displaced((0.10, -0.08, 0.0)))
        self.assertTrue(harness.spin_until(lambda: harness.corrected, 5.0))
