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
The nodes on a robot whose transform tree places its laser.

The tree is the usual one. The wheel odometry places the robot, and the robot
places the laser, all with the frame names that the package ships. A frame has
one parent only. A node in odometry mode that published the laser itself below
its own frame would cut it off from the robot, and whoever looks the laser up
afterwards would no longer find it: the correcting node beside it, and the node
itself when it starts from the wheel odometry.
"""

import unittest

from chord_amelioration_test_support import (
    AmeliorationHarness,
    POSITION_TOLERANCE,
    ROBOT_FRAME,
    SENSOR_ON_ROBOT,
    TRUE_ROBOT_POSE,
)
from chord_localisation_test_support import (
    compose,
    Harness,
    interface_node,
    NODE_NAME,
    NodeCase,
    noisy,
    planar_transform,
    pose_of,
    relative,
    room_scan,
    scan_message,
    SENSOR_FRAME,
    shipped_parameters,
    stamp_of,
    STEP_TOLERANCE,
    TURN_TOLERANCE,
)
import launch
import launch_testing
import launch_testing.actions
import pytest
from tf2_msgs.msg import TFMessage

AMELIORATION_NODE = 'chord_localisation_amelioration'
WHEEL_NODE = 'chord_localisation_wheel'
ODOM_FRAME = 'odom'

SCANS = 5
SHORT_STEP = (0.05, 0.02, 0.03)
LONG_STEP = (0.35, 0.25, 0.2)
ESTIMATE_ERROR = (0.08, -0.06, 0.05)
HEADING_TOLERANCE = 0.03


@pytest.mark.launch_test
def generate_test_description():
    nodes = {
        NODE_NAME: interface_node(shipped_parameters('params_odometry.yaml')),
        AMELIORATION_NODE: interface_node(
            shipped_parameters('params_amelioration.yaml'),
            AMELIORATION_NODE),
        WHEEL_NODE: interface_node({'mode': 'odometry',
                                    'start_from_wheel_odometry': True},
                                   WHEEL_NODE),
    }
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


class RobotCase(NodeCase):
    """Drives the robot past one node in odometry mode."""

    node_name = NODE_NAME
    first_index = 0

    def setUp(self):
        self.odometry = Harness(self.node_name)
        self.addCleanup(self.odometry.destroy_node)
        self.correction = AmeliorationHarness(AMELIORATION_NODE)
        self.addCleanup(self.correction.destroy_node)
        self.transform_publisher = self.odometry.create_publisher(
            TFMessage, '/tf', 10)
        self.odometry.wait_for_connection()
        self.correction.wait_for_connection()
        for node_name in (AMELIORATION_NODE, WHEEL_NODE):
            self.odometry.wait_for_subscriber(self.transform_publisher,
                                              node_name)
        self.correction.publish_sensor_placement()
        self.correction.publish_map(stamp_of(0))
        self.correction.spin(1.0)

    def step_to(self, index, robot):
        """
        Move the robot, and return the step that its scan leads to.

        The transform of the robot goes out before the scan does.
        """
        stamp = stamp_of(self.first_index + index)
        self.transform_publisher.publish(TFMessage(transforms=[
            planar_transform(ODOM_FRAME, ROBOT_FRAME, robot, stamp=stamp)]))
        self.odometry.spin(0.3)

        ranges = noisy(room_scan(*compose(robot, SENSOR_ON_ROBOT)), seed=index)
        scan = scan_message(stamp, ranges, frame_id=SENSOR_FRAME)
        if index == 0:
            self.odometry.publish(scan)
            self.odometry.spin()
            return None
        return self.odometry.step_after(scan, 5.0)


class TestBothModesOnOneRobot(RobotCase):

    def test_corrections_go_on_while_the_odometry_publishes(self):
        """Correct an estimate at every scan that the odometry matches."""
        self.odometry.call('start')
        self.correction.call('start')

        robot = TRUE_ROBOT_POSE
        for index in range(SCANS):
            step = self.step_to(index, robot)
            if index > 0:
                self.assertIsNotNone(step, 'a scan led to no odometry')
                self.assertEqual(step.child_frame_id, SENSOR_FRAME)
            self.correction.spin(0.3)

            self.correction.clear()
            self.correction.publish_estimate(
                stamp_of(index), compose(robot, ESTIMATE_ERROR))
            self.correction.spin_until(lambda: self.correction.corrected, 3.0)
            self.assertEqual(
                len(self.correction.corrected), 1,
                'no correction came after %d steps of the odometry' % index)
            self.assert_pose(
                pose_of(self.correction.corrected[0].pose.pose), robot,
                POSITION_TOLERANCE, HEADING_TOLERANCE)
            robot = compose(robot, SHORT_STEP)

        self.odometry.call('stop')
        self.correction.call('stop')


class TestWheelStartOnOneRobot(RobotCase):

    node_name = WHEEL_NODE
    first_index = SCANS

    def test_every_match_starts_from_the_motion_of_the_wheels(self):
        """
        Measure one long step after another.

        Each one is too long to be reached from the last pose, so each one
        needs the laser in the frame of the wheel odometry.
        """
        self.odometry.call('start')

        laser = compose(TRUE_ROBOT_POSE, SENSOR_ON_ROBOT)
        from_laser_to_robot = relative(SENSOR_ON_ROBOT, (0.0, 0.0, 0.0))
        for index in range(SCANS - 1):
            step = self.step_to(index, compose(laser, from_laser_to_robot))
            if index > 0:
                self.assertIsNotNone(step, 'a long step led to no odometry')
                self.assert_pose(pose_of(step.pose.pose), LONG_STEP,
                                 STEP_TOLERANCE, TURN_TOLERANCE,
                                 'at step %d' % index)
            laser = compose(laser, LONG_STEP)

        self.odometry.call('stop')


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
