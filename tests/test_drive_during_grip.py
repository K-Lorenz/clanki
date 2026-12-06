import threading
import unittest
from unittest.mock import Mock, patch

from brain import Brain
from lidar import BINS, bin_angle
from real_robot import GRIP_DRIVE_SPEED, RealRobot
from roarm import RoArm
from robot import FakeRobot


class DriveDuringGripTest(unittest.TestCase):
    def test_manual_pad_needs_opt_in_and_does_not_cancel_pick(self):
        robot = FakeRobot()
        robot.drive_during_grip = Mock(return_value=True)
        brain = Brain(robot)
        brain.state, brain.goal = "PICK", "bring"

        self.assertFalse(brain.drive_manually(0.15, 0))
        robot.drive_during_grip.assert_not_called()
        brain.set_follow_settings(drive_while_gripping=True)
        self.assertTrue(brain.drive_manually(0.15, 0))
        robot.drive_during_grip.assert_called_once_with(0.15, 0)
        self.assertTrue(brain.q.empty())
        self.assertEqual((brain.state, brain.goal), ("PICK", "bring"))

        brain.state = "HANDOVER"
        self.assertFalse(brain.drive_manually(0.15, 0))
        self.assertEqual(robot.drive_during_grip.call_count, 1)

    def test_waiting_recipient_blocks_pad_with_stationary_arm_and_tool(self):
        robot = FakeRobot()
        robot.drive_during_grip = Mock(return_value=True)
        robot.arm, robot.holding = "holding", "pliers"
        brain = Brain(robot)
        brain.state, brain.goal = "WAIT_RECIPIENT", "bring"

        for enabled in (False, True):
            with self.subTest(drive_while_gripping=enabled):
                brain.set_follow_settings(drive_while_gripping=enabled)
                self.assertFalse(brain.drive_manually(0.2, 0.4))
                self.assertEqual((robot.v, robot.w), (0, 0))
                self.assertTrue(brain.q.empty())
                self.assertEqual(brain.state, "WAIT_RECIPIENT")
        robot.drive_during_grip.assert_not_called()

    def test_pad_cannot_overwrite_brake_during_delivery_pause(self):
        robot = FakeRobot()
        robot.arm, robot.holding = "holding", "pliers"
        robot.drive_during_grip = Mock(return_value=True)
        brain = Brain(robot)
        brain.state, brain.goal = "PICK", "bring"
        brain.set_follow_settings(drive_while_gripping=True)
        robot.pause_handover = lambda: self.assertFalse(brain.drive_manually(0.15, 0))

        brain._pause_delivery()

        robot.drive_during_grip.assert_not_called()
        self.assertEqual(brain.state, "WAIT_RECIPIENT")
        self.assertEqual((robot.v, robot.w), (0, 0))

    def test_unparked_arm_blocks_manual_and_autonomous_drive(self):
        robot = FakeRobot()
        robot.arm = "unparked"
        brain = Brain(robot)

        self.assertFalse(brain.drive_manually(0.15, 0))
        self.assertIn("Ruhepose", brain.follow())
        self.assertIn("Ruhepose", brain.come())
        self.assertTrue(brain.q.empty())
        self.assertEqual((robot.v, robot.w), (0, 0))

    def test_hardware_gate_caps_speed_and_brakes_on_loss_of_clearance_or_window(self):
        robot = RealRobot.__new__(RealRobot)
        robot._grip_drive_lock = threading.RLock()
        robot._grip_drive_open = robot._grip_driving = False
        robot.base = object()
        robot.v = 0.0
        robot.measured_scan = Mock(return_value=[(bin_angle(i), 2.0) for i in range(BINS)])

        def drive(v, w):
            robot.v = v

        robot.drive = Mock(side_effect=drive)
        self.assertFalse(robot.drive_during_grip(0.2, 0))
        with robot._grip_drive_window():
            self.assertFalse(robot.drive_during_grip(0.2, 0.2))
            self.assertTrue(robot.drive_during_grip(-0.2, 0))
            robot.drive.assert_called_with(-GRIP_DRIVE_SPEED, 0)
            clear = robot.measured_scan.return_value
            robot.measured_scan.return_value = []
            self.assertFalse(robot.drive_during_grip(-0.2, 0))
            robot.drive.assert_called_with(0, 0)
            robot.measured_scan.return_value = clear
            self.assertTrue(robot.drive_during_grip(0.2, 0))
            robot.drive.assert_called_with(GRIP_DRIVE_SPEED, 0)
        robot.drive.assert_called_with(0, 0)
        self.assertFalse(robot.drive_during_grip(0.2, 0))

    def test_pick_allows_base_motion_only_during_jaw_closure(self):
        arm = Mock()
        arm.holding.return_value = True
        window = Mock()
        window.__enter__ = Mock()
        window.__exit__ = Mock()
        trace = []
        window.__enter__.side_effect = lambda: trace.append("enter")
        window.__exit__.side_effect = lambda *args: trace.append("exit")
        arm.grip.side_effect = lambda closed, **_: trace.append("close" if closed else "open")
        arm.move.side_effect = lambda *args, **kwargs: trace.append("move")
        with patch("roarm.time.sleep"):
            self.assertTrue(RoArm.pick(arm, 210, 0, grip_window=lambda: window))
        self.assertEqual(trace, ["open", "move", "move", "enter", "close", "exit", "move", "move"])
