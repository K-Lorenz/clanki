import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from brain import Brain
from real_robot import RealRobot, arm_recovery_status
from roarm import FakeSerial, RoArm


class ParkSerial(FakeSerial):
    short_write = False

    def write(self, data):
        sent = super().write(data)
        if self.short_write and json.loads(data)["T"] != 105:
            return sent - 1
        return sent


class StartupParkTests(unittest.TestCase):
    def setUp(self):
        self.arm = RoArm("test", serial_cls=ParkSerial)
        robot = self.robot = RealRobot.__new__(RealRobot)
        robot.arm_dev, robot.arm, robot.holding = self.arm, "home", None
        robot.manual_grip, robot.dropped = False, False
        robot.arm_error = robot.arm_block_reason = robot.arm_park_notice = None
        robot._arm_jobs, robot._busy_until = 0, 0
        robot._arm_lock = threading.Lock()
        robot.v = robot.w = 0
        robot.vision_mode, robot.table_dets = "auto", []
        robot.vision_brain = self.brain = Brain(robot)

    def start_park(self):
        with patch("real_robot.threading.Thread", side_effect=lambda *, target, daemon: SimpleNamespace(start=target)):
            self.robot._arm_job(self.robot._initial_park, 0)
        self.assertEqual(self.robot._arm_jobs, 0)

    def actuator_commands(self):
        return [cmd for cmd in self.arm.s.sent if cmd["T"] != 105]

    def test_clear_start_parks_once_and_stays_home(self):
        self.start_park()
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [102])
        self.assertEqual(self.robot.arm, "home")
        self.assertIsNone(self.robot.arm_error)
        self.assertFalse(self.robot.manual_grip)

    def test_unavailable_feedback_and_possible_load_keep_the_real_lock(self):
        with patch.object(self.arm, "feedback", return_value=None):
            self.start_park()
        self.assertEqual(self.robot.arm, "blocked")
        self.assertTrue(self.robot.manual_grip)
        self.assertIn("Positionsrückmeldung", self.robot.arm_block_reason)
        self.assertEqual(self.actuator_commands(), [])

        self.robot.arm = "home"
        self.arm.s.t = 2.45
        self.start_park()
        self.assertEqual(self.robot.arm, "blocked")
        self.assertIn("teilweise geschlossen", self.robot.arm_block_reason)
        self.assertEqual(self.actuator_commands(), [])

    def test_missing_position_after_a_sent_park_command_stays_blocked(self):
        with patch.object(self.arm, "wait", return_value=None):
            self.start_park()
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [102])
        self.assertEqual(self.robot.arm, "blocked")
        self.robot.arm_error = None  # The Brain consumes the notification, but operators still need the cause.
        self.assertIn("Nach der Parkfahrt fehlt", arm_recovery_status(self.robot))

    def test_incomplete_park_transmission_is_reported_as_actuator_failure(self):
        self.arm.s.short_write = True
        self.start_park()
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [102])
        self.assertEqual(self.robot.arm, "blocked")
        self.assertIn("unvollständig", self.robot.arm_block_reason)
