import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from arm_workspace import MotionDenied, Workspace, WorkspaceCollision, _joint_bounds
from brain import Brain
from real_robot import (ARMCAL, RealRobot, armcal_action, calibration_access, calibration_blocks,
                        calibration_status, operator_controls, status_text)
from roarm import FakeSerial, RoArm


class ParkSerial(FakeSerial):
    short_write = False

    def write(self, data):
        sent = super().write(data)
        cmd = json.loads(data)
        if cmd["T"] == 105:
            feedback = json.loads(self.buf.splitlines()[-1])
            feedback.update(zip(("b", "s", "e"), (lo for lo, _ in _joint_bounds(self.pos, 0.0))))
            self.buf = json.dumps(feedback).encode() + b"\n"
        elif self.short_write:
            return sent - 1
        return sent


class StartupParkTests(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.arm = RoArm("test", serial_cls=ParkSerial, calibration_path=Path(directory) / "calib.json")
        robot = self.robot = RealRobot.__new__(RealRobot)
        robot.arm_dev, robot.arm, robot.holding = self.arm, "home", None
        robot.manual_grip, robot.dropped = False, False
        robot.arm_error = robot.arm_block_reason = robot.arm_park_notice = None
        robot._arm_jobs, robot._busy_until = 0, 0
        robot._arm_lock = threading.Lock()
        robot.v = robot.w = 0
        robot.vision_mode, robot.table_dets = "auto", []
        robot.vision_brain = self.brain = Brain(robot)
        self.enterContext(patch.dict(ARMCAL, {"pairs": [], "arm": None, "loose": False, "msg": ""}, clear=True))

    def set_display(self, lower, upper):
        self.arm.set_workspace(Workspace.from_record({"arm_workspace": {"zones": [
            {"name": "Display", "points_mm": [lower, upper]},
        ]}}))

    def start_park(self):
        with patch("real_robot.threading.Thread", side_effect=lambda *, target, daemon: SimpleNamespace(start=target)):
            self.robot._arm_job(self.robot._initial_park, 0)
        self.assertEqual(self.robot._arm_jobs, 0)

    def actuator_commands(self):
        return [cmd for cmd in self.arm.s.sent if cmd["T"] != 105]

    def test_swept_display_collision_reports_exact_reason_without_actuating(self):
        self.set_display([100, -2, 40], [102, 2, 42])
        self.arm.check_stationary()  # The measured start is clear. Only the proposed park path overlaps.
        self.start_park()
        self.assertEqual(self.actuator_commands(), [])
        self.assertEqual(self.robot.arm, "unparked")
        self.assertIsNone(self.robot.arm_error)
        self.assertIsNone(self.robot.holding)
        self.assertFalse(self.robot.manual_grip)

        controls = operator_controls(self.robot, self.brain, True)
        self.assertEqual(controls["grip_action"], "grip")
        self.assertTrue(controls["torque_available"])
        self.assertIn("Unterarm oder sein Bewegungsweg berührt Sperrbereich „Display“", controls["status"])
        self.assertIn("Display", calibration_status(self.robot)["message"])
        self.assertEqual(status_text(self.robot, self.brain), "Arm nicht geparkt")
        blocks = calibration_blocks(self.robot)
        self.assertIsNone(blocks["move_point"])
        self.assertIn("Display", blocks["grip"])
        self.assertIn("Display", blocks["auto"])

    def test_recovery_keeps_normal_torque_check_when_current_pose_is_blocked(self):
        self.set_display([234, -1, 232], [240, 2, 239])
        self.start_park()
        self.assertEqual(self.robot.arm, "unparked")
        with calibration_access(self.robot, "loose"):
            armcal_action(self.robot, "loose", {})
        self.assertEqual(self.actuator_commands(), [{"T": 210, "cmd": 0}])
        self.assertTrue(ARMCAL["loose"])
        with calibration_access(self.robot, "reset"), self.assertRaisesRegex(MotionDenied, "Halteziel"):
            armcal_action(self.robot, "reset", {})
        self.assertEqual(self.actuator_commands(), [{"T": 210, "cmd": 0}])
        self.assertEqual(self.robot.arm, "unparked")

    def test_safe_torque_recovery_does_not_repeat_the_startup_park(self):
        self.set_display([100, -2, 40], [102, 2, 42])
        self.start_park()
        with calibration_access(self.robot, "loose"):
            armcal_action(self.robot, "loose", {})
        with calibration_access(self.robot, "reset"):
            armcal_action(self.robot, "reset", {})
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [104, 210, 210])
        self.assertEqual(self.robot.arm, "unparked")
        self.assertFalse(ARMCAL["loose"])

    def test_unavailable_feedback_and_possible_load_keep_the_real_lock(self):
        with patch.object(self.arm, "feedback", return_value=None):
            self.start_park()
        self.assertEqual(self.robot.arm, "blocked")
        self.assertTrue(self.robot.manual_grip)
        self.assertIn("Positionsrückmeldung", calibration_blocks(self.robot)["loose"])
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
        self.assertIn("Nach der Parkfahrt fehlt", operator_controls(self.robot, self.brain, True)["status"])

    def test_collision_found_after_a_write_is_not_classified_as_no_motion(self):
        def late_denial(*, require_feedback):
            self.arm.move(235, 0, 240)
            raise WorkspaceCollision("Unterarm berührt Sperrbereich „Display“.")

        with patch.object(self.arm, "rest", side_effect=late_denial):
            self.start_park()
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [104])
        self.assertEqual(self.robot.arm, "blocked")
        self.assertTrue(self.robot.manual_grip)
        self.assertIsNone(self.robot.arm_park_notice)

    def test_incomplete_park_transmission_is_reported_as_actuator_failure(self):
        self.arm.s.short_write = True
        self.start_park()
        self.assertEqual([cmd["T"] for cmd in self.actuator_commands()], [102])
        self.assertEqual(self.robot.arm, "blocked")
        self.assertIn("unvollständig", self.robot.arm_block_reason)
