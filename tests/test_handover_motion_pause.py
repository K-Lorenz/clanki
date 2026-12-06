import json
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from arm_workspace import MotionDenied, Workspace, _joint_bounds
from brain import Brain
from real_robot import FollowFrame, PERSON_STALE, RealRobot
from roarm import CARTESIAN_PARK, FakeSerial, GRIP_HALF, REST, RoArm
from robot import FakeRobot
from vision import PersonTrack


class ReportingSerial(FakeSerial):
    """Der simulierte Arm meldet auch die zuletzt erreichten Gelenkwinkel."""
    def write(self, data):
        command = json.loads(data)
        if command["T"] == 102:
            self.joints = [command[k] for k in ("base", "shoulder", "elbow")]
        count = super().write(data)
        if command["T"] == 105:
            feedback = dict(T=1051, x=self.pos[0], y=self.pos[1], z=self.pos[2], t=self.t)
            joints = self.joints if hasattr(self, "joints") else [lo for lo, _ in _joint_bounds(self.pos, 0)]
            feedback.update(zip(("b", "s", "e"), joints))
            self.buf = json.dumps(feedback).encode() + b"\n"
        return count


class HandoverPauseTests(unittest.TestCase):
    def setUp(self):
        robot = self.robot = RealRobot.__new__(RealRobot)
        robot._handover_lock = threading.Lock()
        robot._handover_motion = None
        robot._follow_mode = SimpleNamespace(lock_target=True)
        robot.holding, robot.arm, robot.vision_mode = "pliers", "handover", "on"
        robot._arm_job = Mock()  # Einzelne Jobs kontrolliert starten, wie beim Warten auf den Arm-Lock.
        self.ready = True
        robot._recipient_ready = lambda mode: mode is robot._follow_mode and self.ready
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        robot.arm_dev = RoArm("memory", serial_cls=ReportingSerial, calibration_path=Path(folder.name) / "missing.json")
        self.device = robot.arm_dev

    def pending_release(self):
        self.robot.arm_release(require_recipient=True)
        return self.robot._arm_job.call_args.args[0]

    def test_pause_keeps_tool_pose_and_identity_and_retires_deferred_open(self):
        r = self.robot
        identity = r._follow_mode
        withdrawal = self.pending_release()
        r.pause_handover()
        r.hand_target = Mock(return_value=(310, 0, 130))
        r.arm_handover()  # Gleicher Empfänger, neues Angebot aus der bisherigen Pose.
        with patch("real_robot.threading.Thread") as follower:
            r._arm_job.call_args.args[0](self.device)
            follower.return_value.start.assert_called_once()
        withdrawal(self.device)
        self.assertIs(r._follow_mode, identity)
        self.assertEqual((r.holding, r.arm), ("pliers", "handover"))
        self.assertFalse(r.handover_opened())
        self.assertTrue(any(c["T"] == 104 for c in self.device.s.sent))
        self.assertFalse(any(c["T"] == 106 for c in self.device.s.sent))

    def test_departure_or_pause_during_last_workspace_check_blocks_open(self):
        zone = {"name": "Halter", "points_mm": [[200, 200, 100], [240, 240, 150]]}
        self.device.set_workspace(Workspace.from_record({"arm_workspace": {"zones": [zone]}}))
        for action in ("leave", "pause", "new_recipient"):
            with self.subTest(action=action):
                self.ready = True
                withdrawal = self.pending_release()
                def before_write():
                    if action == "leave":
                        self.ready = False
                    elif action == "pause":
                        self.robot.pause_handover()
                    else:
                        self.robot.set_follow_appearance("person", lock_target=True)
                with patch.object(self.device, "_start_pose", side_effect=before_write):
                    withdrawal(self.device)
                self.assertEqual(self.device.s.sent, [])
                self.assertFalse(self.robot.handover_opened())
                self.assertEqual(self.robot.holding, "pliers")

    def test_offset_at_final_workspace_check_revokes_open_with_live_brain(self):
        r = self.robot
        del r._recipient_ready
        r.vision_brain = Brain(r)
        r.scan = lambda: [(0.0, 1.0)]
        zone = {"name": "Halter", "points_mm": [[200, 200, 100], [240, 240, 150]]}
        self.device.set_workspace(Workspace.from_record({"arm_workspace": {"zones": [zone]}}))
        frame = FollowFrame(r._follow_mode, time.monotonic(), (0.0, .6), False, .1)
        r._follow_frame = frame
        withdrawal = self.pending_release()

        def move_out_of_center():
            r._follow_frame = frame._replace(stamp=time.monotonic(), image_offset=.3)

        with patch.object(self.device, "_start_pose", side_effect=move_out_of_center):
            withdrawal(self.device)

        self.assertEqual(self.device.s.sent, [])
        self.assertFalse(r.handover_opened())
        self.assertEqual((r.holding, r.arm), ("pliers", "handover"))

    def test_recent_centered_frame_can_be_read_while_brain_lock_is_busy(self):
        r = self.robot
        del r._recipient_ready
        r.vision_brain = Brain(r)
        r.vision_brain.set_follow_settings(center_tolerance=10)
        r.scan = lambda: [(0.0, 1.0)]
        frame = FollowFrame(r._follow_mode, time.monotonic(), (0.0, .6), False, .09)
        r._follow_frame = frame
        with ThreadPoolExecutor(max_workers=1) as pool:
            with r.vision_brain._control_lock:
                self.assertTrue(pool.submit(r._recipient_ready, r._follow_mode).result(timeout=1))
        for update in ({"ambiguous": True}, {"image_offset": None}, {"image_offset": .15},
                       {"stamp": time.monotonic() - PERSON_STALE - .1}):
            with self.subTest(update=update):
                r._follow_frame = frame._replace(**update)
                self.assertFalse(r._recipient_ready(r._follow_mode))

    def test_interrupted_reoffer_does_not_report_the_previous_offer_as_ready(self):
        r = self.robot
        r.arm_handover()
        r.pause_handover()
        r._arm_job.call_args.args[0](self.device)
        self.assertEqual((r.holding, r.arm), ("pliers", "holding"))
        self.assertEqual(self.device.s.sent, [])

    def test_open_retires_follower_and_survives_pause_until_confirmed_home(self):
        r = self.robot
        old_offer = r._begin_handover()
        withdrawal = self.pending_release()
        self.assertTrue(old_offer.stopped.is_set())
        self.assertFalse(r.handover_opened())
        real_write = self.device.s.write
        def watch_retraction(data):
            if json.loads(data)["T"] == 102:
                self.assertTrue(r.handover_opened())
                self.assertNotEqual(r.arm, "home")
                self.ready = False
                r.pause_handover()
                self.assertTrue(r.handover_opened())
            return real_write(data)
        with patch.object(self.device.s, "write", side_effect=watch_retraction):
            withdrawal(self.device)
        opens = [c["cmd"] for c in self.device.s.sent if c["T"] == 106]
        self.assertEqual(opens, [GRIP_HALF])
        self.assertEqual(tuple(self.device.s.joints), REST)
        self.assertEqual((r.holding, r.arm, r.handover_opened()), (None, "home", True))
        self.ready = True
        r.arm_release(require_recipient=True)
        self.assertEqual(r._arm_job.call_count, 1)
        r.set_follow_appearance("person", lock_target=True)
        self.assertFalse(r.handover_opened())

    def test_recipient_switch_waits_for_an_open_started_during_selection_setup(self):
        r = self.robot
        previous = r._follow_mode
        r._begin_handover()  # Altes Angebot läuft, während die neue Auswahl vorbereitet wird.
        preparing, resume_switch = threading.Event(), threading.Event()
        writing, finish_write, at_switch = threading.Event(), threading.Event(), threading.Event()
        write = self.device.s.write

        def make_track():
            preparing.set()
            self.assertTrue(resume_switch.wait(3))
            return PersonTrack()

        def begin_selection():
            r.set_follow_appearance("white_cap", lock_target=True)
            at_switch.set()

        def serial_write(data):
            if json.loads(data)["T"] == 106:
                writing.set()
                self.assertTrue(finish_write.wait(3))
            return write(data)

        with ThreadPoolExecutor(2) as pool, patch("vision.PersonTrack", side_effect=make_track), \
                patch.object(self.device.s, "write", side_effect=serial_write):
            change = pool.submit(begin_selection)
            try:
                self.assertTrue(preparing.wait(2))
                release = self.pending_release()
                motion = r._handover_motion
                opening = pool.submit(release, self.device)
                self.assertTrue(writing.wait(2))
                cancel = motion.cancel

                def cancel_latest_open():
                    at_switch.set()
                    cancel()

                with patch.object(motion, "cancel", side_effect=cancel_latest_open):
                    resume_switch.set()
                    self.assertTrue(at_switch.wait(2))
                    self.assertIs(r._follow_mode, previous)
                    self.assertFalse(motion.opened.is_set())  # UART-Schreiben noch nicht abgeschlossen
                    finish_write.set()
                    change.result(timeout=2)
                opening.result(timeout=2)
            finally:
                resume_switch.set()
                finish_write.set()
        self.assertTrue(motion.opened.is_set())
        self.assertFalse(r.handover_opened())
        self.assertIsNone(r._begin_handover(release_to=previous))  # alter, noch wartender Auftrag

    def test_partial_uart_write_and_empty_jaw_do_not_confirm_a_handoff(self):
        self.robot.dropped = True
        withdrawal = self.pending_release()
        with patch.object(self.device.s, "write", return_value=2), self.assertRaises(OSError):
            withdrawal(self.device)
        self.assertFalse(self.robot.handover_opened())
        self.assertEqual((self.robot.holding, self.robot.arm), ("pliers", "handover"))

    def test_missing_park_feedback_preserves_open_receipt_without_marking_home(self):
        withdrawal = self.pending_release()
        with patch.object(self.device, "feedback", return_value=None), self.assertRaises(MotionDenied):
            withdrawal(self.device)
        self.assertTrue(self.robot.handover_opened())
        self.assertNotEqual(self.robot.arm, "home")

    def test_scoped_release_with_workspace_uses_measured_cartesian_park(self):
        zone = {"name": "Schrank", "points_mm": [[-490, 345, -450], [-425, 412, -300]]}
        self.device.set_workspace(Workspace.from_record({"arm_workspace": {"zones": [zone]}}))
        self.pending_release()(self.device)
        self.assertEqual(self.device.position(), CARTESIAN_PARK)
        self.assertEqual((self.robot.arm, self.robot.handover_opened()), ("home", True))
        self.assertFalse(any(c["T"] == 102 for c in self.device.s.sent))

    def test_simulated_open_belongs_to_exactly_one_selection(self):
        robot = FakeRobot()
        robot.person_pos = [robot.x + .7, robot.y]
        robot.set_follow_appearance("person", lock_target=True)
        robot.holding, robot.arm = "pliers", "handover"
        robot.pause_handover()
        self.assertEqual(robot.holding, "pliers")
        self.assertFalse(robot.handover_opened())
        robot.arm_release(require_recipient=True)
        robot.pause_handover()
        self.assertTrue(robot.handover_opened())
        self.assertTrue(robot.busy())
        robot.set_follow_appearance("person", lock_target=True)
        self.assertFalse(robot.handover_opened())
