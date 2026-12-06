import math
import threading
import time
import unittest
from types import SimpleNamespace

from brain import Brain, FIST_OFFER_SECONDS
from real_robot import HAND_STALE, RealRobot, drive_page
from robot import FIST_CLEARANCE_MM, FakeRobot
from run import command


class OperatorTests(unittest.TestCase):
    def setUp(self):
        self.t = 0.0
        self.r = FakeRobot(clock=lambda: self.t)
        self.messages = []
        self.b = Brain(self.r, self.messages.append)
        self.r.person_pos = [self.r.x + 0.76, self.r.y]

    def advance(self, seconds):
        for _ in range(round(seconds / .05)):
            self.t += .05
            self.b.tick(.05)

    def test_simulation_places_one_slow_stroke_and_waits_for_the_human(self):
        start = self.r.gripper_mm
        command(self.b, "fistbump")
        self.advance(.05)
        self.advance(.5)
        self.assertAlmostEqual(math.dist(start, self.r.gripper_mm), 10.0)
        # Die Hand wandert zur Seite. Der Greifer ändert seine einmal gewählte Richtung nicht.
        self.r.person_pos[1] += .04
        self.advance(.6)
        offered = self.r.gripper_mm
        self.assertAlmostEqual(math.dist(start, offered), 20.0)
        self.assertAlmostEqual(start[1], offered[1])
        self.assertGreaterEqual(math.dist(offered, self.r._seen_hand_mm()), FIST_CLEARANCE_MM)
        self.assertIn("bereit", command(self.b, "armstatus"))
        self.advance(FIST_OFFER_SECONDS)
        self.assertEqual(self.b.state, "IDLE")
        self.assertEqual(self.r.gripper_mm, offered)
        self.assertTrue(self.r.manual_grip)
        self.assertIsNone(self.r.holding)

    def test_stop_or_lost_hand_freezes_intermediate_pose(self):
        for reason in ("stop", "loss"):
            with self.subTest(reason=reason):
                self.setUp()
                command(self.b, "fistbump")
                self.advance(.4)
                partial = self.r.gripper_mm
                if reason == "stop":
                    self.b.stop()
                else:
                    self.r.person_pos = [self.r.x - 1, self.r.y]
                self.advance(2)
                self.assertEqual(self.b.state, "IDLE")
                self.assertEqual(self.r.gripper_mm, partial)
                self.assertIsNone(self.r._fist_stroke)

    def test_operator_reopen_does_not_call_handover_or_move_xyz(self):
        start = self.r.gripper_mm
        command(self.b, "grip")
        self.advance(.05)
        self.assertTrue(self.r.manual_grip)
        command(self.b, "release")
        self.advance(.05)
        self.assertFalse(self.r.manual_grip)
        self.assertEqual(start, self.r.gripper_mm)
        self.r.holding = "ratchet"
        self.assertIn("Werkzeug", command(self.b, "fistbump"))
        self.assertIn("Werkzeug", command(self.b, "grip"))

    def test_stop_supersedes_operator_command_still_in_queue(self):
        self.b.grip()
        self.b.stop()
        self.advance(.1)
        self.assertFalse(self.r.manual_grip)
        self.assertEqual(self.b.state, "IDLE")


class StationaryHardwareTests(unittest.TestCase):
    def setUp(self):
        self.fb = dict(x=270, y=0, z=120, t=3.14)
        self.actions = []
        self.r = RealRobot.__new__(RealRobot)
        self.r._arm_lock = threading.Lock()
        self.r._fist_pose = None
        self.r.manual_grip = False
        self.r.arm = "home"
        self.r.v = self.r.w = 0
        self.r.holding = None
        self.r.busy = lambda: False
        self.hand = (530, 15, 140)
        self.r.hand_target = lambda *, measured: self.hand if measured else self.fail("kein Fallback")

        def grip(closed, *, opening):
            self.actions.append(("grip", closed))
            self.fb["t"] = 3.14 if closed else opening

        self.r.arm_dev = SimpleNamespace(
            check_stationary=lambda: (270, 0, 120), feedback=lambda: dict(self.fb),
            settle=lambda **kwargs: ((270, 0, 120), .15),
            grip=grip, move=lambda *args: self.fail("Keine kartesische Fahrt am Menschen"))

    def test_real_offer_is_stationary_and_holds_exclusive_arm_access(self):
        self.r.offer_fistbump()
        self.assertTrue(self.r.fistbump_ready())
        self.assertTrue(self.r._arm_lock.locked())
        self.hand = None
        with self.assertRaises(ValueError):
            self.r.fistbump_ready()
        self.r.end_fistbump()
        self.assertEqual(self.actions, [])
        self.assertFalse(self.r._arm_lock.locked())

    def test_operator_prepares_empty_grip_and_recovers_in_place(self):
        self.fb["t"] = 1.57
        with self.assertRaisesRegex(ValueError, "Greifen"):
            self.r.offer_fistbump()
        self.r.operator_grip(True)
        self.r.offer_fistbump()
        self.r.end_fistbump()
        self.r.arm = "blocked"
        self.r.operator_grip(False)
        self.assertFalse(self.r.manual_grip)
        self.assertEqual(self.r.arm, "home")
        self.assertEqual(self.actions, [("grip", True), ("grip", False)])

    def test_operator_can_grip_placed_object_and_keeps_control_until_open(self):
        grip = self.r.arm_dev.grip
        def grip_object(closed, *, opening):
            grip(closed, opening=opening)
            if closed:
                self.fb["t"] = 2.45
        self.r.arm_dev.grip = grip_object
        b = Brain(self.r, say=lambda _: None)
        b.grip()
        b.tick(.05)
        self.assertIn("Gegenstand oder Anschlag", b.operator_status)
        self.assertTrue(self.r.manual_grip)
        self.assertIn("Loslassen", b.bring("pliers"))
        with self.assertRaisesRegex(ValueError, "leer geschlossen"):
            self.r.offer_fistbump()
        command(b, "release")
        b.tick(.05)
        self.assertFalse(self.r.manual_grip)
        self.assertEqual(self.actions, [("grip", True), ("grip", False)])

    def test_unavailable_missing_hand_and_failed_feedback_decline(self):
        self.hand = None
        with self.assertRaisesRegex(ValueError, "Hand"):
            self.r.offer_fistbump()
        self.r.arm_dev.feedback = lambda: {}
        with self.assertRaisesRegex(ValueError, "nicht bestätigt"):
            self.r.operator_grip(True)
        self.assertTrue(self.r.manual_grip)
        self.r.arm_dev = None
        with self.assertRaisesRegex(ValueError, "Kein RoArm"):
            self.r.offer_fistbump()
        self.assertFalse(self.r._arm_lock.locked())

    def test_old_sighting_and_body_only_tracking_cannot_start_offer(self):
        sensor = SimpleNamespace(_gesture_hand=None, person=lambda: (0, .6), lidar=SimpleNamespace(points=[(0, .4)]))
        self.assertIsNone(RealRobot.hand_target(sensor, measured=True))
        sensor._gesture_hand = ((320, 240), (480, 640), time.monotonic() - HAND_STALE - .1)
        self.assertIsNone(RealRobot.hand_target(sensor, measured=True))
        sensor._gesture_hand = ((320, 240), (480, 640), time.monotonic())
        self.assertIsNotNone(RealRobot.hand_target(sensor, measured=True))

    def test_page_exposes_gesture_and_live_outcome(self):
        page = drive_page()
        for name in ('data-cmd="fistbump"', 'data-cmd="release"', "<h2>Steuern</h2>"):
            self.assertIn(name, page)
        self.assertNotIn('data-cmd="grip"', page)

    def test_driver_transport_only_reads_during_offer_and_only_moves_jaw_on_request(self):
        import roarm
        self.r.arm_dev = dev = roarm.RoArm("memory", serial_cls=roarm.FakeSerial)
        self.r.operator_grip(True)
        self.assertEqual([msg["T"] for msg in dev.s.sent if msg["T"] != 105], [106])
        dev.s.sent.clear()
        self.r.offer_fistbump()
        self.assertTrue(self.r.fistbump_ready())
        self.r.end_fistbump()
        self.assertTrue(dev.s.sent and all(msg["T"] == 105 for msg in dev.s.sent))
        dev.torque(False)  # von Hand geführt: weder Backe noch Angebot
        dev.s.sent.clear()
        with self.assertRaises(roarm.MotionDenied):
            self.r.operator_grip(False)
        with self.assertRaises(roarm.MotionDenied):
            self.r.offer_fistbump()
        self.assertEqual(dev.s.sent, [])


if __name__ == "__main__":
    unittest.main()
