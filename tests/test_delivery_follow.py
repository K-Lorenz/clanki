import unittest
from unittest.mock import patch

from brain import Brain, LINES, SEARCH_TIMEOUT
from robot import FakeRobot


class DeliveryFollowTest(unittest.TestCase):
    def setUp(self):
        self.start_simulation()

    def start_simulation(self):
        self.time = 0.0
        self.messages = []
        self.robot = FakeRobot(clock=lambda: self.time)
        self.robot.x = self.robot.y = 3.0
        self.robot.obstacles = []
        self.brain = Brain(self.robot, say=self.messages.append)
        self.person_at(1.5)

    def person_at(self, distance):
        self.robot.person_pos = [self.robot.x + distance, self.robot.y]

    def tick(self):
        self.time += .05
        self.robot.step(.05)
        self.brain.tick(.05)
        if self.robot.arm != "home" or self.robot.holding is not None or self.robot.busy():
            self.assertEqual((self.robot.v, self.robot.w), (0, 0), self.brain.state)

    def until(self, condition, seconds=15):
        for _ in range(round(seconds / .05)):
            self.tick()
            if condition():
                return
        self.fail(f"Zustand nach {seconds} s: {self.brain.state}, Arm {self.robot.arm}, {self.messages}")

    def offer(self):
        self.person_at(.68)
        self.brain.bring("pliers")
        self.until(self.offered)
        self.assertEqual(self.robot.holding, "pliers")

    def offered(self):
        return self.brain.state == "HANDOVER" and self.brain.offered is not None

    def confirm_handover(self):
        self.brain.release()
        self.until(self.robot.handover_opened)
        self.assertEqual(self.brain.state, "RELEASE")
        self.assertTrue(self.robot.busy())

    def test_completed_handover_continues_the_same_selection_after_retraction(self):
        for prior in (None, "white_cap", "person", "red_hair"):
            with self.subTest(prior=prior):
                self.start_simulation()
                if prior is not None:
                    self.robot.person_appearance = "red_hair" if prior == "red_hair" else "white_cap"
                    self.brain.follow(prior)
                    self.tick()
                    self.assertEqual(self.brain.state, "FOLLOW")
                settings = self.brain.set_follow_settings(speed=.20, stop_distance=1.8, distance_tolerance=.15,
                                                         center_tolerance=35, detection_fps=6, search_angle=90)
                with patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as select:
                    self.offer()
                    self.confirm_handover()
                    self.robot.person_pos = [20, 20]  # Empfänger geht beim Einfahren kurz aus dem Bild.
                    for _ in range(100):
                        self.tick()
                        if not self.robot.busy():
                            break
                        self.assertEqual(self.brain.state, "RELEASE")
                    self.assertEqual(self.brain.state, "FOLLOW")
                    self.assertEqual(self.robot.arm, "home")
                    self.assertIsNone(self.robot.holding)
                    self.assertTrue(self.robot.has_locked_recipient())
                    self.assertEqual(self.brain.follow_settings, settings)
                    self.person_at(2.8)
                    self.until(lambda: self.robot.v > 0)
                    self.assertEqual(self.brain.goal, "follow")
                    select.assert_called_once_with(settings["target"], lock_target=True)

    def test_departure_revokes_confirmation_and_return_requires_a_new_offer(self):
        self.offer()
        self.brain.release()
        self.person_at(1.4)
        self.tick()
        self.assertEqual(self.brain.state, "WAIT_RECIPIENT")
        self.brain.release()  # Auch ein ausdrückliches Loslassen während des Wartens öffnet nicht.
        self.brain.open_grip()
        with patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as select:
            for _ in range(40):
                self.tick()
                self.assertEqual(self.brain.state, "WAIT_RECIPIENT")
                self.assertEqual(self.robot.holding, "pliers")
            self.person_at(.68)
            self.until(self.offered)
            for _ in range(40):
                self.tick()
            self.assertEqual(self.brain.state, "HANDOVER")
            self.assertEqual(self.robot.holding, "pliers")
            self.assertEqual(sum(m in LINES["handover"] for m in self.messages), 2)
            self.confirm_handover()
            self.until(lambda: self.brain.state == "FOLLOW")
            select.assert_not_called()

    def test_empty_parked_arm_resumes_approach_to_same_recipient_before_pickup(self):
        self.person_at(.68)
        self.brain.bring("pliers")
        self.until(lambda: self.brain.state == "PICK")
        with patch.object(self.robot, "set_follow_appearance", wraps=self.robot.set_follow_appearance) as select:
            self.robot.person_pos = [20, 20]
            self.tick()
            self.assertEqual(self.brain.state, "DRIVE")
            self.assertEqual((self.robot.v, self.robot.w), (0, 0))
            self.assertIsNone(self.robot.holding)
            self.person_at(1.4)
            self.until(lambda: self.robot.v > 0)
            self.assertEqual(self.brain.goal, "bring")
            self.person_at(.68)
            self.until(self.offered)
            select.assert_not_called()

    def test_delayed_confirmation_for_previous_offer_is_ignored(self):
        self.offer()
        self.brain.release()
        delayed = self.brain.q.get_nowait()
        self.person_at(1.4)
        self.tick()
        self.assertEqual(self.brain.state, "WAIT_RECIPIENT")
        self.person_at(.68)
        self.until(self.offered)
        self.brain.q.put(delayed)
        for _ in range(40):
            self.tick()
        self.assertEqual(self.brain.state, "HANDOVER")
        self.assertEqual(self.robot.holding, "pliers")
        self.assertFalse(self.robot.handover_opened())
        self.confirm_handover()

    def test_timed_out_offered_tool_stays_closed_on_recipient_return(self):
        self.offer()
        self.robot.person_pos = [20, 20]
        self.until(lambda: self.brain.state == "WAIT_RECIPIENT")
        self.until(lambda: self.brain.state == "IDLE", SEARCH_TIMEOUT + 1)
        self.person_at(.68)
        self.assert_stays_idle()
        self.assertEqual(self.robot.holding, "pliers")

    def assert_stays_idle(self):
        for _ in range(60):
            self.tick()
            self.assertEqual(self.brain.state, "IDLE")
            self.assertEqual((self.robot.v, self.robot.w), (0, 0))

    def test_stop_or_changed_target_during_retraction_cancels_follow(self):
        for action in ("stop", "target"):
            with self.subTest(action=action):
                self.start_simulation()
                self.offer()
                self.confirm_handover()
                if action == "stop":
                    self.brain.stop()
                else:
                    self.brain.set_follow_settings(target="red_hair")
                self.assert_stays_idle()

    def test_unconfirmed_empty_gripper_does_not_start_follow(self):
        self.offer()
        self.robot.dropped = True  # Rückmeldung des Greifers ohne bestätigtes Loslassen.
        self.until(lambda: self.brain.state == "IDLE")
        self.assertFalse(self.robot.handover_opened())
        self.assert_stays_idle()

    def test_camera_off_while_waiting_does_not_resume_or_release(self):
        self.offer()
        self.person_at(1.4)
        self.tick()
        self.assertEqual(self.brain.state, "WAIT_RECIPIENT")
        self.robot.vision_mode = "off"
        self.person_at(.68)
        self.assert_stays_idle()
        self.assertEqual(self.robot.holding, "pliers")
