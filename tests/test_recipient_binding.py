import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from real_robot import PERSON_STALE, RealRobot
from robot import FakeRobot


class RecipientBindingTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.enterContext(patch("real_robot.time.monotonic", side_effect=lambda: self.now))
        self.robot = RealRobot.__new__(RealRobot)
        self.robot.pose = lambda: (0.0, 0.0, 0.0)
        self.robot.scan = lambda: [(angle / 10, 1.5) for angle in range(-30, 31)]
        self.robot.vision_mode = "auto"
        self.robot._vision_lock = threading.Lock()
        self.robot._handover_lock, self.robot._handover_motion = threading.Lock(), None
        self.robot._vision_generation = 0
        self.robot.front_calibrating = False
        self.robot.vision_brain = SimpleNamespace(state="HANDOVER", goal="bring")
        self.robot.set_follow_appearance("white_cap", lock_target=True)

    def observe(self, people):
        # Ein echter Farbtreffer auf der Kappe jeder simulierten Personenbox.
        image = np.full((330, 380, 3), 38, np.uint8)
        detections = []
        for x, shirt in people:
            detections.append({"name": "person", "box": [x, 30, x + 120, 190]})
            image[33:55, x + 36:x + 84] = 220
            image[76:114, x + 36:x + 84] = shirt
        self.now += .1
        self.robot._update_front(image, detections, None, self.now)

    def test_release_preserves_binding_across_missing_and_stale_frames(self):
        r = self.robot
        selection = r._follow_mode
        self.assertFalse(r.has_locked_recipient())
        self.observe([(190, (130, 75, 50))])
        self.assertTrue(r.has_locked_recipient())
        r.vision_brain.state = "RELEASE"
        self.assertTrue(r._front_needed())
        self.observe([])
        self.assertIsNone(r.follow_person())
        self.assertTrue(r.has_locked_recipient())
        self.now += PERSON_STALE + .1
        self.assertFalse(r.follow_search_ready())
        self.assertTrue(r.has_locked_recipient())
        r.vision_brain.state, r.vision_brain.goal = "FOLLOW", "follow"
        self.observe([(193, (130, 75, 50))])
        self.assertIsNotNone(r.follow_person())
        self.assertTrue(r.has_locked_recipient())
        self.assertIs(r._follow_mode, selection)

    def test_second_cap_or_changed_shirt_latches_ambiguity_after_handover(self):
        r = self.robot
        recipient = (190, (130, 75, 50))
        for replacements in ([(190, (30, 190, 160))], [recipient, (30, (130, 75, 50))]):
            with self.subTest(replacements=replacements):
                r.set_follow_appearance("white_cap", lock_target=True)
                self.observe([recipient])
                self.assertTrue(r.has_locked_recipient())
                self.observe([])
                self.observe(replacements)
                self.assertTrue(r.follow_ambiguous())
                self.assertIsNone(r.follow_person())
                self.assertFalse(r.has_locked_recipient())
                self.observe([recipient])
                self.assertIsNone(r.follow_person())
                self.assertFalse(r.has_locked_recipient())

    def test_new_selection_and_recognition_reset_discard_prior_binding(self):
        r = self.robot
        self.observe([(190, (130, 75, 50))])
        self.assertTrue(r.has_locked_recipient())
        r.set_follow_appearance("white_cap", lock_target=True)
        self.assertFalse(r.has_locked_recipient())
        self.observe([(190, (130, 75, 50))])
        r.vision_mode = "off"
        r.set_vision_mode("auto")
        self.assertFalse(r.has_locked_recipient())
        r.set_follow_appearance("person")
        self.observe([(190, (130, 75, 50))])
        self.assertIsNotNone(r.follow_person())
        self.assertFalse(r.has_locked_recipient())
        r.vision_brain.state, r.vision_brain.goal = "RELEASE", None
        self.assertFalse(r._front_needed())

    def test_simulation_binds_on_first_sighting_and_resets_on_stop(self):
        r = FakeRobot()
        r.person_pos = [-4, 1]
        r.set_follow_appearance("white_cap", lock_target=True)
        self.assertIsNone(r.follow_person())
        self.assertFalse(r.has_locked_recipient())
        r.person_pos = [2, 1]
        self.assertIsNotNone(r.follow_person())
        self.assertTrue(r.has_locked_recipient())
        r.person_pos = [-4, 1]
        self.assertIsNone(r.follow_person())
        self.assertTrue(r.has_locked_recipient())
        r.set_follow_appearance(None)
        self.assertFalse(r.has_locked_recipient())
