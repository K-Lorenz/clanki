"""Freude beim Wiederfinden über den lokalen Regelkreis prüfen."""
import unittest
from unittest.mock import Mock

from brain import Brain, LOST_TIMEOUT, SEARCH_TIMEOUT
from face_state import FACE_LOST_AFTER, FACE_REACTION_TIMES
from robot import FakeRobot


class PersonFoundTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.robot = FakeRobot(clock=lambda: self.now)
        self.robot.person = Mock(return_value=None)
        self.robot.scan = lambda: [(0.0, 5.0)]
        self.brain = Brain(self.robot, say=lambda _: None, clock=lambda: self.now)

    def tick(self, dt=0.05):
        self.now += dt
        self.brain.tick(dt)
        return self.brain.face

    def test_search_then_found_plays_once_while_approaching(self):
        self.brain.come()
        self.assertEqual(self.tick(), "searching")
        self.robot.person.return_value = (0.0, 3.0)
        self.assertEqual(self.tick(), "happy")
        self.assertEqual(self.brain.state, "DRIVE")
        self.assertEqual(self.tick(), "happy")
        self.assertGreater(self.robot.v, 0)
        self.assertEqual(self.tick(FACE_REACTION_TIMES["happy"]), "forward")
        self.assertEqual(self.tick(), "forward")

    def test_visible_at_start_and_detection_flicker_do_not_trigger_joy(self):
        self.robot.person.return_value = (0.0, 3.0)
        self.brain.come()
        self.assertNotEqual(self.tick(), "happy")
        # Gleich nach der ersten Kameraaufnahme fehlt das nächste Bild.
        self.robot.person.return_value = None
        self.tick()
        self.robot.person.return_value = (0.0, 3.0)
        self.assertEqual(self.tick(), "forward")

    def test_tracking_loss_followed_by_immediate_reacquisition(self):
        self.robot.person.return_value = (0.0, 3.0)
        self.brain.come()
        self.tick()
        self.tick()
        self.robot.person.return_value = None
        self.assertEqual(self.tick(LOST_TIMEOUT + 0.05), "searching")
        self.robot.person.return_value = (0.0, 3.0)
        self.assertEqual(self.tick(), "happy")
        self.robot.person.return_value = None
        self.assertEqual(self.tick(FACE_LOST_AFTER + 0.05), "worried")
        self.robot.person.return_value = (0.0, 3.0)
        self.assertEqual(self.tick(), "forward")

    def test_arrival_preserves_reunion_and_stop_preempts_it(self):
        self.brain.come()
        self.tick()
        self.robot.person.return_value = (0.0, 0.6)
        self.assertEqual(self.tick(), "happy")
        self.assertEqual(self.tick(), "happy")
        self.assertEqual(self.brain.state, "IDLE")
        self.brain.stop()
        self.assertEqual(self.brain.face, "stopped")
        self.assertEqual(self.tick(1.3), "idle")

    def test_expired_search_does_not_carry_to_next_request(self):
        self.brain.come()
        self.assertEqual(self.tick(), "searching")
        self.assertEqual(self.tick(SEARCH_TIMEOUT + 0.05), "disappointed")
        self.robot.person.return_value = (0.0, 3.0)
        self.brain.come()
        self.assertNotEqual(self.tick(), "happy")
