import unittest
from unittest.mock import Mock, patch

from brain import Brain
from robot import FakeRobot
from voice import Voice, WAIT_RELEASE


class DeliveryVoiceTests(unittest.TestCase):
    def setUp(self):
        self.brain = Brain(FakeRobot(), say=lambda _: None)
        self.brain.goal = "bring"
        self.brain.robot.holding = "pliers"
        self.brain.robot.arm = "handover"
        self.brain._to("HANDOVER")
        self.voice = Voice.__new__(Voice)
        self.voice.brain, self.voice.conv, self.voice.log = self.brain, Mock(), Mock()
        self.tools = self.voice._tools().tools
        self.addCleanup(self.voice.commands.close)

    def call(self, name):
        return self.tools[name][0]({})

    def test_silent_interruption_rejects_delayed_model_release_after_new_offer(self):
        first = self.brain.handover_offer
        with patch("voice.threading.Thread"):
            self.voice._heard("Danke")
        self.assertEqual(list(self.brain.q.queue), [("release", first)])
        self.brain._to("WAIT_RECIPIENT")
        self.brain._to("HANDOVER")
        second = self.brain.handover_offer
        self.assertIsNot(first, second)
        self.brain._drain_commands()
        self.assertFalse(self.brain.release_wanted)
        self.voice._end_after_handover(self.voice.conv, first)
        self.voice.conv.end_session.assert_not_called()
        self.assertEqual(self.call("release"), WAIT_RELEASE)
        self.voice._heard("Wie spät ist es?")
        self.assertEqual(self.call("open_grip"), WAIT_RELEASE)
        self.assertTrue(self.brain.q.empty())
        self.voice._heard("Ich hab es")
        self.assertEqual(list(self.brain.q.queue), [("release", second)])

    def test_thanks_and_gripper_commands_while_waiting_cannot_open_on_return(self):
        self.brain._to("WAIT_RECIPIENT")
        with patch("voice.threading.Thread") as thread:
            for text in ("Danke", "Lass los", "Öffne den Greifer"):
                self.voice._heard(text)
            thread.assert_not_called()
        self.voice.conv.end_session.assert_not_called()
        self.assertIn(WAIT_RELEASE, self.voice.conv.send_contextual_update.call_args.args[0])
        self.assertTrue(self.brain.q.empty())
        self.brain._to("HANDOVER")
        self.call("release")
        self.call("open_grip")
        self.assertTrue(self.brain.q.empty())
        self.voice._heard("Öffne den Greifer")
        self.assertEqual(list(self.brain.q.queue), [("release", self.brain.handover_offer)])

    def test_delayed_callback_after_stop_cannot_become_manual_grip_command(self):
        self.voice._heard("Okay, lass los")
        self.brain.stop()
        self.brain._drain_commands()
        self.assertIsNone(self.brain.handover_offer)
        self.call("open_grip")
        self.assertTrue(self.brain.q.empty())
