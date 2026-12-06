import unittest
import threading
from unittest.mock import Mock

from voice_commands import VoiceCommands, direct_command


class DirectVoiceTests(unittest.TestCase):
    def test_explicit_and_default_units(self):
        examples = [
            ("Link!", "turn", {"direction": "left", "degrees": 90}),
            ("Clänki, dreh dich bitte rechtsrum.", "turn", {"direction": "right", "degrees": 90}),
            ("Drehe dich um fünfundvierzig Grad nach links.", "turn", {"direction": "left", "degrees": 45}),
            ("Rechts 120°", "turn", {"direction": "right", "degrees": 120}),
            ("Fahre 40 cm rückwärts.", "move", {"direction": "backward", "distance_m": 0.4}),
            ("Fahr vorwärts", "move", {"direction": "forward", "distance_m": 0.25}),
            ("Licht einschalten", "set_light", {"enabled": True}),
            ("Mach die Armlampe aus", "set_light", {"enabled": False}),
            ("Gib mir einen Fistbump", "fistbump", {}),
            ("Clanki, folge mir", "clanki_follow_person", {}),
            ("Clanki, halt sofort an!", "stop", {}),
            ("Nein, stopp!", "stop", {}),
            ("Stopp, stopp!", "stop", {}),
            ("Bring mir die Ratsche", "bring_tool", {"tool": "ratchet"}),
        ]
        for text, tool, args in examples:
            with self.subTest(text=text):
                self.assertEqual(direct_command(text), (tool, args))

    def test_quotes_negations_and_retired_table(self):
        for text in ("Hebe den Tisch", "Was bedeutet links?", "Bitte nicht nach rechts drehen",
                     "Sag „stopp“", "Die Halterung ist links", "Tisch senken"):
            self.assertIsNone(direct_command(text), text)

    def test_stopped_turn_ignores_late_tool_and_next_spoken_turn_runs(self):
        brain = Mock()
        router = VoiceCommands(brain)
        router.heard("Links")
        router.tool("turn", {"tool_call_id": "t1", "direction": "left", "degrees": 90})
        router.heard("Stopp!")
        router.tool("turn", {"tool_call_id": "stale", "direction": "left"})
        brain.turn.assert_called_once_with("left", 90)
        brain.stop.assert_called_once_with()
        router.heard("Links")
        self.assertEqual(brain.turn.call_count, 2)

    def test_negated_movement_does_not_run_on_model_followup(self):
        brain = Mock()
        router = VoiceCommands(brain)
        router.heard("Dreh dich nicht nach links.")
        router.tool("turn", {"tool_call_id": "t", "direction": "left"})
        brain.turn.assert_not_called()

    def test_tool_retries_and_legacy_lamp_do_not_repeat_hardware(self):
        brain = Mock()
        router = VoiceCommands(brain)
        router.heard("Mach das Licht an")
        router.tool("set_arm_light", {"enabled": True, "tool_call_id": "lamp"})
        router.heard("Was kannst du?")
        router.tool("set_arm_light", {"enabled": True, "tool_call_id": "lamp"})
        brain.set_light.assert_called_once_with(True)
        self.assertNotIn("set_table", router.handlers)

    def test_slow_camera_does_not_block_next_spoken_stop_or_duplicate_tool(self):
        brain = Mock()
        working, finish, reported = threading.Event(), threading.Event(), threading.Event()
        def camera():
            working.set()
            self.assertTrue(finish.wait(2))
            return "Ratsche erkannt."
        brain.describe.side_effect = camera
        router = VoiceCommands(brain)
        try:
            router.heard("Was siehst du?", on_result=lambda _: reported.set())
            self.assertTrue(working.wait(1))
            router.heard("Stopp!")
            brain.stop.assert_called_once_with()
            self.assertFalse(reported.is_set())
            finish.set()
            self.assertTrue(reported.wait(1))
        finally:
            finish.set()
            router.close()
