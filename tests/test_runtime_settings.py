import json
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

from brain import Brain
from robot import FakeRobot
from runtime_settings import FOLLOW_DEFAULTS, RuntimeSettings, SettingsWriteError


class RuntimeSettingsTests(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.path = Path(directory) / "clanki" / "runtime-settings.json"
        self.settings = RuntimeSettings(self.path)

    def test_follow_and_vision_restart_without_restoring_motion(self):
        robot = FakeRobot()
        brain = Brain(robot, preferences=self.settings)
        self.assertFalse(self.path.exists())
        values = brain.set_follow_settings(speed=.22, detection_fps=6, search_angle=30, stop_distance=2.2,
                                           distance_tolerance=.30, center_tolerance=35, drive_while_gripping=True)
        self.assertIn("roten Haaren", brain.follow("red_hair"))
        self.settings.save_vision_mode("off")

        restored = RuntimeSettings(self.path)
        self.assertEqual(restored.vision_mode, "off")
        restored_robot = FakeRobot()
        restored_brain = Brain(restored_robot, preferences=restored)
        self.assertEqual(restored_brain.follow_settings, {**values, "target": "red_hair"})
        self.assertEqual(restored_robot.detection_fps, 6)
        self.assertTrue(restored_brain.q.empty())
        self.assertEqual((restored_brain.state, restored_robot.v, restored_robot.w), ("IDLE", 0, 0))
        self.assertEqual(Brain(FakeRobot()).follow_settings, FOLLOW_DEFAULTS)

    def test_startup_ignores_only_invalid_saved_fields(self):
        self.settings.save_vision_mode("on")
        self.path.write_text(json.dumps({"follow": {"speed": .23, "detection_fps": 150, "target": "person",
                                                   "drive_while_gripping": 1, "motor_running": True},
                                         "vision_mode": ["on"]}), encoding="utf-8")
        with self.assertLogs("runtime_settings", "WARNING"):
            restored = RuntimeSettings(self.path)
        self.assertEqual(restored.follow, {**FOLLOW_DEFAULTS, "speed": .23, "target": "person"})
        self.assertEqual(restored.vision_mode, "auto")
        self.path.write_text("{", encoding="utf-8")
        with self.assertLogs("runtime_settings", "WARNING"):
            restored = RuntimeSettings(self.path)
        self.assertEqual(restored.follow, FOLLOW_DEFAULTS)

    def test_concurrent_sections_keep_all_changes(self):
        with ThreadPoolExecutor(max_workers=3) as executor:
            updates = [executor.submit(self.settings.save_follow, {"speed": .22}),
                       executor.submit(self.settings.save_follow, {"center_tolerance": 37}),
                       executor.submit(self.settings.save_vision_mode, "on")]
            for update in updates:
                update.result(timeout=3)
        restored = RuntimeSettings(self.path)
        self.assertEqual(restored.follow, {**FOLLOW_DEFAULTS, "speed": .22, "center_tolerance": 37})
        self.assertEqual(restored.vision_mode, "on")

    def test_failed_replace_leaves_previous_setting_and_no_temp_file(self):
        brain = Brain(FakeRobot(), preferences=self.settings)
        accepted = brain.set_follow_settings(speed=.22)
        with patch("runtime_settings.os.replace", side_effect=OSError("test")), self.assertLogs("runtime_settings"):
            with self.assertRaises(SettingsWriteError):
                brain.set_follow_settings(speed=.25, detection_fps=8)
        self.assertEqual(brain.follow_settings, accepted)
        self.assertEqual(brain.robot.detection_fps, FOLLOW_DEFAULTS["detection_fps"])
        self.assertEqual(RuntimeSettings(self.path).follow, accepted)
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])
