import json
import tempfile
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
from pathlib import Path
from unittest.mock import Mock, patch

from brain import Brain
from real_robot import RealRobot, serve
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

    def test_disabling_drive_while_gripping_saves_and_stops_before_publishing(self):
        robot = FakeRobot()
        brain = Brain(robot, preferences=self.settings)
        observed = []
        robot.stop_grip_drive = lambda: observed.append((RuntimeSettings(self.path).follow["drive_while_gripping"],
                                                         brain.follow_settings["drive_while_gripping"]))
        brain.set_follow_settings(drive_while_gripping=True)
        brain.set_follow_settings(drive_while_gripping=False)
        brain.set_follow_settings(drive_while_gripping=False)
        self.assertEqual(observed, [(False, True)])
        self.assertFalse(brain.follow_settings["drive_while_gripping"])

    def test_failed_grip_drive_stop_does_not_leave_permission_enabled(self):
        robot = FakeRobot()
        brain = Brain(robot, preferences=self.settings)
        robot.stop_grip_drive = Mock(side_effect=OSError("test"))
        brain.set_follow_settings(drive_while_gripping=True)
        with self.assertRaises(OSError):
            brain.set_follow_settings(drive_while_gripping=False)
        self.assertFalse(brain.follow_settings["drive_while_gripping"])
        self.assertFalse(RuntimeSettings(self.path).follow["drive_while_gripping"])

    def test_vision_http_saves_accepted_mode_only(self):
        robot = RealRobot.__new__(RealRobot)
        robot._preferences = self.settings
        robot._vision_settings_lock = threading.Lock()
        robot._vision_lock = threading.Lock()
        robot.vision_mode = "auto"
        robot.vision_brain = None
        robot.front_active = robot.table_active = False
        brain = Brain(robot, preferences=self.settings)
        server = serve(robot, 0, host="::1", brain=brain)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def post(path, body):
            conn = HTTPConnection("::1", server.server_port, timeout=3)
            try:
                conn.request("POST", path, body)
                response = conn.getresponse()
                return response.status, json.loads(response.read())
            finally:
                conn.close()

        self.assertEqual(post("/vision", "invalid")[0], 400)
        self.assertEqual(post("/vision", "on"), (200, {"mode": "on", "front_active": False, "table_active": False}))
        brain.state = "PICK"
        self.assertEqual(post("/vision", "off")[0], 409)
        self.assertEqual(RuntimeSettings(self.path).vision_mode, "on")
        with patch("runtime_settings.os.replace", side_effect=OSError("test")), self.assertLogs("runtime_settings"):
            self.assertEqual(post("/vision", "auto")[0], 503)
            self.assertEqual(post("/follow-settings", '{"speed": 0.25}')[0], 503)
        self.assertEqual(robot.vision_mode, "auto")
        self.assertEqual(RuntimeSettings(self.path).vision_mode, "on")
        self.assertEqual(brain.follow_settings, FOLLOW_DEFAULTS)
