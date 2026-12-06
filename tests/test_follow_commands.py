import json
import unittest
from copy import deepcopy
from html.parser import HTMLParser
from http.client import HTTPConnection
from types import SimpleNamespace
from unittest.mock import Mock

from elevenlabs import PromptAgentApiModelOutput

from brain import Brain
from real_robot import drive_page, serve
from robot import FakeRobot
from run import command
from setup_agent import TOOL_DEFS, agent_tool_settings


class FollowCommands(unittest.TestCase):
    def test_drive_buttons_and_console(self):
        brain = Brain(FakeRobot())
        page = drive_page(brain.follow_settings)
        self.assertIn('data-cmd="come"', page)
        self.assertIn('data-cmd="follow"', page)
        for line, appearance in (("follow", "white_cap"), ("follow red_hair", "red_hair"),
                                 ("Folge mir", "red_hair"), ("follow person", "person"),
                                 ("follow", "person"), ("follow white_cap", "white_cap")):
            command(brain, line)
            brain.tick(.05)
            self.assertEqual(brain.state, "FOLLOW")
            self.assertEqual(brain.follow_settings["target"], appearance)
        command(brain, "follow pink_hat")
        self.assertTrue(brain.q.empty())

    def test_voice_setup_migrates_existing_follow_tool_and_preserves_other_tools(self):
        definitions = {d["name"]: d for d in TOOL_DEFS}
        follow = definitions["clanki_follow_person"]
        old = deepcopy(follow)
        old["parameters"]["required"] = ["appearance"]
        old["parameters"]["properties"]["appearance"]["enum"] = ["red_hair", "white_cap"]
        custom = {**definitions["stop"], "name": "custom"}

        inline = PromptAgentApiModelOutput(tools=[custom, old])
        updated = agent_tool_settings(None, inline)
        by_name = {d["name"]: d for d in updated["tools"]}
        self.assertIn("custom", by_name)
        self.assertEqual(by_name[follow["name"]], follow)

        api = Mock()
        records = {name: definition for name, definition in definitions.items()
                   if name != follow["name"]}
        records.update({"custom-id": custom, "old-follow": old})
        api.tools.get.side_effect = lambda tool_id: SimpleNamespace(tool_config=records[tool_id])
        def create(request):
            records["new-follow"] = request["tool_config"]
            return SimpleNamespace(id="new-follow")
        api.tools.create.side_effect = create

        prompt = SimpleNamespace(tools=None, tool_ids=list(records))
        updated = agent_tool_settings(api, prompt)
        self.assertIn("custom-id", updated["tool_ids"])
        self.assertIn("new-follow", updated["tool_ids"])
        self.assertNotIn("old-follow", updated["tool_ids"])
        self.assertEqual(records["new-follow"], follow)
        self.assertEqual(agent_tool_settings(api, SimpleNamespace(**updated)), updated)
        api.tools.create.assert_called_once()
        api.tools.update.assert_not_called()


class DrivePageControls(HTMLParser):
    def __init__(self):
        super().__init__()
        self.sliders = {}
        self.steps = {}
        self.target_options = {}
        self.select = None

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "input" and attrs.get("type") == "range" and "data-setting" in attrs:
            self.sliders[attrs["id"]] = tuple(float(attrs[a]) for a in ("min", "max", "value"))
            self.steps[attrs["id"]] = float(attrs["step"])
        if tag == "select":
            self.select = attrs.get("id")
        if tag == "option" and self.select == "target":
            self.target_options[attrs["value"]] = "selected" in attrs

    def handle_endtag(self, tag):
        if tag == "select":
            self.select = None


class DriveSettingsHTTPTest(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.brain = Brain(self.robot)
        self.abort = Mock()

    def start_server(self, **kwargs):
        self.server = serve(self.robot, 0, brain=self.brain, abort=self.abort, host="::1", **kwargs)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, body=None):
        conn = HTTPConnection("::1", self.server.server_port, timeout=3)
        try:
            conn.request(method, path, json.dumps(body) if body is not None else None,
                         {"Content-Type": "application/json"})
            response = conn.getresponse()
            return response.status, response.read()
        finally:
            conn.close()

    def test_settings_api_validates_and_updates_the_live_drive_page(self):
        self.start_server()
        status, raw = self.request("GET", "/follow-settings")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(raw), {"speed": .15, "detection_fps": 3, "search_angle": 180, "stop_distance": 1.5,
                                           "distance_tolerance": .20, "center_tolerance": 20, "target": "white_cap",
                                           "drive_while_gripping": False})
        settings = {"speed": .25, "detection_fps": 6, "search_angle": 30, "stop_distance": 2.2,
                    "distance_tolerance": .35, "center_tolerance": 35, "target": "person", "drive_while_gripping": True}
        status, raw = self.request("POST", "/follow-settings", settings)
        self.assertEqual((status, json.loads(raw)), (200, settings))
        self.assertEqual(self.brain.follow_settings, settings)
        self.assertEqual(self.robot.detection_fps, 6)
        self.assertEqual(self.request("POST", "/follow-settings", {"detection_fps": 2.5})[0], 400)
        self.assertEqual(self.request("POST", "/follow-settings", {"distance_tolerance": .55})[0], 400)
        self.assertEqual(self.request("POST", "/follow-settings", {"center_tolerance": 65})[0], 400)
        self.assertEqual(self.request("POST", "/follow-settings", {"speed": .05, "search_angle": 181})[0], 400)
        self.assertEqual(self.brain.follow_settings, settings)
        self.abort.assert_not_called()
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))

        status, raw = self.request("GET", "/drive")
        self.assertEqual(status, 200)
        form = DrivePageControls()
        form.feed(raw.decode())
        self.assertIn("Erkennungsrate", raw.decode())
        self.assertIn("Abstandstoleranz ±", raw.decode())
        self.assertIn("Toleranz um die Bildmitte", raw.decode())
        self.assertIn('id="center-guides"', raw.decode())
        self.assertIn("Abstandsbereich von", raw.decode())
        self.assertIn('for="stop_distance distance_tolerance"', raw.decode())
        self.assertEqual(list(form.sliders), ["speed", "detection_fps", "search_angle", "stop_distance",
                                              "distance_tolerance", "center_tolerance"])
        self.assertLess(raw.index(b'id="still-range"'), raw.index(b'id="center_tolerance"'))
        self.assertEqual(form.sliders["detection_fps"], (2, 8, 6))
        self.assertEqual(form.steps["detection_fps"], 1)
        self.assertEqual(form.sliders["speed"], (.05, .30, .25))
        self.assertEqual(form.sliders["search_angle"], (0, 180, 30))
        self.assertEqual(form.sliders["stop_distance"], (.6, 3.0, 2.2))
        self.assertEqual(form.sliders["distance_tolerance"], (.05, .50, .35))
        self.assertEqual(form.steps["distance_tolerance"], .05)
        self.assertEqual(form.sliders["center_tolerance"], (5, 60, 35))
        self.assertEqual(form.steps["center_tolerance"], 5)
        self.assertEqual(form.target_options, {"white_cap": False, "person": True, "red_hair": False})

    def test_manual_pad_uses_updated_speed_and_accepts_existing_velocity_commands(self):
        self.start_server()
        self.assertEqual(self.request("POST", "/drive?forward=1&turn=0")[0], 204)
        self.assertAlmostEqual(self.robot.v, .15)
        self.assertEqual(self.request("POST", "/follow-settings", {"speed": .05})[0], 200)
        self.assertEqual(self.request("POST", "/drive?forward=1&turn=0")[0], 204)
        self.assertAlmostEqual(self.robot.v, .05)
        self.assertEqual(self.request("POST", "/drive?v=0.1&w=-0.2")[0], 204)
        self.assertEqual((self.robot.v, self.robot.w), (.1, -.2))


    def test_manual_drive_callback_receives_validated_velocities_and_release(self):
        manual_drive = Mock()
        self.start_server(manual_drive=manual_drive)
        self.assertEqual(self.request("POST", "/follow-settings", {"speed": .20})[0], 200)

        self.assertEqual(self.request("POST", "/drive?forward=1&turn=-1")[0], 204)
        self.assertEqual(self.request("POST", "/drive?v=0.1&w=-0.2")[0], 204)
        self.assertEqual(self.request("POST", "/drive?forward=0&turn=0")[0], 204)
        self.assertEqual(self.request("POST", "/drive?forward=2")[0], 400)

        self.assertEqual([call.args for call in manual_drive.call_args_list],
                         [(.20, -.80), (.10, -.20), (0.0, 0.0)])
        self.abort.assert_not_called()
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))

    def test_controller_arrows_and_stop_reach_the_live_face(self):
        self.start_server(manual_drive=self.brain.drive_manually, stop=self.brain.stop)
        for forward, turn, face in ((1, 0, "forward"), (-1, 0, "reverse"),
                                    (0, 1, "turn_left"), (0, -1, "turn_right")):
            with self.subTest(face=face):
                path = f"/drive?forward={forward}&turn={turn}"
                for _ in range(2):  # gedrückt halten
                    self.assertEqual(self.request("POST", path)[0], 204)
                    self.brain.tick(.05)
                    self.assertEqual(self.brain.face, face)

        self.assertEqual(self.request("POST", "/drive?forward=0&turn=0")[0], 204)
        self.brain.tick(.05)
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))
        self.assertEqual(self.brain.face, "stopped")
        self.assertEqual(self.request("POST", "/stop")[0], 200)
        self.assertEqual(self.brain.face, "stopped")


if __name__ == "__main__":
    unittest.main()
