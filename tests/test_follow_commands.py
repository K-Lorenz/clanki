import json
import unittest
from copy import deepcopy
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
        page = drive_page()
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

    def test_manual_pad_uses_updated_speed(self):
        self.start_server()
        self.assertEqual(self.request("POST", "/drive?forward=1&turn=0")[0], 204)
        self.assertAlmostEqual(self.robot.v, .15)
        self.brain.set_follow_settings(speed=.05)
        self.assertEqual(self.request("POST", "/drive?forward=1&turn=0")[0], 204)
        self.assertAlmostEqual(self.robot.v, .05)
        self.assertEqual(self.request("POST", "/drive?forward=0&turn=0")[0], 204)
        self.assertEqual((self.robot.v, self.robot.w), (0, 0))

    def test_manual_drive_callback_receives_validated_velocities_and_release(self):
        manual_drive = Mock()
        self.start_server(manual_drive=manual_drive)
        self.brain.set_follow_settings(speed=.20)

        self.assertEqual(self.request("POST", "/drive?forward=1&turn=-1")[0], 204)
        self.assertEqual(self.request("POST", "/drive?forward=0&turn=0")[0], 204)
        self.assertEqual(self.request("POST", "/drive?forward=2")[0], 400)

        self.assertEqual([call.args for call in manual_drive.call_args_list],
                         [(.20, -.80), (0.0, 0.0)])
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
