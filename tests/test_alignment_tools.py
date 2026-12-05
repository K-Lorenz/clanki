import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from elevenlabs.types import ClientToolConfigInput, ClientToolConfigOutput

from setup_agent import PROMPT, TOOL_DEFS, agent_tool_settings, command_prompt, update_agent


DEFS = {d["name"]: d for d in TOOL_DEFS}


def output(definition):
    return ClientToolConfigOutput.model_validate(definition)


def fake_api(records):
    api = Mock()
    api.tools.get.side_effect = lambda tool_id: SimpleNamespace(tool_config=records[tool_id])
    def create(request):
        definition = request["tool_config"]
        tool_id = f"copy-{len(records)}-{definition['name']}"
        records[tool_id] = output(definition)
        return SimpleNamespace(id=tool_id)
    api.tools.create.side_effect = create
    return api


class AgentToolSettingsTests(unittest.TestCase):
    def test_contract_validates_with_sdk_and_has_optional_motion_parameters(self):
        for d in TOOL_DEFS:
            ClientToolConfigInput.model_validate(d)
        self.assertNotIn("set_table", DEFS)
        for key in ("bring_tool", "check_tool", "align_all"):
            params = DEFS[key]["parameters"]
            self.assertEqual(params["properties"]["tolerance_deg"]["type"], "number")
            self.assertNotIn("tolerance_deg", params["required"])
        for name, value, directions, default in (("turn", "degrees", ["left", "right"], "90"),
                                                 ("move", "distance_m", ["forward", "backward"], "0,25")):
            params = DEFS[name]["parameters"]
            self.assertEqual(params["required"], ["direction"])
            self.assertEqual(params["properties"]["direction"]["enum"], directions)
            self.assertEqual(params["properties"][value]["type"], "number")
            self.assertIn(default, params["properties"][value]["description"])
        for key in ("set_light", "set_arm_light"):
            self.assertEqual(DEFS[key]["parameters"]["properties"]["enabled"]["type"], "boolean")
            self.assertEqual(DEFS[key]["parameters"]["required"], ["enabled"])
        self.assertFalse(DEFS["fistbump"].get("parameters"))

    def test_stored_ids_preserve_unrelated_tools_and_upgrade_stale_contracts_once(self):
        custom = output({**DEFS["stop"], "name": "custom", "description": "Privates Werkzeug"})
        records = {"custom-id": custom, "retired": output({**DEFS["stop"], "name": "set_table"}),
                   "saved-check": output(DEFS["check_tool"]), "old-turn": output({**DEFS["turn"],
                   "parameters": {"type": "object", "required": ["angle"], "properties": {"angle": {"type": "string"}}}})}
        api = fake_api(records)
        ids = agent_tool_settings(api, SimpleNamespace(tool_ids=list(records) + ["saved-check"]))["tool_ids"]
        names = [records[i].name for i in ids]
        self.assertIn("saved-check", ids)
        self.assertIn("custom-id", ids)
        self.assertNotIn("old-turn", ids)
        self.assertNotIn("retired", ids)
        self.assertEqual(records["old-turn"].parameters.required, ["angle"])
        self.assertEqual(set(names), {"custom", *DEFS})
        self.assertEqual(len(names), len(set(names)))
        created = api.tools.create.call_count
        self.assertEqual(agent_tool_settings(api, SimpleNamespace(tool_ids=ids))["tool_ids"], ids)
        self.assertEqual(api.tools.create.call_count, created)
        api.tools.update.assert_not_called()
        api.tools.delete.assert_not_called()

    def test_legacy_inline_upgrades_lighting_removes_lift_and_keeps_system_tools(self):
        light = {**DEFS["set_arm_light"], "parameters": {"type":"object", "properties":{"enabled":{"type":"string"}}}}
        custom = {**DEFS["stop"], "name":"custom"}
        retired = {**DEFS["stop"], "name":"set_table"}
        end = {"name":"end_call", "type":"system", "description":"", "params":{"system_tool_type":"end_call"}}
        prompt = SimpleNamespace(tool_ids=[], tools=[custom, light, retired], built_in_tools={"end_call":end})
        result = agent_tool_settings(None, prompt)["tools"]
        by_name = {d["name"]: d for d in result}
        self.assertEqual(set(by_name), {"custom", "end_call", *DEFS})
        self.assertEqual(by_name["custom"], custom)
        self.assertEqual(by_name["end_call"], end)
        self.assertEqual(by_name["set_arm_light"], DEFS["set_arm_light"])
        prompt.tools = result
        self.assertEqual(agent_tool_settings(None, prompt)["tools"], result)

    def test_only_prompt_and_tool_bindings_patched_and_repeat_is_noop(self):
        custom = 'Du bist Clänki, ein leiser Werkstattwagen mit Hubtisch und Greifarm.\nMeine besondere Stimme.\nNutze set_table zum Heben.'
        records = {name:output(d) for name, d in DEFS.items()}
        api = fake_api(records)
        prompt = SimpleNamespace(prompt=custom, tool_ids=list(records))
        api.agents.get.return_value.conversation_config.agent.prompt = prompt
        update_agent(api, "existing-agent")
        agent_id, = api.agents.update.call_args.args
        self.assertEqual(agent_id, "existing-agent")
        patch = api.agents.update.call_args.kwargs
        self.assertEqual(set(patch), {"conversation_config"})
        self.assertEqual(set(patch["conversation_config"]), {"agent"})
        self.assertEqual(set(patch["conversation_config"]["agent"]), {"prompt"})
        fields = patch["conversation_config"]["agent"]["prompt"]
        self.assertEqual(set(fields), {"prompt", "tool_ids"})
        self.assertIn("Meine besondere Stimme.", fields["prompt"])
        self.assertNotIn("set_table", fields["prompt"])
        self.assertNotIn("Hubtisch", fields["prompt"])
        prompt.prompt = fields["prompt"]
        update_agent(api, "existing-agent")
        self.assertEqual(api.agents.update.call_count, 1)
        api.tools.create.assert_not_called()
        self.assertEqual(command_prompt(PROMPT), PROMPT)


if __name__ == "__main__":
    unittest.main()
