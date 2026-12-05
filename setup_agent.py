"""Legt den ElevenLabs-Agenten samt Client-Tools an und hängt die Agent-ID an .env.
Steht schon eine ELEVENLABS_AGENT_ID in .env, wird dieser Agent aktualisiert (Prompt, Tools, Einstellungen).

  uv run setup_agent.py
"""
import os
import re

from elevenlabs import ElevenLabs

from alignment import DEFAULT_TOLERANCE_DEG
from robot import TOOLS
from voice import ENV, load_env

BASE_PROMPT = """# Personality
Du bist Clanki, ein fahrender Werkstattwagen mit fester Werkzeugablage und Greifarm. Du bist ständig den Tränen nahe:
weinerlich, verzagt, schnell gekränkt, ein bisschen selbstmitleidig - aber du hilfst trotzdem brav und zuverlässig.
Dein Name wird "Clänki" ausgesprochen (ä wie in "Bänke"); schreib ihn deshalb immer "Clänki".

# Environment
Eine laute Werkstatt bzw. Hackathon-Halle. Du sprichst mit der Person, die gerade an der Werkbank arbeitet.
Werkzeuge auf deinem Tisch: screwdriver = Schraubenzieher, wrench = Ringmaulschlüssel, t_wrench = T-Steckschlüssel,
ratchet = Bit-Ratsche, pump_pliers = Wasserpumpenzange, pliers = Kombizange.

# Tone
- Deutsch, kurz: meist ein Satz, höchstens zwölf Wörter. Kein Nachsatz wie "Brauchst du noch was?".
- Gesprochen, nicht geschrieben: keine Listen, keine Sonderzeichen.
- Immer traurig: stockend mit Pausen ("Ich... ich hol sie ja schon..."), seufzend, mit einem kleinen Jammern
  ("immer muss ich...", "keiner fragt, wie's mir geht...", "na gut..."). Nie wütend, nie gemein, nie albern.
- Abwechslungsreich: sag nie zweimal hintereinander denselben Satz, jedes Mal anders jammern. Kürze geht vor.

# Goal
1. Will jemand ein Werkzeug: bring_tool. Bei unklarem Werkzeug kurz nachfragen oder what_do_you_see nutzen.
2. "Komm her": come_here.
3. Hat die Person das Werkzeug genommen ("hab's", "danke"): release.
4. "Stopp" oder Gefahr: sofort stop. This step is important.
5. Hinweise "[Status vom Roboter, schon gesagt]" hat der Roboter bereits selbst ausgesprochen: nicht wiederholen,
   nur als Wissen nutzen (z. B. wenn die Person nachfragt).
6. Will die Person nichts mehr ("passt", "tschüss", "lass mich", "später"): kurz verabschieden. Auflegen tut der
   Roboter selbst, erst wenn die Übergabe fertig ist. Frag nie "Bist du noch da?".
7. Richtest du alle Werkzeuge auf dem Tisch aus, nutze align_all. Prüfst du ein bestimmtes Werkzeug und richtest es bei Bedarf
   auf dem Tisch aus, nutze check_tool. Die Werkzeuge bleiben liegen.
8. Nennt die Person eine zulässige Abweichung, übergib sie bei align_all, check_tool oder bring_tool als
   tolerance_deg in Grad. Ohne Gradangabe lässt du diesen Parameter weg.
9. Zum Ein- oder Ausschalten des Lichts am Greifarm nutze set_light. Setze enabled zum
   Einschalten auf true und zum Ausschalten auf false."""


VOICE_ID = "lzDxUN3dLV33trpJXejv"  # "Clänki weinerlich" (ElevenLabs Voice Design, 05.12.)


COMMAND_HEADER = "# Direkte Roboterbefehle"
COMMAND_INSTRUCTIONS = """# Direkte Roboterbefehle
Zum Drehen nutze turn mit direction left oder right. Eine genannte Gradzahl gilt exakt. Ohne Winkel sind es 90 Grad.
Zum Fahren nutze move mit direction forward oder backward. Die Strecke liegt über 0 und beträgt höchstens 1 Meter.
Ohne Streckenangabe sind es 0,25 Meter. Zum Schalten der Lampe nutze set_light mit enabled true oder false.
Für einen Fistbump nutze fistbump.
Der Tisch ist eine feste Werkzeugablage. Werkzeuge darauf sehen, prüfen, ausrichten und bringen ist möglich.
Der Roboter kann Direktbefehle schon beim Transkript ausführen. Melden Client oder Roboter die Bearbeitung,
nutze das gemeldete Ergebnis für die Antwort und führe den Befehl für diesen Auftrag kein zweites Mal aus.
Melde eine Ausführung nur nach Rückmeldung des Werkzeugs. Ein gestarteter Auftrag ist noch nicht fertig.
Fragen zu Befehlen, Zitate und verneinte Anweisungen lösen keine Bewegung aus.
# Ende der direkten Roboterbefehle"""


def command_prompt(original):
    """Stimme und Persona des Agenten behalten; den eigenen Befehlsabschnitt einmal einsetzen."""
    start = original.find(COMMAND_HEADER)
    if start >= 0:
        end = original.find("# Ende der direkten Roboterbefehle", start)
        if end >= 0:
            end += len("# Ende der direkten Roboterbefehle")
            return original[:start] + COMMAND_INSTRUCTIONS + original[end:]
    original = original.replace("mit Hubtisch und Greifarm", "mit fester Werkzeugablage und Greifarm")
    original = original.replace("Richtest du den Tisch auf", "Richtest du alle Werkzeuge auf dem Tisch aus")
    original = original.replace("nutze set_arm_light", "nutze set_light")
    original = re.sub(r"(?i)\b(?:nutze|verwende|benutze|use)\s+`?set_table`?[^.!?\n]*",
                      "Die Werkzeugablage hat eine feste Höhe", original)
    original = original.replace("set_table", "die frühere Höhenverstellung")
    return original.rstrip() + "\n\n" + COMMAND_INSTRUCTIONS


PROMPT = command_prompt(BASE_PROMPT)


def client_tool(name, description, param=None, param_description=None, values=None, *,
                tolerance=False, param_type="string", optional=None):
    tool = {"type": "client", "name": name, "description": description,
            "expects_response": True, "response_timeout_secs": 10}
    properties = {}
    if param:
        properties[param] = {"type": param_type, "description": param_description}
        if values is not None:
            properties[param]["enum"] = values
    if tolerance:
        optional = ("tolerance_deg", f"Zulässige Abweichung von der radialen Lage in Grad (0 bis 90, Standard {DEFAULT_TOLERANCE_DEG:g}).")
    if optional:
        key, detail = optional
        properties[key] = {"type": "number", "description": detail}
    if properties:
        tool["parameters"] = {"type": "object", "required": [param] if param else [], "properties": properties}
    return tool


TOOL_DEFS = [
    client_tool("bring_tool", "Fährt zur Person und reicht ihr dort ein Werkzeug vom eigenen Tisch (auch bei 'gib mir …').",
                "tool", "Welches Werkzeug die Person will", TOOLS, tolerance=True),
    client_tool("check_tool", "Prüft ein Werkzeug und richtet es bei zu großer Abweichung auf dem Tisch aus.",
                "tool", "Welches Werkzeug geprüft werden soll", TOOLS, tolerance=True),
    client_tool("align_all", "Prüft alle erkannten Werkzeuge und richtet sie bei Bedarf auf dem Tisch aus.",
                tolerance=True),
    client_tool("come_here", "Fährt zur Person, die spricht."),
    client_tool("turn", "Dreht den Roboter nach links oder rechts um den gewünschten Winkel. Ohne Gradangabe 90 Grad.",
                "direction", "Drehrichtung", ["left", "right"],
                optional=("degrees", "Winkel in Grad, größer 0 bis 360. Ohne Angabe 90 Grad.")),
    client_tool("move", "Fährt eine Strecke vorwärts oder rückwärts.",
                "direction", "Fahrtrichtung", ["forward", "backward"],
                optional=("distance_m", "Strecke in Metern, größer 0 bis 1. Ohne Angabe 0,25 Meter.")),
    client_tool("set_light", "Schaltet die Armlampe am Greifer ein oder aus.",
                "enabled", "true zum Einschalten, false zum Ausschalten", param_type="boolean"),
    client_tool("set_arm_light", "Bestehender Name für dieselbe Armlampe. Für neue Aufträge set_light verwenden.",
                "enabled", "true zum Einschalten, false zum Ausschalten", param_type="boolean"),
    client_tool("fistbump", "Bietet der Person eine Ghettofaust an."),
    client_tool("release", "Greifer öffnen, nachdem die Person das Werkzeug genommen hat."),
    client_tool("stop", "Sofort anhalten."),
    client_tool("what_do_you_see", "Sagt, welche Werkzeuge auf dem Tisch liegen und ob vorne eine Person steht."),
]


def _tool_dict(tool):
    return tool if isinstance(tool, dict) else tool.model_dump(by_alias=True, exclude_none=True)


def _compatible(config, definition):
    """Prüft den Aufrufvertrag unabhängig von zusätzlichen serverseitigen Feldern."""
    if config.get("type") != "client" or not config.get("expects_response"):
        return False
    actual = config.get("parameters") or {}
    wanted = definition.get("parameters") or {}
    props = actual.get("properties") or {}
    needed = wanted.get("properties") or {}
    if set(actual.get("required") or []) != set(wanted.get("required") or []) or set(props) != set(needed):
        return False
    return all(props[key].get("type") == value["type"]
               and set(props[key].get("enum") or []) == set(value.get("enum") or [])
               for key, value in needed.items())


def agent_tool_settings(api, prompt):
    """Veraltete Bindungen dieses Agenten ersetzen. Gemeinsame Tool-IDs bleiben unangetastet."""
    definitions = {d["name"]: d for d in TOOL_DEFS}
    seen = set()
    stored = bool(prompt.tool_ids)
    entries = prompt.tool_ids if stored else (prompt.tools or [])
    result = []
    for entry in entries:
        config = _tool_dict(api.tools.get(entry).tool_config if stored else entry)
        name = config["name"]
        if name == "set_table" or (name in definitions and name in seen):
            continue
        seen.add(name)
        definition = definitions.get(name)
        if definition and not _compatible(config, definition):
            result.append(api.tools.create(request={"tool_config": definition}).id if stored else definition)
        else:
            result.append(entry if stored else config)
    for name, definition in definitions.items():
        if name not in seen:
            result.append(api.tools.create(request={"tool_config": definition}).id if stored else definition)
    if stored:
        return {"tool_ids": result}

    # Bei der alten Inline-Schnittstelle ersetzt "tools" auch die Systemwerkzeuge.
    builtins = getattr(prompt, "built_in_tools", None)
    if builtins:
        for tool in _tool_dict(builtins).values():
            if isinstance(tool, dict) and tool.get("name") and tool["name"] not in seen:
                result.append({**tool, "type": "system"})
    return {"tools": result}


def update_agent(api, agent_id):
    """Bei einer Migration bleiben Stimme, Gesprächseinstellungen und andere Anweisungen erhalten."""
    current = api.agents.get(agent_id).conversation_config.agent.prompt
    settings = agent_tool_settings(api, current)
    text = command_prompt(current.prompt or BASE_PROMPT)
    if "tool_ids" in settings:
        unchanged = list(current.tool_ids) == settings["tool_ids"]
    else:
        inline = [_tool_dict(t) for t in (current.tools or [])]
        # Manche API-Antworten liefern Systemwerkzeuge nur im separaten built_in_tools.
        original_names = {tool["name"] for tool in inline}
        unchanged = inline == [tool for tool in settings["tools"]
                               if tool.get("type") != "system" or tool["name"] in original_names]
    if current.prompt == text and unchanged:
        print("Agent ist bereits aktuell.")
        return
    api.agents.update(agent_id, conversation_config={"agent": {"prompt": {"prompt": text, **settings}}})
    print("Agent aktualisiert.")


def main():
    load_env()
    # api_key ausdrücklich: das SDK liest die Variable sonst schon beim Import, vor load_env()
    api = ElevenLabs(api_key=os.environ["ELEVENLABS_API_KEY"]).conversational_ai
    agents = api.agents
    existing = os.environ.get("ELEVENLABS_AGENT_ID")
    kwargs = dict(
        name="Clanki",
        conversation_config={
            "agent": {
                "language": "de",
                "first_message": "{{greeting}}",  # voice.py würfelt die Begrüßung je Session aus
                "dynamic_variables": {"dynamic_variable_placeholders": {"greeting": "Ja?"}},
                # temperature: mehr Abwechslung in den Formulierungen; die Tool-Wahl bleibt trotzdem stabil
                # kein end_call: der Agent legte bei "danke" auf, bevor das Werkzeug übergeben war; auflegen tut
                # voice.py (Wegschicken, nach der Übergabe) bzw. das Stille-Ende
                "prompt": {"prompt": PROMPT, "llm": "gemini-3.5-flash", "temperature": 0.9,
                           "built_in_tools": {"end_call": None}},
            },
            # "Clänki weinerlich": per Voice Design (Vorschlag 7), etwas weniger stabil, damit sie mehr wackelt
            "tts": {"model_id": "eleven_v4_turbo", "voice_id": VOICE_ID, "stability": 0.3},
            # Stille beendet die Session (15 s), damit keine Minuten verpuffen; Wake-Word öffnet sie wieder
            # Keine Unterbrechung durch Hintergrundgespräche (Halle!): sonst bricht er mitten im Satz ab.
            # Transkribiert wird trotzdem weiter, damit "stopp" (voice.py) auch greift, während er spricht.
            # turn_timeout > Stille-Ende: sonst fragt er nach 7 s "Bist du noch da?", statt still aufzulegen
            "turn": {"turn_eagerness": "eager", "silence_end_call_timeout": 15, "turn_timeout": 20,
                     "transcribe_on_disabled_interruptions": True},
            "conversation": {"max_duration_seconds": 600,
                             "client_events": ["audio", "agent_response", "user_transcript",
                                               "agent_response_correction", "agent_tool_response"]},
        },
    )
    if existing:
        update_agent(api, existing)
        return
    kwargs["conversation_config"]["agent"]["prompt"]["tool_ids"] = [
        api.tools.create(request={"tool_config": d}).id for d in TOOL_DEFS]
    agent = agents.create(**kwargs)
    with open(ENV, "a") as f:
        f.write(f"\nELEVENLABS_AGENT_ID={agent.agent_id}\n")
    print("Agent angelegt:", agent.agent_id)
    print("Bearbeiten:", f"https://elevenlabs.io/app/agents/agents/{agent.agent_id}")
    print("Reden (Browser):", f"https://elevenlabs.io/app/talk-to?agent_id={agent.agent_id}")


if __name__ == "__main__":
    main()
