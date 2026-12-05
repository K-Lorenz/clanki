"""Direkte Sprachbefehle für den Roboter, unabhängig von ElevenLabs."""
import math
import re
import threading
from concurrent.futures import Future, ThreadPoolExecutor

from alignment import DEFAULT_TOLERANCE_DEG


_ONES = "null eins zwei drei vier fünf sechs sieben acht neun".split()
_TEENS = "zehn elf zwölf dreizehn vierzehn fünfzehn sechzehn siebzehn achtzehn neunzehn".split()
_TENS = "zwanzig dreißig vierzig fünfzig sechzig siebzig achtzig neunzig".split()
_NUMBERS = {name: n for n, name in enumerate(_ONES + _TEENS)}
for tens, name in enumerate(_TENS, 2):
    _NUMBERS[name] = tens * 10
    for digit in range(1, 10):
        prefix = "ein" if digit == 1 else _ONES[digit]
        _NUMBERS[prefix + "und" + name] = tens * 10 + digit
for hundreds, name in [(1, "hundert"), (1, "einhundert"), (2, "zweihundert"), (3, "dreihundert")]:
    _NUMBERS[name] = hundreds * 100
    for word, value in list(_NUMBERS.items()):
        if 0 < value < 100:
            _NUMBERS[name + word] = hundreds * 100 + value
_NUMBERS.update(ein=1, einen=1, einem=1, eine=1, halben=0.5, halbe=0.5, viertel=0.25)
_NUMBERS = {key.casefold(): value for key, value in _NUMBERS.items()}
_AMOUNT = r"[+-]?\d+(?:[.,]\d+)?|[a-zäöü]+"
_DIRECTION = r"links?|rechts"
_TURN = re.compile(rf"(?:(?:dreh(?:e|en)?|wend(?:e|en)?|biege?|bieg)\s+(?:dich\s+)?)?"
                   rf"(?:(?:um\s+)?(?P<before>{_AMOUNT})\s*(?:grad|°)\s+)?"
                   rf"(?:nach\s+)?(?P<side>{_DIRECTION})"
                   rf"(?:\s+(?:um\s+)?(?P<after>{_AMOUNT})\s*(?:grad|°)?)?(?:\s+ab)?")
_DISTANCE = rf"({_AMOUNT})\s*(zentimeter|cm|meter|m)"
_MOVE = re.compile(rf"(?:(?:fahr(?:e|en)?|roll(?:e|en)?|geh(?:e|en)?)\s+)?"
                   rf"(?:{_DISTANCE}\s+)?(vorwärts|geradeaus|vor|zurück|rückwärts)(?:\s+{_DISTANCE})?")
_ON_OFF = r"(an|ein|aus|einschalten|anschalten|ausschalten|anmachen|ausmachen)"
_LIGHT = re.compile(rf"(?:(?:schalt(?:e)?|mach(?:e)?|knips(?:e)?)\s+)?(?:(?:das|die|dein|deine)\s+)?"
                    rf"(?:licht|lampe|armlampe)\s+{_ON_OFF}")
_TOOLS = {"ratsche": "ratchet", "bit-ratsche": "ratchet", "bit ratsche": "ratchet",
          "schraubenzieher": "screwdriver", "schraubendreher": "screwdriver",
          "schraubenschlüssel": "wrench", "ringmaulschlüssel": "wrench", "maulschlüssel": "wrench",
          "t-steckschlüssel": "t_wrench", "t steckschlüssel": "t_wrench",
          "wasserpumpenzange": "pump_pliers", "kombizange": "pliers"}


def _number(value):
    if value in _NUMBERS:
        return _NUMBERS[value]
    try:
        return float(value.replace(",", "."))
    except ValueError:
        return None


def direct_command(text):
    """Ein eigenständiger Auftrag; ein Thema, Zitat oder verneinter Satz löst nichts aus."""
    text = text.casefold().replace("’", "'").strip()
    if any(mark in text for mark in '„“”«»"'):
        return None
    text = re.sub(r"(?<=stopp)[!.]+\s+(?=stopp?\b)", " ", text)
    text = re.sub(r"[,](?!\d)|[.!?…]+$", " ", text)
    text = re.sub(r"\b(?:bitte|mal)\b", " ", text)
    text = re.sub(r"\b(links|rechts)(?:rum|herum)\b", r"\1", text)
    text = " ".join(text.split())
    text = re.sub(r"^(?:(?:(?:hey|hallo) )?cl[äa]nk[iy] |(?:kannst|könntest) du )+", "", text)
    text = re.sub(r"\s+cl[äa]nk[iy]$", "", text)
    if re.fullmatch(r"(?:nein )?(?:(?:stopp?|halt) )*(?:(?:sofort|jetzt) )?(?:(?:stopp?|stoppe|notstopp|halt|anhalten)(?: (?:an|sofort|jetzt))?|"
                    r"(?:halt|halte)(?: (?:sofort|jetzt))? an|bleib(?: sofort)? stehen|stehen bleiben)", text):
        return "stop", {}
    # „Rechts drehen“ und „fahr nach links“ sind ebenfalls reine Drehungen.
    text = re.sub(r"^(?:fahr|fahre) (?:nach )?(links?|rechts)\b", r"\1", text)
    text = re.sub(r"\s+(?:drehen|abbiegen)$", "", text)
    if match := _TURN.fullmatch(text):
        before, after = match["before"], match["after"]
        if not (before and after):
            degrees = _number(before or after) if before or after else 90
            if degrees is not None:
                return "turn", {"direction": "right" if match["side"] == "rechts" else "left", "degrees": degrees}
    if match := _MOVE.fullmatch(text):
        before, unit1, direction, after, unit2 = match.groups()
        if not (before and after):
            distance = _number(before or after) if before or after else 0.25
            if distance is not None and math.isfinite(distance):
                if (unit1 or unit2) in ("zentimeter", "cm"):
                    distance /= 100
                return "move", {"direction": "backward" if direction in ("rückwärts", "zurück") else "forward",
                                "distance_m": distance}
    if match := _LIGHT.fullmatch(text):
        return "set_light", {"enabled": match[1] not in ("aus", "ausschalten", "ausmachen")}
    if re.fullmatch(r"(?:(?:gib|geb|gibst|mach|zeig|biete) (?:mir )?(?:(?:einen|den|einen kleinen) )?)?"
                    r"(?:fist[- ]?bump|faustgruss|faust[- ]?check|ghetto[- ]?faust)(?: an)?", text) or text == "gib mir die faust":
        return "fistbump", {}
    if text in ("komm her", "komm zu mir"):
        return "come_here", {}
    if text in ("lass los", "loslassen", "lass das werkzeug los"):
        return "release", {}
    if text in ("öffne den greifer", "greifer öffnen", "mach den greifer auf"):
        return "open_grip", {}
    if text in ("schliess den greifer", "schliesse den greifer", "greifer schliessen", "greif zu"):
        return "grip", {}
    if text in ("was siehst du", "welche werkzeuge siehst du", "schau auf den tisch"):
        return "what_do_you_see", {}
    if text in ("richte alle werkzeuge aus", "richte die werkzeuge aus", "alle werkzeuge ausrichten"):
        return "align_all", {}
    tool = re.fullmatch(r"(bring(?:e)?|hol(?:e)?|gib|prüfe?) (?:mir )?(?:(?:den|die|das|einen|eine|ein) )?(.+)", text)
    if tool and tool[2] in _TOOLS:
        return ("check_tool" if tool[1].startswith("prüf") else "bring_tool"), {"tool": _TOOLS[tool[2]]}
    return None


class VoiceCommands:
    """Ein direkter Auftrag wird einmal ausgelöst, auch wenn der Agent ein Tool nachliefert."""

    def __init__(self, brain):
        self.handlers = {
            "bring_tool": lambda p: brain.bring(p.get("tool", ""), p.get("tolerance_deg", DEFAULT_TOLERANCE_DEG)),
            "check_tool": lambda p: brain.check_tool(p.get("tool", ""), p.get("tolerance_deg", DEFAULT_TOLERANCE_DEG)),
            "align_all": lambda p: brain.align_all(p.get("tolerance_deg", DEFAULT_TOLERANCE_DEG)),
            "come_here": lambda p: brain.come(),
            "release": lambda p: brain.release(),
            "stop": lambda p: brain.stop(),
            "what_do_you_see": lambda p: brain.describe(),
            "turn": lambda p: brain.turn(p.get("direction"), p.get("degrees", 90)),
            "move": lambda p: brain.move(p.get("direction"), p.get("distance_m", 0.25)),
            "set_light": lambda p: brain.set_light(p.get("enabled")),
            "fistbump": lambda p: brain.fistbump(),
        }
        # Der bestehende Pi-Agent verwendet für dieselbe Armlampe diesen Toolnamen.
        self.handlers["set_arm_light"] = self.handlers["set_light"]
        if hasattr(brain, "open_grip") and hasattr(brain, "grip"):
            self.handlers["open_grip"] = lambda p: brain.open_grip()
            self.handlers["grip"] = lambda p: brain.grip()
        self.last_direct = None
        self.indirect = False
        self.results = {}
        self.lock = threading.Lock()
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="clanki-voice-io")
        self.closed = False

    def close(self):
        with self.lock:
            self.closed = True
        self.worker.shutdown(wait=False)

    def _execute(self, name, params, pending):
        # Kamerazugriffe und Hardware-I/O dürfen den Stopp-Callback nie am Router sperren.
        try:
            result = self.handlers[name](params)
        except Exception as exc:
            pending.set_exception(exc)
            raise
        pending.set_result(result)
        return result

    def heard(self, text, *, on_result=None):
        command = direct_command(text)
        with self.lock:
            if self.closed:
                return None
            self.last_direct = None
            self.indirect = command is None and bool(re.search(
                r'[„“”«»"]|\b(?:nein|nicht|kein\w*|erklär\w*|bedeutet|zitiere|angenommen|wenn)\b', text.casefold()))
            if command is None or command[0] not in self.handlers:
                return None
            name, params = command
            pending = Future()
            self.last_direct = (name, pending)
            if on_result is not None and name in ("what_do_you_see", "set_light", "bring_tool", "check_tool", "align_all"):
                # Der SDK-Thread empfängt auch den nächsten Stopp. Kamera und serielle
                # Lampenzugriffe laufen separat, in der Reihenfolge der Sprachaufträge.
                self.worker.submit(self._background, name, params, pending, on_result)
                return True
        result = self._execute(name, params, pending)
        if on_result is not None:
            on_result(result)
        return result

    def _background(self, name, params, pending, on_result):
        with self.lock:
            if self.closed or self.last_direct != (name, pending):
                pending.set_result("Auftrag wurde zwischenzeitlich abgelöst.")
                return
        try:
            result = self._execute(name, params, pending)
        except Exception as exc:
            result = f"Befehl fehlgeschlagen: {exc}"
        on_result(result)

    def tool(self, name, params):
        call_id = params.get("tool_call_id")
        canonical = "set_light" if name == "set_arm_light" else name
        execute = False
        with self.lock:
            if call_id and call_id in self.results:
                pending = self.results[call_id]
            elif self.closed:
                return "Gespräch beendet."
            elif self.last_direct and canonical == self.last_direct[0]:
                pending = self.last_direct[1]
            else:
                pending = Future()
                if self.indirect and canonical != "what_do_you_see":
                    pending.set_result("Kein direkter Auftrag zur Ausführung.")
                elif self.last_direct and canonical != "stop":
                    pending.set_result("Der gesprochene Direktbefehl wurde bereits bearbeitet.")
                else:
                    execute = True
                    if canonical == "stop":
                        self.last_direct = (canonical, pending)
            if call_id:
                self.results[call_id] = pending
        return self._execute(name, params, pending) if execute else pending.result()
