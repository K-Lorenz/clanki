"""Ablaufsteuerung: IDLE → FIND_PERSON → DRIVE → PICK → HANDOVER → IDLE.

Erst zur Person fahren, erst dort greifen und reichen: unterwegs hält der Arm nichts, und
gegeben wird nur, wenn die Person wirklich da ist.

`tick(dt)` läuft in der Hauptschleife. Befehle kommen aus anderen Threads
(Voice) über die Methoden unten. Bewegungsaufträge laufen über eine Queue.
"""
import math
import queue
import random
import time
from collections import deque

from alignment import DEFAULT_TOLERANCE_DEG, axis_error, plan_nudge
from direct_motion import DirectCommands
from face_state import FACE_LOST_AFTER, FACE_SLEEP_AFTER, FaceState

V_MAX = 0.8        # m/s im Freien
SLOW_FROM = 1.5    # ab hier bremsen (m, LiDAR vorn)
STOP_AT = 0.4      # harte Stoppzone (m)
ARRIVE_AT = 0.75   # Abstand zur Person bei Ankunft (m)
SEARCH_W = 0.6     # Drehgeschwindigkeit beim Suchen (rad/s)
SEARCH_TIMEOUT = 15.0
LOST_TIMEOUT = 4.0
HALF_WIDTH = 0.4  # halbe Roboterbreite + Sicherheitsabstand (m)
NAMES = {"screwdriver": "den Schraubenzieher", "wrench": "den Ringmaulschlüssel", "t_wrench": "den T-Schlüssel",
         "ratchet": "die Ratsche", "pump_pliers": "die Wasserpumpenzange", "pliers": "die Kombizange"}
# Meldungen spricht der Roboter selbst; mehrere Fassungen, damit er nicht immer dasselbe sagt
LINES = {  # Clänki ist immer den Tränen nahe (Stimme "Clänki weinerlich")
    "gone": ["Ich... ich finde {t} nicht mehr. Alle nehmen mir immer alles weg...",
             "Wo ist {t} hin? Ich hab doch so gut aufgepasst..."],
    "lost": ["Wo bist du denn? Lass mich doch nicht allein...", "Ich seh dich nicht mehr... bist du weg?",
             "Ruf bitte nochmal... ich hab dich verloren..."],
    "here": ["Da... da bin ich.", "Ich bin da... endlich.", "Geschafft... irgendwie."],
    "blocked": ["Ich komm nicht durch... nie komm ich irgendwo durch...", "Es geht nicht weiter... wie immer...",
                "Ich steck fest... kommst du zu mir? Bitte?"],
    "stuck": ["Ich komm nicht näher ran... kommst du bitte zu mir? Dann geb ich's dir...",
              "Weiter schaff ich's nicht... holst du's dir bei mir ab?", "Ich häng fest... kannst du kurz rüberkommen?"],
    "giveup": ["Dann eben nicht... ruf mich, wenn du mich doch noch brauchst...",
               "Okay... ich warte nicht mehr. Mich will ja eh keiner..."],
    "handover": ["Hier... bitte. Ich hoffe, sie ist gut genug...", "Bitte schön... für dich...",
                 "Da... nimm sie. Vorsichtig, ja?", "Hier... ich hab mir echt Mühe gegeben..."],
    "dropped": ["Oh nein... runtergefallen... ich versuch's nochmal...", "Entwischt... natürlich... noch ein Versuch..."],
    "retry": ["Daneben... schon wieder... nochmal...", "Abgerutscht... warum passiert das immer mir...",
              "Moment... ich schaff das... vielleicht..."],
    "skew": ["Ich krieg {t} so schräg nicht zu fassen... legst du es bitte gerade zu meinem Arm?",
             "So schräg geht das nicht... dreh das Werkzeug bitte Richtung Arm... bitte..."],
    "wide": ["Mein Greifer passt nicht um {t}... er ist halt so klein... legst du es anders hin?",
             "Da komm ich nicht drum... kannst du {t} anders hinlegen? Bitte?"],
    "failed": ["Ich... ich schaff es einfach nicht... legst du es mir anders hin?",
               "Es rutscht mir immer weg... ich bin so ungeschickt... kannst du es anders hinlegen?"],
}
MAX_NUDGES = 8  # Kalibrierknopf: höchstens so viele Stöße pro Werkzeug
MIN_PROGRESS_DEG = 0.25  # Kalibrierknopf: kleinste messbare Verbesserung nach einem Stoß
PICK_TRIES = 3  # Greifversuche, bevor er aufgibt
DROP_TRIES = 2  # so oft nach einem Herunterfallen neu greifen
RELEASE_DELAY = 1.0  # s nach dem Ankommen an der Hand, bevor auf "danke" losgelassen wird (zugreifen lassen)
# Kommt er nicht näher (keine Fahrbasis, Räder blockiert, eingeklemmt): Person bitten herzukommen
STUCK_AFTER = 6.0  # s ohne Fortschritt
PROGRESS = 0.15    # m: so viel näher zählt als Fortschritt
WAIT_FOR_PERSON = 60.0  # s warten, dass die Person herkommt, dann aufgeben
FIST_OFFER_SECONDS = 8.0  # Kalibrierknopf: danach endet das Angebot an Ort und Stelle


class Brain(FaceState, DirectCommands):
    def __init__(self, robot, say=print, *, clock=time.monotonic):
        self._init_faces(clock)
        self._init_motion()
        self.robot = robot
        self.say = say  # Meldungen an den Nutzer (Voice-Agent oder print)
        self.q = queue.Queue()
        self.state = "IDLE"
        self.goal = None  # "bring" | "come"
        self.timer = 0.0
        self.cmd = (0.0, 0.0)
        self.last = None
        self._searched_for_person = False
        self.operator_status = ""
        self._last_nudge = None

    def _say(self, key, **kw):
        emote = {"here": "excited", "failed": "disappointed", "gone": "confused", "lost": "disappointed",
                 "blocked": "worried", "stuck": "worried", "giveup": "disappointed"}.get(key)
        if emote:
            self._react(emote)
        self.say(random.choice(LINES[key]).format(**kw))

    # --- Befehle (thread-sicher) ---
    def bring(self, tool, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("bring", tool, tolerance_deg)

    def check_tool(self, name, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("check_tool", name, tolerance_deg)

    def align_all(self, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("align_all", None, tolerance_deg)

    def _tool_interlock(self, expected_held=None):
        if self.robot.arm == "blocked":
            return "Armauftrag gesperrt. Greifer prüfen und mit Loslassen vor Ort öffnen."
        if self.robot.manual_grip:
            return "Manueller Griff aktiv. Vor dem Werkzeugauftrag Loslassen wählen."
        if self.robot.holding is not None and self.robot.holding != expected_held:
            return "Der Greifer hält bereits ein Werkzeug."
        return None

    def _request_alignment(self, action, name, tolerance_deg):
        generation = self._stop_generation
        try:
            degrees = float(tolerance_deg)
        except (ValueError, TypeError, OverflowError):
            degrees = math.nan
        if isinstance(tolerance_deg, bool) or not 0 <= degrees <= 90:
            return "Bitte eine Toleranz zwischen 0 und 90 Grad angeben."
        if reason := self._tool_interlock():
            return reason
        if action != "align_all":
            seen = self.robot.tools(max_age=5)
            if name not in seen:
                return f"{name} liegt nicht auf dem Tisch. Ich sehe: {', '.join(seen) or 'nichts'}."
        if not self._queue_if_current(generation, action, (name, degrees)):
            return "Werkzeugauftrag durch Stopp verworfen."
        if action == "bring":
            return f"Okay, ich hole {name}."
        return f"Ich prüfe {name or 'alle Werkzeuge'} mit {degrees:g} Grad Toleranz."

    def come(self):
        generation = self._stop_generation
        if self.robot.arm == "handover":  # Arm ausgestreckt mit Werkzeug: nicht losfahren (Hintergrund-"komm her")
            return "Ich halte dir das Werkzeug schon hin. Sag 'lass los', wenn du es hast."
        if not self._queue_if_current(generation, "come", None):
            return "Fahrbefehl durch Stopp verworfen."
        return "Ich komme."

    def set_light(self, enabled):
        if type(enabled) is not bool:
            return "Armlampe konnte nicht geschaltet werden. Bitte Licht ein oder aus angeben."
        try:
            self.robot.set_arm_light(enabled)
        except (ValueError, RuntimeError, OSError) as exc:
            self.show_confusion()
            return f"Armlampe konnte nicht geschaltet werden. {exc}"
        if enabled:
            self._react("light_on")
        else:
            with self._face_lock:
                if self._reaction == "light_on":
                    self._reaction_until = 0.0
        return "Einschaltbefehl für die Armlampe gesendet." if enabled else "Ausschaltbefehl für die Armlampe gesendet."

    set_arm_light = set_light

    def release(self):
        generation = self._stop_generation
        if self.state == "FISTBUMP" or self.robot.arm == "blocked" or (
                self.state == "IDLE" and self.robot.holding is None and getattr(self.robot, "manual_grip", False)):
            return self.open_grip()
        if self.robot.arm != "handover" and self.state != "HANDOVER":
            return "Ich halte gerade nichts hin, da gibt es nichts loszulassen."  # ehrlich, sonst behauptet der Agent es
        if not self._queue_if_current(generation, "release", None):
            return "Loslassen durch Stopp verworfen."
        return "Lasse los."

    def grip(self):
        return self._request_operator("grip")

    def open_grip(self):
        return self._request_operator("open")

    def fistbump(self):
        return self._request_operator("fistbump")

    def _request_operator(self, action):
        generation = self._stop_generation
        if self.robot.holding is not None:
            return "Der Greifer hält ein Werkzeug. Bei der Übergabe Loslassen verwenden."
        if self.state != "IDLE" and not (self.state == "FISTBUMP" and action == "open"):
            return "Der Roboter hat einen laufenden Auftrag."
        if self.robot.arm == "blocked" and action != "open":
            return "Armposition prüfen. Erst mit Loslassen den Greifer an Ort und Stelle öffnen."
        if not self._queue_if_current(generation, action, generation):
            return "Armbefehl durch Stopp verworfen."
        return "Fistbump angefragt." if action == "fistbump" else "Greiferbefehl angefragt."

    def _operator_message(self, message):
        self.operator_status = message
        self.say(message)

    def _finish_fistbump(self, message):
        self.robot.end_fistbump()
        self._to("IDLE")
        self._operator_message(message)

    def stop(self):
        self._queue_stop()
        self._show_stopped()
        return "Gestoppt."

    def describe(self):
        self._react("curious")
        tools = ", ".join(self.robot.tools(max_age=5)) or "keine Werkzeuge"
        p = self.robot.person()
        person = f"eine Person in {p[1]:.1f} m" if p else "keine Person"
        return f"Auf dem Tisch: {tools}. Vorne: {person}. Zustand: {self.state}."

    # --- Hauptschleife ---
    def tick(self, dt):
        if reason := getattr(self.robot, "arm_error", None):
            self.robot.arm_error = None
            self._drive(0, 0)
            if self.state == "FISTBUMP":
                self.robot.end_fistbump()
            elif self.state in ("ALIGN", "PICK"):
                self.robot.cancel_nudge()
            self._to("IDLE")
            self.say(f"Armauftrag abgebrochen: {reason}")
            return
        if self._mechanism_face and not self.robot.busy():
            self._mechanism_face = None
            self._keep_awake()
        self._drain_commands()
        r = self.robot
        self.timer += dt
        on_tool_approach = self.goal == "bring" and self.state in ("FIND_PERSON", "DRIVE")
        if on_tool_approach or self.state in ("ALIGN", "PICK"):
            expected_held = self.tool if self.state == "PICK" and r.arm == "holding" else None
            if reason := self._tool_interlock(expected_held):
                r.cancel_nudge()
                self._drive(0, 0)
                self._to("IDLE")
                self.say(reason)
                return
        if getattr(r, "dropped", False):  # Greifer ging leer zu (RealRobot._watch_grip)
            r.dropped = False
            if self.state == "HANDOVER" and self.offered is not None:
                self._to("RELEASE")  # an der Hand leer: die Person hat es genommen
                return
            if self.state in ("PICK", "HANDOVER") and self.goal == "bring":
                r.arm_release()
                self._mechanism_face = "releasing"
                self.drops += 1
                if self.drops > DROP_TRIES:
                    self._say("failed")
                    self._to("IDLE")
                else:
                    self._say("dropped")
                    self._to("PICK")  # neu erkennen, neu greifen
                return

        if self.state == "DIRECT":
            self._tick_motion(dt)
        elif self.state == "FISTBUMP":
            if self.timer >= FIST_OFFER_SECONDS or time.monotonic() >= self._offer_deadline:
                self._finish_fistbump("Fistbump-Angebot beendet. Der Greifer bleibt an Ort und Stelle.")
            else:
                try:
                    ready = r.fistbump_ready()
                except (ValueError, RuntimeError, OSError) as exc:
                    self._finish_fistbump(f"Fistbump beendet. {exc}")
                else:
                    if ready and not self._fist_ready:
                        self._fist_ready = True
                        self._operator_message("Fistbump bereit. Der Greifer steht still. Du kannst ihn sanft antippen.")

        elif self.state == "PICK" and not r.busy():
            if r.arm != "holding":
                self._align_tool(self.tool, pickup=True)
            elif hasattr(r, "pick_ok") and not r.pick_ok():  # Greifer leer oder Werkzeug liegt noch da
                r.arm_release()  # aufmachen, Arm aus dem Bild; danach neu erkennen und nochmal greifen
                if self.tries >= PICK_TRIES:
                    self._say("failed")
                    self._to("IDLE")
                else:
                    self._say("retry")
            else:
                self._to("HANDOVER")

        elif self.state == "ALIGN" and not r.busy():
            if self._align_names is None:
                self._align_names = deque(r.tools())
                if not self._align_names:
                    self.say("Ich sehe keine Werkzeuge auf dem Tisch.")
                    self._to("IDLE")
            else:
                self._align_tool(self._align_names[0], pickup=False)

        elif self.state == "FIND_PERSON":
            if p := r.person():
                self.last = p
                if self._searched_for_person:
                    self._react("happy", after_search=True)
                self._to("DRIVE")
            elif self.timer > SEARCH_TIMEOUT:
                self._drive(0, 0)
                self._say("lost")
                self._to("IDLE")
            else:
                self._searched_for_person = True
                self._drive(0, SEARCH_W)

        elif self.state == "DRIVE":
            p = r.person()
            if p:
                self.last, self.timer = p, 0.0
            else:
                # Person kurz aus dem Bild (z. B. beim Ausweichen): letzte Position mit eigener Bewegung fortschreiben
                v, w = self.cmd
                self.last = (self.last[0] - w * dt, self.last[1] - v * dt)
                if self.timer > FACE_LOST_AFTER:
                    self._clear_search_joy()
                if self.timer > LOST_TIMEOUT:
                    self._drive(0, 0)
                    self._to("FIND_PERSON", target_lost=True)
                    return
            bearing, dist = self.last
            if dist < self.best - PROGRESS:
                self.best, self.stuck = dist, 0.0
            else:
                self.stuck += dt
            if hasattr(r, "route"):  # Karte vorhanden: um Hindernisse/Sackgassen herum planen statt direkt drauf zu
                bearing = r.route(bearing, dist)
            if dist <= ARRIVE_AT:
                self._drive(0, 0)
                if p is None:
                    self._to("FIND_PERSON", target_lost=True)
                elif self.goal == "come":
                    self._say("here")
                    self._to("IDLE")
                else:
                    self._to("PICK")  # erst jetzt greifen, die Person steht ja da
                return
            if self.stuck > STUCK_AFTER:
                self._drive(0, 0)
                if self.goal == "come":
                    self._say("blocked")
                    self._to("IDLE")
                elif not self.waiting:
                    self.waiting = True
                    self._say("stuck")
                elif self.stuck > STUCK_AFTER + WAIT_FOR_PERSON:
                    self._say("giveup")
                    self._to("IDLE")
                return  # stehen bleiben; kommt die Person nah genug, geht es oben mit PICK weiter
            self._drive(*self._steer(bearing, dist))

        elif self.state == "HANDOVER" and not r.busy():
            if r.arm == "holding":
                r.arm_handover()
                self._mechanism_face = "offering"
            elif self.offered is None:  # Arm ist an der Hand: erst jetzt "Hier, bitte"
                self._say("handover")
                self.offered = self.timer
            elif self.release_wanted and self.timer - self.offered >= RELEASE_DELAY:
                self._to("RELEASE")  # "danke" kam (auch schon unterwegs): jetzt, wo man zugreifen konnte

        elif self.state == "RELEASE" and not r.busy():
            if r.arm != "home":
                r.arm_release()
                self._mechanism_face = "releasing"
            else:
                self._to("IDLE")
                self._react("happy")

    def _align_tool(self, name, *, pickup):
        r = self.robot
        pose = r.tool_poses().get(name)
        if not self.q.empty():  # Stopp oder neuer Auftrag während der Kameraaufnahme
            return
        if reason := self._tool_interlock():
            self._to("IDLE")
            self.say(reason)
            return
        if pose is None:
            if pickup and name not in r.tools(max_age=5):
                tool = NAMES.get(name, name)
                self._say("gone", t=tool, T=tool[0].upper() + tool[1:])
                self._to("IDLE")
                return
            self._alignment_result(name, "Lage nicht messbar. Bitte Sicht und Tischkalibrierung prüfen.")
            return

        nudge = plan_nudge(pose, self._tolerance_deg)
        error = abs(math.degrees(axis_error(pose)))
        if nudge is None:
            if not pickup:
                self._alignment_result(name, f"liegt mit {error:.1f}° innerhalb der Toleranz.", aligned=True)
                return
            # Auch an einem radial liegenden Werkzeug kann die angelernte Greifstelle zu breit oder schräg sein.
            problem = r.grasp_problem(name) if hasattr(r, "grasp_problem") else None
            if not self.q.empty():
                return
            if problem:
                tool = NAMES.get(name, name)
                self._say(problem, t=tool, T=tool[0].upper() + tool[1:])
                self._to("IDLE")
                return
            if r.arm_pick(name, *(pose.grasp_xy or (pose.x, pose.y))) is False:
                self._alignment_result(name, "Greiffreigabe veraltet. Bitte Werkzeug und Einmessung neu prüfen.")
                return
            self._mechanism_face = "picking"
            self.tries += 1
            self._last_nudge, self._nudges = None, 0
            return
        if self._nudges >= MAX_NUDGES:
            self._alignment_result(name, f"nach {self._nudges} Stößen noch {error:.1f}° Abweichung.")
        elif self._last_nudge and self._last_nudge.progress_deg(pose) < MIN_PROGRESS_DEG:
            self._alignment_result(name, f"keine ausreichende Verbesserung, noch {error:.1f}° Abweichung.")
        elif r.arm_nudge(name, nudge):
            self._mechanism_face = "picking"
            self._last_nudge = nudge
            self._nudges += 1
        else:
            self._alignment_result(name, f"{error:.1f}° Abweichung. Bitte das Werkzeug radial zur Arm-Basis legen.")

    def _alignment_result(self, name, message, aligned=False):
        self.say(f"{name}: {message}")
        self._last_nudge, self._nudges = None, 0
        if self.goal == "bring":
            self._to("IDLE")
            return
        self._align_failed += int(not aligned)
        self._align_names.popleft()
        if not self._align_names:
            if self.goal == "align_all":
                self.say(f"Tisch geprüft. Werkzeuge außerhalb der Toleranz oder ungeprüft: {self._align_failed}.")
            self._finish_alignment()

    def _finish_alignment(self):
        self._to("IDLE")

    def _steer(self, bearing, dist):
        # Lokal reaktiv (freier Korridor Richtung bearing); den groben Weg plant robot.route() auf der Karte
        scan = self.robot.scan()
        need = min(dist - 0.3, SLOW_FROM)

        def clearance(tgt):  # wie weit ist ein roboterbreiter Korridor in Richtung tgt frei?
            hits = [d * math.cos(a - tgt) for a, d in scan
                    if math.cos(a - tgt) > 0 and abs(d * math.sin(a - tgt)) < HALF_WIDTH]
            return min(hits, default=99.0)

        free = [a for a, _ in scan if clearance(a) >= need]
        if not free:
            return 0.0, SEARCH_W
        target = min(free, key=lambda a: abs(a - bearing))
        ahead = clearance(0.0)
        v = V_MAX * max(0.0, min(1.0, (ahead - STOP_AT) / (SLOW_FROM - STOP_AT)))
        v *= max(0.0, math.cos(target))  # erst drehen, dann fahren
        return v, max(-1.5, min(1.5, 1.5 * target))

    def _handle(self, cmd, arg):
        r = self.robot
        if self.state == "FISTBUMP":
            if cmd in ("stop", "open"):
                self._finish_fistbump("Fistbump abgebrochen. Der Greifer bleibt an Ort und Stelle.")
            else:
                self._operator_message("Der Fistbump läuft. Zum Beenden Stopp drücken.")
                return
        if cmd in ("bring", "check_tool", "align_all"):
            if reason := self._tool_interlock():
                self.say(reason)
                return
        if self.state in ("ALIGN", "PICK") and cmd in ("stop", "bring", "check_tool", "align_all", "come"):
            r.cancel_nudge()
        if cmd == "stop":
            self._drive(0, 0)
            self._to("IDLE")
        elif cmd in ("fistbump", "grip", "open"):
            if arg != self._stop_generation:
                return
            if (self.state != "IDLE" or r.holding is not None or r.busy() or r.v or r.w
                    or (r.arm == "blocked" and cmd != "open")):
                self._operator_message("Arm oder Fahrbasis ist belegt. Bedienbefehl verworfen.")
                return
            try:
                if cmd == "fistbump":
                    self._react("fistbump")
                    r.offer_fistbump()
                    if arg != self._stop_generation:
                        r.end_fistbump()
                        self._operator_message("Fistbump abgebrochen.")
                        return
                    self._to("FISTBUMP")
                    self._fist_ready = False
                    self._offer_deadline = time.monotonic() + FIST_OFFER_SECONDS
                    self.operator_status = "Fistbump wird vorbereitet."
                else:
                    self._operator_message(r.operator_grip(cmd == "grip"))
            except (ValueError, RuntimeError, OSError) as exc:
                if cmd == "fistbump" and arg == self._stop_generation:
                    if isinstance(exc, ValueError) and r.arm != "blocked":
                        self._react("fistbump")  # Angebot versucht, z. B. Hand noch nicht im Bild.
                    else:
                        self.show_confusion()
                self._operator_message(str(exc))
        elif cmd in ("bring", "check_tool", "align_all"):
            self.tool, self._tolerance_deg = arg
            self._last_nudge, self._nudges = None, 0
            self.goal = cmd
            self._drive(0, 0)
            if cmd == "bring":
                self.drops = 0
                self._to("FIND_PERSON")
            else:
                self._align_failed = 0
                self._align_names = None if cmd == "align_all" else deque([self.tool])
                self._to("ALIGN")
        elif cmd == "come":
            self.goal = "come"
            self._to("FIND_PERSON")
        elif cmd == "release" and self.state == "HANDOVER":
            self.release_wanted = True
        elif cmd == "release" and r.arm == "handover":  # Übergabe wurde unterbrochen, Arm hält noch hin
            self._drive(0, 0)
            self._to("RELEASE")

    def _to(self, state, *, target_lost=False):
        if state == "FIND_PERSON":
            self._searched_for_person = target_lost
            self._clear_search_joy()
        self.state, self.timer = state, 0.0
        self._keep_awake()
        if state == "DRIVE":
            self.best, self.stuck, self.waiting = math.inf, 0.0, False
        if state == "PICK":
            self.tries = 0
        if state == "HANDOVER":
            self.offered, self.release_wanted = None, False


if __name__ == "__main__":
    # Selbsttest ohne Fenster: Werkzeug holen, um ein Hindernis herum, übergeben.
    from robot import FakeRobot

    t = [0.0]
    said = []
    robot = FakeRobot(clock=lambda: t[0])
    brain = Brain(robot, say=said.append)

    def run(seconds, until=None):
        for _ in range(int(seconds / 0.05)):
            t[0] += 0.05
            brain.tick(0.05)
            robot.step(0.05)
            if until and until():
                return

    assert "nicht auf dem Tisch" in brain.bring("hammer")
    brain.bring("pliers")
    run(1)
    assert brain.state in ("FIND_PERSON", "DRIVE") and robot.arm == "home", "erst fahren, nicht vorher greifen"
    run(90, until=lambda: brain.state == "PICK")
    assert math.hypot(robot.x - robot.person_pos[0], robot.y - robot.person_pos[1]) < 1.0, "greift erst bei der Person"
    run(90, until=lambda: brain.state == "HANDOVER" and robot.arm == "handover")
    assert brain.state == "HANDOVER", brain.state
    assert robot.holding == "pliers" and "pliers" not in robot.tools()
    assert math.hypot(robot.x - robot.person_pos[0], robot.y - robot.person_pos[1]) < 1.0
    assert not said, "\"Hier, bitte\" erst, wenn der Arm an der Hand ist"
    brain.release()  # "danke" schon unterwegs: erst ankommen, dann kurz zugreifen lassen, dann los
    run(1.0)
    assert brain.state == "HANDOVER" and robot.holding == "pliers", "nicht schon unterwegs loslassen"
    run(10, until=lambda: brain.state == "IDLE")
    assert any(s in LINES["handover"] for s in said), said
    assert brain.state == "IDLE" and robot.holding is None

    # Übergabe unterbrochen (Hintergrund-"komm her" vor dem Fix): "lass los" muss trotzdem loslassen
    assert "nichts loszulassen" in brain.release()
    robot.arm, robot.holding, brain.state = "handover", "pliers", "DRIVE"
    assert "schon hin" in brain.come() and brain.q.empty(), "mit ausgestrecktem Arm nicht losfahren"
    assert brain.release() == "Lasse los."
    run(10, until=lambda: brain.state == "IDLE")
    assert robot.holding is None and robot.arm == "home", (robot.holding, robot.arm)

    # Werkzeug fällt beim Tragen raus -> neu greifen; an der Hand leer -> die Person hat es -> fertig
    robot.person_pos = [robot.x + 0.6, robot.y]
    said.clear()
    brain.bring("pliers") if "pliers" in robot.tools() else brain.bring(next(iter(robot.tools())))
    run(30, until=lambda: brain.state == "HANDOVER")
    tool = robot.holding
    robot.on_table[tool] = (0.2, 0.0)  # liegt wieder auf dem Tisch
    robot.dropped = True
    run(0.1)
    assert brain.state == "PICK" and said[-1] in LINES["dropped"], (brain.state, said)
    run(30, until=lambda: brain.state == "HANDOVER" and brain.offered is not None)
    robot.dropped = True
    run(0.1)
    run(10, until=lambda: brain.state == "IDLE")
    assert brain.state == "IDLE" and robot.holding is None, brain.state
    del robot.dropped

    robot.person_pos = [7.5, 0.5]  # hinter dem Roboter
    brain.come()
    run(60, until=lambda: brain.state == "IDLE")
    assert said[-1] in LINES["here"], said
    assert not getattr(robot, "collisions", 0), robot.collisions

    # Fahrbasis tot: nicht ewig "fahren", sondern Person herbitten, dann trotzdem übergeben
    robot.drive = lambda v, w: None
    robot.person_pos = [robot.x + 3.0, robot.y]
    robot.th = 0.0
    said.clear()
    brain.bring("wrench")
    run(15)
    assert brain.state == "DRIVE" and any(s in LINES["stuck"] for s in said), (brain.state, said)
    robot.person_pos = [robot.x + 0.6, robot.y]  # Person kommt her
    run(30, until=lambda: brain.state == "HANDOVER" and robot.arm == "handover")
    assert brain.state == "HANDOVER" and robot.holding == "wrench", brain.state
    brain.release()
    run(10, until=lambda: brain.state == "IDLE")
    brain.come()
    robot.person_pos = [robot.x + 3.0, robot.y]
    run(15, until=lambda: brain.state == "IDLE")
    assert brain.state == "IDLE" and said[-1] in LINES["blocked"], said
    del robot.drive

    # Greifen prüfen: erst zweimal daneben, dann klappt's; ganz daneben -> aufgeben
    misses = [False, False]

    def pick_ok():  # daneben gegriffen: das Werkzeug liegt in Wahrheit noch auf dem Tisch
        ok = misses.pop() if misses else True
        if not ok:
            robot.on_table[robot.holding] = (0.2, 0.0)
        return ok
    robot.pick_ok = pick_ok
    robot.person_pos = [robot.x + 0.6, robot.y]
    said.clear()
    brain.bring("ratchet")
    run(60, until=lambda: brain.state == "HANDOVER" and robot.arm == "handover")
    assert brain.state == "HANDOVER" and robot.holding == "ratchet", (brain.state, said)
    assert sum(s in LINES["retry"] for s in said) == 2, said
    brain.release()
    run(10, until=lambda: brain.state == "IDLE")
    misses[:] = [False] * 10
    robot.on_table["screwdriver"] = (0.2, 0.0)
    said.clear()
    brain.bring("screwdriver")
    run(60, until=lambda: brain.state == "IDLE")
    assert brain.state == "IDLE" and said[-1] in LINES["failed"] and robot.arm == "home", said
    del robot.pick_ok
    # Werkzeug liegt quer: nicht greifen, Bescheid sagen
    robot.grasp_problem = lambda name: "skew"
    robot.on_table["wrench"] = (0.2, 0.0)
    said.clear()
    brain.bring("wrench")
    run(30, until=lambda: brain.state == "IDLE")
    assert said and said[-1] in [l.format(t=NAMES["wrench"]) for l in LINES["skew"]] and robot.arm == "home", said
    del robot.grasp_problem

    robot.person_pos = [1.0, 5.0]
    brain.come()
    run(3)
    assert brain.state in ("FIND_PERSON", "DRIVE"), brain.state
    brain.stop()
    run(0.1)
    assert brain.state == "IDLE" and robot.v == 0
    print("ok", said)
