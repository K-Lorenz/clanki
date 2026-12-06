"""Werkzeugauftrag: Person erreichen, im Stand greifen und übergeben, danach derselben Person folgen.

Erst zur Person fahren, erst dort greifen und reichen: unterwegs hält der Arm nichts, und
gegeben wird nur, wenn die Person wirklich da ist.

`tick(dt)` läuft in der Hauptschleife. Befehle kommen aus anderen Threads
(Voice) über die Methoden unten. Bewegungsaufträge laufen über eine Queue.
"""
import math
import queue
import random
import threading
import time
from collections import deque

from alignment import DEFAULT_TOLERANCE_DEG, axis_error, plan_nudge
from direct_motion import DirectCommands
from lidar import BINS, bin_angle
from robot import valid_scan
from runtime_settings import DEFAULT_FOLLOW, FOLLOW_DEFAULTS, FOLLOW_LIMITS, FOLLOW_NAMES, FOLLOW_SPEED
from runtime_settings import SettingsWriteError, follow_values

V_MAX = 0.8        # m/s im Freien
SLOW_FROM = 1.5    # ab hier bremsen (m, LiDAR vorn)
STOP_AT = 0.4      # harte Stoppzone (m)
ARRIVE_AT = 0.75   # Abstand zur Person bei Ankunft (m)
FOLLOW_BRAKE_RANGE = 0.6  # Kalibrierknopf: ab diesem Abstand vor dem Haltepunkt linear verlangsamen (m)
REAR_STOP = 0.60  # m vom LiDAR bis zum Mindestabstand hinter der Basis
REAR_STOP_MARGIN = 0.02  # m vor der hinteren Stoppzone die Räder ganz anhalten
LIDAR_HALF_BIN = math.pi / BINS
# Rückraum bis zu beiden Seitenkanten, einschließlich Sektoren, die 90° berühren.
REAR_SECTORS = tuple((i, bin_angle(i)) for i in range(BINS)
                     if abs(bin_angle(i)) >= math.pi / 2 - LIDAR_HALF_BIN - 1e-9)
FOLLOW_W_MAX = 1.0  # rad/s, Drehgrenze der Fahrbasis
SEARCH_COMMAND_HORIZON = 0.75  # s: 0,5 s Basis-Watchdog plus Spielraum für Prüftakt und Regellatenz
SEARCH_ANGLE_TOL = math.radians(0.20)  # Kalibrierknopf: unter dieser Restdrehung Räder ausschalten
CAP_SEARCH_DELAY = 3.0  # s ohne Sichtung vor der Suchdrehung
CAP_SEARCH_W = 0.30  # Kalibrierknopf: langsame Suche ohne sichtbares Ziel (rad/s)
CENTER_W = 0.50    # rad/s bei vollem Bildversatz und Standardtempo; auch bei verzögerten Bildern ruhig einregeln
CAP_TURN_CLEARANCE = 0.60  # Kalibrierknopf: Mindestabstand rundum für die Drehung (m)
CAP_CENTER = 0.12  # nahe der Bildmitte zählt die letzte Bewegung für die Suchrichtung
CAP_MOTION_MIN = 0.03  # kleinere Änderungen können Kamerazittern sein
SEARCH_W = 0.6     # Drehgeschwindigkeit beim Suchen (rad/s)
SEARCH_TIMEOUT = 15.0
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
FIST_WAIT_SECONDS = 2.0
FIST_OFFER_SECONDS = 8.0  # Kalibrierknopf: danach endet das Angebot an Ort und Stelle


FACE_TURN_AT = 0.25  # Kalibrierknopf: rad/s ab denen die Anzeige eine Kurve zeigt
FACE_LOST_AFTER = 0.3  # s; kurze Lücken der Erkennung überspringen
FACE_STOP_TIME = 1.2  # s
FACE_SLEEP_AFTER = 45.0  # s ohne Bewegung, Befehl oder Gespräch
FACE_REACTION_TIMES = {  # s
    "happy": 1.8, "excited": 1.6, "curious": 3.0, "surprised": 0.7,
    "confused": 2.0, "disappointed": 2.6, "light_on": 1.8, "worried": 2.0, "fistbump": 1.5,
    "picking": 1.2, "releasing": 1.2, "holding": 1.2, "stopped": FACE_STOP_TIME,
}
FACE_STATUS = {
    "gone": "confused", "lost": "disappointed", "here": "excited",
    "blocked": "worried", "stuck": "worried", "giveup": "disappointed", "dropped": "surprised",
    "retry": "confused", "skew": "confused", "wide": "confused", "failed": "disappointed",
}


NAVIGATION_GOALS = frozenset(("come", "bring", "follow"))
VISION_COMMANDS = NAVIGATION_GOALS | {"check_tool", "align_all"}
VISION_MISSIONS = frozenset(("FIND_PERSON", "DRIVE", "FOLLOW", "PICK", "HANDOVER", "WAIT_RECIPIENT",
                             "ALIGN", "FIST_WAIT", "FISTBUMP"))
VISION_OFF_MESSAGE = "Die Bilderkennung ist aus. Schalte sie im Stream auf Auto oder Ein."


def _corridor_clearance(nearby, angle, stop_below):
    """Nächstes Echo im Fahrkorridor bis zur Bremsdistanz; unter der Schwelle genügt der erste Treffer."""
    nearest = SLOW_FROM
    for a, d in nearby:
        delta = a - angle
        cosine = math.cos(delta)
        forward = d * cosine
        if cosine > 0 and forward < nearest and abs(d * math.sin(delta)) < HALF_WIDTH:
            nearest = forward
            if nearest < stop_below:
                break
    return nearest


class Brain(DirectCommands):
    def __init__(self, robot, say=print, *, clock=time.monotonic, preferences=None):
        self.robot = robot
        self.say = say  # Meldungen an den Nutzer (Voice-Agent oder print)
        self.q = queue.Queue()
        self.state = "IDLE"
        self.goal = None  # "bring" | "come" | "follow"
        self.timer = 0.0
        self.cmd = (0.0, 0.0)
        self._control_lock = threading.RLock()
        self._settings_lock = threading.RLock()
        self._preferences = preferences
        self._follow_settings = FOLLOW_DEFAULTS.copy() if preferences is None else preferences.follow
        if preferences is not None:
            self.robot.detection_fps = self._follow_settings["detection_fps"]
        self._target_revision = self._active_revision = 0
        self._restarting = self._dispatch_active = False
        self._delivery_pausing = False
        self._searched_for_person = False
        self._stop_pending = None
        self.grip_pending = False
        self._offer_id = object()
        self.operator_status = ""
        self._stop_generation = 0
        self._last_nudge = None
        self._clock = clock
        self._face_lock = threading.Lock()
        self._mechanism_face = None  # nur im Hauptthread gesetzt
        self._reaction, self._reaction_until = None, 0.0
        self._stopped_until = 0.0
        self._awake_at = clock()
        self._listening = False
        self._speaking_until = 0.0
        self._local_speaking = False

    @property
    def face(self):
        """Aktueller Animationsname für die Anzeige in der Hauptschleife."""
        with self._face_lock:
            now = self._clock()
            stopped = now < self._stopped_until
            reaction = self._reaction if now < self._reaction_until else None
            sleepy = now - self._awake_at >= FACE_SLEEP_AFTER
            listening = self._listening
            speaking = self._local_speaking or now < self._speaking_until

        if self.state == "IDLE" and (motion := self._manual_face()):
            return motion
        if stopped:
            return "stopped"
        if self.state == "DIRECT":
            return self._motion_face
        if self.state == "FISTBUMP":
            return "fistbump"
        if self._mechanism_face:
            return self._mechanism_face
        if self.state == "FIND_PERSON" or (self.state in ("DRIVE", "FOLLOW") and self.search_rate):
            return "searching"
        if self.state in ("DRIVE", "FOLLOW"):
            if self.state == "DRIVE" and (self.stuck > STUCK_AFTER or self.timer > FACE_LOST_AFTER):
                return "worried"
            if reaction == "happy":
                return reaction
            return self._drive_face(*self.cmd) or ("idle" if self.state == "FOLLOW" else "stopped")
        if reaction:
            return reaction
        if speaking:
            return "speaking"
        if self.robot.arm == "handover":
            return "holding"
        if listening:
            return "listening"
        return "sleepy" if sleepy and self.state == "IDLE" else "idle"

    @staticmethod
    def _drive_face(v, w):
        if abs(w) >= FACE_TURN_AT or (v == 0 and w != 0):
            return "turn_left" if w > 0 else "turn_right"
        if v != 0:
            return "forward" if v > 0 else "reverse"
        return None

    def _manual_face(self):
        # Die Browsersteuerung fährt direkt. Der Base-Watchdog kann schon gestoppt haben,
        # bevor robot.v und robot.w wieder auf Null gesetzt werden.
        base = getattr(self.robot, "base", None)
        if not getattr(self.robot, "drive_available", True) or (base is not None and not base.moving):
            return None
        return self._drive_face(getattr(self.robot, "v", 0), getattr(self.robot, "w", 0))

    def _say(self, key, **kw):
        if (face := FACE_STATUS.get(key)) and (key != "here" or self.face != "happy"):
            self.show_reaction(face)
        self.say(random.choice(LINES[key]).format(**kw))

    # --- Befehle (thread-sicher) ---
    def _vision_off(self):
        return getattr(self.robot, "vision_mode", "auto") == "off"

    def bring(self, tool, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("bring", tool, tolerance_deg)

    def check_tool(self, name, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("check_tool", name, tolerance_deg)

    def align_all(self, tolerance_deg=DEFAULT_TOLERANCE_DEG):
        return self._request_alignment("align_all", None, tolerance_deg)

    def _tool_interlock(self, expected_held=None):
        if self.robot.arm == "blocked":
            return "Armauftrag gesperrt. Greifer prüfen und mit Loslassen vor Ort öffnen."
        if getattr(self.robot, "manual_grip", False):
            return "Manueller Griff aktiv. Vor dem Werkzeugauftrag Loslassen wählen."
        if self.robot.holding is not None and self.robot.holding != expected_held:
            return "Der Greifer hält bereits ein Werkzeug."
        return None

    def _request_alignment(self, action, name, tolerance_deg):
        generation = self._stop_generation
        if self._vision_off():
            return VISION_OFF_MESSAGE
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
                self.show_confusion()
                return f"{name} liegt nicht auf dem Tisch. Ich sehe: {', '.join(seen) or 'nichts'}."
        if not self._queue_if_current(generation, action, (name, degrees)):
            return "Werkzeugauftrag durch Stopp verworfen."
        if action == "bring":
            return f"Okay, ich hole {name}."
        return f"Ich prüfe {name or 'alle Werkzeuge'} mit {degrees:g} Grad Toleranz."

    def come(self):
        generation = self._stop_generation
        if self._vision_off():
            return VISION_OFF_MESSAGE
        if self.state == "WAIT_RECIPIENT":
            return "Ich warte hier. Komm wieder vor die Kamera und in Reichweite."
        if self.robot.arm == "handover":  # Arm ausgestreckt mit Werkzeug: nicht losfahren (Hintergrund-"komm her")
            return "Ich halte dir das Werkzeug schon hin. Sag 'lass los', wenn du es hast."
        if self.robot.arm != "home" or self.robot.busy():
            return "Ich kann erst mit ruhendem Arm in Ruhepose fahren."
        if not self._queue_if_current(generation, "come", None):
            return "Fahrbefehl durch Stopp verworfen."
        return "Ich komme."

    def follow(self, appearance=None):
        generation = self._stop_generation
        if self._vision_off():
            return VISION_OFF_MESSAGE
        if appearance is not None and (not isinstance(appearance, str) or appearance not in FOLLOW_NAMES):
            return f"Unbekanntes Merkmal. Möglich: {', '.join(FOLLOW_NAMES)}."
        if self.robot.arm != "home" or self.robot.busy():
            return "Folgen geht nur mit ruhendem Arm in Ruhepose."
        with self._settings_lock:
            with self._control_lock:
                if generation != self._stop_generation or self._stop_pending:
                    return "Folgeauftrag durch Stopp verworfen."
                selected = self._follow_settings["target"]
            if appearance is not None:
                try:
                    self.set_follow_settings(target=appearance)
                except SettingsWriteError as exc:
                    return str(exc)
                selected = appearance
            if not self._queue_if_current(generation, "follow", selected):
                return "Folgeauftrag durch Stopp verworfen."
        return f"Ich folge {FOLLOW_NAMES[selected]}."

    @property
    def follow_settings(self):
        with self._control_lock:
            return self._follow_settings.copy()

    @property
    def recipient_center_limit(self):
        # Einzelnen Zahlenwert lesen: Beim Öffnen darf keine Sperre auf den Regeltakt warten.
        return self._follow_settings["center_tolerance"] / 100

    def set_follow_settings(self, **updates):
        updates = follow_values(updates)
        with self._settings_lock:
            # Schreibzugriffe dürfen weder den Regeltakt noch einen Stopp blockieren.
            if self._preferences is not None:
                self._preferences.save_follow(updates)
            with self._control_lock:
                if "detection_fps" in updates:
                    self.robot.detection_fps = updates["detection_fps"]
                try:
                    if "target" in updates and updates["target"] != self._follow_settings["target"]:
                        self._target_revision += 1
                        if self.goal in NAVIGATION_GOALS:
                            self._brake_now()
                    if updates.get("drive_while_gripping") is False and self._follow_settings["drive_while_gripping"]:
                        if stop_grip_drive := getattr(self.robot, "stop_grip_drive", None):
                            stop_grip_drive()
                finally:
                    self._follow_settings.update(updates)
                return self._follow_settings.copy()

    def apply_arm_light(self, enabled):
        self.robot.set_arm_light(enabled)
        if enabled:
            self.show_reaction("light_on")
        else:
            self._clear_reaction("light_on")
            self._keep_awake()

    def set_light(self, enabled):
        if type(enabled) is not bool:
            return "Armlampe konnte nicht geschaltet werden. Bitte Licht ein oder aus angeben."
        try:
            self.apply_arm_light(enabled)
        except (ValueError, RuntimeError, OSError) as exc:
            self.show_confusion()
            return f"Armlampe konnte nicht geschaltet werden. {exc}"
        return "Einschaltbefehl für die Armlampe gesendet." if enabled else "Ausschaltbefehl für die Armlampe gesendet."

    set_arm_light = set_light

    @property
    def handover_offer(self):
        return self._offer_id if self.state == "HANDOVER" else None

    def release(self):
        generation = self._stop_generation
        offer = self.handover_offer
        if self.goal == "bring" or offer is not None:
            return self.release_offer(offer)
        if self.state in ("FIST_WAIT", "FISTBUMP") or self.robot.arm == "blocked" or (
                self.state == "IDLE" and self.robot.holding is None and getattr(self.robot, "manual_grip", False)):
            return self.open_grip()
        parked_holding = self.state == "IDLE" and self.robot.arm == "holding"
        if self.robot.arm != "handover" and not parked_holding:
            return "Ich halte gerade nichts hin, da gibt es nichts loszulassen."  # ehrlich, sonst behauptet der Agent es
        return self._queue_release(generation, None)

    def release_offer(self, offer):
        generation = self._stop_generation
        if offer is None or offer is not self.handover_offer:
            return "Zum Loslassen muss die Übergabe an dieselbe Person bereit sein."
        return self._queue_release(generation, offer)

    def _queue_release(self, generation, offer):
        with self._control_lock:
            if self.grip_pending or (offer is not None and getattr(self, "release_wanted", False)):
                return "Loslassen ist bereits angefragt."
            if not self._queue_if_current(generation, "release", offer):
                return "Loslassen durch Stopp verworfen."
            self.grip_pending = True
        return "Lasse los."

    def grip(self):
        return self._request_operator("grip")

    def open_grip(self):
        return self._request_operator("open")

    def fistbump(self):
        return self._request_operator("fistbump")

    def _request_operator(self, action):
        generation = self._stop_generation
        if action == "fistbump" and self._vision_off():
            return VISION_OFF_MESSAGE
        if self.robot.holding is not None:
            return "Der Greifer hält ein Werkzeug. Bei der Übergabe Loslassen verwenden."
        if self.state != "IDLE" and not (self.state in ("FIST_WAIT", "FISTBUMP") and action == "open"):
            return "Der Roboter hat einen laufenden Auftrag."
        if self.robot.arm == "blocked" and action != "open":
            return "Armposition prüfen. Erst mit Loslassen den Greifer an Ort und Stelle öffnen."
        with self._control_lock:
            if self.grip_pending:
                return "Der Greifer führt den letzten Befehl noch aus."
            if action == "grip" and self.robot.manual_grip:
                return "Der manuelle Griff ist bereits geschlossen."
            if not self._queue_if_current(generation, action, generation):
                return "Greiferbefehl durch Stopp verworfen."
            self.grip_pending = action in ("grip", "open")
        return "Fistbump angefragt." if action == "fistbump" else "Greiferbefehl angefragt."

    def _operator_message(self, message):
        self.operator_status = message
        self.say(message)

    def _finish_fistbump(self, message):
        if self.state == "FISTBUMP":
            self.robot.end_fistbump()
        self._to("IDLE")
        self._operator_message(message)

    def _offer_fistbump(self, generation):
        r = self.robot
        if generation != self._stop_generation or self._vision_off():
            self._finish_fistbump("Fistbump abgebrochen.")
            return
        if r.holding is not None or r.busy() or r.v or r.w or r.arm == "blocked":
            self._finish_fistbump("Arm oder Fahrbasis ist belegt. Bedienbefehl verworfen.")
            return
        self.show_reaction("fistbump")
        try:
            r.offer_fistbump()
        except (ValueError, RuntimeError, OSError) as exc:
            if generation == self._stop_generation and (not isinstance(exc, ValueError) or r.arm == "blocked"):
                self.show_confusion()
            self._finish_fistbump(str(exc))
            return
        if generation != self._stop_generation or self._vision_off():
            r.end_fistbump()
            self._finish_fistbump("Fistbump abgebrochen.")
            return
        self._to("FISTBUMP")
        self._fist_ready = False
        self._offer_deadline = time.monotonic() + FIST_OFFER_SECONDS
        self.operator_status = "Fistbump wird vorbereitet."

    def stop(self):
        with self._control_lock:
            self._stop_generation += 1
            enqueue_stop = not self._stop_pending
            self._stop_pending = "stop"
            if enqueue_stop:
                self.q.put(("stop", None))
            try:
                self._brake_now()
            finally:
                if cancel := getattr(self.robot, "cancel_arm_activity", None):
                    cancel()
        self._show_stopped()
        return "Gestoppt."

    def drive_manually(self, v, w):
        """Manuelle Fahrt übernimmt die Basis, bevor der alte Auftrag erneut senden kann."""
        with self._control_lock:
            if self._restarting or self._stop_pending == "stop" or self._delivery_pausing:
                return False
            r = self.robot
            if r.arm == "unparked":
                return False
            if (self.state in ("PICK", "HANDOVER", "WAIT_RECIPIENT", "RELEASE") or self.grip_pending
                    or r.arm in ("handover", "blocked", "fistbump")
                    or (r.holding is not None and r.busy())):
                if (self._follow_settings.get("drive_while_gripping")
                        and (self.state == "PICK" or (self.state == "IDLE" and self.grip_pending))
                        and (drive := getattr(r, "drive_during_grip", None))):
                    return drive(v, w)
                return False
            self._stop_generation += 1
            enqueue_stop = not self._stop_pending
            self._stop_pending = "manual"
            if enqueue_stop:
                self.q.put(("stop", None))
                if self.goal == "bring":
                    self.robot.set_follow_appearance(None)
            releasing_pad = not (v or w) and self._manual_face() is not None
            self.robot.drive(v, w)
            if releasing_pad:
                self.show_reaction("stopped")
            return True

    def _queue_if_current(self, generation, cmd, arg):
        # Eine vor Stopp begonnene Prüfung darf danach keinen Auftrag nachreichen.
        with self._control_lock:
            if generation != self._stop_generation or self._stop_pending or self._restarting:
                return False
            self.q.put((cmd, arg))
            return True

    def _drain_commands(self):
        while True:
            with self._control_lock:
                if self._restarting:
                    return
                try:
                    cmd, arg = self.q.get_nowait()
                except queue.Empty:
                    return
                self._dispatch_active = True
            try:
                if cmd == "stop" or not self._stop_pending:
                    self._handle(cmd, arg)
            finally:
                with self._control_lock:
                    self._dispatch_active = False
                    if cmd in ("grip", "open", "release"):
                        self.grip_pending = False

    def _brake_now(self):
        self._drive(0, 0)
        if self.goal == "bring":
            self.robot.set_follow_appearance(None)  # Ziel auch für einen bereits laufenden Arm-Thread entziehen

    def describe(self):
        if self._vision_off():
            return VISION_OFF_MESSAGE
        self.show_reaction("curious")
        tools = ", ".join(self.robot.tools(max_age=5)) or "keine Werkzeuge"
        p = self.robot.person()
        if p:
            person = f"eine Person in {p[1]:.1f} m"
        else:
            person = "keine Person" if getattr(self.robot, "front_active", True) else "Personenerkennung pausiert"
        return f"Auf dem Tisch: {tools}. Vorne: {person}. Zustand: {self.state}."

    def show_confusion(self):
        self.show_reaction("confused")

    def set_listening(self, active):
        with self._face_lock:
            if active != self._listening:
                now = self._clock()
                if (active and self.state == "IDLE" and self._mechanism_face is None
                        and now - self._awake_at >= FACE_SLEEP_AFTER):
                    self._reaction = "surprised"
                    self._reaction_until = now + FACE_REACTION_TIMES["surprised"]
                self._awake_at = now
            self._listening = active
            if not active:
                self._speaking_until = 0.0

    def speak_audio(self, seconds):
        """Die Wiedergabedauer der neuen Audioblöcke addieren; 0 bei Unterbrechung."""
        with self._face_lock:
            if seconds > 0 and self._listening:
                self._speaking_until = max(self._clock(), self._speaking_until) + seconds
            else:
                self._speaking_until = 0.0

    def set_local_speaking(self, active):
        with self._face_lock:
            self._local_speaking = active
            self._awake_at = self._clock()

    def show_reaction(self, face):
        """Zeitlich begrenztes Emote setzen, auch aus einem HTTP- oder Arm-Thread."""
        with self._face_lock:
            if self._stop_pending == "stop":
                return
            self._reaction = face
            self._awake_at = self._clock()
            self._reaction_until = self._awake_at + FACE_REACTION_TIMES[face]

    def _clear_reaction(self, face):
        with self._face_lock:
            if self._reaction == face:
                self._reaction_until = 0.0

    def _keep_awake(self):
        with self._face_lock:
            self._awake_at = self._clock()

    def _show_stopped(self):
        with self._face_lock:
            self._awake_at = self._clock()
            self._stopped_until = self._awake_at + FACE_STOP_TIME
            self._reaction_until = 0.0

    # --- Hauptschleife ---
    def tick(self, dt):
        if self._mechanism_face and not self.robot.busy():
            self._mechanism_face = None
            self._keep_awake()
        if self.state == "IDLE" and self._manual_face():
            self._keep_awake()
        if reason := getattr(self.robot, "arm_error", None):
            self.robot.arm_error = None
            self.stop()
            if self.state == "FISTBUMP":
                self.robot.end_fistbump()
            elif self.state in ("ALIGN", "PICK"):
                self.robot.cancel_nudge()
            self._to("IDLE")
            self.say(f"Armauftrag abgebrochen: {reason}")
            return
        self.timer += dt  # gehört zum bisherigen Zustand; ein neuer Auftrag beginnt jetzt bei null
        if self.state in ("FOLLOW", "FIND_PERSON", "DRIVE"):
            # Während des letzten Zeitintervalls galt der vorige Befehl; Pausen und Randkorrekturen zählen nicht.
            self.search_swept += abs(self.search_rate) * dt
            self.search_rate = 0.0
        self._drain_commands()
        r = self.robot
        if self.state in VISION_MISSIONS and self._vision_off():
            if self.state in ("FIST_WAIT", "FISTBUMP"):
                self._finish_fistbump(VISION_OFF_MESSAGE)
            else:
                if self.state in ("ALIGN", "PICK"):
                    r.cancel_nudge()
                self._to("IDLE")
            return
        if self.goal in NAVIGATION_GOALS and self._active_revision != self._target_revision:
            if self.goal == "follow":
                self._start_navigation("follow")
            else:
                self._to("IDLE")
                return
        on_tool_approach = self.goal == "bring" and self.state in ("FIND_PERSON", "DRIVE")
        if on_tool_approach or self.state in ("ALIGN", "PICK", "WAIT_RECIPIENT"):
            expected_held = self.tool if self.state in ("PICK", "WAIT_RECIPIENT") else None
            if reason := self._tool_interlock(expected_held):
                r.cancel_nudge()
                self._drive(0, 0)
                self._to("IDLE")
                self.say(reason)
                return
        if getattr(r, "dropped", False):  # Greifer ging leer zu (RealRobot._watch_grip)
            r.dropped = False
            if self.state in ("PICK", "HANDOVER", "WAIT_RECIPIENT", "RELEASE") and self.goal == "bring":
                offered = self.state == "HANDOVER" and self.offered is not None
                if self.state in ("RELEASE", "WAIT_RECIPIENT") or offered or not self._recipient_ready():
                    # Ein leer gemeldeter Greifer allein bestätigt keine Übergabe.
                    confirmed = self.release_to_recipient or (offered and self.release_wanted)
                    self.release_to_recipient = bool(confirmed and (r.handover_opened() or self._recipient_ready()))
                    r.pause_handover()
                    self._to("RELEASE")
                    return
                r.arm_release()
                self.drops += 1
                if self.drops > DROP_TRIES:
                    self._mechanism_face = "disappointed"
                    self._say("failed")
                    self._to("IDLE")
                else:
                    self._mechanism_face = "surprised"
                    self._say("dropped")
                    self._to("PICK")  # neu erkennen, neu greifen
                return
        if self.goal == "bring":
            if self.state == "WAIT_RECIPIENT":
                self._wait_for_recipient()
                return
            needs_recipient = self.state in ("PICK", "HANDOVER") or (
                self.state == "RELEASE" and self.release_to_recipient and not r.handover_opened())
            if needs_recipient and not self._recipient_ready():
                self._pause_delivery()
                return

        if self.state == "DIRECT":
            self._tick_motion(dt)

        elif self.state == "FIST_WAIT":
            if self.timer >= FIST_WAIT_SECONDS:
                self._finish_fistbump("Fistbump abgebrochen. Kein aktuelles Bild der Vorderkamera.")
            elif r.front_ready():
                self._offer_fistbump(self._fist_generation)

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

        elif self.state in ("FOLLOW", "FIND_PERSON", "DRIVE"):
            self._navigate(dt)

        elif self.state == "HANDOVER" and not r.busy():
            if r.arm == "holding" or (r.arm == "handover" and not self.offer_started):
                with self._control_lock:
                    if self._recipient_ready():
                        self.offer_started = r.arm_handover() is not False
                        self._mechanism_face = "offering"
            elif r.arm == "handover" and self.offered is None:
                self._say("handover")
                self.offered = self.timer
            elif self.offered is not None and self.release_wanted and self.timer - self.offered >= RELEASE_DELAY:
                self.release_to_recipient = True
                self._to("RELEASE")  # "danke" kam (auch schon unterwegs): jetzt, wo man zugreifen konnte

        elif self.state == "RELEASE" and not r.busy():
            if r.arm != "home":
                with self._control_lock:
                    if self._stop_pending:
                        return
                    check = self.goal == "bring" and self.release_to_recipient
                    if check and not self._recipient_ready():
                        self._pause_delivery()
                    else:
                        r.arm_release(require_recipient=check)
                        self._mechanism_face = "releasing"
            else:
                self._finish_release()
                self.show_reaction("happy")

    def _pause_delivery(self):
        r = self.robot
        # Während des Widerrufs darf kein Steuerkreuz-Impuls den Stopp überschreiben.
        with self._control_lock:
            self._delivery_pausing = True
        try:
            self._drive(0, 0)
            r.pause_handover()
            if self.state == "PICK":
                r.cancel_nudge()
            if self.state == "RELEASE" and r.handover_opened():
                return  # Der Greifer hat bereits geöffnet, der leere Arm fährt in Ruhepose.
            if r.follow_ambiguous():
                self._to("IDLE")
                self._say("lost")
                return
            if self.state == "PICK" and r.arm == "home" and not r.busy() and r.holding is None:
                self._to("DRIVE")  # Derselbe Empfänger; keine neue Zielauswahl.
                return
            self._resume_pick = self.state == "PICK"
            self.release_to_recipient = self.release_wanted = False
            self._to("WAIT_RECIPIENT")
        finally:
            with self._control_lock:
                self._delivery_pausing = False

    def _wait_for_recipient(self):
        r = self.robot
        visible = r.follow_person() is not None
        if r.follow_ambiguous() or (not visible and self.timer >= SEARCH_TIMEOUT):
            self._to("IDLE")
            self._say("lost")
            return
        if visible:
            self.timer = 0.0
        if r.busy():
            return
        if self._resume_pick and r.arm == "home" and r.holding is None:
            self._to("DRIVE")
        elif r.holding == self.tool and self._recipient_ready():
            self._to("PICK" if self._resume_pick else "HANDOVER")

    def _finish_release(self):
        r = self.robot
        with self._control_lock:
            if (self.goal == "bring" and self.release_to_recipient and r.handover_opened()
                    and r.holding is None and r.has_locked_recipient() and not self._vision_off()
                    and not self._stop_pending and self._active_revision == self._target_revision):
                # Bestehenden PersonTrack behalten, auch während einer kurzen Sichtlücke beim Einfahren.
                self.goal = "follow"
                self.search_swept = self.search_rate = 0.0
                self.search_complete = self._searched_for_person = False
                self.release_to_recipient = False
                self._to("FOLLOW")
            else:
                self._to("IDLE")

    def _recipient_ready(self):
        if (self.goal != "bring" or self._stop_pending or self._vision_off()
                or self._active_revision != self._target_revision or self.robot.follow_ambiguous()):
            return False
        recipient = self.robot.follow_person()
        offset = self.robot.follow_image_offset()
        return (recipient is not None and 0 < recipient[1] <= ARRIVE_AT and offset is not None
                and abs(offset) <= self.recipient_center_limit and valid_scan(self.robot.scan()))

    def _start_navigation(self, goal):
        self._clear_reaction("happy")
        with self._control_lock:
            self._drive(0, 0)
            target = self._follow_settings["target"]
            self.robot.set_follow_appearance(target, lock_target=goal != "follow")
            self._active_revision = self._target_revision
            self.goal = goal
        self.search_complete = self._searched_for_person = False
        self._bring_detouring = False
        self.last_offset, self.search_direction = None, 1.0  # ohne erste Sichtung links suchen
        self.search_rate = self.search_swept = 0.0
        self.release_to_recipient = False
        self.come_point = None
        self._to("FOLLOW" if goal == "follow" else "FIND_PERSON")

    def _search(self, settings):
        r = self.robot
        self._bring_detouring = False
        if self.timer > FACE_LOST_AFTER:
            self._clear_reaction("happy")
        ambiguous = r.follow_ambiguous()
        search_ready = not ambiguous and self.timer >= CAP_SEARCH_DELAY and r.follow_search_ready()
        if search_ready:
            self._searched_for_person = True
        remaining = math.radians(settings["search_angle"]) - self.search_swept
        if self.timer >= CAP_SEARCH_DELAY and remaining <= SEARCH_ANGLE_TOL:
            self.search_complete = True
        acquiring = self.state == "FIND_PERSON" and self.goal in ("come", "bring")
        if acquiring and ambiguous:
            # Vor der ersten eindeutigen Sichtung gibt es noch keine zu schützende Zuordnung.
            with self._control_lock:
                self._drive(0, 0)
                if not self._stop_pending and self._active_revision == self._target_revision:
                    r.set_follow_appearance(settings["target"], lock_target=True)
        elif self.goal != "follow" and not acquiring and (
                ambiguous or self.search_complete or self.timer >= SEARCH_TIMEOUT):
            self._to("IDLE")
            self._say("lost")
        elif self.search_complete or not search_ready:
            self._drive(0, 0)
        else:
            rate = min(CAP_SEARCH_W * settings["speed"] / FOLLOW_SPEED, remaining / SEARCH_COMMAND_HORIZON)
            self._follow_turn(math.copysign(rate, self.search_direction), r.scan())
            self.search_rate = self.cmd[1]

    def _navigate(self, dt):
        r = self.robot
        delivery = self.goal == "bring"
        if r.arm != "home" or r.busy() or (delivery and r.holding is not None):
            self._to("IDLE")
            return
        settings = self.follow_settings
        speed = settings["speed"]
        turn_scale = speed / FOLLOW_SPEED
        p = r.follow_person()
        if p is None:
            self._search(settings)
            return

        bearing, dist = p
        offset = r.follow_image_offset()
        if offset is None or not -1 <= offset <= 1 or not math.isfinite(bearing) or not 0 < dist < math.inf:
            self._search(settings)
            return
        scan = r.scan()
        if not valid_scan(scan):
            self._bring_detouring = False
            self._drive(0, 0)
            return
        if self.state == "FIND_PERSON":
            self._to("DRIVE")
        if self._searched_for_person:
            with self._control_lock:
                if (not self._stop_pending and not self._vision_off()
                        and self._active_revision == self._target_revision
                        and not r.follow_ambiguous() and r.follow_person() is not None):
                    self._searched_for_person = False
                    self.show_reaction("happy")
        self.timer = self.search_swept = 0.0
        self.search_complete = False
        self._remember_follow_side(offset)
        if self.goal == "come":
            x, y, yaw = r.pose()
            if self.come_point is None:
                self.come_point = x + dist * math.cos(yaw + bearing), y + dist * math.sin(yaw + bearing)

        centered = abs(offset) <= settings["center_tolerance"] / 100
        tolerance = settings["distance_tolerance"]
        if delivery:
            # Der Bremspunkt liegt innerhalb der Übergabereichweite, damit die Basis diese Grenze erreicht.
            standoff = max(STOP_AT, ARRIVE_AT - tolerance)
            in_range = dist <= ARRIVE_AT
            if in_range:
                self._bring_detouring = False
            else:
                need = min(dist - 0.3, SLOW_FROM)
                nearby = ((a, d) for a, d in scan if d <= SLOW_FROM + HALF_WIDTH)
                if _corridor_clearance(nearby, bearing, need) < need:
                    self._bring_detouring = True
                elif self._bring_detouring and all(d > CAP_TURN_CLEARANCE for _, d in scan):
                    # Nach dem Vorbeifahren erst wieder auf der Stelle zentrieren, wenn rundum Platz ist.
                    self._bring_detouring = False
        else:
            standoff = settings["stop_distance"]
            if dist < standoff - tolerance:
                self._back_away(standoff - dist, speed)
                return
            in_range = dist <= standoff + tolerance
        if not centered and (in_range or self.goal == "follow" or (delivery and not self._bring_detouring)):
            self._follow_turn(CENTER_W * turn_scale * offset, scan)
            return
        if in_range:
            self._drive(0, 0)
            if delivery:
                with self._control_lock:
                    if self._recipient_ready():
                        self._to("PICK")
            elif self.goal == "come":
                self._to("IDLE")
                self._say("here")
            return

        approach_speed = speed * min(1.0, (dist - standoff) / FOLLOW_BRAKE_RANGE)
        if self.goal == "come":
            dx, dy = self.come_point[0] - x, self.come_point[1] - y
            bearing, dist = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi), math.hypot(dx, dy)
        if self.goal != "follow":
            # Auch langsames Bremsen vor einem schmalen Abstandsbereich zählt als Fortschritt.
            progress = min(PROGRESS, approach_speed * STUCK_AFTER / 2)
            if self._stuck(dist, dt, progress):
                return
            if self.goal == "come" and dist <= tolerance:
                self._drive(0, 0)  # Person ist inzwischen weiter weg als ihr gespeicherter Zielpunkt.
                return
        if hasattr(r, "route"):
            bearing = r.route(bearing, dist)
        v, w = self._steer(bearing, dist, scan, prefer_straight=centered)
        v = min(v, approach_speed)
        w = max(-FOLLOW_W_MAX, min(FOLLOW_W_MAX, w * turn_scale))
        if v <= 1e-12:  # cos(±90°) kann numerisch positiv sein, die Basis würde sich auf der Stelle drehen.
            self._follow_turn(w, scan)
        else:
            self._drive(v, w)

    def _back_away(self, deficit, speed):
        scan = self.robot.measured_scan()
        if len(scan) != BINS:
            self._drive(0, 0)
            return
        room = deficit
        for i, sector in REAR_SECTORS:
            angle, distance = scan[i]
            if not (abs(angle - sector) <= LIDAR_HALF_BIN + 1e-9 and 0 < distance < math.inf):
                room = 0  # keine verlässliche Sicht in diesen Teil des Rückraums
                break
            # Die kürzeste Messung kann irgendwo im 5°-Sektor liegen.
            off_axis = math.pi - abs(angle)  # 0 = gerade nach hinten
            lateral = distance * math.sin(max(0, off_axis - LIDAR_HALF_BIN))
            if lateral <= HALF_WIDTH:
                behind = distance * math.cos(min(math.pi / 2, off_axis + LIDAR_HALF_BIN))
                room = min(room, behind - REAR_STOP)
                if room <= REAR_STOP_MARGIN:
                    room = 0  # Auch vor einem Hindernis vollständig zum Stillstand kommen.
                    break
        self._drive(-0.5 * speed * max(0.0, min(1.0, room / FOLLOW_BRAKE_RANGE)), 0)

    def _stuck(self, dist, dt, progress=PROGRESS):
        if dist < self.best - progress:
            self.best, self.stuck = dist, 0.0
        else:
            self.stuck += dt
        if self.stuck <= STUCK_AFTER:
            return False
        self._drive(0, 0)
        if self.goal == "come":
            self._to("IDLE")
            self._say("blocked")
        elif not self.waiting:
            self.waiting = True
            self._say("stuck")
        elif self.stuck > STUCK_AFTER + WAIT_FOR_PERSON:
            self._to("IDLE")
            self._say("giveup")
        return True

    def _follow_turn(self, w, scan):
        clear = valid_scan(scan) and all(d > CAP_TURN_CLEARANCE for _, d in scan)
        self._drive(0, max(-FOLLOW_W_MAX, min(FOLLOW_W_MAX, w)) if clear else 0)

    def _remember_follow_side(self, offset):
        direction = offset  # links im Kamerabild ist positiv, unabhängig von der LiDAR-Kalibrierung
        if abs(offset) < CAP_CENTER and self.last_offset is not None:
            direction = offset - self.last_offset
            if abs(direction) < CAP_MOTION_MIN:
                return
        self.last_offset = offset
        if direction:
            self.search_direction = direction

    def _align_tool(self, name, *, pickup):
        r = self.robot
        pose = r.tool_poses().get(name)
        if not self.q.empty() or self._vision_off():  # Stopp oder neuer Auftrag während der Kameraaufnahme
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
            if problem == "unmeasured":
                self._alignment_result(name, "Greifpunkt nicht sicher messbar.")
                return
            if problem:
                tool = NAMES.get(name, name)
                self._say(problem, t=tool, T=tool[0].upper() + tool[1:])
                self._to("IDLE")
                return
            with self._control_lock:
                if not self._recipient_ready():
                    return
                picked = r.arm_pick(name, *(pose.grasp_xy or (pose.x, pose.y)))
            if picked is False:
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
        else:
            with self._control_lock:
                if self._stop_pending or self._vision_off() or (pickup and not self._recipient_ready()):
                    return
                nudging = r.arm_nudge(name, nudge)
            if nudging:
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
            self._to("IDLE")

    def _steer(self, bearing, dist, scan, *, prefer_straight=False):
        # Lokal reaktiv (freier Korridor Richtung bearing); den groben Weg plant robot.route() auf der Karte
        need = min(dist - 0.3, SLOW_FROM)

        # Jenseits dieser konservativen Grenze kann ein Echo nicht im Bremskorridor liegen.
        nearby = [(a, d) for a, d in scan if d <= SLOW_FROM + HALF_WIDTH]

        ahead = _corridor_clearance(nearby, 0.0, STOP_AT)
        if prefer_straight and abs(bearing) <= 2 * LIDAR_HALF_BIN and ahead >= need:
            target = 0.0  # Zwischen den realen LiDAR-Sektormitten bei ±2,5° liegt die Geradeausfahrt.
        else:
            # Bei gleichem Winkelfehler entscheidet die Scanreihenfolge.
            for target, echo_dist in sorted(scan, key=lambda ray: abs(ray[0] - bearing)):
                if echo_dist >= need and _corridor_clearance(nearby, target, need) >= need:
                    break
            else:
                return 0.0, SEARCH_W
        v = V_MAX * max(0.0, min(1.0, (ahead - STOP_AT) / (SLOW_FROM - STOP_AT)))
        v *= max(0.0, math.cos(target))  # erst drehen, dann fahren
        return v, max(-1.5, min(1.5, 1.5 * target))

    def _drive(self, v, w, *, direct=False):
        with self._control_lock:
            if self._stop_pending == "manual":
                # Die Warteschlange räumt nur den alten Auftrag auf; das Steuerkreuz hat die Basis übernommen.
                self.cmd = (0.0, 0.0)
                return
            cancelled = (
                self._stop_pending
                or (direct and self.state != "DIRECT")
                or (self.goal in NAVIGATION_GOALS and self._active_revision != self._target_revision)
            )
            requested = (0.0, 0.0) if cancelled else (v, w)
            # Ausschließlich der LiDAR-geprüfte Direktauftrag fährt ohne Kamerafreigabe.
            vision_drive = None if direct else getattr(self.robot, "vision_drive", None)
            if vision_drive is not None:
                self.cmd = vision_drive(*requested)
            else:
                self.cmd = requested
                self.robot.drive(*requested)

    def _handle(self, cmd, arg):
        r = self.robot
        if self.state == "DIRECT" and cmd != "stop":
            self.say("Ein Fahrbefehl läuft. Erst stoppen.")
            return
        if cmd == "motion":
            self._begin_motion(arg)
            return
        if cmd in VISION_COMMANDS and self._vision_off():
            return
        if self.state in ("FIST_WAIT", "FISTBUMP"):
            if cmd in ("stop", "open"):
                self._finish_fistbump("Fistbump abgebrochen. Der Greifer bleibt an Ort und Stelle.")
            else:
                self._operator_message("Der Fistbump läuft. Zum Beenden Stopp drücken.")
                return
        if cmd in ("bring", "check_tool", "align_all"):
            if reason := self._tool_interlock():
                self.say(reason)
                return
        if self.state in ("ALIGN", "PICK") and (cmd == "stop" or cmd in VISION_COMMANDS):
            r.cancel_nudge()
        if cmd == "stop":
            with self._control_lock:
                self._drive(0, 0)
                if self._stop_pending != "manual" or self.state != "IDLE":
                    self._to("IDLE")
                self._stop_pending = None
        elif cmd in ("fistbump", "grip", "open"):
            if arg != self._stop_generation:
                return
            if (self.state != "IDLE" or r.holding is not None or r.busy() or r.v or r.w
                    or (r.arm == "blocked" and cmd != "open")):
                self._operator_message("Arm oder Fahrbasis ist belegt. Bedienbefehl verworfen.")
                return
            if cmd == "fistbump":
                if self._vision_off():
                    self._operator_message(VISION_OFF_MESSAGE)
                elif getattr(r, "front_ready", lambda: True)():
                    self._offer_fistbump(arg)
                else:
                    self._fist_generation = arg
                    self.operator_status = "Fistbump wartet auf die Vorderkamera."
                    self._to("FIST_WAIT")
                return
            try:
                message = r.operator_grip(cmd == "grip")
            except (ValueError, RuntimeError, OSError) as exc:
                self._operator_message(str(exc))
            else:
                if arg == self._stop_generation:
                    self.show_reaction("picking" if cmd == "grip" else "releasing")
                self._operator_message(message)
        elif cmd in VISION_COMMANDS:
            if r.arm != "home" or r.busy():
                return
            if cmd in ("bring", "check_tool", "align_all"):
                self.tool, self._tolerance_deg = arg
                self._last_nudge, self._nudges = None, 0
            if cmd in NAVIGATION_GOALS:
                if cmd == "bring":
                    self.drops = 0
                self._start_navigation(cmd)
            else:
                self._drive(0, 0)
                if self.goal in NAVIGATION_GOALS:
                    r.set_follow_appearance(None)
                self.goal = cmd
                self._align_failed = 0
                self._align_names = None if cmd == "align_all" else deque([self.tool])
                self._to("ALIGN")
        elif cmd == "release" and self.state == "HANDOVER" and arg is self._offer_id:
            self.release_wanted = True
        elif cmd == "release" and arg is None and self.goal != "bring" and (
                r.arm == "handover" or (self.state == "IDLE" and r.arm == "holding")):
            self._drive(0, 0)
            self._to("RELEASE")

    def _to(self, state):
        previous = self.state
        if state == "IDLE" and self.goal is not None:
            self._drive(0, 0)
            if self.goal in NAVIGATION_GOALS:
                self.robot.set_follow_appearance(None)
            self.goal = None
        self.state, self.timer = state, 0.0
        self._keep_awake()
        if state == "DRIVE":
            self.best, self.stuck, self.waiting = math.inf, 0.0, False
        if state == "PICK" and previous != "WAIT_RECIPIENT":
            self.tries = 0
        if state == "HANDOVER":
            self._offer_id = object()  # Ein verspäteter Sprachbefehl gehört nur zum ursprünglichen Angebot.
            self.offered, self.release_wanted, self.offer_started = None, False, False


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
    run(10, until=lambda: brain.state == "FOLLOW")
    assert any(s in LINES["handover"] for s in said), said
    assert brain.state == "FOLLOW" and robot.holding is None and robot.arm == "home"
    assert robot.handover_opened() and robot.has_locked_recipient()
    brain.stop()
    run(0.1)

    # Übergabe unterbrochen (Hintergrund-"komm her" vor dem Fix): "lass los" muss trotzdem loslassen
    assert "nichts loszulassen" in brain.release()
    robot.arm, robot.holding, brain.state = "handover", "pliers", "DRIVE"
    assert "schon hin" in brain.come() and brain.q.empty(), "mit ausgestrecktem Arm nicht losfahren"
    assert brain.release() == "Lasse los."
    run(10, until=lambda: brain.state == "IDLE")
    assert robot.holding is None and robot.arm == "home", (robot.holding, robot.arm)

    # Werkzeug fällt beim Tragen raus -> neu greifen. Leerer Greifer ohne Quittierung beendet den Auftrag.
    robot.person_pos = [robot.x + 0.6 * math.cos(robot.th), robot.y + 0.6 * math.sin(robot.th)]
    said.clear()
    brain.bring("pliers") if "pliers" in robot.tools() else brain.bring(next(iter(robot.tools())))
    run(30, until=lambda: brain.state == "HANDOVER")
    assert brain.state == "HANDOVER" and robot.holding is not None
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
    assert not robot.handover_opened()
    del robot.dropped

    # Gerade außerhalb des Bilds auf der Suchseite. Die Suchfahrt ist auf maximal 180° begrenzt.
    direction = robot.th + math.radians(55)
    robot.person_pos = [robot.x + 1.8 * math.cos(direction), robot.y + 1.8 * math.sin(direction)]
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
    run(10, until=lambda: brain.state == "FOLLOW")
    assert brain.state == "FOLLOW" and robot.handover_opened()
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
    run(10, until=lambda: brain.state == "FOLLOW")
    assert brain.state == "FOLLOW" and robot.handover_opened()
    misses[:] = [False] * 10
    robot.on_table["screwdriver"] = (0.2, 0.0)
    said.clear()
    brain.bring("screwdriver")
    run(60, until=lambda: brain.state == "IDLE")
    assert brain.state == "IDLE" and said[-1] in LINES["failed"] and robot.arm == "home", said
    del robot.pick_ok
    run(3, until=lambda: not robot.busy())  # nach dem letzten Fehlgriff den Arm fertig parken lassen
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

    # Beide Kopfmerkmale: fremde Person ignorieren, Abstand halten, beim Weitergehen wieder folgen.
    robot = FakeRobot(clock=lambda: t[0])
    brain = Brain(robot, say=said.append)
    robot.person_pos = [3.0, 1.0]
    for wanted, other in (("red_hair", "white_cap"), ("white_cap", "red_hair")):
        robot.person_appearance = other
        brain.follow(wanted)
        run(0.1)
        assert robot.person() and brain.state == "FOLLOW" and brain.cmd == (0, 0)
        robot.person_appearance = wanted
        run(0.1)
        assert 0 < robot.v <= brain.follow_settings["speed"]
        run(30)
        assert brain.state == "FOLLOW" and brain.cmd == (0, 0)
        assert abs(robot.person()[1] - brain.follow_settings["stop_distance"]) <= brain.follow_settings["distance_tolerance"]
        robot.person_pos[0] += 1
        run(0.1)
        assert robot.v > 0
        robot.person_appearance = other
        run(0.05)
        assert brain.cmd == (0, 0)

    # Sichtung vorhanden, aber LiDAR veraltet oder der Weg direkt vor der Basis verstellt.
    robot.person_appearance = "white_cap"
    robot.scan = lambda: [(0.0, 0.0)]
    run(0.1)
    assert brain.cmd == (0, 0)
    del robot.scan
    robot.obstacles = [(robot.x + 0.4, robot.y, 0.12)]
    run(0.05)
    assert robot.v == 0
    brain.stop()
    run(0.05)
    assert brain.state == "IDLE" and brain.cmd == (0, 0) and robot.follow_person() is None

    brain.set_follow_settings(search_angle=15)
    brain.follow("red_hair")
    run(SEARCH_TIMEOUT + 0.1)
    assert brain.state == "FOLLOW" and brain.cmd == (0, 0)
    brain.follow("white_cap")
    run(0.05)
    brain.come()
    run(0.05)
    assert brain.state == "DRIVE" and robot.follow_person() is not None
    robot.person_pos = [robot.x - 1, robot.y]  # gleich nach der ersten Sichtung aus dem Bild
    run(0.05)
    assert robot.person() is None and brain.cmd == (0, 0)
    robot.arm = "handover"
    assert "Ruhepose" in brain.follow("white_cap") and brain.q.empty()

    # Stopp/Zielwechsel während das Tischbild rechnet: selbst im selben Takt darf kein Armauftrag mehr starten.
    for action in ("stop", "target"):
        robot = FakeRobot(clock=lambda: t[0])
        robot.person_pos = [robot.x + 0.6, robot.y]
        brain = Brain(robot, say=said.append)
        brain.bring("ratchet")
        brain.tick(0)
        assert brain.state == "PICK"
        observe_tool_poses = robot.tool_poses

        def interrupted_tool_poses():
            poses = observe_tool_poses()
            if action == "stop":
                brain.stop()
            else:
                brain.set_follow_settings(target="red_hair")
            return poses

        robot.tool_poses = interrupted_tool_poses
        brain.tick(0.05)
        brain.tick(0.05)
        assert brain.state == "IDLE" and robot.holding is None and "ratchet" in robot.on_table

    robot = FakeRobot(clock=lambda: t[0])
    robot.person_pos = [robot.x + 0.6, robot.y]
    brain = Brain(robot, say=said.append)
    brain.bring("ratchet")
    run(15, until=lambda: robot.holding is not None)
    robot.person_pos = [robot.x - 2, robot.y]
    run(3)
    assert brain.state == "WAIT_RECIPIENT" and brain.cmd == (0, 0)
    assert robot.holding == "ratchet" and not robot.handover_opened()
    run(SEARCH_TIMEOUT, until=lambda: brain.state == "IDLE")
    assert brain.state == "IDLE" and robot.arm == "holding" and robot.holding == "ratchet"
    assert brain.release() == "Lasse los."
    run(6, until=lambda: brain.state == "IDLE")
    assert robot.arm == "home" and robot.holding is None

    # Frühes Danke, dann fällt die letzte Bestätigung genau vor dem Öffnen weg.
    for loss in ("person", "ambiguous", "lidar", "taken"):
        robot = FakeRobot(clock=lambda: t[0])
        robot.person_pos = [robot.x + 0.6, robot.y]
        brain = Brain(robot, say=said.append)
        brain.bring("ratchet")
        run(15, until=lambda: brain.state == "HANDOVER")
        brain.release()
        run(10, until=lambda: brain.state == "RELEASE")
        assert brain.state == "RELEASE" and robot.holding == "ratchet"
        if loss == "ambiguous":
            robot.follow_ambiguous = lambda: True
        elif loss == "lidar":
            robot.scan = lambda: [(0.0, 0.0)]
        else:
            robot.person_pos = [robot.x - 2, robot.y]
        if loss == "taken":
            robot.dropped = True  # Rückmeldung: Greifer ist tatsächlich bereits leer
        run(6, until=lambda: brain.state == "IDLE")
        if loss in ("person", "lidar"):
            assert brain.state == "WAIT_RECIPIENT" and brain.cmd == (0, 0)
            assert robot.holding == "ratchet" and not robot.handover_opened()
        if loss == "person":
            robot.person_pos = [robot.x + 0.6, robot.y]
            run(4)
            assert brain.state == "HANDOVER" and brain.offered is not None
            assert robot.holding == "ratchet" and not brain.release_wanted  # neue Freigabe erforderlich
            brain.release()
            run(6, until=lambda: brain.state == "FOLLOW")
            assert brain.state == "FOLLOW" and robot.handover_opened() and robot.holding is None
            continue
        if loss == "lidar":
            brain.stop()
            run(0.1)
        assert brain.state == "IDLE" and not robot.handover_opened()
        if loss != "taken":
            assert robot.holding == "ratchet" and robot.arm == "handover"
            brain.release()  # ausdrücklich nach dem Abbruch, auch ohne automatische Zielfreigabe
            run(6, until=lambda: brain.state == "IDLE")
        assert robot.arm == "home" and robot.holding is None
    print("ok", said)
