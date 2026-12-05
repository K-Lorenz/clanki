"""Ablaufsteuerung: IDLE → FIND_PERSON → DRIVE → PICK → HANDOVER → IDLE.

Erst zur Person fahren, erst dort greifen und reichen: unterwegs hält der Arm nichts, und
gegeben wird nur, wenn die Person wirklich da ist.

`tick(dt)` läuft in der Hauptschleife. Befehle kommen aus anderen Threads
(Voice) über die Methoden unten; die werfen nur in eine Queue.
"""
import math
import queue
import random
import threading
import time

from robot import TABLE_LEVELS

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
PICK_TRIES = 3  # Greifversuche, bevor er aufgibt
DROP_TRIES = 2  # so oft nach einem Herunterfallen neu greifen
RELEASE_DELAY = 1.0  # s nach dem Ankommen an der Hand, bevor auf "danke" losgelassen wird (zugreifen lassen)
# Kommt er nicht näher (keine Fahrbasis, Räder blockiert, eingeklemmt): Person bitten herzukommen
STUCK_AFTER = 6.0  # s ohne Fortschritt
PROGRESS = 0.15    # m: so viel näher zählt als Fortschritt
WAIT_FOR_PERSON = 60.0  # s warten, dass die Person herkommt, dann aufgeben


FACE_TURN_AT = 0.25  # Kalibrierknopf: rad/s ab denen die Anzeige eine Kurve zeigt
FACE_LOST_AFTER = 0.3  # s; kurze Lücken der Erkennung überspringen
FACE_STOP_TIME = 1.2  # s
FACE_SLEEP_AFTER = 45.0  # s ohne Bewegung, Befehl oder Gespräch
FACE_REACTION_TIMES = {  # s
    "happy": 1.8, "excited": 1.6, "curious": 3.0, "surprised": 0.7,
    "confused": 2.0, "disappointed": 2.6,
}
FACE_STATUS = {
    "gone": "confused", "lost": "disappointed", "here": "excited",
    "blocked": "disappointed", "giveup": "disappointed", "dropped": "surprised",
    "retry": "confused", "skew": "confused", "wide": "confused", "failed": "disappointed",
}


class Brain:
    def __init__(self, robot, say=print, *, clock=time.monotonic):
        self.robot = robot
        self.say = say  # Meldungen an den Nutzer (Voice-Agent oder print)
        self.q = queue.Queue()
        self.state = "IDLE"
        self.goal = None  # "bring" | "come"
        self.timer = 0.0
        self.cmd = (0.0, 0.0)
        self.last = None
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
        if self._mechanism_face:
            return self._mechanism_face
        if self.state == "FIND_PERSON":
            return "searching"
        if self.state == "DRIVE":
            if self.stuck > STUCK_AFTER or self.timer > FACE_LOST_AFTER:
                return "worried"
            return self._drive_face(*self.cmd) or "stopped"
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
        if base is not None and not base.moving:
            return None
        return self._drive_face(getattr(self.robot, "v", 0), getattr(self.robot, "w", 0))

    def _say(self, key, **kw):
        if face := FACE_STATUS.get(key):
            self._react(face)
        self.say(random.choice(LINES[key]).format(**kw))

    # --- Befehle (thread-sicher) ---
    def bring(self, tool):
        seen = self.robot.tools(max_age=5)  # gemerkte Erkennung: Antwort im Gespräch sofort statt nach 1–2 s
        if tool not in seen:
            self.show_confusion()
            return f"{tool} liegt nicht auf dem Tisch. Ich sehe: {', '.join(seen) or 'nichts'}."
        self.q.put(("bring", tool))
        return f"Okay, ich hole {tool}."

    def come(self):
        if self.robot.arm == "handover":  # Arm ausgestreckt mit Werkzeug: nicht losfahren (Hintergrund-"komm her")
            return "Ich halte dir das Werkzeug schon hin. Sag 'lass los', wenn du es hast."
        self.q.put(("come", None))
        return "Ich komme."

    def set_table(self, level):
        if level not in TABLE_LEVELS:
            self.show_confusion()
            return f"Unbekannte Höhe. Möglich: {', '.join(TABLE_LEVELS)}."
        self.q.put(("table", level))
        return "Okay."

    def release(self):
        if self.robot.arm != "handover" and self.state != "HANDOVER":
            return "Ich halte gerade nichts hin, da gibt es nichts loszulassen."  # ehrlich, sonst behauptet der Agent es
        self.q.put(("release", None))
        return "Lasse los."

    def stop(self):
        self._drive(0, 0)  # sofort, nicht erst im nächsten tick
        self._show_stopped()
        self.q.put(("stop", None))
        return "Gestoppt."

    def describe(self):
        self._react("curious")
        tools = ", ".join(self.robot.tools(max_age=5)) or "keine Werkzeuge"
        p = self.robot.person()
        person = f"eine Person in {p[1]:.1f} m" if p else "keine Person"
        return f"Auf dem Tisch: {tools}. Vorne: {person}. Zustand: {self.state}."

    def show_confusion(self):
        self._react("confused")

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

    def _react(self, face):
        with self._face_lock:
            self._reaction = face
            self._awake_at = self._clock()
            self._reaction_until = self._awake_at + FACE_REACTION_TIMES[face]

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
        r = self.robot
        if self._mechanism_face and not r.busy():
            self._mechanism_face = None
            self._keep_awake()
        if self.state == "IDLE" and self._manual_face():
            self._keep_awake()
        while not self.q.empty():
            self._handle(*self.q.get())
        self.timer += dt
        if getattr(r, "dropped", False):  # Greifer ging leer zu (RealRobot._watch_grip)
            r.dropped = False
            if self.state == "HANDOVER" and self.offered is not None:
                self._to("RELEASE")  # an der Hand leer: die Person hat es genommen
                return
            if self.state in ("PICK", "HANDOVER") and self.goal == "bring":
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

        if self.state == "PICK" and not r.busy():
            if r.level != "grab":
                self._move_table("grab")
            elif r.arm != "holding":
                # 1. Versuch: Erkennung der letzten 5 s reicht (Tisch fährt mit, Werkzeuge liegen noch da); danach frisch
                pos = r.tools(max_age=5 if self.tries == 0 else 0).get(self.tool)
                if pos is None:  # in der Zwischenzeit weggenommen oder nicht mehr erkannt
                    name = NAMES.get(self.tool, self.tool)
                    self._say("gone", t=name, T=name[0].upper() + name[1:])
                    self._to("IDLE")
                    return
                problem = r.grasp_problem(self.tool) if hasattr(r, "grasp_problem") else None
                if problem:  # so kann der Greifer nicht zupacken: lieber Bescheid sagen als blind greifen
                    name = NAMES.get(self.tool, self.tool)
                    self._say(problem, t=name, T=name[0].upper() + name[1:])
                    self._to("IDLE")
                    return
                self.tries += 1
                r.arm_pick(self.tool, *pos)
                self._mechanism_face = "picking"
            elif hasattr(r, "pick_ok") and not r.pick_ok():  # Greifer leer oder Werkzeug liegt noch da
                r.arm_release()  # aufmachen, Arm aus dem Bild; danach neu erkennen und nochmal greifen
                if self.tries >= PICK_TRIES:
                    self._mechanism_face = "disappointed"
                    self._say("failed")
                    self._to("IDLE")
                else:
                    self._mechanism_face = "confused"
                    self._say("retry")
            else:
                self._move_table("handover")
                self._to("HANDOVER")

        elif self.state == "FIND_PERSON":
            if p := r.person():
                self.last = p
                self._to("DRIVE")
            elif self.timer > SEARCH_TIMEOUT:
                self._drive(0, 0)
                self._say("lost")
                self._to("IDLE")
            else:
                self._drive(0, SEARCH_W)

        elif self.state == "DRIVE":
            p = r.person()
            if p:
                self.last, self.timer = p, 0.0
            else:
                # Person kurz aus dem Bild (z. B. beim Ausweichen): letzte Position mit eigener Bewegung fortschreiben
                v, w = self.cmd
                self.last = (self.last[0] - w * dt, self.last[1] - v * dt)
                if self.timer > LOST_TIMEOUT:
                    self._drive(0, 0)
                    self._to("FIND_PERSON")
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
                    self._to("FIND_PERSON")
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
            elif r.level != "low":
                self._move_table("low")
            else:
                self._to("IDLE")
                self._react("happy")

    def _move_table(self, level):
        previous = self.robot.level
        self.robot.table(level)
        if TABLE_LEVELS.index(level) < TABLE_LEVELS.index(previous):
            self._mechanism_face = "lowering"
        elif level != previous:
            self._mechanism_face = f"raising_{level}"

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

    def _drive(self, v, w):
        self.cmd = (v, w)
        self.robot.drive(v, w)

    def _handle(self, cmd, arg):
        r = self.robot
        if cmd == "stop":
            self._drive(0, 0)
            self._to("IDLE")
        elif cmd == "bring":
            self.goal, self.tool, self.drops = "bring", arg, 0
            self._to("FIND_PERSON")
        elif cmd == "come":
            self.goal = "come"
            self._to("FIND_PERSON")
        elif cmd == "table":
            self._move_table(arg)
        elif cmd == "release" and self.state == "HANDOVER":
            self.release_wanted = True
        elif cmd == "release" and r.arm == "handover":  # Übergabe wurde unterbrochen, Arm hält noch hin
            self._drive(0, 0)
            self._to("RELEASE")

    def _to(self, state):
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
    assert brain.state == "IDLE" and robot.holding is None and robot.level == "low"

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
