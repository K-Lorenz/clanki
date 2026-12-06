"""Waveshare RoArm-M2 über USB-Seriell (JSON-Zeilen, 115200 Baud).

Befehle laut Firmware (github.com/waveshareteam/roarm_m2, RoArm-M2_example/json_cmd.h):
  {"T":100}                                   Grundstellung
  {"T":104,"x":..,"y":..,"z":..,"t":..,"spd":..}  Greifer zu x/y/z (mm, Arm-Basis), t = Greiferwinkel (rad)
  {"T":105}  -> {"T":1051,"x":..,"y":..,"z":..,"t":..,...}   aktuelle Position
  {"T":106,"cmd":1.57|3.14}                   Greifer auf / zu
  {"T":210,"cmd":0|1}                         Motoren locker / fest

  uv run roarm.py            Port suchen, Position anzeigen
  uv run roarm.py home       Grundstellung
  uv run roarm.py test       Selbsttest ohne Arm
"""
import glob
import json
import os
import sys
import threading
import time
import math


class MotionDenied(ValueError):
    """Bewegung wurde nicht zur Ausführung freigegeben."""


def xyz(value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise MotionDenied("Drei endliche Armkoordinaten X/Y/Z in mm erforderlich.")
    try:
        v = tuple(float(c) for c in value)
    except (TypeError, ValueError) as exc:
        raise MotionDenied("Armkoordinaten müssen Zahlen sein.") from exc
    if not all(math.isfinite(c) and abs(c) <= 2000 for c in v):
        raise MotionDenied("Armkoordinate außerhalb von ±2000 mm.")
    return v



# Kalibrierknöpfe: an der echten Montage nachmessen
Z_ABOVE = 120.0    # mm über der Arm-Basis: sichere Höhe über dem Tisch (nach der Einmessung: Tisch + ABOVE_TABLE)
ABOVE_TABLE = 100.0  # mm über der Tischfläche anfahren
Z_FLOOR = None      # mm: tiefster erlaubter Punkt (tiefste Tischstelle + TABLE_CLEAR), kommt aus der Einmessung
TABLE_CLEAR = 3.0   # mm: so weit bleibt der Greifer immer über der eingemessenen Tischfläche (er knallte sonst auf)


SPERRZONEN = []    # greifen.sperrzone(...) je Zone; real_robot setzt sie aus der Einmessung


def set_table_height(z_table_mm):
    """Tiefste Stelle der eingemessenen Tischfläche (greifen.py) übernehmen."""
    global Z_ABOVE, Z_FLOOR
    Z_FLOOR = z_table_mm + TABLE_CLEAR
    Z_ABOVE = z_table_mm + ABOVE_TABLE
GRIP_OPEN, GRIP_CLOSED = 1.57, 3.14   # rad, aus json_cmd.h ("release"/"grab")
GRIP_HALF = GRIP_OPEN  # rad: Öffnung zum Greifen/Loslassen. Halb offen (2.3) war schneller, aber zu knapp (05.12.)
SCHWENK_AB = 45.0  # Kalibrierknopf: Grad Basisdrehung, ab denen das Werkzeug erst nah an die Achse geholt wird
SCHWENK_R = 150.0  # Kalibrierknopf: mm Abstand zur Achse beim Schwenken (kein Roundhouse-Kick mit ausgestrecktem Arm)
SCHWENK_Z = 150.0  # Kalibrierknopf: mm Mindesthöhe beim Schwenken
NAHT = 30.0        # Kalibrierknopf: so weit (Grad) jenseits von ±180° bleibt der Arm an der Naht statt herumzuschwenken
# Basis-Nullpunkt: am 06.12. per {"T":110,"xAxisAngle":-45} um 45° gegen den Uhrzeigersinn gedreht (im Servo
# gespeichert), damit die Naht bei ±180° hinten rechts liegt statt genau hinter dem Arm, wo die Person steht.
# Maße unten sind im ursprünglichen Aufbau (x = Richtung Tisch) gemessen und werden hiermit umgerechnet.
BASIS_NULL_GRAD = 45.0


def aufbau(x, y):
    """Punkt im ursprünglichen Aufbau (x zum Tisch, y links) -> Arm-Koordinaten mit gedrehtem Basis-Nullpunkt."""
    a = math.radians(-BASIS_NULL_GRAD)
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


HANDOVER = (*aufbau(-300.0, 0.0), 200.0)  # mm: Übergabepose ohne gesehene Hand hinter dem Arm (Aufbau: x -300)
# Ruhepose (rad, per Gelenkwinkel T:102): Oberarm senkrecht hoch, Unterarm senkrecht nach unten eingeklappt - steht
# schmal neben dem Sockel und stört die Tischkamera nicht (Konrad 05.12.). base, shoulder (+ = runter), elbow (+ = runter,
# 1.57 = waagerecht, 3.14 = senkrecht nach unten). Kalibrierknopf
REST = (math.radians(-BASIS_NULL_GRAD), 0.0, 3.14)  # Basis zeigt wie vorher Richtung Tisch
# Geschwindigkeiten (Firmware "spd", linear: 2x Wert = 2x so schnell; Beispiel dort 0.25). Jede Fahrt der Firmware
# beschleunigt und bremst sanft (Bezier). Tragend begrenzt man die Beschleunigung, sonst rutscht das Werkzeug raus:
# langsam losreißen, dann zügig.
# "Maxen" (Konrad 05.12.): Werte über 1 lassen die Firmware Zwischenschritte überspringen, die Servos fahren dann so
# schnell sie können. Schwingt oder verliert er Werkzeuge, hier zuerst SPEED_CARRY und SPEED_LIFT zurücknehmen
SPEED = 3.0        # leer / ohne Werkzeug
SPEED_APPROACH = 1.0  # von der Ruhepose über das Werkzeug fahren, ohne nach unten zu schwingen
SPEED_DOWN = 0.4   # aufs Werkzeug absenken (schneller schoss er unten übers Ziel hinaus auf den Tisch)
SPEED_LIFT = 0.12  # die ersten LIFT_MM mit Werkzeug: vorsichtig losreißen (schnell war zu ruppig, 05.12.)
SPEED_CARRY = 1.5  # mit Werkzeug weiter
SPEED_PUSH = 0.3   # Werkzeug auf dem Tisch schieben (zum Drehen): langsam, damit es nicht wegspringt
SPEED_HAND = 1.0   # zur Hand und ihr nach: höchstens 1, damit die Firmware weich beschleunigt/bremst (Konrad 06.12.)
SPEED_SCHWENK = 2.5  # Kalibrierknopf: Basisdrehung nah an der Achse (Arm eingezogen) darf schnell sein (Konrad 06.12.)
LIFT_MM = 40.0
MOVE_TIMEOUT = 8.0  # s
SETTLE = 0.2       # s unten zur Ruhe kommen, bevor der Greifer schließt
GRIP_WAIT = 2.5    # s höchstens fürs Zugreifen/Öffnen; fertig, sobald der Greifer stillsteht
GENAU_MM = 3.0     # Kalibrierknopf: so nah muss die gemeldete Position am Ziel sein, sonst nachkorrigieren
KORREKTUR_MAX = 60.0  # mm: größere Abweichung ist ein Messfehler, nicht korrigieren
VORHALT = 25.0     # Kalibrierknopf: mm über der Greifhöhe messen und korrigieren, dann erst ganz runter (Konrad 06.12.)
PARK_JAW_WAIT = 5.0  # s: so lange beim Start auf einen ruhenden Greifer warten
EMPTY_T = 3.08     # rad: geht der Greifer weiter zu (leer gemessen: 3.135), hält er nichts. Kalibrierknopf


def find_port(exclude=()):
    """Den Port, an dem ein RoArm auf {"T":105} mit T=1051 antwortet (der LiDAR hängt ggf. auch an USB-Seriell)."""
    ports = [
        p
        for p in glob.glob("/dev/serial/by-id/*") + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
        if os.path.realpath(p) not in {os.path.realpath(e) for e in exclude}
    ]
    for port in dict.fromkeys(os.path.realpath(p) for p in ports):
        try:
            arm = RoArm(port)
            for _ in range(12):  # der ESP32 antwortet nach dem Öffnen erst nach ~2 s, am 06.12. auch mal nach >4 s
                if arm.position():
                    return arm
                time.sleep(0.8)
            arm.close()
        except Exception:
            pass
    return None


class HandoverMotion:
    """Freigabe einer Übergabe bis zum Stopp. Nur der kurze Schreibvorgang wird mit dem Stopp synchronisiert."""
    def __init__(self, *, allow_open=None):
        self.stopped = threading.Event()
        self.opened = threading.Event()  # vollständiger, freigegebener Öffnungsbefehl auf der seriellen Leitung
        self._allow_open = allow_open
        self._lock = threading.Lock()

    def cancel(self):
        with self._lock:
            self.stopped.set()

    def write_if_active(self, write, cmd):
        with self._lock:
            if self.stopped.is_set():
                return False
            opens_jaw = cmd.get("T") == 106
            if opens_jaw and (cmd.get("cmd") != GRIP_HALF or self.opened.is_set()
                              or self._allow_open is None or not self._allow_open()):
                return False
            if not write(cmd):
                raise OSError("Übergabebefehl unvollständig an den Arm übertragen.")
            if opens_jaw:
                self.opened.set()
            return True


def _feedback_line(line):
    try:
        msg = json.loads(line.decode(errors="replace"))
        if isinstance(msg, dict) and msg.get("T") == 1051:
            return msg, xyz([msg[key] for key in ("x", "y", "z")])
    except (ValueError, KeyError):
        pass
    return None


class RoArm:
    def __init__(self, port, serial_cls=None):
        self._io_lock = threading.RLock()
        self._park_actuator_attempts = None
        self._feedback_stamp = None
        self._arm_light_enabled = None
        self._manual = False
        self._letztes_ziel = None  # zuletzt befohlenes XYZ (Start der nächsten Strecke für die Sperrzonen-Prüfung)
        # RTS/DTR nicht schalten: sonst startet der ESP32 im Arm beim Öffnen neu (so auch die Waveshare-Beispiele).
        # Echter Port: Leitungen schon VOR dem Öffnen auf aus, sonst gibt es beim Öffnen einen kurzen Reset-Puls
        if serial_cls is None:
            import serial

            self.s = serial.Serial(baudrate=115200, timeout=0.5, write_timeout=0.25)
            self.s.port, self.s.dtr, self.s.rts = port, False, False
            self.s.open()
        else:
            self.s = serial_cls(port, baudrate=115200, timeout=0.5, dsrdtr=None)
            self.s.setRTS(False)
            self.s.setDTR(False)
        self.t = GRIP_OPEN
        self.pos = None  # (x, y, z) mm, zuletzt gemeldet

    @property
    def loose(self):
        """Motoren zum Führen von Hand gelöst."""
        return self._manual

    @property
    def feedback_age_s(self):
        with self._io_lock:
            return math.inf if self._feedback_stamp is None else time.monotonic() - self._feedback_stamp

    @property
    def arm_light_enabled(self) -> bool | None:
        """Zuletzt vollständig gesendeter Lichtbefehl. Die Lampe liefert keine Rückmeldung."""
        with self._io_lock:
            return self._arm_light_enabled

    def set_arm_light(self, enabled: bool) -> None:
        """Schaltbefehl für die Leuchte am Greifer über den seriellen Port senden."""
        if type(enabled) is not bool:
            raise ValueError("Für das Armlicht wird ein boolescher Schaltwert erwartet.")
        self.send(T=114, led=255 if enabled else 0)

    def _write(self, cmd):
        data = (json.dumps(cmd, allow_nan=False) + "\n").encode()
        actuator = cmd["T"] not in (105, 114)
        tracking_park = actuator and self._park_actuator_attempts is not None
        if tracking_park:
            self._park_actuator_attempts += 1  # auch bei Fehler oder Teilübertragung
        if actuator:
            self._feedback_stamp = None
            if cmd["T"] != 106:
                self.pos = None
        complete = self.s.write(data) == len(data)
        if tracking_park and not complete:
            raise OSError("Parkbefehl unvollständig an den RoArm übertragen.")
        return complete

    def _read_feedback(self, timeout):
        self._feedback_stamp = None
        self.pos = None
        self.s.reset_input_buffer()
        self._write({"T": 105})
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            feedback = _feedback_line(self.s.readline())
            if feedback is None:
                continue
            msg, self.pos = feedback
            self._feedback_stamp = time.monotonic()
            return msg
        return None

    def feedback(self):
        """Frische T1051-Rückmeldung. Ein Fehlschlag entwertet den Positionscache."""
        with self._io_lock:
            return self._read_feedback(1.0)

    def position(self):
        with self._io_lock:
            return self.pos if self.feedback() is not None else None

    def wait(self):
        with self._io_lock:
            return self.pos if self._read_feedback(MOVE_TIMEOUT) is not None else None

    def check_stationary(self):
        with self._io_lock:
            if self._manual:
                raise MotionDenied("Motoren sind zum Führen gelöst.")
            if self.feedback() is None:
                raise MotionDenied("Keine frische Armposition. Bewegung gesperrt.")
            return self.pos

    def send(self, *, handover_motion=None, **cmd):
        """Letzte Schranke vor dem Schreiben eines Aktorbefehls, auch für direkte Aufrufe."""
        with self._io_lock:
            op = cmd.get("T")
            if op == 210:
                if cmd.get("cmd") not in (0, 1):
                    raise MotionDenied("Unbekannter Drehmomentbefehl.")
                self._set_torque(bool(cmd["cmd"]))
                return
            if op == 105:
                self._write(cmd)
                return
            if op == 114:
                led = cmd.get("led")
                if type(op) is not int or set(cmd) != {"T", "led"} or type(led) is not int or led not in (0, 255):
                    raise ValueError("Armlicht erwartet T=114 und led=0 oder 255.")
                self._arm_light_enabled = None
                if not self._write(cmd):
                    raise OSError("Lichtbefehl unvollständig an den Arm übertragen.")
                self._arm_light_enabled = led == 255
                return
            if self._manual:
                raise MotionDenied("Motoren sind zum Führen gelöst. Zuerst wieder festsetzen.")
            if op == 104:
                target = xyz([cmd.get(k) for k in ("x", "y", "z")])
                if Z_FLOOR is not None and target[2] < Z_FLOOR - 1e-7:
                    raise MotionDenied("Greifziel unterschreitet die eingemessene Tischgrenze.")
                speed = cmd.get("spd")
                if type(speed) not in (int, float) or not 0 < speed <= SPEED:
                    raise MotionDenied("Unzulässige Bewegungsgeschwindigkeit.")
                if handover_motion is not None:
                    return handover_motion.write_if_active(self._write, cmd)
            elif op == 106:
                if handover_motion is not None:
                    return handover_motion.write_if_active(self._write, cmd)
            elif op not in (100, 102):
                raise MotionDenied("Unbekannter Bewegungsbefehl. Weg kann nicht geprüft werden.")
            self._write(cmd)

    def _set_torque(self, on):
        # Wie im Lehrmodus vom 05.12. (6 geführte Runden): T210 an, danach hält der Arm, wo er steht.
        self._write({"T": 210, "cmd": 1 if on else 0})
        self._manual = not on

    def move(self, x, y, z, spd=SPEED, wait=True, *, handover_motion=None):
        x, y, z = xyz((x, y, z))
        if Z_FLOOR is not None:
            z = max(z, Z_FLOOR)  # nie in den Tisch, egal was eingestellt ist
        with self._io_lock:
            goal = (round(x, 1), round(y, 1), math.ceil(z * 10) / 10)
            if SPERRZONEN:
                import greifen
                start = self._letztes_ziel or self.pos
                if (k := greifen.gesperrt(SPERRZONEN, goal, start)) is not None:
                    raise MotionDenied(f"Sperrzone {k + 1}: Fahrt nach x {goal[0]:.0f} / y {goal[1]:.0f} / "
                                       f"z {goal[2]:.0f} mm gesperrt.")
            if self.send(T=104, x=goal[0], y=goal[1], z=goal[2], t=self.t, spd=spd,
                         handover_motion=handover_motion) is False:
                return False
            self._letztes_ziel = goal
            if not wait:
                return True
            return self.wait() is not None

    def settle(self, target=None, still_mm=1.0, near_mm=15.0, timeout=5.0):
        """Warten, bis der Arm wirklich steht: zwei Messungen hintereinander auf still_mm gleich (und, mit target,
        höchstens near_mm vom Ziel). -> (Position, Wartezeit s) oder (letzte Position, None) bei Zeitüberschreitung."""
        t0, last = time.monotonic(), None
        while time.monotonic() - t0 < timeout:
            p = self.position()
            if (
                p
                and last
                and max(abs(a - b) for a, b in zip(p, last)) <= still_mm
                and (target is None or max(abs(a - b) for a, b in zip(p, target)) <= near_mm)
            ):
                return p, time.monotonic() - t0
            last = p
            time.sleep(0.15)
        return last, None

    def torque(self, on):
        """Motoren fest (True) oder locker (False): locker lässt sich der Arm von Hand führen."""
        self.send(T=210, cmd=1 if on else 0)

    def grip(self, closed, wait=True, opening=GRIP_HALF, *, handover_motion=None):
        target = GRIP_CLOSED if closed else opening
        with self._io_lock:
            if self.send(T=106, cmd=target, spd=0, acc=0, handover_motion=handover_motion) is False:
                return False
            self.t = target
        if not wait:
            return
        # Warten, bis der Greifer stillsteht (am Werkzeug, ganz zu oder ganz auf), statt einer festen Zeit:
        # mit den gedruckten Aufsätzen dauerte das Öffnen länger als die früheren 0,6 s (06.12.)
        end, last = time.monotonic() + GRIP_WAIT, None
        time.sleep(0.3)
        while time.monotonic() < end:
            m = self.feedback()
            t = m and m.get("t")
            if t is not None and last is not None and abs(t - last) < 0.01:
                return
            last = t
            time.sleep(0.1)

    def holding(self):
        """Hält der Greifer etwas? Leer geht er ganz zu (t ≈ 3.135); ohne Rückmeldung: ja annehmen."""
        m = self.last_fb = self.feedback()  # fürs Protokoll (Greiferwinkel, Last)
        return m is None or m.get("t") is None or m["t"] < EMPTY_T

    def home(self):
        self.s.reset_input_buffer()
        self.send(T=100)
        self.wait()

    def move_genau(self, x, y, z, spd):
        """Fahren und an der eigenen Rückmeldung nachkorrigieren: der Arm blieb in Armrichtung 15-50 mm zu kurz
        (06.12.). -> (x, y) des Befehls, mit dem die gemeldete Position am Ziel liegt."""
        cx, cy = x, y
        self.move(cx, cy, z, spd=spd)
        for _ in range(2):
            p, _ = self.settle(still_mm=1.0, near_mm=1e6, timeout=1.5)
            if not p:
                break
            dx, dy = x - p[0], y - p[1]
            if math.hypot(dx, dy) < GENAU_MM or math.hypot(cx + dx - x, cy + dy - y) > KORREKTUR_MAX:
                break
            cx, cy = cx + dx, cy + dy
            self.move(cx, cy, z, spd=SPEED_DOWN)
        self.korrektur = (round(cx - x, 1), round(cy - y, 1))
        return cx, cy

    def pick(self, x_mm, y_mm, z_mm, schritt=None):
        """Werkzeug bei (x, y) in Greifhöhe z greifen: Greifer auf, drüber, runter bis VORHALT über die Greifhöhe,
        dort an der eigenen Rückmeldung nachkorrigieren, langsam ganz runter, zu, langsam losreißen, zügig hoch.
        schritt(name): nach jedem Abschnitt (Greiftest macht dort ein Bild). -> True, wenn er danach etwas hält."""
        schritt = schritt or (lambda name: None)
        above = max(Z_ABOVE, z_mm + LIFT_MM)
        self.grip(False, wait=False)
        self.move(x_mm, y_mm, above, spd=SPEED_APPROACH)
        schritt("über dem Ziel")
        x_mm, y_mm = self.move_genau(x_mm, y_mm, z_mm + VORHALT, spd=SPEED_DOWN)
        self.move(x_mm, y_mm, z_mm, spd=SPEED_DOWN)
        time.sleep(SETTLE)
        schritt("unten, vor dem Zugreifen")
        self.grip(True)
        self.move(x_mm, y_mm, z_mm + LIFT_MM, spd=SPEED_LIFT)
        schritt("zugegriffen und angehoben")
        self.move(x_mm, y_mm, above, spd=SPEED_CARRY)
        return self.holding()

    def place(self, x_mm, y_mm, z_mm):
        """Gegriffenes Werkzeug bei (x, y) in Greifhöhe z ablegen: drüber, sanft runter, auf, hoch."""
        above = max(Z_ABOVE, z_mm + LIFT_MM)
        self.move(x_mm, y_mm, above, spd=SPEED_CARRY)
        self.move(x_mm, y_mm, z_mm, spd=SPEED_DOWN)
        self.grip(False)
        self.move(x_mm, y_mm, above)

    def handover(self, *, handover_motion=None):
        return self.schwenken(*HANDOVER, spd=SPEED_HAND, handover_motion=handover_motion)

    def schwenken(self, x, y, z, spd=SPEED_HAND, *, handover_motion=None, von=None, immer=False):
        """Wie move, aber bei großer Basisdrehung erst nah an die Achse (SCHWENK_R), dort in 45°-Schritten drehen,
        dann ausfahren (kein Roundhouse-Kick). Die Basis kann nur -180..180°: liegt das Ziel knapp jenseits der Naht
        (NAHT), bleibt der Arm an ihr stehen statt fast 360° herumzuschwenken. von = Startpunkt (sonst gemeldet).
        immer = auch bei kleiner Drehung über die Achse (kein direkter Weg quer über den Tisch, an Sperrzonen vorbei)."""
        hier = von or self.position()
        if not hier:
            return self.move(x, y, z, spd=spd, handover_motion=handover_motion)
        a0 = math.degrees(math.atan2(hier[1], hier[0]))
        a1 = math.degrees(math.atan2(y, x))
        if abs(a0) > 90 and a0 * a1 < 0 and abs(a1) > 180 - NAHT:  # knapp hinter der Naht: davor stehen bleiben
            r, a1 = math.hypot(x, y), math.copysign(179.0, a0)
            x, y = r * math.cos(math.radians(a1)), r * math.sin(math.radians(a1))
        if abs(a1 - a0) > SCHWENK_AB or immer:
            hz = max(z, hier[2], SCHWENK_Z)
            n = max(1, math.ceil(abs(a1 - a0) / SCHWENK_AB))
            for k in range(n + 1):
                a = math.radians(a0 + (a1 - a0) * k / n)
                if self.move(SCHWENK_R * math.cos(a), SCHWENK_R * math.sin(a), hz, spd=SPEED_SCHWENK,
                             handover_motion=handover_motion) is False:
                    return False
        return self.move(x, y, z, spd=spd, handover_motion=handover_motion)

    def park_at_startup(self):
        """Parkfahrt mit sicherer Unterscheidung zwischen Sperrprüfung und Aktorfehler."""
        with self._io_lock:
            # Erst warten, bis der Greifer stillsteht: nach dem Verbinden fährt die Firmware ggf. noch in die
            # Grundstellung und schließt dabei den Greifer; mittendrin sah er "teilweise geschlossen" aus (06.12.).
            jaw, end = None, time.monotonic() + PARK_JAW_WAIT
            while True:
                feedback = self.feedback()
                if feedback is None:
                    raise MotionDenied("Vor der Parkfahrt fehlt die Positionsrückmeldung des Arms.")
                last, jaw = jaw, feedback.get("t")
                if type(jaw) not in (int, float):
                    raise MotionDenied("Greiferstellung unbekannt.")
                if (last is not None and abs(jaw - last) < 0.01) or time.monotonic() > end:
                    break
                time.sleep(0.3)
            if GRIP_OPEN + 0.12 < jaw < EMPTY_T:
                raise MotionDenied("Die Backen sind beim Start teilweise geschlossen. Eine Last ist möglich.")
            self.t = jaw
            self._park_actuator_attempts = 0
            try:
                self.rest(require_feedback=True)
            finally:
                self._park_actuator_attempts = None

    def rest(self, *, confirm_open=False, require_feedback=False):
        """In die Ruhepose (aus dem Kamerabild). Greifer bleibt, wie er ist. Steht der Arm tief, erst senkrecht hoch:
        das Einklappen über Gelenkwinkel zieht den Greifer sonst unterwegs über den Tisch."""
        p = self.position()
        if require_feedback and p is None:
            raise MotionDenied("Vor der Parkfahrt fehlt die Positionsrückmeldung des Arms.")
        if p and p[2] < Z_ABOVE:
            if self.move(p[0], p[1], Z_ABOVE) is False and require_feedback:
                raise MotionDenied("Nach dem Anheben zum Parken fehlt die Positionsrückmeldung des Arms.")
        self.s.reset_input_buffer()
        b, sh, el = REST
        self.send(T=102, base=b, shoulder=sh, elbow=el, hand=self.t, spd=0, acc=0)  # spd/acc 0 = so schnell es geht
        if self.wait() is None and require_feedback:
            raise MotionDenied("Nach der Parkfahrt fehlt die Positionsrückmeldung des Arms.")
        if confirm_open:
            self._confirm_release_pose(("b", "s", "e"), REST, math.radians(1))
        self._feedback_stamp = None
        self.pos = self._letztes_ziel = None  # in Ruhepose: nicht über dem Tisch (Werkzeugerkennung blendet keinen Arm aus)

    def _confirm_release_pose(self, axes, target, tolerance):
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            fb = self.feedback() or {}
            if (type(fb.get("t")) in (int, float) and abs(fb["t"] - GRIP_HALF) <= 0.12
                    and all(type(fb.get(k)) in (int, float) and abs(fb[k] - want) <= tolerance
                            for k, want in zip(axes, target))):
                return
            time.sleep(0.1)
        raise MotionDenied("Offene Backen und Ruhepose nach der Übergabe nicht bestätigt.")

    def release(self, *, handover_motion=None):
        if self.grip(False, wait=False, handover_motion=handover_motion) is False:
            return False
        time.sleep(0.25)  # erst loslassen, dann wegziehen
        self.rest(confirm_open=handover_motion is not None)

    def close(self):
        self.s.close()


class FakeSerial:
    """Für den Selbsttest: merkt sich Gesendetes, antwortet auf T=105 mit der zuletzt befohlenen Position."""
    def __init__(self, *a, **k):
        self.sent, self.pos, self.buf = [], (235.0, 0.0, 234.0), b""
        self.grip_stop = 3.135  # so weit geht der Greifer zu (kleiner = Werkzeug dazwischen)
        self.t = 1.57

    def setRTS(self, v):
        self.rts = v

    def setDTR(self, v):
        self.dtr = v

    def write(self, data):
        cmd = json.loads(data)
        self.sent.append(cmd)
        if cmd["T"] == 104:
            self.pos = (cmd["x"], cmd["y"], cmd["z"])
        if cmd["T"] == 106:
            self.t = min(cmd["cmd"], self.grip_stop)
        if cmd["T"] == 105:
            x, y, z = self.pos
            self.buf += data + json.dumps({"T": 1051, "x": x, "y": y, "z": z, "t": self.t}).encode() + b"\n"
        return len(data)

    def readline(self):
        line, _, self.buf = self.buf.partition(b"\n")
        return line + b"\n" if line else b""

    def reset_input_buffer(self):
        self.buf = b""

    def close(self):
        pass


def selftest():
    global MOVE_TIMEOUT, SETTLE, GRIP_WAIT
    MOVE_TIMEOUT, SETTLE, GRIP_WAIT = 0.5, 0, 0.5
    arm = RoArm("fake", serial_cls=FakeSerial)
    assert arm.s.rts is False and arm.s.dtr is False
    assert arm.position() == (235.0, 0.0, 234.0)  # Echo der Anfrage wird übersprungen
    assert arm.pick(250, -40, 20) is False, "leer zugegriffen (Greifer ganz zu) muss als Fehlgriff zählen"
    arm.s.sent.clear()
    arm.s.grip_stop = 2.9  # Werkzeug zwischen den Backen
    assert arm.pick(250, -40, 20) is True
    moves = [(c["x"], c["y"], c["z"], c["t"]) for c in arm.s.sent if c["T"] == 104]
    grips = [c["cmd"] for c in arm.s.sent if c["T"] == 106]
    assert moves == [(250, -40, Z_ABOVE, GRIP_HALF), (250, -40, 20 + VORHALT, GRIP_HALF), (250, -40, 20, GRIP_HALF),
                     (250, -40, 20 + LIFT_MM, GRIP_CLOSED), (250, -40, Z_ABOVE, GRIP_CLOSED)], moves
    speeds = [c["spd"] for c in arm.s.sent if c["T"] == 104]
    assert speeds == [SPEED_APPROACH, SPEED_DOWN, SPEED_DOWN, SPEED_LIFT, SPEED_CARRY], "erst vorsichtig, dann schneller"
    # Arm fährt 8 % zu kurz (Armrichtung): nach der Korrektur meldet er das Ziel
    kurz = RoArm("fake", serial_cls=FakeSerial)
    schreiben = kurz.s.write
    def zu_kurz(data):
        n = schreiben(data)
        if json.loads(data)["T"] == 104:
            x, y, z = kurz.s.pos
            kurz.s.pos = (0.92 * x, 0.92 * y, z)
        return n
    kurz.s.write = zu_kurz
    kurz.s.grip_stop = 2.9
    assert kurz.pick(250, -40, 20)
    assert math.dist(kurz.position()[:2], (250, -40)) < GENAU_MM and kurz.korrektur[0] > 15, (kurz.position(), kurz.korrektur)
    assert grips == [GRIP_HALF, GRIP_CLOSED]
    arm.release()
    cmds = [c for c in arm.s.sent if c["T"] != 105]  # Positionsabfragen dazwischen ignorieren
    assert cmds[-2]["cmd"] == GRIP_HALF and cmds[-1]["T"] == 102 and cmds[-1]["elbow"] == REST[2], cmds[-3:]
    assert not any(c["T"] == 100 for c in arm.s.sent), "keine langsame Grundstellung im Ablauf"
    p, dt = arm.settle((250, -40, Z_ABOVE), timeout=1.0)  # FakeSerial meldet die zuletzt befohlene Position
    # Tischschutz: nichts unter Tischfläche + TABLE_CLEAR
    set_table_height(-114.0)
    arm.move(250, 0, -200)
    assert arm.s.sent[-2]["z"] == -114.0 + TABLE_CLEAR, arm.s.sent[-2]
    arm.torque(False)
    assert arm.loose and arm.s.sent[-1] == {"T": 210, "cmd": 0}
    try:
        arm.move(250, 0, 0)
        raise AssertionError("gelöst darf er nicht fahren")
    except MotionDenied:
        pass
    arm.torque(True)
    assert not arm.loose
    # Schwenken: von vorn (250, 0) nach hinten (-300, -50): erst an die Achse, in Schritten drehen, dann ausfahren
    arm.move(250, 0, 100)
    arm.s.sent.clear()
    arm.schwenken(-300, -50, 200)
    ziele = [(c["x"], c["y"], c["z"]) for c in arm.s.sent if c["T"] == 104]
    assert all(math.isclose(math.hypot(x, y), SCHWENK_R, abs_tol=0.2) for x, y, _ in ziele[:-1]), ziele
    winkel = [math.degrees(math.atan2(y, x)) for x, y, _ in ziele[:-1]]
    assert all(b < a for a, b in zip(winkel, winkel[1:])) and max(abs(b - a) for a, b in zip(winkel, winkel[1:])) <= 45.1
    assert ziele[-1] == (-300, -50, 200)
    # Naht: Arm steht hinten rechts (-170°), Hand knapp jenseits (+175°) -> bleibt bei -179°, kein Rundschwung
    arm.s.sent.clear()
    arm.schwenken(-300, 26, 200, von=(-300, -53, 200))
    ziele = [(c["x"], c["y"], c["z"]) for c in arm.s.sent if c["T"] == 104]
    assert len(ziele) == 1 and math.degrees(math.atan2(ziele[0][1], ziele[0][0])) < -178, ziele
    # Sperrzone: Fahrt hinein wird vor dem Senden abgelehnt, daneben erlaubt
    import greifen
    global SPERRZONEN
    SPERRZONEN = [greifen.sperrzone([[280, 80, -30], [320, 80, -30], [320, 120, -30]])]
    arm.move(250, 200, 100)
    gesendet = len(arm.s.sent)
    try:
        arm.move(300, 95, -80)
        raise AssertionError("Fahrt in die Sperrzone muss abgelehnt werden")
    except MotionDenied:
        pass
    assert len(arm.s.sent) == gesendet, "abgelehnte Fahrt darf nichts senden"
    arm.move(250, 0, 100)
    SPERRZONEN = []
    assert dt is not None and p[:2] == (250, -40), (p, dt)
    print("ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["test"]:
        selftest()
        sys.exit()
    arm = find_port()
    if not arm:
        sys.exit("Kein RoArm gefunden (USB eingesteckt? Arm eingeschaltet?)")
    print("RoArm an", arm.s.port, "Position (mm):", arm.position())
    if sys.argv[1:] == ["home"]:
        arm.home()
        print("Grundstellung:", arm.position())
