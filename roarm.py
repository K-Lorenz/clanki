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
from contextlib import nullcontext
from pathlib import Path

from arm_workspace import MotionDenied, Workspace, WorkspaceCollision, xyz

TEMPERATURE_INTERVAL = 5.0  # s zwischen Messungen, gemeinsam für alle offenen Browser
TEMPERATURE_MAX_AGE = 15.0
EMPTY_TEMPERATURES = (None,) * 5  # Servos 11 bis 15 in der Reihenfolge der Firmware
LIVE_POSITION_IO_TIMEOUT = 0.025  # s je USB-Lese- oder Schreibvorgang der Anzeige

# Kalibrierknöpfe: an der echten Montage nachmessen
Z_ABOVE = 120.0    # mm über der Arm-Basis: Anfahrhöhe über dem Werkzeug (nach der Einmessung: Tisch + ABOVE_TABLE)
Z_GRAB = 20.0      # mm: Greifhöhe (nach der Einmessung: Tisch + GRAB_TABLE)
GRAB_TABLE = 12.0  # mm über der eingemessenen Tischfläche greifen (halbe Werkzeugdicke)
ABOVE_TABLE = 100.0  # mm über der Tischfläche anfahren


Z_FLOOR = None      # mm: tiefster erlaubter Punkt (Tischfläche + TABLE_CLEAR), kommt aus der Einmessung
TABLE_CLEAR = 3.0   # mm: so weit bleibt der Greifer immer über der eingemessenen Tischfläche (er knallte sonst auf)


def set_table_height(z_table_mm):
    """Tischhöhe aus der Einmessung (real_robot: Arm einmessen) übernehmen."""
    global Z_GRAB, Z_ABOVE, Z_FLOOR
    Z_FLOOR = z_table_mm + TABLE_CLEAR
    Z_GRAB, Z_ABOVE = max(z_table_mm + GRAB_TABLE, Z_FLOOR), z_table_mm + ABOVE_TABLE
GRIP_OPEN, GRIP_CLOSED = 1.57, 3.14   # rad, aus json_cmd.h ("release"/"grab")
GRIP_HALF = GRIP_OPEN  # rad: Öffnung zum Greifen/Loslassen. Halb offen (2.3) war schneller, aber zu knapp (05.12.)
HANDOVER = (-300.0, 0.0, 200.0)       # mm: Übergabepose ohne gesehene Hand hinter dem Arm
# Ruhepose (rad, per Gelenkwinkel T:102): Oberarm senkrecht hoch, Unterarm senkrecht nach unten eingeklappt - steht
# schmal neben dem Sockel und stört die Tischkamera nicht (Konrad 05.12.). base, shoulder (+ = runter), elbow (+ = runter,
# 1.57 = waagerecht, 3.14 = senkrecht nach unten). Kalibrierknopf
REST = (0.0, 0.0, 3.14)
CARTESIAN_PARK = (60.0, 0.0, 235.0)  # Kalibrierknopf: serienmäßiger Arm, hoch und nahe am Sockel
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
LIFT_MM = 40.0
MOVE_TIMEOUT = 8.0  # s
SETTLE = 0.2       # s unten zur Ruhe kommen, bevor der Greifer schließt
GRIP_WAIT = 1.5    # s höchstens fürs Zugreifen; fertig, sobald der Greifer stillsteht
EMPTY_T = 3.08     # rad: geht der Greifer weiter zu (leer gemessen: 3.135), hält er nichts. Kalibrierknopf


class WorkspaceLoadError(ValueError):
    """Die gespeicherten Grenzen lassen sich vor der Portfreigabe nicht sicher laden."""


class StartupParkDenied(MotionDenied):
    """Ein Sperrbereich hat das Startparken vor jedem Aktorbefehl verhindert."""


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
            for _ in range(5):  # der ESP32 antwortet nach dem Öffnen erst nach ~2 s (gemessen 05.12.)
                if arm.position():
                    return arm
                time.sleep(0.8)
            arm.close()
        except WorkspaceLoadError:
            raise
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
    def __init__(self, port, serial_cls=None, *, calibration_path=None):
        # Vor dem Öffnen des Ports laden, auch beim CLI-Start und bei der automatischen Portsuche.
        path = Path(calibration_path) if calibration_path is not None else Path(__file__).with_name("calib.json")
        try:
            self._workspace = Workspace.from_record(json.loads(path.read_text(encoding="utf-8")))
        except FileNotFoundError:
            self._workspace = Workspace.from_record({})
        except (ValueError, OSError) as exc:
            raise WorkspaceLoadError(f"Arm-Arbeitsbereich in {path.name} ungültig: {exc}") from exc
        self._io_lock = threading.RLock()
        self._park_actuator_attempts = None
        self._feedback_stamp = None
        self._arm_light_enabled = None
        self._temperature_wanted = threading.Event()
        self._temperature_probe_after = 0.0
        self._temperature_sample = (0.0, "missing", EMPTY_TEMPERATURES)
        self._manual = False
        self._return_pose = None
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

    def set_workspace(self, workspace):
        if not isinstance(workspace, Workspace):
            raise TypeError("Geprüfter Arm-Arbeitsbereich erforderlich.")
        with self._io_lock:
            self._workspace = workspace

    @property
    def teach_return_xyz(self):
        """Bestätigte Halteposition vor der Handführung, in Arm-mm."""
        with self._io_lock:
            return self._return_pose[0] if self._manual and self._return_pose is not None else None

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

    def servo_temperatures(self, *, idle):
        """Aktuelle °C je Servo. Wenn der Arm belegt ist, fragt der nächste reguläre T105 mit."""
        now = time.monotonic()
        if now >= self._temperature_probe_after:
            self._temperature_wanted.set()
        if idle and self._temperature_wanted.is_set() and self._io_lock.acquire(blocking=False):
            try:
                if self._temperature_wanted.is_set() and time.monotonic() >= self._temperature_probe_after:
                    self._read_feedback(0.3, temperature_only=True)
            except OSError:
                self._temperature_sample = (time.monotonic(), "missing", EMPTY_TEMPERATURES)
            finally:
                self._io_lock.release()
        stamp, state, values = self._temperature_sample
        if time.monotonic() - stamp > TEMPERATURE_MAX_AGE:
            state, values = "missing", EMPTY_TEMPERATURES
        return {"state": state, "celsius": list(values)}

    def _save_temperatures(self, msg):
        values = msg["servo_celsius"]
        if isinstance(values, list) and len(values) == 5:
            readings = tuple(v if type(v) is int and 0 <= v <= 255 else None for v in values)
        else:
            readings = EMPTY_TEMPERATURES
        state = "measured" if any(v is not None for v in readings) else "missing"
        self._temperature_sample = (time.monotonic(), state, readings)

    def _read_feedback(self, timeout, *, temperature_only=False):
        if not temperature_only:
            self._feedback_stamp = None
            self.pos = None
        query = {"T": 105}
        temperatures = self._temperature_wanted.is_set() and time.monotonic() >= self._temperature_probe_after
        if temperatures:
            self._temperature_probe_after = time.monotonic() + TEMPERATURE_INTERVAL
            self._temperature_wanted.clear()
            query["servo_temperatures"] = True
        self.s.reset_input_buffer()
        if not self._write(query) and temperature_only:
            raise OSError("Unvollständige Temperaturabfrage.")
        deadline = time.monotonic() + timeout
        plain_reply = False
        while time.monotonic() < deadline:
            if temperature_only and getattr(self.s, "in_waiting", None) == 0:
                time.sleep(0.005)
                continue
            feedback = _feedback_line(self.s.readline())
            if feedback is None:
                continue
            msg, pos = feedback
            if temperatures and "servo_celsius" in msg:
                self._save_temperatures(msg)
                if temperature_only:
                    return msg
            elif temperature_only:
                # Der optionale Firmware-Stream kann vor der angeforderten Antwort eintreffen.
                plain_reply = True
                continue
            self.pos = pos
            self._feedback_stamp = time.monotonic()
            return msg
        if temperatures:
            state = "unsupported" if plain_reply else "missing"
            self._temperature_sample = (time.monotonic(), state, EMPTY_TEMPERATURES)
        return None

    def feedback(self):
        """Frische T1051-Rückmeldung. Ein Fehlschlag entwertet den Positionscache."""
        with self._io_lock:
            return self._read_feedback(1.0)

    def position(self):
        with self._io_lock:
            return self.pos if self.feedback() is not None else None

    def live_position(self, max_cache_age, *, refresh):
        """Zeitstempel und gemessenes XYZ für die Anzeige, ohne auf laufende USB-Befehle zu warten."""
        if not self._io_lock.acquire(blocking=False):
            return None
        try:
            stamp = self._feedback_stamp
            if stamp is not None and self.pos is not None and time.monotonic() - stamp < max_cache_age:
                return stamp, self.pos
            if not refresh:
                return None
            serial = self.s
            timeout, write_timeout = serial.timeout, serial.write_timeout
            try:
                serial.timeout = serial.write_timeout = LIVE_POSITION_IO_TIMEOUT
                serial.reset_input_buffer()
                deadline = time.monotonic() + 2 * LIVE_POSITION_IO_TIMEOUT
                if self._write({"T": 105}):
                    pending = b""
                    while time.monotonic() < deadline:
                        available = min(serial.in_waiting, 512 - len(pending))
                        if available == 0:
                            time.sleep(0.002)
                            continue
                        pending += serial.read(available)
                        while b"\n" in pending:
                            line, _, pending = pending.partition(b"\n")
                            if feedback := _feedback_line(line):
                                # Die Anzeige darf den Positionscache für Bewegungen und das Kameramodell nicht verändern.
                                return time.monotonic(), feedback[1]
                        if len(pending) == 512:
                            break
            finally:
                serial.timeout, serial.write_timeout = timeout, write_timeout
        except OSError:
            return None
        finally:
            self._io_lock.release()
        return None

    def wait(self):
        with self._io_lock:
            return self.pos if self._read_feedback(MOVE_TIMEOUT) is not None else None

    def _start_pose(self, target=None, *, require_joints=False):
        msg = self.feedback()
        if msg is None:
            raise MotionDenied("Keine frische Armposition. Bewegung gesperrt.")
        pos = self.pos
        joints = None
        if require_joints or self._workspace.zones:
            joints = [msg.get(k) for k in ("b", "s", "e")]
        self._workspace.check_path(pos, pos if target is None else target, joints=joints)
        return pos, msg

    def check_stationary(self):
        with self._io_lock:
            if self._manual:
                raise MotionDenied("Motoren sind zum Führen gelöst.")
            return self._start_pose()[0]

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
                self._validate_jaw(cmd.get("t"))
                speed = cmd.get("spd")
                if type(speed) not in (int, float) or not 0 < speed <= SPEED:
                    raise MotionDenied("Unzulässige Bewegungsgeschwindigkeit.")
                if self._workspace.zones:
                    self._start_pose(target)
                if handover_motion is not None:
                    return handover_motion.write_if_active(self._write, cmd)
            elif op == 106:
                self._validate_jaw(cmd.get("cmd"))
                if self._workspace.zones:
                    self._start_pose()
                if handover_motion is not None:
                    return handover_motion.write_if_active(self._write, cmd)
            elif op in (100, 102):
                if self._workspace.zones:
                    raise MotionDenied("Gelenkfahrt bei aktiver Sperrzone gesperrt. Geprüftes XYZ-Ziel verwenden.")
            else:
                raise MotionDenied("Unbekannter Bewegungsbefehl. Weg kann nicht geprüft werden.")
            self._write(cmd)

    @staticmethod
    def _validate_jaw(angle):
        if type(angle) not in (int, float) or not GRIP_OPEN - 0.15 <= angle <= math.pi + 0.15:
            raise MotionDenied("Unbekannte Greiferstellung. Bewegung gesperrt.")

    def _set_torque(self, on):
        if not on:
            if self._manual:
                return
            # Vor der Freigabe den aktuellen TCP als explizites Halteziel setzen. Nach dem Führen kann
            # das Einschalten sonst ein altes Servo-Ziel anfahren (T210 ändert nur den Torque-Schalter).
            self._return_pose = None
            try:
                pos, fb = self._start_pose(require_joints=True)
                self._validate_jaw(fb.get("t"))
                if Z_FLOOR is not None and pos[2] < Z_FLOOR:
                    raise MotionDenied("Halteposition unterschreitet die Tischgrenze.")
                measured = tuple(fb[k] for k in ("b", "s", "e", "t"))
                self._write({"T": 104, "x": pos[0], "y": pos[1], "z": pos[2], "t": measured[3], "spd": SPEED_DOWN})
                final = self._read_feedback(MOVE_TIMEOUT)
                if final and math.dist(pos, self.pos) <= 3 and self._angles_match(final, measured):
                    self._return_pose = (pos, measured)
            except MotionDenied:
                pass  # Lösen bleibt möglich. Für erneutes Einschalten braucht es ein nachweisbares Halteziel.
            self._write({"T": 210, "cmd": 0})
            self._manual = True
            return
        if self._manual and self._workspace.zones:
            if self._return_pose is None:
                raise MotionDenied(
                    "Halteziel vor dem Lösen unbekannt. Antrieb für die manuelle Inbetriebnahme ausgeschaltet lassen."
                )
            pos, expected = self._return_pose
            here, fb = self._start_pose(pos, require_joints=True)
            if math.dist(here, pos) > 3 or not self._angles_match(fb, expected):
                raise MotionDenied(
                    "Zum Festsetzen von Hand zur Freigabeposition zurückführen "
                    f"(X {pos[0]:.1f}, Y {pos[1]:.1f}, Z {pos[2]:.1f} mm, ursprüngliche Backenstellung)."
                )
        elif self._workspace.zones:
            raise MotionDenied("Kein verifiziertes Halteziel für erneutes Einschalten. Zuerst zum Führen lösen.")
        self._write({"T": 210, "cmd": 1})
        self._manual, self._return_pose = False, None

    @staticmethod
    def _angles_match(feedback, expected):
        return all(
            type(feedback.get(k)) in (int, float) and abs(feedback[k] - value) <= math.radians(1)
            for k, value in zip(("b", "s", "e", "t"), expected)
        )

    def move(self, x, y, z, spd=SPEED, wait=True, *, exact=False, handover_motion=None):
        x, y, z = xyz((x, y, z))
        if Z_FLOOR is not None and z < Z_FLOOR:
            if exact:
                raise MotionDenied("Ziel liegt unter der eingemessenen Tischgrenze.")
            z = Z_FLOOR
        with self._io_lock:
            goal = (round(x, 1), round(y, 1), round(z, 1))
            if Z_FLOOR is not None and goal[2] < Z_FLOOR:
                if exact:
                    raise MotionDenied("Auf Firmware-Auflösung gerundetes Ziel unterschreitet die Tischgrenze.")
                goal = (*goal[:2], math.ceil(Z_FLOOR * 10) / 10)
            jaw = self.t
            if exact:
                # Beim Einlernen nur XYZ ändern, auch nach Handführung oder Neustart.
                _, feedback = self._start_pose(goal)
                jaw = feedback.get("t")
                self._validate_jaw(jaw)
            if self.send(T=104, x=goal[0], y=goal[1], z=goal[2], t=jaw, spd=spd, handover_motion=handover_motion) is False:
                return False
            self.t = jaw
            if not wait:
                return True
            measured = self.wait()
            if not (exact or self._workspace.zones):
                return measured is not None
            if measured is None:
                raise MotionDenied("Nach der Fahrt fehlt die Positionsrückmeldung. Ablauf angehalten.")
            if math.dist(measured, goal) > 5:
                _, settled = self.settle(goal, near_mm=5, timeout=1.5)
                if settled is None:
                    raise MotionDenied("Der Arm hat das geprüfte Ziel nicht erreicht. Ablauf angehalten.")
            return True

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
        if not closed:
            time.sleep(0.6 if opening <= GRIP_OPEN + 0.1 else 0.35)
            return
        # Zu: warten, bis der Greifer stillsteht (am Werkzeug oder ganz zu), statt immer die volle Zeit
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

    def pick(self, x_mm, y_mm, at_bottom=None, *, grip_window=nullcontext):
        """Werkzeug bei (x, y) greifen. Ein ausdrückliches False von at_bottom() bricht den Griff ab.

        Die Rückgabe ist True, wenn der Greifer danach etwas hält.
        """
        self.grip(False, wait=False)
        self.move(x_mm, y_mm, Z_ABOVE, spd=SPEED_APPROACH)
        self.move(x_mm, y_mm, Z_GRAB, spd=SPEED_DOWN)
        time.sleep(SETTLE)
        if at_bottom and at_bottom() is False:
            self.move(x_mm, y_mm, Z_ABOVE)
            return False
        with grip_window():
            self.grip(True)
        self.move(x_mm, y_mm, Z_GRAB + LIFT_MM, spd=SPEED_LIFT)
        self.move(x_mm, y_mm, Z_ABOVE, spd=SPEED_CARRY)
        return self.holding()

    def place(self, x_mm, y_mm):
        """Gegriffenes Werkzeug bei (x, y) ablegen: drüber, sanft runter, auf, hoch."""
        self.move(x_mm, y_mm, Z_ABOVE, spd=SPEED_CARRY)
        self.move(x_mm, y_mm, Z_GRAB, spd=SPEED_DOWN)
        self.grip(False)
        self.move(x_mm, y_mm, Z_ABOVE)

    def handover(self, *, handover_motion=None):
        self.move(*HANDOVER, spd=SPEED_CARRY, handover_motion=handover_motion)

    def park_at_startup(self):
        """Parkfahrt mit sicherer Unterscheidung zwischen Sperrprüfung und Aktorfehler."""
        with self._io_lock:
            feedback = self.feedback()
            if feedback is None:
                raise MotionDenied("Vor der Parkfahrt fehlt die Positionsrückmeldung des Arms.")
            jaw = feedback.get("t")
            self._validate_jaw(jaw)
            if GRIP_OPEN + 0.12 < jaw < EMPTY_T:
                raise MotionDenied("Die Backen sind beim Start teilweise geschlossen. Eine Last ist möglich.")
            self.t = jaw
            self._park_actuator_attempts = 0
            try:
                self.rest(require_feedback=True)
            except WorkspaceCollision as exc:
                if self._park_actuator_attempts:
                    raise
                raise StartupParkDenied(str(exc)) from exc
            finally:
                self._park_actuator_attempts = None

    def rest(self, *, confirm_open=False, require_feedback=False):
        """In die Ruhepose (aus dem Kamerabild). Greifer bleibt, wie er ist. Steht der Arm tief, erst senkrecht hoch:
        das Einklappen über Gelenkwinkel zieht den Greifer sonst unterwegs über den Tisch."""
        if self._workspace.zones:
            with self._io_lock:
                here = self.check_stationary()
                above = (here[0], here[1], max(here[2], Z_ABOVE))
                park = (*CARTESIAN_PARK[:2], max(CARTESIAN_PARK[2], above[2]))
                # Vorab beide Wege prüfen; move misst vor jedem Abschnitt erneut.
                self._workspace.check_path(here, above)
                self._workspace.check_path(above, park)
                if here != above:
                    self.move(*above, spd=SPEED_CARRY)
                self.move(*park, spd=SPEED_CARRY)
                if confirm_open:
                    self._confirm_release_pose(("x", "y", "z"), park, 5.0)
            return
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
        self.pos = None  # in Ruhepose: nicht über dem Tisch (die Werkzeugerkennung blendet dann keinen Arm aus)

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
    import tempfile
    with tempfile.TemporaryDirectory() as test_dir:
        arm = RoArm("fake", serial_cls=FakeSerial, calibration_path=Path(test_dir) / "calib.json")
    assert arm.s.rts is False and arm.s.dtr is False
    assert arm.position() == (235.0, 0.0, 234.0)  # Echo der Anfrage wird übersprungen
    assert arm.pick(250, -40) is False, "leer zugegriffen (Greifer ganz zu) muss als Fehlgriff zählen"
    arm.s.sent.clear()
    arm.s.grip_stop = 2.9  # Werkzeug zwischen den Backen
    assert arm.pick(250, -40) is True
    moves = [(c["x"], c["y"], c["z"], c["t"]) for c in arm.s.sent if c["T"] == 104]
    grips = [c["cmd"] for c in arm.s.sent if c["T"] == 106]
    assert moves == [(250, -40, Z_ABOVE, GRIP_HALF), (250, -40, Z_GRAB, GRIP_HALF),
                     (250, -40, Z_GRAB + LIFT_MM, GRIP_CLOSED), (250, -40, Z_ABOVE, GRIP_CLOSED)], moves
    speeds = [c["spd"] for c in arm.s.sent if c["T"] == 104]
    assert speeds == [SPEED_APPROACH, SPEED_DOWN, SPEED_LIFT, SPEED_CARRY], "erst vorsichtig, dann schneller anheben"
    assert grips == [GRIP_HALF, GRIP_CLOSED]
    arm.release()
    cmds = [c for c in arm.s.sent if c["T"] != 105]  # Positionsabfragen dazwischen ignorieren
    assert cmds[-2]["cmd"] == GRIP_HALF and cmds[-1]["T"] == 102 and cmds[-1]["elbow"] == REST[2], cmds[-3:]
    assert not any(c["T"] == 100 for c in arm.s.sent), "keine langsame Grundstellung im Ablauf"
    p, dt = arm.settle((250, -40, Z_ABOVE), timeout=1.0)  # FakeSerial meldet die zuletzt befohlene Position
    # Tischschutz: nichts unter Tischfläche + TABLE_CLEAR, auch bei negativer Greifhöhe
    global GRAB_TABLE
    GRAB_TABLE = -10.0
    set_table_height(-114.0)
    assert Z_GRAB == -114.0 + TABLE_CLEAR
    arm.move(250, 0, -200)
    assert arm.s.sent[-2]["z"] == -114.0 + TABLE_CLEAR, arm.s.sent[-2]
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
