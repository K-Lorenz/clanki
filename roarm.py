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
import math
import os
import sys
import time

# Kalibrierknöpfe: an der echten Montage nachmessen
Z_ABOVE = 120.0    # mm über der Arm-Basis: Anfahrhöhe über dem Werkzeug (nach der Einmessung: Tisch + ABOVE_TABLE)
Z_GRAB = 20.0      # mm: Greifhöhe (nach der Einmessung: Tisch + GRAB_TABLE)
GRAB_TABLE = 12.0  # mm über der eingemessenen Tischfläche greifen (halbe Werkzeugdicke)
ABOVE_TABLE = 100.0  # mm über der Tischfläche anfahren
PUSH_TABLE = 6.0   # mm über der Tischfläche schubsen (Backen treffen die Werkzeugkante, schleifen nicht)
Z_PUSH = 26.0      # mm: Schubhöhe (nach der Einmessung: Tisch + PUSH_TABLE)
PUSH_STEP = 10.0   # mm je Teilstrecke beim Schubsen


Z_FLOOR = None      # mm: tiefster erlaubter Punkt (Tischfläche + TABLE_CLEAR), kommt aus der Einmessung
TABLE_CLEAR = 3.0   # mm: so weit bleibt der Greifer immer über der eingemessenen Tischfläche (er knallte sonst auf)


def set_table_height(z_table_mm):
    """Tischhöhe aus der Einmessung (real_robot: Arm einmessen) übernehmen."""
    global Z_GRAB, Z_ABOVE, Z_FLOOR, Z_PUSH
    Z_FLOOR = z_table_mm + TABLE_CLEAR
    Z_GRAB, Z_ABOVE = max(z_table_mm + GRAB_TABLE, Z_FLOOR), z_table_mm + ABOVE_TABLE
    Z_PUSH = max(z_table_mm + PUSH_TABLE, Z_FLOOR)
GRIP_OPEN, GRIP_CLOSED = 1.57, 3.14   # rad, aus json_cmd.h ("release"/"grab")
GRIP_HALF = GRIP_OPEN  # rad: Öffnung zum Greifen/Loslassen. Halb offen (2.3) war schneller, aber zu knapp (05.12.)
HANDOVER = (-300.0, 0.0, 200.0)       # mm: Übergabepose ohne gesehene Hand: nach hinten zur Person (steht hinter dem Arm)
# Ruhepose (rad, per Gelenkwinkel T:102): Oberarm senkrecht hoch, Unterarm senkrecht nach unten eingeklappt - steht
# schmal neben dem Sockel und stört die Tischkamera nicht (Konrad 05.12.). base, shoulder (+ = runter), elbow (+ = runter,
# 1.57 = waagerecht, 3.14 = senkrecht nach unten). Kalibrierknopf
REST = (0.0, 0.0, 3.14)
# Geschwindigkeiten (Firmware "spd", linear: 2x Wert = 2x so schnell; Beispiel dort 0.25). Jede Fahrt der Firmware
# beschleunigt und bremst sanft (Bezier). Tragend begrenzt man die Beschleunigung, sonst rutscht das Werkzeug raus:
# langsam losreißen, dann zügig.
# "Maxen" (Konrad 05.12.): Werte über 1 lassen die Firmware Zwischenschritte überspringen, die Servos fahren dann so
# schnell sie können. Schwingt oder verliert er Werkzeuge, hier zuerst SPEED_CARRY und SPEED_LIFT zurücknehmen
SPEED = 3.0        # leer / ohne Werkzeug
SPEED_APPROACH = 1.0  # aus der Ruhepose übers Werkzeug: mit SPEED schwang der Arm runter, als ließe er sich fallen (05.12.)
SPEED_DOWN = 0.4   # aufs Werkzeug absenken (schneller schoss er unten übers Ziel hinaus auf den Tisch)
SPEED_LIFT = 0.12  # die ersten LIFT_MM mit Werkzeug: vorsichtig losreißen (schnell war zu ruppig, 05.12.)
SPEED_CARRY = 1.5  # mit Werkzeug weiter
LIFT_MM = 40.0
MOVE_TIMEOUT = 8.0  # s
SETTLE = 0.2       # s unten zur Ruhe kommen, bevor der Greifer schließt
GRIP_WAIT = 1.5    # s höchstens fürs Zugreifen; fertig, sobald der Greifer stillsteht
EMPTY_T = 3.08     # rad: geht der Greifer weiter zu (leer gemessen: 3.135), hält er nichts. Kalibrierknopf


def find_port(exclude=()):
    """Den Port, an dem ein RoArm auf {"T":105} mit T=1051 antwortet (der LiDAR hängt ggf. auch an USB-Seriell)."""
    ports = [p for p in glob.glob("/dev/serial/by-id/*") + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
             if os.path.realpath(p) not in {os.path.realpath(e) for e in exclude}]
    for port in dict.fromkeys(os.path.realpath(p) for p in ports):
        try:
            arm = RoArm(port)
            for _ in range(5):  # der ESP32 antwortet nach dem Öffnen erst nach ~2 s (gemessen 05.12.)
                if arm.position():
                    return arm
                time.sleep(0.8)
            arm.close()
        except Exception:
            pass
    return None


class RoArm:
    def __init__(self, port, serial_cls=None):
        # RTS/DTR nicht schalten: sonst startet der ESP32 im Arm beim Öffnen neu (so auch die Waveshare-Beispiele).
        # Echter Port: Leitungen schon VOR dem Öffnen auf aus, sonst gibt es beim Öffnen einen kurzen Reset-Puls
        if serial_cls is None:
            import serial
            self.s = serial.Serial(baudrate=115200, timeout=0.5)
            self.s.port, self.s.dtr, self.s.rts = port, False, False
            self.s.open()
        else:
            self.s = serial_cls(port, baudrate=115200, timeout=0.5, dsrdtr=None)
            self.s.setRTS(False)
            self.s.setDTR(False)
        self.t = GRIP_OPEN
        self.pos = None  # (x, y, z) mm, zuletzt gemeldet

    def send(self, **cmd):
        self.s.write((json.dumps(cmd) + "\n").encode())

    def feedback(self):
        """-> Rückmeldung der Firmware (x, y, z mm; t = gemessener Greiferwinkel rad; torH = Greiferlast) oder None.
        Die Firmware schickt auch Echos; nur T=1051 zählt."""
        self.s.reset_input_buffer()
        self.send(T=105)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            line = self.s.readline().decode(errors="ignore").strip()
            if line.startswith("{"):
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if msg.get("T") == 1051:
                    return msg
        return None

    def position(self):
        """-> (x, y, z) in mm oder None."""
        m = self.feedback()
        if m:
            self.pos = (m["x"], m["y"], m["z"])
        return self.pos if m else None

    def wait(self):
        """Bis die laufende Fahrt fertig ist. Die Firmware arbeitet Befehle nacheinander ab und antwortet während
        einer Fahrt nicht: die Antwort auf T:105 kommt also genau am Ende der Fahrt (Abfragen im Takt verloren
        Antworten und machten Pausen). -> (x, y, z) oder None (Zeitüberschreitung)."""
        self.send(T=105)
        end = time.monotonic() + MOVE_TIMEOUT
        while time.monotonic() < end:
            line = self.s.readline().decode(errors="ignore").strip()
            if line.startswith("{") and '"T":1051' in line.replace(" ", ""):
                try:
                    m = json.loads(line)
                    self.pos = (m["x"], m["y"], m["z"])  # zuletzt gemeldete Greiferposition (Werkzeugerkennung)
                    return self.pos
                except (ValueError, KeyError):
                    pass
        return None

    def move(self, x, y, z, spd=SPEED, wait=True):
        if Z_FLOOR is not None:
            z = max(z, Z_FLOOR)  # nie in den Tisch, egal was eingestellt ist
        self.s.reset_input_buffer()
        self.send(T=104, x=round(x, 1), y=round(y, 1), z=round(z, 1), t=self.t, spd=spd)
        return self.wait() is not None if wait else True

    def settle(self, target=None, still_mm=1.0, near_mm=15.0, timeout=5.0):
        """Warten, bis der Arm wirklich steht: zwei Messungen hintereinander auf still_mm gleich (und, mit target,
        höchstens near_mm vom Ziel). -> (Position, Wartezeit s) oder (letzte Position, None) bei Zeitüberschreitung."""
        t0, last = time.monotonic(), None
        while time.monotonic() - t0 < timeout:
            p = self.position()
            if p and last and max(abs(a - b) for a, b in zip(p, last)) <= still_mm and (
                    target is None or max(abs(a - b) for a, b in zip(p, target)) <= near_mm):
                return p, time.monotonic() - t0
            last = p
            time.sleep(0.15)
        return last, None

    def torque(self, on):
        """Motoren fest (True) oder locker (False): locker lässt sich der Arm von Hand führen."""
        self.send(T=210, cmd=1 if on else 0)

    def grip(self, closed, wait=True, opening=GRIP_HALF):
        self.t = GRIP_CLOSED if closed else opening
        self.send(T=106, cmd=self.t, spd=0, acc=0)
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

    def pick(self, x_mm, y_mm, at_bottom=None):
        """Werkzeug bei (x, y) greifen: Greifer auf (schon beim Anfahren), zügig drüber, langsam runter, zu,
        langsam losreißen, zügig hoch. at_bottom(): unten, vor dem Zugreifen (Lage bewerten, Kamerabild);
        gibt sie False zurück, wird nicht zugegriffen.
        -> True, wenn der Greifer danach etwas hält."""
        self.grip(False, wait=False)
        self.move(x_mm, y_mm, Z_ABOVE, spd=SPEED_APPROACH)
        self.move(x_mm, y_mm, Z_GRAB, spd=SPEED_DOWN)
        time.sleep(SETTLE)
        # Pause vor dem Zugreifen: at_bottom() bewertet die Lage (Kamera, Position); False = so nicht zugreifen
        if at_bottom and at_bottom() is False:
            self.move(x_mm, y_mm, Z_ABOVE)
            return False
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

    def push(self, start, stop):
        """Werkzeug schubsen: Greifer zu, bei start auf Schubhöhe absenken, in kleinen Schritten zu stop ziehen (die
        Firmware fährt sonst Gelenkwinkel, keine Gerade), hoch. start/stop in mm wie bei pick()."""
        self.grip(True)
        self.move(*start, Z_ABOVE)
        self.move(*start, Z_PUSH, spd=SPEED_DOWN)
        n = max(1, int(math.dist(start, stop) // PUSH_STEP))
        for i in range(1, n + 1):
            self.move(*(a + (b - a) * i / n for a, b in zip(start, stop)), Z_PUSH, spd=SPEED_DOWN)
        self.move(*stop, Z_ABOVE)

    def handover(self):
        self.move(*HANDOVER, spd=SPEED_CARRY)

    def rest(self):
        """In die Ruhepose (aus dem Kamerabild). Greifer bleibt, wie er ist. Steht der Arm tief, erst senkrecht hoch:
        das Einklappen über Gelenkwinkel zieht den Greifer sonst unterwegs über den Tisch."""
        p = self.position()
        if p and p[2] < Z_ABOVE:
            self.move(p[0], p[1], Z_ABOVE)
        self.s.reset_input_buffer()
        b, sh, el = REST
        self.send(T=102, base=b, shoulder=sh, elbow=el, hand=self.t, spd=0, acc=0)  # spd/acc 0 = so schnell es geht
        self.wait()
        self.pos = None  # in Ruhepose: nicht über dem Tisch (die Werkzeugerkennung blendet dann keinen Arm aus)

    def release(self):
        self.grip(False, wait=False)
        time.sleep(0.25)  # erst loslassen, dann wegziehen
        self.rest()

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
    assert arm.pick(250, -40) is False, "leer zugegriffen (Greifer ganz zu) muss als Fehlgriff zählen"
    arm.s.sent.clear()
    arm.s.grip_stop = 2.9  # Werkzeug zwischen den Backen
    assert arm.pick(250, -40) is True
    n = len(arm.s.sent)
    assert arm.pick(250, -40, at_bottom=lambda: False) is False  # Lage schlecht: nicht zugreifen, hoch
    assert not any(c["T"] == 106 and c["cmd"] == GRIP_CLOSED for c in arm.s.sent[n:]), arm.s.sent[n:]
    arm.s.sent = arm.s.sent[:n]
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
    # Schubsen: Greifer zu, unten in Schritten von start nach stop, nie unter den Tischschutz, danach hoch
    arm.s.sent.clear()
    arm.push((200.0, 0.0), (200.0, 35.0))
    moves = [(c["x"], c["y"], c["z"]) for c in arm.s.sent if c["T"] == 104]
    low = [m for m in moves if m[2] == Z_PUSH]
    assert low[0][:2] == (200, 0) and low[-1][:2] == (200, 35) and len(low) == 4, moves
    assert all(m[2] >= Z_FLOOR for m in moves) and moves[-1][2] == Z_ABOVE, moves
    assert [c["cmd"] for c in arm.s.sent if c["T"] == 106] == [GRIP_CLOSED]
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
