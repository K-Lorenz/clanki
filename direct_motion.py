"""Begrenzte Fahr- und Drehaufträge für Clankis Regelkreis (m, rad, s)."""
import math
import queue
import threading


LINEAR_SPEED = 0.10  # Kalibrierknopf: langsame Direktfahrt in m/s
TURN_SPEED = 0.50    # Kalibrierknopf: langsame Drehung in rad/s
CLEARANCE = 0.40     # Kalibrierknopf: freie Roboterbreite und Mindestabstand in m


class DirectCommands:
    """Gemeinsame Bewegungsbefehle der Ablaufsteuerung, auch ohne Odometrie."""

    def _init_motion(self):
        self._drive_lock = threading.Lock()
        self._stop_pending = 0
        self._stop_generation = 0
        self._remaining = 0.0
        self._motion_face = None

    def turn(self, direction, degrees=90):
        if direction not in ("left", "right"):
            return "Drehrichtung muss left oder right sein."
        return self._request_motion("turn_" + direction, degrees, 360)

    def move(self, direction, distance_m=0.25):
        if direction not in ("forward", "backward"):
            return "Fahrtrichtung muss forward oder backward sein."
        return self._request_motion("forward" if direction == "forward" else "reverse", distance_m, 1)

    def _request_motion(self, face, value, limit):
        generation = self._stop_generation
        try:
            amount = float(value)
        except (ValueError, TypeError, OverflowError):
            amount = math.nan
        turning = face.startswith("turn_")
        if isinstance(value, bool) or not 0 < amount <= limit:
            return ("Der Drehwinkel muss größer als 0 und höchstens 360 Grad sein." if turning else
                    "Die Strecke muss größer als 0 und höchstens 1 Meter sein.")
        if reason := self._motion_blocked():
            return reason
        if not self.q.empty():
            return "Es wartet bereits ein Auftrag."
        if not self._queue_if_current(generation, "motion", (face, math.radians(amount) if turning else amount)):
            return "Fahrbefehl durch Stopp verworfen."
        return "Drehung angefragt." if turning else "Fahrt angefragt."

    def _motion_blocked(self):
        if not self.robot.drive_available:
            return "Keine Fahrbasis angeschlossen."
        if (self.state != "IDLE" or self.robot.busy() or self.robot.arm != "home"
                or self.robot.holding is not None or self.robot.v or self.robot.w):
            return "Ein Auftrag oder der Arm ist noch aktiv."
        if getattr(self.robot, "manual_grip", False):
            return "Der Greifer ist belegt."
        return None

    def _begin_motion(self, args):
        if reason := self._motion_blocked():
            self.say(reason)
            return
        self._motion_face, self._remaining = args
        speed = TURN_SPEED if self._motion_face.startswith("turn_") else LINEAR_SPEED
        self._motion_deadline = self._clock() + self._remaining / speed
        self._to("DIRECT")

    def _tick_motion(self, dt):
        if self._remaining <= 1e-8 or self._clock() >= self._motion_deadline:
            self._drive(0, 0)
            self._to("IDLE")
            self.say("Bewegung beendet.")
            return
        if dt <= 0:
            return
        turn = self._motion_face.startswith("turn_")
        sign = -1 if self._motion_face in ("turn_right", "reverse") else 1
        scan = self.robot.scan()
        sector = [(angle, distance) for angle, distance in scan
                  if turn or sign * math.cos(angle) > 0]
        def blocked(angle, distance):
            if not math.isfinite(distance) or distance <= 0:
                return True
            if turn:
                return distance <= CLEARANCE
            lateral = abs(distance * math.sin(angle))
            forward = sign * distance * math.cos(angle)
            return lateral < CLEARANCE and forward <= CLEARANCE + LINEAR_SPEED * dt

        if not sector or any(blocked(angle, distance) for angle, distance in sector):
            self._drive(0, 0)
            self._to("IDLE")
            self.say("Bewegung gestoppt. Der Weg ist nicht frei.")
            return
        if self._clock() >= self._motion_deadline:
            self._drive(0, 0)
            self._to("IDLE")
            self.say("Fahrzeit während der Abstandsprüfung abgelaufen.")
            return
        # Ohne Rad-Odometrie sind Weg und Winkel eine zeitgesteuerte Schätzung.
        step = min(self._remaining, (TURN_SPEED if turn else LINEAR_SPEED) * dt)
        velocity = sign * step / dt
        self._drive(0 if turn else velocity, velocity if turn else 0)
        self._remaining -= step

    def _queue_stop(self):
        with self._drive_lock:
            self._stop_generation += 1
            self._stop_pending += 1
            self.cmd = (0.0, 0.0)
            try:
                self.robot.drive(0, 0)
            finally:
                self.q.put(("stop", None))

    def _queue_if_current(self, generation, cmd, args):
        """Ein Auftrag, der vor dem letzten Stopp geprüft wurde, wird nicht nachgereicht."""
        with self._drive_lock:
            if generation != self._stop_generation or self._stop_pending:
                return False
            self.q.put((cmd, args))
            return True

    def _drain_commands(self):
        while True:
            try:
                cmd, args = self.q.get_nowait()
            except queue.Empty:
                return
            if cmd == "stop":
                self._handle(cmd, args)
                with self._drive_lock:
                    self._stop_pending -= 1
            elif not self._stop_pending:
                if self.state == "DIRECT":
                    self.say("Ein Fahrbefehl läuft. Erst stoppen.")
                elif cmd == "motion":
                    self._begin_motion(args)
                else:
                    self._handle(cmd, args)

    def _drive(self, v, w):
        # Ein Kamerazugriff kann im Regeltick laufen, während die Sprache bereits stoppt.
        with self._drive_lock:
            if self._stop_pending:
                v = w = 0.0
            self.robot.drive(v, w)
            self.cmd = (v, w)
