"""Ausdruck aus Stimme, Fahrzustand und kurzzeitigen Reaktionen bestimmen."""
import threading

FACE_TURN_AT = 0.25  # rad/s; kleine Lenkkorrekturen bleiben im Fahrgesicht
FACE_LOST_AFTER = 0.3  # s; kurze Lücken der Erkennung überspringen
FACE_STOP_TIME = 1.2  # s
FACE_SLEEP_AFTER = 45.0  # s ohne Bewegung, Befehl oder Gespräch
FACE_REACTION_TIMES = {  # s
    "happy": 1.8, "excited": 1.6, "curious": 3.0, "surprised": 0.7,
    "light_on": 1.8, "fistbump": 1.5, "worried": 2.0, "confused": 2.0, "disappointed": 2.6,
}

class FaceState:
    def _init_faces(self, clock):
        self._clock = clock
        self._face_lock = threading.Lock()
        self._mechanism_face = None  # nur im Hauptthread gesetzt
        self._reaction, self._reaction_until = None, 0.0
        self._happy_after_search = False
        self._stopped_until = 0.0
        self._awake_at = clock()
        self._listening = False
        self._speaking_until = 0.0

    @property
    def face(self):
        """Aktueller Animationsname für die Anzeige in der Hauptschleife."""
        with self._face_lock:
            now = self._clock()
            stopped = now < self._stopped_until
            reaction = self._reaction if now < self._reaction_until else None
            happy_after_search = self._happy_after_search and reaction == "happy"
            sleepy = now - self._awake_at >= FACE_SLEEP_AFTER
            listening = self._listening
            speaking = now < self._speaking_until

        if stopped:
            return "stopped"
        if self.state == "DIRECT":
            return self._motion_face
        if self.state == "FISTBUMP":
            return "fistbump"
        if self._mechanism_face:
            return self._mechanism_face
        if self.state == "FIND_PERSON":
            return "searching"
        if self.state == "DRIVE":
            if self.timer > FACE_LOST_AFTER:
                return "worried"
            if happy_after_search:
                return "happy"
            v, w = self.cmd
            if abs(w) >= FACE_TURN_AT or (v == 0 and w != 0):
                return "turn_left" if w > 0 else "turn_right"
            if v != 0:
                return "forward" if v > 0 else "reverse"
            return "stopped"
        if reaction:
            return reaction
        if speaking:
            return "speaking"
        if self.state == "HANDOVER" and self.robot.arm == "handover":
            return "holding"
        if listening:
            return "listening"
        return "sleepy" if sleepy and self.state == "IDLE" else "idle"

    def show_confusion(self):
        self._react("confused")

    def set_listening(self, active):
        with self._face_lock:
            if active != self._listening:
                now = self._clock()
                if (active and self.state == "IDLE" and self._mechanism_face is None
                        and now - self._awake_at >= FACE_SLEEP_AFTER):
                    self._happy_after_search = False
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

    def _react(self, face, *, after_search=False):
        with self._face_lock:
            now = self._clock()
            if after_search and self._stop_pending:
                return
            if face == "excited" and self._happy_after_search and now < self._reaction_until:
                return  # Direkt nach dem Wiederfinden kann Clanki bereits angekommen sein.
            self._happy_after_search = after_search
            self._reaction = face
            self._awake_at = now
            self._reaction_until = self._awake_at + FACE_REACTION_TIMES[face]

    def _clear_search_joy(self):
        with self._face_lock:
            if self._happy_after_search:
                self._happy_after_search = False
                self._reaction_until = 0.0

    def _keep_awake(self):
        with self._face_lock:
            self._awake_at = self._clock()

    def _show_stopped(self):
        with self._face_lock:
            self._awake_at = self._clock()
            self._stopped_until = self._awake_at + FACE_STOP_TIME
            self._happy_after_search = False
            self._reaction_until = 0.0
