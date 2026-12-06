"""Der echte Roboter hinter dem Robot-Vertrag (robot.py).

Echt: LiDAR (lidar.py), Person = Richtung aus der Vorderkamera + Abstand aus dem LiDAR,
Werkzeuge aus der Tischkamera. Platzhalter bis die Hardware da ist: Fahrbasis, Tisch, Arm
(protokollieren nur und tun so, als bräuchten sie Zeit, damit die Ablaufsteuerung normal läuft).
"""
import collections
import json
import math
import os
import socket
import sys
import threading
import time
from typing import TYPE_CHECKING, NamedTuple

from robot import DETECTION_FPS_DEFAULT, FIST_OFFER_RANGE_MM, TOOLS, valid_scan
from runtime_settings import SettingsWriteError, VISION_MODES

if TYPE_CHECKING:
    from vision import PersonTrack, WhiteCapTracker


# Kalibrierknopf: welche Kamera wo steckt; pi0/pi1 = Flachbandkabel, 0/1/… = USB (/dev/videoN)
FRONT_CAM = os.environ.get("CLANKI_FRONT_CAM", "pi0")
TABLE_CAM = os.environ.get("CLANKI_TABLE_CAM", "pi1")
# Kalibrierknopf: waagerechtes Sichtfeld der Vorderkamera in Grad; 120°-Weitwinkel (diagonal) ≈ 110° waagerecht
FRONT_HFOV = float(os.environ.get("CLANKI_FRONT_HFOV", 110 if FRONT_CAM.startswith("pi") else 70))
CALIB_FRONT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_front.json")  # aus `calibrate`
FRONT_OFFSET = 0.0  # Grad; Verdrehung Kamera gegen LiDAR (links positiv), kommt aus calib_front.json
PERSON_STALE = 0.8   # s seit der Aufnahme, unabhängig vom eingestellten Erkennungstakt
# Ganz nah sieht die Kamera nur noch Bauch/Beine und erkennt keine Person mehr: dann mit dem LiDAR weiterverfolgen
TRACK_FROM = 1.5     # m: nur so nah übernimmt der LiDAR
TRACK_STEP = 0.4     # m: so weit darf die Person zwischen zwei Abfragen springen
TRACK_WIN = math.radians(25)  # Suchfenster um die letzte Richtung
TRACK_MAX = 30.0     # s ohne Kamera, dann zählt es nicht mehr (sonst hält er irgendwann einen Stuhl für dich)
FUSE_WIDTH = math.radians(10)  # Kalibrierknopf: LiDAR-Sektor um die Kamera-Richtung, aus dem der Abstand kommt


def fuse(bearing, cam_dist, scan, width=FUSE_WIDTH, ratio=2.0, cut=False):
    """Abstand zur Person: LiDAR in Kamera-Richtung (genau), aber nur Echos, die grob zur Kameraschätzung
    passen (Faktor ratio). Sonst stand etwas zwischen Roboter und Person -> grobe Kameraschätzung.
    cut: Person oben/unten abgeschnitten (nah) -> Kameraschätzung ist nur Obergrenze, näher ist immer plausibel."""
    lo = 0.0 if cut else cam_dist / ratio
    near = [d for a, d in scan if abs(math.remainder(a - bearing, 2 * math.pi)) <= width / 2
            and lo <= d <= cam_dist * ratio]
    return min(near) if near else cam_dist


def track(last, scan):
    """Kamera hat die Person verloren: nächstes LiDAR-Echo nahe der letzten Position, oder None."""
    if not last or last[1] > TRACK_FROM:
        return None
    b0, d0 = last
    near = [(a, d) for a, d in scan if d > 0 and abs(math.remainder(a - b0, 2 * math.pi)) <= TRACK_WIN / 2
            and abs(d - d0) <= TRACK_STEP]
    return min(near, key=lambda p: abs(p[1] - d0) + 0.3 * abs(math.remainder(p[0] - b0, 2 * math.pi))) if near else None


def lidar_hand(points, bearing, win=None):
    """LiDAR-Punkte [(winkel, m)] um bearing -> (winkel, abstand) des nächsten Punkts + Abstand des Körpers
    (Median der Punkte bis 0,8 m hinter dem nächsten), oder None."""
    win = HAND_LIDAR_WIN if win is None else win
    near = [(a, d) for a, d in points if abs(math.remainder(a - bearing, 2 * math.pi)) <= win and d >= 0.2]
    if not near:
        return None
    a, d = min(near, key=lambda q: q[1])
    body = sorted(q[1] for q in near if q[1] <= d + 0.8)
    return a, d, body[len(body) // 2]


def load_front_calib():
    """calib_front.json (Sichtfeld, Verdrehung, Abstandsfaktor) übernehmen, falls vorhanden."""
    global FRONT_HFOV, FRONT_OFFSET
    import json
    import vision
    if os.path.exists(CALIB_FRONT):
        c = json.load(open(CALIB_FRONT))
        FRONT_HFOV, FRONT_OFFSET, vision.PERSON_K = c["hfov"], c["offset"], c["person_k"]
        log(f"Kalibrierung geladen: Sichtfeld {FRONT_HFOV:.0f}°, Verdrehung {FRONT_OFFSET:+.1f}°, "
            f"Abstandsfaktor {vision.PERSON_K:.2f}")


# Übergabe an die Hand (Vorderkamera, Pose-Modell). Kalibrierknöpfe – an der echten Montage nachmessen:
# Die Vorderkamera sitzt 33 cm vor der Armbasis. Sie blickt zur Übergabeseite hinter dem Arm.
from roarm import BASIS_NULL_GRAD, aufbau  # noqa: E402  Basis-Nullpunkt gedreht (06.12.)
CAM_IN_ARM = (*aufbau(0.33, 0.0), 0.61 - 0.114)  # m: Vorderkamera; Aufbau: 33 cm vor dem Arm Richtung Tisch, z hoch
CAM_YAW = 180.0 - BASIS_NULL_GRAD  # Grad: Blickrichtung der Kamera im Arm-System; Aufbau: zum Arm zurück (180°)
HAND_AHEAD = 0.30   # m: so weit hält man die Hand vor den Körper (LiDAR misst den Körper); 05.12.: 0.25 lag zu weit weg
REACH = (0.15, 0.40)  # m: waagerechte Reichweite mit Werkzeug; zur Hand darf er ganz ausfahren, nur beim Drehen nicht
HAND_Z = (0.00, 0.30)  # m: Höhe über der Arm-Basis, in der übergeben wird
HAND_WAIT = 3.0     # s auf eine Hand warten, sonst Standard-Übergabepose
HAND_ABOVE = 0.05   # m: Werkzeug so weit über der Handfläche halten (fällt beim Loslassen hinein)
HAND_FOLLOW_MM = 50.0   # Kalibrierknopf: Werkzeug so nah an der Hand -> Arm bleibt stehen (Konrad 06.12.)
HAND_VOLL_MM = 120.0    # Kalibrierknopf: ab so viel Abstand fährt der Arm die ganze Abweichung nach, darunter anteilig
HAND_AT_MM = 30.0   # so nah dran zählt als "an der Hand": die erste Fahrt geht immer ganz hin
HAND_NAEHER = 0.05  # Kalibrierknopf: m; so viel näher (LiDAR) muss eine Hand sein, damit sie als die nähere gilt
HAND_SMOOTH = 0.6   # Anteil der neuen Messung beim Glätten der Handposition (kleiner = ruhiger, träger)
HAND_STALE = 0.8    # s; ältere Hand-Sichtung zählt nicht
HAND_LIDAR_WIN = math.radians(12)  # ± um die Richtung der Hand (Kamera) bzw. Person: dort sucht der LiDAR
HAND_LIDAR_AHEAD = 0.10  # m: so weit vor dem Körper zählt der nächste LiDAR-Punkt als hingehaltene Hand
LIDAR_Z = CAM_IN_ARM[2] + 0.10  # m: Höhe der LiDAR-Ebene über der Arm-Basis (10 cm über der Kamera, Konrad 05.12.)
# ponytail: LiDAR waagerecht an der Stelle der Vorderkamera angenommen; sonst eigene Position eintragen
GRIP_CHECK = 0.5    # s: so oft prüfen, ob der Greifer das Werkzeug noch hält
GRASPLOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grasplog")  # Greiftests: Bilder + Daten
SLAM_HZ = 4.0       # Karten-Updates je Sekunde (jeder Scan = ~10/s fraß ein Viertel der CPU)
DRIVE_V_MAX = 0.3   # m/s: Höchsttempo der echten Fahrbasis (Ablaufsteuerung plant mit bis zu 0,8)
DRIVE_W_MAX = 1.0   # rad/s
BILD_RUHIG = 2.0     # Kalibrierknopf: mittlere Graustufen-Änderung zwischen zwei Bildern, ab der der Tisch als ruhig gilt
BILD_RUHIG_MAX = 3.0  # s höchstens auf ein ruhiges Bild warten


def ruhiges_bild(grab):
    """Neuestes Tischbild, sobald sich nichts mehr bewegt (Arm fährt aus dem Bild, geschobenes Werkzeug rutscht nach):
    zwei Bilder im Abstand von 0,25 s, die sich kaum unterscheiden. Spätestens nach BILD_RUHIG_MAX das neueste."""
    import cv2
    klein = lambda f: cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (160, 90), interpolation=cv2.INTER_AREA)
    ende = time.monotonic() + BILD_RUHIG_MAX
    frame = grab()
    while time.monotonic() < ende:
        time.sleep(0.25)
        neu = grab()
        if float(cv2.absdiff(klein(frame), klein(neu)).mean()) < BILD_RUHIG:
            return neu
        frame = neu
    return frame


def load_table_height():
    """Tiefste Stelle der eingemessenen Tischfläche (greifen.py) als Untergrenze an den Arm-Treiber geben."""
    import greifen
    import roarm
    e = greifen.Einmessung.laden()
    roarm.SPERRZONEN = [greifen.sperrzone(z) for z in e.sperrzonen if len(z) >= 3]
    if e.fertig:
        roarm.set_table_height(e.tiefster_tisch())
        log(f"Tisch eingemessen ({len(e.punkte)} Punkte): nie tiefer als {roarm.Z_FLOOR:.0f} mm")
    return e


def log(text):
    print(f"[robot] {text}", file=sys.stderr, flush=True)


class FollowSelection(NamedTuple):
    appearance: str | None
    since: float
    cap: "WhiteCapTracker | None"
    track: "PersonTrack | None"
    lock_target: bool


class FollowFrame(NamedTuple):
    selection: FollowSelection
    stamp: float
    target: tuple[float, float] | None
    ambiguous: bool
    image_offset: float | None


class RealRobot:
    def __init__(self, lidar=None, *, preferences=None):
        from lidar import Lidar
        import greifen
        load_front_calib()
        self.greifen = greifen.Einmessung.laden()
        self.calibrating = False  # Seite /greifen bewegt gerade den Arm (Greiftest, geführter Griff)
        self.arm_error = None
        self.arm_block_reason = None
        self.arm_park_notice = None
        self.lidar = lidar or Lidar()
        self.arm_dev = self.base = None
        if not lidar:
            try:
                import base
                if base.find_port():
                    self.base = base.Base()
                    log(f"Fahrbasis an {self.base.port}")
            except Exception as e:
                log(f"Fahrbasis: {e}")
            try:
                import roarm
                # Servo-Bus nicht antasten: die Armsuche öffnet jeden Port mit 115200 Baud
                self.arm_dev = roarm.find_port(exclude=[self.lidar.port] + ([self.base.port] if self.base else []))
            except Exception as e:
                log(f"RoArm-Suche: {e}")
            log(f"RoArm an {self.arm_dev.s.port}" if self.arm_dev else "Kein RoArm gefunden, Arm bleibt Platzhalter")
            self.greifen = load_table_height()
        self.arm, self.holding = "home", None
        self.v = self.w = 0.0
        self._busy_until = 0.0
        self._arm_jobs = 0
        self._person, self._person_stamp = None, 0.0
        self._follow_mode = FollowSelection(None, 0.0, None, None, False)
        self._follow_frame = None
        self._track = None  # (winkel, distanz) zuletzt, für die LiDAR-Verfolgung aus der Nähe
        self._hand = None  # ((x, y) Pixel, (h, w) Bild, zeitpunkt) der ausgestreckten Hand (Vorderkamera)
        self._gesture_hand = None  # nur die Hand aus dem letzten verarbeiteten Bild
        self.manual_grip = False
        self._fist_pose = None
        self.front_person = None  # Erkennung der Hauptperson (nächste per LiDAR), für die Anzeige
        self._arm_lock = threading.Lock()
        self._handover_lock = threading.Lock()
        self._handover_motion = None
        self._handover_release = None
        self._front = self._table = self._table_raw = self._table_view = None
        self._table_stamp = 0.0
        self._table_lock = threading.Lock()
        self._detect_lock = threading.Lock()
        self.table_frame = None
        self.table_watchers = 0  # offene MJPEG-Verbindungen der Tischansicht
        self.front_view = None
        self.table_dets = []
        self._tools_cache = None  # (zeitpunkt, ergebnis) der letzten Erkennung
        self._preferences = preferences
        self._vision_settings_lock = threading.Lock()
        self.detection_fps = DETECTION_FPS_DEFAULT if preferences is None else preferences.follow["detection_fps"]
        self.vision_mode = "auto" if preferences is None else preferences.vision_mode
        self.vision_brain = None
        self.front_calibrating = False
        self.front_active = self.table_active = False
        self._vision_generation = 0
        self._front_seen_at = 0.0
        self._vision_lock = threading.Lock()
        threading.Thread(target=self._watch_front, daemon=True).start()
        from slam import Slam
        self.slam = Slam()
        self._goal = None  # (x, y, zeitpunkt) in der Karte, von route()
        threading.Thread(target=self._map, daemon=True).start()
        self.dropped = False  # Greifer ging leer zu, während er etwas halten sollte (Ablaufsteuerung reagiert)
        threading.Thread(target=self._watch_grip, daemon=True).start()
        if self.arm_dev:  # Erst nach der Initialisierung und nur bei freiem Arm parken.
            def initial_rest():
                with greifen.LOCK:
                    if (not getattr(getattr(self, "vision_brain", None), "_restarting", False)
                            and self.arm == "home" and not self.busy() and not self.manual_grip
                            and not self._arm_lock.locked()):
                        self._arm_job(self._initial_park, 0)
            threading.Timer(0.5, initial_rest).start()

    def _initial_park(self, arm):
        from roarm import MotionDenied
        try:
            arm.park_at_startup()
        except (MotionDenied, OSError) as exc:
            raise RuntimeError(f"Parken beim Start abgebrochen. {exc}") from exc

    # --- Wahrnehmung (echt) ---
    def _front_needed(self):
        from brain import VISION_MISSIONS
        if self.vision_mode != "auto":
            return self.vision_mode == "on"
        brain = self.vision_brain
        if time.monotonic() < getattr(self, "hand_einmessen_bis", 0.0):
            return True  # Seite Greifen: Hand einmessen
        return self.front_calibrating or (brain is not None and (
            (brain.state in VISION_MISSIONS and brain.state != "ALIGN")
            or (brain.state == "RELEASE" and brain.goal == "bring")))

    def front_ready(self):
        return time.monotonic() - self._front_seen_at <= PERSON_STALE

    def _clear_front_recognition(self):
        self._person = self._track = self._hand = self._gesture_hand = self._follow_frame = self.front_person = None
        self._person_stamp = self._front_seen_at = 0.0

    def set_vision_mode(self, mode):
        preferences = getattr(self, "_preferences", None)
        if preferences is None:
            self._apply_vision_mode(mode)
            return
        # Der Moduswechsel stoppt ggf. sofort. Erst danach außerhalb der Aktor-Locks speichern.
        with self._vision_settings_lock:
            self._apply_vision_mode(mode)
            try:
                preferences.save_vision_mode(mode)
            except SettingsWriteError as exc:
                raise SettingsWriteError("Die Bildanalyse wurde umgestellt, konnte aber nicht gespeichert werden.") from exc

    def _apply_vision_mode(self, mode):
        import greifen
        if mode not in VISION_MODES:
            raise ValueError("Unbekannter Modus für die Bilderkennung.")
        with greifen.LOCK, self._vision_lock:
            if mode == self.vision_mode:
                return
            brain = self.vision_brain
            reset = mode == "off" or self.vision_mode == "off"
            if mode == "off":
                if brain and brain.state in ("PICK", "HANDOVER", "WAIT_RECIPIENT", "RELEASE", "FISTBUMP"):
                    raise RuntimeError(f"Der Armablauf {brain.state} benötigt noch die Bilderkennung.")
                self._cancel_handover()
                self.vision_mode = mode
            else:
                self.vision_mode = mode
            if not reset:
                return
            self._vision_generation += 1
            self.set_follow_appearance(None)
            self._clear_front_recognition()
            if self.front_view is not None:
                self.front_view = (self.front_view[0], [], None)
            self.table_dets, self.table_frame, self._tools_cache = [], None, None
            self._table_stamp = 0.0
            self.front_active = False
        if mode == "off" and brain is not None and brain.state in ("FIND_PERSON", "DRIVE", "FOLLOW", "FIST_WAIT"):
            brain.stop()  # Kameragesteuerte Fahrt beim Ausschalten sofort beenden.

    def vision_status(self):
        return {"mode": self.vision_mode, "front_active": self.front_active, "table_active": self.table_active}

    def scan(self):
        return self.lidar.scan()

    def measured_scan(self):
        return self.lidar.scan(measured=True)

    def set_follow_appearance(self, appearance, *, lock_target=False):
        from vision import PersonTrack, WhiteCapTracker
        cap = WhiteCapTracker() if appearance == "white_cap" else None
        track = PersonTrack() if lock_target or appearance == "person" else None
        # Zwischen Widerruf und Empfängerwechsel darf kein neuer Auftrag für die alte Generation starten.
        with self._handover_lock:
            if self._handover_motion is not None:
                self._handover_motion.cancel()
                self._handover_motion = None
            self._handover_release = None
            self._follow_mode = FollowSelection(appearance, time.monotonic(), cap, track, lock_target)
            self._follow_frame = self._person = self._track = self._hand = None

    def _current_follow_frame(self):
        frame = self._follow_frame
        if frame and frame.selection is self._follow_mode and time.monotonic() - frame.stamp <= PERSON_STALE:
            return frame
        return None

    def follow_person(self):
        """Nur die aktuelle, eindeutige Sichtung seit Beginn dieses Folgeauftrags."""
        frame = self._current_follow_frame()
        return frame.target if frame else None

    def has_locked_recipient(self):
        """Bestehende Zuordnung, unabhängig von der aktuellen Sichtung und den Fahrfreigaben."""
        mode = self._follow_mode
        return bool(mode.lock_target and mode.track.position is not None and not mode.track.ambiguous)

    def follow_search_ready(self):
        """Nur ein frisches Bild ohne Treffer gibt die Suche frei; bei mehreren Treffern warten."""
        frame = self._current_follow_frame()
        return frame is not None and frame.target is None and not frame.ambiguous

    def follow_ambiguous(self):
        frame = self._current_follow_frame()
        return frame is not None and frame.ambiguous

    def follow_image_offset(self):
        frame = self._current_follow_frame()
        return frame.image_offset if frame else None

    def person(self):
        if getattr(self, "vision_mode", "auto") == "off":
            return None
        if self._follow_mode.appearance is not None:
            return self.follow_person()
        age = time.monotonic() - self._person_stamp
        person = self._person
        if person is not None and age <= PERSON_STALE:
            bearing, cam_dist, cut = person
            bearing += math.radians(FRONT_OFFSET)
            self._track = (bearing, fuse(bearing, cam_dist, self.scan(), cut=cut))
            return self._track
        self._track = track(self._track, self.scan()) if age <= TRACK_MAX else None
        return self._track

    def tools(self, max_age=0):
        """Tischkamera auf Anfrage (~1–2 s auf dem Pi): name -> (x, y) in Arm-Koordinaten.
        max_age > 0: ein höchstens so altes Ergebnis wiederverwenden (fürs Gespräch; Greifen will frisch)."""
        with self._detect_lock:  # Bild, Entzerrung, H und Cache gehören zu derselben Einmessung.
            if self.vision_mode == "off":
                return {}
            generation = self._vision_generation
            if max_age and self._tools_cache and time.monotonic() - self._tools_cache[0] < max_age:
                return dict(self._tools_cache[1])
            found = self._detect_tools()
            with self._vision_lock:
                if generation != self._vision_generation:
                    return {}
                self._tools_cache = (time.monotonic(), found)
            return dict(found)

    def _observe_table(self):
        """Aufrufer hält _detect_lock von der entzerrten Aufnahme bis zur Auswertung."""
        with self._vision_lock:
            if self.vision_mode == "off":
                return None
            generation = self._vision_generation
            self.table_active = True
        try:
            v, grab = self.table_source()
            frame = ruhiges_bild(grab)
            if generation != self._vision_generation:
                return None
            p = self.arm_dev.pos if self.arm_dev else None
            v.arm_xy = (p[0] / 1000, p[1] / 1000) if p and self.arm != "home" and math.hypot(*p[:2]) > 80 else None
            all_dets = v.detect(frame)
            with self._vision_lock:
                if generation != self._vision_generation:
                    return None
                self.table_dets, self.table_frame = all_dets, frame
                self._table_stamp = time.monotonic()
            dets = [d for d in all_dets if d["name"] in TOOLS]
            return v, frame, dets
        except (Exception, SystemExit) as e:
            log(f"Tischkamera: {e}")
            return None
        finally:
            self.table_active = False

    def _detect_tools(self):
        observation = self._observe_table()
        if observation is None:
            return {}
        return self._positions(*observation)

    @staticmethod
    def _positions(v, frame, dets):
        if v.H is not None:
            return v.tools(dets)
        # ponytail: Platzhalter-Abbildung ohne calib.json, bis die Tischmarken eingemessen sind
        h, w = frame.shape[:2]
        return {d["name"]: (0.12 + 0.23 * (1 - d["center"][1] / h), 0.15 - 0.3 * d["center"][0] / w) for d in dets}

    def table_camera(self):
        with self._table_lock:
            if self._table_raw is None:
                import vision
                self._table_raw = vision.open_source(["--cam", TABLE_CAM])
            return self._table_raw

    def table_source(self):
        """Tischmodell erst beim ersten Erkennungsauftrag laden."""
        grab = self.table_camera()
        with self._table_lock:
            if self._table is None:
                import vision
                self._table = (vision.Vision(("table",)), grab)
            return self._table

    def table_raw_frame(self):
        return self.table_camera()()

    table_view_frame = table_raw_frame

    def reload_greifen(self):
        """Nach dem Speichern der Einmessung: Arm-Untergrenze, Kamera-Abbildung und Erkennungen neu."""
        with self._detect_lock, self._table_lock:
            self.greifen = load_table_height()
            if self._table is not None:
                self._table[0].reload_calib()
            self.table_dets, self.table_frame, self._tools_cache = [], None, None

    def _map(self):
        """Jeden neuen LiDAR-Scan in die Karte: Selbstortung (slam.py)."""
        last = -1
        while True:
            if self.lidar.count != last:
                last = self.lidar.count
                try:
                    slam = self.slam  # /map/reset kann die Karte zwischendurch austauschen
                    slam.update(list(self.lidar.points), person=self.person())  # Person ist keine Wand
                    if self._goal and time.monotonic() - self._goal[2] < 1.0:
                        slam.plan(self._goal[:2])
                    else:
                        slam.route = []
                except Exception as e:
                    log(f"Karte: {e}")
                time.sleep(1 / SLAM_HZ)  # ponytail: feste Rate; mit Fahrbasis ggf. höher, solange er fährt
            time.sleep(0.02)

    def _watch_grip(self):
        """Solange der Arm etwas hält: Greiferwinkel prüfen. Ganz zu = Werkzeug ist weg (rausgefallen oder
        genommen) -> dropped. Nur wenn gerade keine Armbewegung läuft (Lock frei; die Firmware antwortet während
        einer Fahrt nicht)."""
        while True:
            time.sleep(GRIP_CHECK)
            self._poll_grip()

    def _poll_grip(self):
        import greifen
        import roarm
        # Speichern wartet auf eine kurze reine Rückfrage. Sie ist keine Armbewegung.
        with greifen.LOCK:
            if self.arm not in ("holding", "handover") or not self.arm_dev or self.dropped:
                return
            if not self._arm_lock.acquire(blocking=False):
                return
            try:
                m = self.arm_dev.feedback()
            except Exception:
                m = None
            finally:
                self._arm_lock.release()
            if m and m.get("t") is not None and m["t"] >= roarm.EMPTY_T and self.arm in ("holding", "handover"):
                log(f"Greifer leer (t={m['t']:.2f}): Werkzeug weg")
                self.dropped = True

    def pose(self):
        """(x, y, theta) in der Karte; Start = (0, 0, 0)."""
        return self.slam.pose

    def route(self, bearing, dist):
        """Ziel (winkel, distanz) im Roboter -> Richtung entlang des Wegs auf der Karte (A* in slam.py).
        Geplant wird im Karten-Thread; solange noch kein Weg da ist: direkt aufs Ziel."""
        x, y, th = self.slam.pose
        self._goal = (x + dist * math.cos(th + bearing), y + dist * math.sin(th + bearing), time.monotonic())
        h = self.slam.heading()
        return bearing if h is None else h

    def _watch_front(self):
        import vision
        vision.CAM_HFOV = math.radians(FRONT_HFOV)
        grab = model = None
        last_start = last_stamp = -math.inf
        retry_model_at = 0.0
        while True:
            # Start-zu-Start, auch wenn Inferenz oder Aufnahme länger als eine Periode dauert.
            remaining = 1 / self.detection_fps - (time.monotonic() - last_start)
            if remaining > 1e-6:
                time.sleep(remaining)
                continue  # bei live geändertem Regler die Frist neu berechnen
            try:
                if grab is None:
                    grab = vision.open_source(["--cam", FRONT_CAM], timestamped=True,
                                              frame_rate=lambda: self.detection_fps, max_age=PERSON_STALE)
                frame, stamp = grab()
            except (Exception, SystemExit) as exc:
                with self._vision_lock:
                    self.front_active = False
                    self.front_view = None
                    self._clear_front_recognition()
                log(f"Vorderkamera nicht verfügbar: {exc}")
                time.sleep(1)
                continue
            now = time.monotonic()
            if 1 / self.detection_fps - (now - last_start) > 1e-6:
                continue  # Rate während einer blockierenden Aufnahme gesenkt: nächste Frist abwarten
            last_start = now
            if frame is None or not 0 <= last_start - stamp <= PERSON_STALE or stamp <= last_stamp:
                continue
            last_stamp = stamp
            with self._vision_lock:
                generation = self._vision_generation
                if not self._front_needed() or now < retry_model_at:
                    self.front_active = False
                    self._clear_front_recognition()
                    self.front_view = (frame, [], None)
                    continue
                self.front_active = True
            try:
                if model is None:
                    model = vision.Vision(("front",))
                if generation != self._vision_generation:
                    continue
                confidence = vision.CAP_PERSON_CONF if self._follow_mode.appearance == "white_cap" else vision.PERSON_CONF
                detections = model.detect(frame, person_conf=confidence)
            except (Exception, SystemExit) as exc:
                with self._vision_lock:
                    self.front_active = False
                    self.front_view = (frame, [], None)
                    self._clear_front_recognition()
                log(f"Personenerkennung ausgefallen, neuer Versuch: {exc}")
                model = None
                retry_model_at = time.monotonic() + 1.0
                continue
            with self._vision_lock:
                if generation == self._vision_generation and self._front_needed():
                    if time.monotonic() - stamp <= PERSON_STALE:
                        self._update_front(frame, detections, model, stamp)
                        self._front_seen_at = stamp
                    else:
                        self.front_view = (frame, [], None)

    def _update_front(self, frame, dets, v, stamp):
        import vision
        mode = self._follow_mode
        if stamp < mode.since:  # Auftrag gewechselt, während die Kamera noch am alten Bild gearbeitet hat
            return
        scan = self.scan()
        if mode.appearance and not valid_scan(scan):
            self._follow_frame = self.front_person = self._hand = self._gesture_hand = None
            self.front_view = (frame, dets, v)
            if mode.track:
                mode.track.missing = True
            return
        if mode.appearance is None:
            chosen = vision.choose_person(dets, frame.shape, lambda q: fuse(
                q[0] + math.radians(FRONT_OFFSET), q[1], scan, cut=q[2]))
            if chosen:
                self._person, self._person_stamp = chosen[1], stamp
        else:
            if mode.cap is not None:
                detection, ambiguous = mode.cap.choose(frame, dets, stamp)
            else:
                from follow_appearance import matches_appearance
                matches = [d for d in dets if d["name"] == "person" and
                           (mode.appearance == "person" or matches_appearance(frame, d, mode.appearance))]
                detection, ambiguous = vision.distinct_person(matches)
            chosen = (detection, vision.person_of(detection, frame.shape)) if detection is not None else None
            target = None
            if chosen:
                bearing, cam_dist, cut = chosen[1]
                bearing += math.radians(FRONT_OFFSET)
                target = bearing, fuse(bearing, cam_dist, scan, cut=cut)
                if mode.track and not mode.track.accepts(frame, detection, target, self.pose(), stamp):
                    ambiguous = True
            if mode.track and (not chosen or ambiguous):
                mode.track.missing = True
            if mode.lock_target:
                # Auch ein einzelnes mehrdeutiges Kamerabild zwischen zwei Regeltakten beendet die Zuordnung.
                mode.track.ambiguous |= ambiguous
                ambiguous = mode.track.ambiguous
            if ambiguous:
                chosen = target = None
            offset = vision.head_image_offset(detection, frame.shape[1]) if chosen else None
            self._follow_frame = FollowFrame(mode, stamp, target, ambiguous, offset)
        self.front_person = chosen[0] if chosen else None
        dets = [d for d in dets if d["name"] != "person" or d is self.front_person]
        self.front_view = (frame, dets, v)
        gefunden = vision.main_hand(dets, self.front_person, getattr(self, "_hand_seite", None))
        hd, self._hand_seite = gefunden if gefunden else (None, getattr(self, "_hand_seite", None))
        if hd and (naechste := self._naechste_hand(frame.shape[:2])) is not None:
            hd, self._hand_seite = naechste  # die Hand, die Clanki am nächsten ist, ist die aktive (Konrad 06.12.)
        self._gesture_hand = (hd, frame.shape[:2], stamp) if hd else None
        if hd:
            self._hand = (hd, frame.shape[:2], stamp)
        elif mode.lock_target:
            self._hand = None

    # --- Aktoren ---
    @property
    def drive_available(self) -> bool:
        return self.base is not None

    def vision_drive(self, v, w):
        """Befehle der Ablaufsteuerung mit dem Moduswechsel synchronisieren."""
        with self._vision_lock:
            if self.vision_mode == "off":
                v, w = 0, 0
            self.drive(v, w)
        return v, w

    def drive(self, v, w):
        with DRIVE_CAL_LOCK:
            if self.arm == "fistbump" or self.calibrating or (self.arm_dev is not None and self.arm_dev.loose):
                v, w = 0.0, 0.0
            v = max(-DRIVE_V_MAX, min(DRIVE_V_MAX, v))
            w = max(-DRIVE_W_MAX, min(DRIVE_W_MAX, w))
            if (round(v, 2), round(w, 2)) != (round(self.v, 2), round(self.w, 2)):
                log(f"fahren v={v:.2f} m/s w={w:.2f} rad/s")
            self.v, self.w = v, w
            if self.base:
                self.base.drive(v, w)

    def arm_pick(self, name, x, y):
        """Werkzeug am Greifpunkt (x, y) m greifen (Ziel mit Versatz und Höhe aus greifen.py), danach mit dem
        Werkzeug zur Hand bzw. in die Übergabepose. Ob er hält, sagt danach pick_ok()."""
        if self.arm != "home" or self.holding is not None or self.busy() or self._arm_lock.locked():
            return False
        if self.arm_dev and not self.greifen.fertig:
            log("Greifen: Tisch noch nicht eingemessen (Seite Greifen)")
            return False
        target = self.greifen.ziel(x * 1000, y * 1000, self.werkzeug_winkel(name)) if self.greifen.fertig else None
        self.holding, self.arm, self._grip_ok = name, "holding", False
        motion = self._begin_handover()
        log(f"Arm greift {name} bei ({x:.3f}, {y:.3f}) m" + (
            f" -> x {target[0]:.0f}, y {target[1]:.0f}, z {target[2]:.0f} mm" if target else ""))

        def job(a):
            if motion.stopped.is_set():
                self.holding, self.arm = None, "home"
                return
            self._grip_ok = a.pick(*target)
            log(f"Greifer hält etwas: {'ja' if self._grip_ok else 'nein'}")
        self._pick_target = target
        self._arm_job(job, 2.5)
        return True

    def arm_place(self):
        """Gehaltenes Werkzeug dort ablegen, wo es gegriffen wurde; Arm in Ruhepose. False: nichts zu tun."""
        target = getattr(self, "_pick_target", None)
        if self.holding is None or self.arm not in ("holding", "handover") or (self.arm_dev and target is None):
            return False
        self._cancel_handover()  # Handfolger anhalten
        self.arm = "holding"
        log(f"Lege {self.holding} zurück")

        def job(a):
            a.place(*target)
            a.rest()
            self.holding, self.arm = None, "home"
        if not self.arm_dev:
            self.holding, self.arm = None, "home"
        self._arm_job(job, 2.0)
        return True

    def grasp_problem(self, name):
        """Kann der Greifer das Werkzeug so packen, wie es zuletzt erkannt wurde?
        -> None, "zone" (Greifpunkt in einer Sperrzone), "skew" (zu schräg) oder "wide" (zu breit)."""
        import greifen
        import vision
        with self._detect_lock:
            dets = [d for d in self.table_dets if d["name"] == name]
            if not dets or not self._table or self._table[0].H is None:
                return None
            d = max(dets, key=lambda d: d["conf"])
            x, y = vision.to_table(self._table[0].H, d["center"])
            import roarm
            z = self.greifen.tisch_z(x * 1000, y * 1000) if self.greifen.fertig else -1e6
            if roarm.SPERRZONEN and greifen.gesperrt(roarm.SPERRZONEN, (x * 1000, y * 1000, z)) is not None:
                return "zone"
            return vision.grasp_check(self._table[0].H, d["poly"], d["center"], d["angle"])

    def _werkzeuglage(self, name):
        """Zuletzt erkannte Lage: (greifpunkt (x, y) mm, achse rad, enden (min, max) mm entlang der Achse) oder None."""
        import cv2
        import numpy as np
        import vision
        dets = [d for d in self.table_dets if d["name"] == name]
        if not dets or not self._table or self._table[0].H is None:
            return None
        H, d = self._table[0].H, max(dets, key=lambda d: d["conf"])
        g = np.array(vision.to_table(H, d["center"])) * 1000
        cx, cy = d["center"]
        q = np.array(vision.to_table(H, (cx + 10 * math.cos(d["angle"]), cy + 10 * math.sin(d["angle"])))) * 1000
        achse = math.atan2(*(q - g)[::-1])
        pts = cv2.perspectiveTransform(np.float32(d["poly"]).reshape(-1, 1, 2), H).reshape(-1, 2) * 1000
        t = (pts - g) @ np.array([math.cos(achse), math.sin(achse)])
        return tuple(g), achse, (float(t.min()), float(t.max()))

    def werkzeug_winkel(self, name):
        """Schräglage mit Vorzeichen (greifen.winkel_grad) der zuletzt erkannten Lage oder None."""
        import greifen
        lage = self._werkzeuglage(name)
        return None if lage is None else greifen.winkel_grad(*lage[0], lage[1])

    def skew_deg(self, name):
        """Winkel zwischen Werkzeugachse am Greifpunkt und Armrichtung (0..90°) oder None."""
        import greifen
        lage = self._werkzeuglage(name)
        return None if lage is None else greifen.schraeg_deg(*lage[0], lage[1])

    def arm_push(self, name):
        """Zu schräg liegendes Werkzeug mit geschlossenem Greifer am fernen Ende Richtung Armrichtung drehen.
        Danach Ruhepose (Kamera frei); die Ablaufsteuerung erkennt neu und prüft. False: nichts geplant."""
        import greifen
        lage = self._werkzeuglage(name)
        plan = greifen.stoss_plan(*lage) if lage and self.greifen.fertig else None
        if plan is None or self.arm != "home" or self.busy() or self._arm_lock.locked():
            return False
        start, ende, drehung = plan
        log(f"Drehe {name} um {drehung:+.0f}°: schiebe von x {start[0]:.0f} / y {start[1]:.0f} nach "
            f"x {ende[0]:.0f} / y {ende[1]:.0f} mm")

        self._arm_job(lambda a: self._stoss(a, plan), 2.0)
        return True

    def _stoss(self, a, plan):
        """Den Stoß aus greifen.stoss_plan fahren: Greifer zu, neben dem Werkzeug absenken, quer schieben, hoch,
        Greifer auf, Ruhepose (Kamera frei zum Nachprüfen)."""
        import greifen
        import roarm
        start, ende, _ = plan
        s = self.greifen.befehl(*start, greifen.STOSS_HOEHE)
        e = self.greifen.befehl(*ende, greifen.STOSS_HOEHE)
        a.grip(True)
        a.move(s[0], s[1], s[2] + 60, spd=roarm.SPEED_APPROACH)
        sx, sy = a.move_genau(s[0], s[1], s[2] + roarm.VORHALT, spd=roarm.SPEED_DOWN)  # wie beim Greifen
        a.move(sx, sy, s[2], spd=roarm.SPEED_DOWN)
        dx, dy = sx - s[0], sy - s[1]
        a.move(e[0] + dx, e[1] + dy, e[2], spd=roarm.SPEED_PUSH)
        a.move(e[0] + dx, e[1] + dy, e[2] + 60, spd=roarm.SPEED_DOWN)
        a.grip(False)
        a.rest()

    def pick_ok(self):
        """Hat das Greifen geklappt? Greifer nicht ganz zu (roarm.holding). Ohne echten Arm: ja."""
        return True if not self.arm_dev else self._grip_ok

    def _naechste_hand(self, shape):
        """Beide Hände der Hauptperson sichtbar und der LiDAR sieht in ihrer Richtung verschieden weit: die nähere
        ((x, y), seite). Sonst None (dann gilt die Unterarm-Regel aus vision.hand)."""
        import vision
        person = self.front_person
        haende = vision.haende(person["kpts"]) if person is not None and person.get("kpts") is not None else {}
        if len(haende) < 2:
            return None
        h, w = shape
        hfov, punkte = math.radians(FRONT_HFOV), list(getattr(self.lidar, "points", []))
        abstand = {}
        for seite, ((px, _), *_) in haende.items():
            richtung = -(px - w / 2) / (w / 2) * hfov / 2 + math.radians(FRONT_OFFSET)
            nah = lidar_hand(punkte, richtung, HAND_LIDAR_WIN / 2)
            abstand[seite] = nah[1] if nah else None
        if time.monotonic() - getattr(self, "_haende_log_at", 0) > 1.0:  # Diagnose, höchstens 1x/s
            self._haende_log_at = time.monotonic()
            log("Hände: " + ", ".join(f"{'links' if s_ == 0 else 'rechts'} LiDAR "
                                      f"{'-' if abstand[s_] is None else f'{abstand[s_]:.2f} m'}, Unterarm/Oberarm "
                                      f"{'-' if haende[s_][1] is None else f'{haende[s_][1]:.2f}'}" for s_ in haende))
        if None in abstand.values():
            return None
        a, b = sorted(abstand, key=abstand.get)
        if abstand[b] - abstand[a] < HAND_NAEHER:
            return None
        return haende[a][0], a

    def hand_target(self, *, measured=False, roh=False):
        """Hingehaltene Hand -> Übergabepunkt (x, y, z) in mm im Arm-System, oder None.
        Waagerecht: nächster LiDAR-Punkt am Körper in Richtung der Hand (Kamera) bzw. der Person - liegt er
        deutlich vor dem Körper, ist es die Hand (genauer als die Kamera allein). Sonst Körper minus HAND_AHEAD.
        Höhe: aus dem Kamerabild der Hand (der LiDAR sieht nur eine Ebene), ohne Hand im Bild HAND_Z_DEFAULT.
        Danach die Korrektur aus der Hand-Einmessung (Seite Greifen; roh=True: ohne, zum Einmessen).
        Ergebnis in die Reichweite des Arms geklemmt."""
        seen = self._gesture_hand if measured else self._hand
        cam = seen if seen and 0 <= time.monotonic() - seen[2] <= HAND_STALE else None
        if measured and cam is None:
            return None
        p = self.person()
        if not cam and not p:
            return None
        hfov = math.radians(FRONT_HFOV)
        elev = None
        if cam:
            (px, py), (h, w), _ = cam
            bearing = -(px - w / 2) / (w / 2) * hfov / 2 + math.radians(FRONT_OFFSET)
            elev = -(py - h / 2) / (h / 2) * hfov * h / w / 2
        else:
            bearing = p[0]
        near = lidar_hand(getattr(self.lidar, "points", []), bearing)
        if near and near[2] - near[1] >= HAND_LIDAR_AHEAD:
            bearing, d = near[0], near[1]  # LiDAR sieht die Hand vor dem Körper: sie ist in seiner Ebene
            cz = LIDAR_Z
        elif cam and (not measured or near or p):
            d = max((near[2] if near else p[1] if p else 0.8) - HAND_AHEAD, 0.2)
            cz = CAM_IN_ARM[2] + d * math.tan(elev)
        else:
            return None  # weder Hand im Bild noch vor dem Körper: Standard-Übergabepose
        # Kamera-System (x Blickrichtung, y links, z hoch) -> um CAM_YAW drehen -> an CAM_IN_ARM verschieben
        yaw = math.radians(CAM_YAW) + bearing
        x = CAM_IN_ARM[0] + d * math.cos(yaw)
        y = CAM_IN_ARM[1] + d * math.sin(yaw)
        if not roh and getattr(self, "greifen", None) is not None:
            dx, dy, dz = self.greifen.hand_versatz()[0]
            x, y, cz = x + dx / 1000, y + dy / 1000, cz + dz / 1000
        if time.monotonic() - getattr(self, "_hand_log_at", 0) > 1.0:  # Diagnose Übergabe, höchstens 1x/s
            self._hand_log_at = time.monotonic()
            quelle = "LiDAR-Hand" if near and near[2] - near[1] >= HAND_LIDAR_AHEAD else ("Kamera" if cam else "Person")
            log(f"Hand-Schätzung: Richtung {math.degrees(bearing):+.0f}°, Abstand {d:.2f} m ({quelle}), Höhenwinkel "
                f"{math.degrees(elev) if elev is not None else float('nan'):+.0f}° -> x {x * 1000:.0f} / y {y * 1000:.0f} "
                f"/ z {cz * 1000:.0f} mm (ungeklemmt)")
        if measured:
            point = (1000 * x, 1000 * y, 1000 * cz)  # ungeklemmte Hand, ohne Übergabe-Versatz
            return point if all(math.isfinite(v) for v in point) else None
        r = math.hypot(x, y)
        k = min(max(r, REACH[0]), REACH[1]) / r if r else 0
        return x * k * 1000, y * k * 1000, min(max(cz + HAND_ABOVE, HAND_Z[0]), HAND_Z[1]) * 1000

    def _recipient_ready(self, selection):
        from brain import ARRIVE_AT
        if selection is not self._follow_mode or not valid_scan(self.scan()):
            return False
        limit = getattr(getattr(self, "vision_brain", None), "recipient_center_limit", None)
        if type(limit) is float:
            frame = self._current_follow_frame()
            if (frame is None or frame.selection is not selection or frame.ambiguous
                    or frame.image_offset is None or not abs(frame.image_offset) <= limit):
                return False
            target = frame.target
        else:
            target = self.follow_person()
        return selection is self._follow_mode and target is not None and 0 < target[1] <= ARRIVE_AT

    def _begin_handover(self, *, release_to=None):
        from roarm import HandoverMotion
        with self._handover_lock:
            if release_to is not None and release_to is not self._follow_mode:
                return None
            if self._handover_motion is not None:
                self._handover_motion.cancel()
            if release_to is None:
                self._handover_motion = HandoverMotion()
            else:
                if self.handover_opened():  # Öffnungsbefehl konnte vor dem Widerruf bereits auf der Leitung sein.
                    return None
                self._handover_motion = HandoverMotion(allow_open=lambda: self._recipient_ready(release_to))
                self._handover_release = (release_to, self._handover_motion)
            return self._handover_motion

    def _cancel_handover(self):
        with self._handover_lock:
            if self._handover_motion is not None:
                self._handover_motion.cancel()

    def pause_handover(self):
        """Künftige Übergabe- und Öffnungsbefehle sperren, auch während der Arm noch fährt."""
        self._cancel_handover()

    def handover_opened(self):
        """Für diesen gebundenen Empfänger wurde der Öffnungsbefehl vollständig geschrieben."""
        receipt = getattr(self, "_handover_release", None)
        return receipt is not None and receipt[0] is self._follow_mode and receipt[1].opened.is_set()

    def arm_handover(self):
        selection = self._follow_mode
        if self.holding is None or self.handover_opened():
            return False
        motion = self._begin_handover()
        if (self.arm == "blocked" or self.vision_mode == "off"
                or (selection.lock_target and not self._recipient_ready(selection))):
            return False
        log("Arm reicht rüber")
        if not self.arm_dev:
            self.arm = "handover"

        def job(a):
            # Auch beim Wiederanbieten bestätigt erst dieser Armauftrag das Erreichen der Übergabepose.
            self.arm = "holding"
            if motion.stopped.is_set():
                return
            end = time.monotonic() + HAND_WAIT
            while (t := self.hand_target()) is None and time.monotonic() < end:
                if (selection.lock_target and not self._recipient_ready(selection)) or motion.stopped.wait(.1):
                    return
            here = a.position()
            if motion.stopped.is_set() or (selection.lock_target and not self._recipient_ready(selection)):
                return
            if t and here and math.dist(t, here) <= HAND_AT_MM:
                pass  # steht schon an der Hand (direkt nach dem Greifen hingefahren)
            elif t:
                log(f"Hand gesehen: reiche nach x {t[0]:.0f}, y {t[1]:.0f}, z {t[2]:.0f} mm")
                a.schwenken(*t, spd=roarm.SPEED_HAND, handover_motion=motion, von=here)
            else:
                log("Keine Hand gesehen: Standard-Übergabepose")
                a.handover(handover_motion=motion)
            if not motion.stopped.is_set():
                self.arm = "handover"
                threading.Thread(target=self._follow_hand, args=(t, motion, selection if selection.lock_target else None),
                                 daemon=True).start()
        import roarm
        self._arm_job(job, 1.5)

    def _follow_hand(self, last, motion, selection=None):
        """Solange übergeben wird: der Hand laufend folgen (Werkzeug über der Handfläche halten).
        Pausieren und Loslassen sperren weitere Fahrten. Ein bereits gesendeter Hub kann noch auslaufen."""
        import roarm
        smooth = last
        while (not motion.stopped.is_set() and self.arm == "handover" and self.arm_dev
               and getattr(self, "vision_mode", "auto") != "off"):
            if selection is not None and not self._recipient_ready(selection):
                break
            t = self.hand_target()
            if t:  # glätten: Erkennungs-Zittern soll den Arm nicht jedes Mal ruckeln lassen
                smooth = t if smooth is None else tuple(HAND_SMOOTH * a + (1 - HAND_SMOOTH) * b for a, b in zip(t, smooth))
                t = smooth
            if t and last is not None and math.dist(t, last) > HAND_FOLLOW_MM:
                # je weiter weg, desto stärker korrigieren: anteilig ab HAND_FOLLOW_MM, voll ab HAND_VOLL_MM
                d = math.dist(t, last)
                k = min(1.0, (d - HAND_FOLLOW_MM) / (HAND_VOLL_MM - HAND_FOLLOW_MM))
                t = tuple(b + k * (a - b) for a, b in zip(t, last))
            elif t and last is not None:
                t = None
            if t:
                with self._arm_lock:
                    try:
                        if (motion.stopped.is_set() or self.arm != "handover" or getattr(self, "vision_mode", "auto") == "off"
                                or (selection is not None and not self._recipient_ready(selection))):
                            break
                        if not getattr(self, "_arm_jobs", 0):  # z. B. ausstehendes Loslassen zuerst ausführen
                            try:
                                log(f"Hand folgen: x {t[0]:.0f} / y {t[1]:.0f} / z {t[2]:.0f} mm")
                                self.arm_dev.schwenken(*t, spd=roarm.SPEED_HAND, handover_motion=motion, von=last)
                                last = t
                            except roarm.MotionDenied:
                                pass  # Hand hinter einer Sperrzone: stehen bleiben, nicht abbrechen
                    except Exception as exc:
                        self._arm_failed(exc)
                        return
            motion.stopped.wait(0.15)

    def arm_release(self, *, require_recipient=False):
        import greifen
        if self.arm == "blocked":
            return
        selection = self._follow_mode if require_recipient else None
        if require_recipient and (not selection.lock_target or not self._recipient_ready(selection)):
            return
        # Der Handfolger darf auch während des Wartens auf den Arm-Lock keine weitere Fahrt anfangen.
        motion = self._begin_handover(release_to=selection)
        if motion is None:
            return

        def release(a):
            # Der Arm kann noch eine Bewegung abschließen, während der Auftrag abgebrochen wird.
            if selection is not None and (motion.stopped.is_set() or not self._recipient_ready(selection)):
                return
            log("Greifer auf, Arm in Ruhepose")
            if selection is None:
                a.release()
            elif a.release(handover_motion=motion) is False or not motion.opened.is_set():
                return
            self.holding, self.arm = None, "home"
            self.manual_grip = False

        with greifen.LOCK:
            if not self.arm_dev:
                self.holding, self.arm = None, "home"
                self.manual_grip = False
            self._arm_job(release, 1.5)

    def _lock_empty_arm(self, *, recover=False):
        import greifen
        with greifen.LOCK:
            if self.arm_dev is None:
                raise ValueError("Kein RoArm angeschlossen.")
            if not callable(getattr(self.arm_dev, "check_stationary", None)):
                raise ValueError("Die Arbeitsraumprüfung des RoArm ist nicht verfügbar.")
            if self.holding is not None or self.busy() or self.v or self.w or (self.arm == "blocked" and not recover):
                raise ValueError("Arm oder Fahrbasis ist belegt.")
            if not self._arm_lock.acquire(blocking=False):
                raise ValueError("Der Arm führt gerade einen anderen Befehl aus.")

    def arm_light_state(self):
        arm = self.arm_dev
        return {"available": arm is not None, "enabled": arm.arm_light_enabled if arm is not None else None}

    def set_arm_light(self, enabled: bool):
        if self.arm_dev is None:
            raise RuntimeError("Kein RoArm angeschlossen.")
        self.arm_dev.set_arm_light(enabled)

    def operator_grip(self, closed):
        """Nur die Greiferbacke bewegen. Erfolg erfordert die Winkelrückmeldung des Arms."""
        import roarm
        self._lock_empty_arm(recover=not closed)
        try:
            self.arm_dev.check_stationary()
            try:
                self.arm_dev.grip(closed, opening=roarm.GRIP_OPEN)
            except OSError as exc:
                self._arm_failed(exc)  # Übertragung kann nach dem Stellbefehl abgebrochen sein.
                raise
            # Auch nach einer unbestätigten Schließung muss Loslassen wieder öffnen können.
            if closed:
                self.manual_grip = True
            try:
                fb = self.arm_dev.feedback() or {}
            except OSError as exc:
                self._arm_failed(exc)
                raise
            t = fb.get("t")
            problem = None
            if not isinstance(t, (int, float)) or not math.isfinite(t):
                problem = "Backenwinkel nach dem Greiferbefehl nicht bestätigt. Rückmeldung fehlt."
            elif closed and not roarm.GRIP_OPEN + 0.03 < t <= roarm.GRIP_CLOSED + 0.12:
                problem = "Die Backen haben den Schließweg nicht bestätigt."
            elif not closed and abs(t - roarm.GRIP_OPEN) > 0.12:
                problem = "Der Arm hat die offene Backenposition nicht bestätigt."
            if problem:
                self.arm_block_reason = problem
                self.arm = "blocked"
                raise ValueError(arm_recovery_status(self))
            self.manual_grip = closed
            if not closed and self.arm == "blocked":
                self.arm = "unparked" if getattr(self, "arm_park_notice", None) else "home"
                self.arm_error = self.arm_block_reason = None
            if closed and t < roarm.EMPTY_T:
                return "Backen an Ort und Stelle geschlossen. Gegenstand oder Anschlag möglich."
            return "Greifer an Ort und Stelle geschlossen." if closed else "Greifer an Ort und Stelle geöffnet."
        finally:
            self._arm_lock.release()

    def offer_fistbump(self):
        """Stationäres Angebot. Die Firmware garantiert keinen abbrechbaren, kraftbegrenzten Annäherungshub."""
        from brain import VISION_OFF_MESSAGE
        if self.arm == "unparked":
            raise ValueError(arm_recovery_status(self))
        if getattr(self, "vision_mode", "auto") == "off":
            raise ValueError(VISION_OFF_MESSAGE)
        import roarm
        self._lock_empty_arm()
        try:
            if self.hand_target(measured=True) is None:
                raise ValueError("Keine aktuelle Hand im Bild. Bitte die Hand vor der Kamera zeigen.")
            pose = self.arm_dev.check_stationary()
            _, elapsed = self.arm_dev.settle(target=pose, still_mm=1, near_mm=2, timeout=1.0)
            if elapsed is None:
                raise ValueError("Der Arm ist noch nicht sicher zum Stillstand gekommen.")
            feedback = self.arm_dev.feedback() or {}
            jaw = feedback.get("t")
            if not isinstance(jaw, (float, int)) or not roarm.EMPTY_T <= jaw <= roarm.GRIP_CLOSED + 0.12:
                raise ValueError("Der Greifer muss leer geschlossen sein. Bei Bedarf mit Loslassen öffnen, Gegenstand "
                                 "entnehmen, Hände wegnehmen, Greifen drücken und dann Fistbump anbieten.")
            measured = tuple(feedback.get(k) for k in ("x", "y", "z"))
            if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in measured) or math.dist(pose, measured) > 2:
                raise ValueError("Ruhende Armposition nicht bestätigt.")
            hand = self.hand_target(measured=True)
            if hand is None or math.dist(measured, hand) > FIST_OFFER_RANGE_MM:
                raise ValueError("Die Hand näher an den ruhenden Greifer halten und erneut anbieten.")
            self.manual_grip = True
            self._fist_pose = measured
            self._fist_check_at = time.monotonic() + 0.5
            self.arm = "fistbump"
        except BaseException:
            self._arm_lock.release()
            raise

    def fistbump_ready(self):
        hand = self.hand_target(measured=True)
        if hand is None or self.v or self.w or math.dist(hand, self._fist_pose) > FIST_OFFER_RANGE_MM:
            raise ValueError("Hand verloren oder Basis bewegt.")
        if time.monotonic() >= self._fist_check_at:
            feedback = self.arm_dev.feedback() or {}
            coords = [feedback.get(k) for k in ("x", "y", "z")]
            if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in coords) or math.dist(coords, self._fist_pose) > 6:
                raise ValueError("Ruhende Armposition nicht mehr bestätigt.")
            self._fist_check_at = time.monotonic() + 0.5
        return True

    def end_fistbump(self):
        if self._fist_pose is not None:
            self._fist_pose = None
            if self.arm == "fistbump":
                self.arm = "home"
            self._arm_lock.release()

    def _arm_job(self, job, fake_seconds):
        """Echter Arm: Bewegung im Hintergrund, busy() bis fertig. Ohne Arm: so tun als ob."""
        if not self.arm_dev:
            self._hold(fake_seconds)
            return
        import greifen
        with greifen.LOCK:
            self._arm_jobs += 1

        def run():
            try:
                with self._arm_lock:  # nie zwei Befehlsfolgen gleichzeitig am Arm (Hand folgen vs. loslassen)
                    if self.arm != "blocked":
                        try:
                            job(self.arm_dev)
                        except Exception as e:
                            self._arm_failed(e)  # vor dem nächsten wartenden Auftrag sperren
            finally:
                with greifen.LOCK:
                    self._arm_jobs -= 1
                    self._tools_cache = None  # der Arm hat ggf. etwas bewegt: nächste Abfrage erkennt frisch
        try:
            threading.Thread(target=run, daemon=True).start()
        except RuntimeError as exc:
            with greifen.LOCK:
                self._arm_jobs -= 1
            self._arm_failed(exc)

    def _arm_failed(self, error):
        # Eine mehrteilige Bewegung kann vor oder nach dem Schließen abgebrochen sein.
        # Erst ein ausdrücklich ausgelöstes Öffnen stellt wieder einen bekannten Greifzustand her.
        self.arm_block_reason = str(error)
        self.holding, self.arm, self._grip_ok = None, "blocked", False
        self.manual_grip = True  # mögliche Last bleibt bis zum bestätigten Öffnen reserviert
        self.dropped = False
        self.arm_error = self.arm_block_reason
        log(f"Armauftrag abgebrochen: {error}")

    def busy(self):
        return (getattr(self, "_arm_jobs", 0) > 0 or time.monotonic() < self._busy_until
                or getattr(self, "calibrating", False) or (getattr(self, "arm_dev", None) is not None and self.arm_dev.loose))

    def _hold(self, s):
        self._busy_until = time.monotonic() + s

    def cancel_arm_activity(self):
        self._cancel_handover()

    def arm_reset(self):
        """Reset-Knopf: Motoren fest, Ruhepose, Zustand aus dem gemessenen Greiferwinkel. Der Greifer bleibt, wie er
        ist (ein Werkzeug darin fällt nicht herunter); leer oder offen gilt der Arm danach als frei."""
        import roarm
        self._cancel_handover()
        if self._fist_pose is not None:
            self.end_fistbump()
        if not self.arm_dev:
            self.arm = "holding" if self.holding else "home"
            return
        self.arm, self.arm_error, self.arm_block_reason = "home" if self.holding is None else "holding", None, None

        def job(a):
            a.torque(True)
            a.rest()
            t = (a.feedback() or {}).get("t")
            empty = t is None or t >= roarm.EMPTY_T or abs(t - roarm.GRIP_OPEN) < 0.15
            if empty:
                self.holding, self.manual_grip, self.arm = None, False, "home"
            else:
                self.manual_grip, self.arm = self.holding is None, "holding" if self.holding else "home"
            log(f"Reset: Ruhepose, Greifer {t}, " + ("frei" if empty else "hält etwas"))
        self._arm_job(job, 1.5)

    def stop(self):
        self.drive(0, 0)
        self.cancel_arm_activity()
        if self.base:
            self.base.close()
        self.lidar.close()


RADAR_RANGE = 6.0  # m; Radar-Ausschnitt in der Live-Ansicht (der C1 misst bis ~12 m)


def draw_radar(img, scan, person, size=220, rng=RADAR_RANGE):
    """LiDAR-Draufsicht unten rechts ins Bild: vorn = oben, links = links. Person als gelbe Linie."""
    import cv2
    h, w = img.shape[:2]
    cx, cy, r = w - size // 2 - 10, h - size // 2 - 10, size // 2
    cv2.circle(img, (cx, cy), r, (40, 40, 40), -1)
    to = lambda a, d: (int(cx - math.sin(a) * min(d, rng) / rng * r), int(cy - math.cos(a) * min(d, rng) / rng * r))
    for a, d in scan:
        cv2.line(img, (cx, cy), to(a, d), (60, 60, 200) if d < 1.0 else (70, 120, 70), 1)
    if person:
        cv2.line(img, (cx, cy), to(person[0], person[1]), (0, 220, 255), 3)
    cv2.circle(img, (cx, cy), 4, (255, 255, 255), -1)
    cv2.putText(img, f"{rng:.0f} m", (cx - r, cy - r + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)


def compose(robot):
    """Live-Bild: Vorderkamera mit Erkennung + Person/Abstand + LiDAR-Radar (schwarz, wenn keine Kamera)."""
    import cv2
    import numpy as np
    import vision
    p, scan = robot.person(), robot.scan()
    view = robot.front_view
    if view:
        frame, dets, v = view
        img = frame.copy()
        main = robot.front_person if any(d is robot.front_person for d in dets) else None
        if v is not None:
            vision.draw(img, dets, v, main)
    else:
        img = np.zeros((480, 640, 3), np.uint8)
    if p:
        who = f"Person {math.degrees(p[0]):+4.0f} Grad in {p[1]:.2f} m"
    else:
        who = "keine Person" if robot.front_active else "Personenerkennung pausiert"
    cv2.putText(img, who, (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 220, 255), 2)
    if CAL_STATUS["text"]:
        cv2.putText(img, CAL_STATUS["text"], (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 120, 255), 2)
    chat = list(CHAT)  # Kopie: der Sprach-Thread hängt währenddessen an (deque mutated during iteration)
    for i, line in enumerate(chat):  # Gespräch unten links
        cv2.putText(img, line[:60], (10, img.shape[0] - 20 - 28 * (len(chat) - 1 - i)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    draw_radar(img, scan, p)
    return img


TABLE_REFRESH = 6.0  # s; so oft läuft die (teure) Werkzeugerkennung für die Live-Anzeige
STREAM_WIDTH = 800   # px; Stream-Bilder verkleinert (JPEG-Kodieren in voller Größe kostete viel CPU)
STREAM_FPS = 7


class JpegStream:
    """Ein JPEG pro Ansicht und Anzeigeintervall, auch wenn mehrere Browser gleichzeitig zuschauen."""

    def __init__(self, view, robot):
        self.view, self.robot = view, robot
        self.lock = threading.Lock()
        self.updated = -math.inf
        self.image = b""
        self.part = None

    def _update(self):
        import cv2
        now = time.monotonic()
        if now - self.updated >= 1 / STREAM_FPS:
            img = self.view(self.robot)
            if img is None:
                raise RuntimeError("Kein Kamerabild verfügbar.")
            if img.shape[1] > STREAM_WIDTH:
                img = cv2.resize(img, (STREAM_WIDTH, img.shape[0] * STREAM_WIDTH // img.shape[1]),
                                 interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ok:
                raise RuntimeError("Kamerabild konnte nicht kodiert werden.")
            self.image = encoded.tobytes()
            self.part = None
            self.updated = now

    def jpeg(self):
        # Abgebrochene Browseranfragen sollen sich bei einer blockierten Kamera nicht stapeln.
        if not self.lock.acquire(timeout=1):
            raise RuntimeError("Die Kamera liefert noch kein Bild.")
        try:
            self._update()
            return self.image
        finally:
            self.lock.release()

    def frame(self):
        with self.lock:
            self._update()
            if self.part is None:
                self.part = (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(self.image)
                             + self.image + b"\r\n")
            return self.part


def compose_map(robot):
    """Karte mit eigener Position, Weg und Person (aus Kamera + LiDAR)."""
    import cv2
    img = robot.slam.image(person=robot.person())
    x, y, th = robot.pose()
    cv2.putText(img, f"x {x:+.2f} m  y {y:+.2f} m  {math.degrees(th):+.0f} Grad", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 200), 1)
    return img


def compose_table(robot):
    """Live-Bild der Tischkamera mit den zuletzt erkannten Werkzeugen (Erkennung alle TABLE_REFRESH s)."""
    import cv2
    import numpy as np
    import vision
    try:
        img = robot.table_view_frame().copy()
    except Exception as e:
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.putText(img, f"Tischkamera: {e}"[:60], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return img
    dets, model = robot.table_dets, robot._table
    if robot.vision_mode != "off" and time.monotonic() - robot._table_stamp <= TABLE_REFRESH + 1 and model:
        vision.draw(img, dets, model[0])
        names = ", ".join(d["name"] for d in dets) or "keine Werkzeuge"
    else:
        names = "Werkzeugerkennung pausiert"
    cv2.putText(img, names, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 220, 80), 2)
    return img


TEACH = {}  # eingefrorenes Bild + Erkennungen fürs Anlernen im Browser
DRIVE_CAL_LOCK = threading.Lock()  # Basisfahrt und Armbewegung der Seite Greifen schließen sich aus
WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
MISSION_STATUS = {
    "FIND_PERSON": "Sucht eine Person",
    "DRIVE": "Fahrt zum Ziel",
    "FOLLOW": "Folgemodus aktiv",
    "FIST_WAIT": "Wartet auf eine Hand",
    "FISTBUMP": "Bietet Fistbump an",
    "PICK": "Holt ein Werkzeug",
    "HANDOVER": "Übergabe läuft",
    "WAIT_RECIPIENT": "Wartet auf dieselbe Person für die Übergabe",
    "RELEASE": "Legt das Werkzeug ab",
}
IDLE_STATUS = {
    "listening": "Hört zu",
    "speaking": "Spricht",
    "sleepy": "Ruht",
    "stopped": "Fahrt gestoppt",
}


def arm_recovery_status(robot):
    if robot.arm == "unparked":
        return "Der Arm steht außerhalb der Parkposition. Arbeitsraum vor Ort prüfen."
    detail = getattr(robot, "arm_block_reason", None) or "Der letzte Armauftrag konnte nicht bestätigt werden."
    return f"{detail} Arm und Greifer vor Ort prüfen, Last abstützen, dann „Greifer auf“."


def status_text(robot, brain):
    """Aktivität für die Kopfzeile aus vorhandenen Zuständen, ohne Geräteabfragen."""
    if getattr(robot, "arm_dev", None) is not None and robot.arm_dev.loose:
        return "Armmotoren gelöst"
    if getattr(robot, "calibrating", False):
        return "Greifen: Arm bewegt sich"
    if brain is not None and (status := MISSION_STATUS.get(brain.state)):
        return status
    if getattr(robot, "base", None) and robot.base.moving:
        return "Fährt"
    if robot.arm == "handover":
        return "Arm in Übergabe"
    if robot.busy():
        return "Bewegungsablauf läuft"
    if robot.arm in ("blocked", "unparked"):
        return arm_recovery_status(robot)
    if brain is not None:
        return IDLE_STATUS.get(brain.face, "Bereit")
    return "Diagnose aktiv"


CSS = """
.cams{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,420px),1fr));gap:1rem}
.cams img{width:100%;height:auto;display:block;background:#111}
.actions{display:flex;flex-wrap:wrap;gap:.5rem;margin:.5rem 0}
.actions button,.actions [role=button]{margin:0;width:auto}
nav .stop{background:#c62828;border-color:#c62828;color:#fff;font-weight:700;margin:0}
#status{color:var(--pico-muted-color)}
.msg{padding:.5rem .75rem;border-radius:.4rem;background:var(--pico-card-sectioning-background-color)}
.msg.warn{background:#5a2a00}
.hint{color:var(--pico-muted-color)}
"""


def html(title, body, here=""):
    """Seitenrahmen: Pico.css (liegt in web/, geht ohne Internet), Navigation, Status und Stopp."""
    links = [("/", "Stream"), ("/drive", "Steuern"), ("/teach", "Anlernen"), ("/greifen", "Greifen")]
    nav = "".join(f'<li><a href="{u}"{" aria-current=page" if u == here else ""}>{t}</a></li>' for u, t in links)
    return f"""<!doctype html><html lang=de data-theme=dark><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>{title} · Clanki</title>
<link rel=stylesheet href="/pico.css"><style>{CSS}</style>
<nav class=container-fluid><ul><li><strong>Clanki</strong></li><li><span id=status role=status>…</span></li></ul>
<ul>{nav}<li><button class=stop onclick="fetch('/stop',{{method:'POST'}})">Stopp</button></li>
<li><button class="secondary" style="margin:0" onclick="fetch('/reset',{{method:'POST'}})">Ruhepose</button></li></ul></nav>
<main class=container-fluid>{body}</main>
<script>
const statusLine = document.getElementById("status");  // window.status ist schon belegt
setInterval(() => fetch("/status").then(r => r.json()).then(s => statusLine.textContent = s.text)
  .catch(() => statusLine.textContent = "keine Verbindung"), 1000);
</script>"""


def note(text, warn=False):
    return f'<p class="msg{" warn" if warn else ""}">{text}</p>' if text else ""


PAGE = html("Stream", """<div class=cams>
<article><header><strong>Vorn</strong></header><img src="/front" alt="Vorderkamera"></article>
<article><header><strong>Tisch</strong></header><img src="/table" alt="Tischkamera"></article></div>
<div class=actions><a role=button class="secondary outline" href="/wake">Clanki wecken</a>
<a role=button class="secondary outline" href="/calibrate">Vorderkamera kalibrieren</a>
<a role=button class="secondary outline" href="/map/reset">Karte neu</a></div>""")


def drive_page():
    tools = "".join(f'<button class="secondary" data-cmd="bring {t}">{t}</button>' for t in TOOLS)
    return html("Steuern", f"""<h2>Steuern</h2>
<style>.pad3{{display:grid;grid-template-columns:repeat(3,4.5rem);gap:.5rem;margin-bottom:1rem}}
.pad3 button{{height:4.5rem;font-size:1.6rem;margin:0;touch-action:none}}</style>
<p class=hint>Gedrückt halten zum Fahren (auch Pfeiltasten). Loslassen hält an.</p>
<div class=pad3><span></span><button data-v=1 data-w=0>↑</button><span></span>
<button data-v=0 data-w=1>↺</button><button data-v=0 data-w=0>■</button><button data-v=0 data-w=-1>↻</button>
<span></span><button data-v=-1 data-w=0>↓</button><span></span></div>
<h3>Am Tisch</h3>
<div class=actions><select id=nimm>{"".join(f"<option>{t}</option>" for t in TOOLS)}</select>
<button onclick="fetch('/cmd', {{method: 'POST', body: 'take ' + nimm.value}}).then(r => r.text()).then(t => answer.textContent = t)">Nimm auf</button>
<button data-cmd="give">Übergib an die Hand</button><button class=secondary data-cmd="putback">Leg zurück auf den Tisch</button></div>
<h3>Bring mir (fährt zur Person)</h3>
<div class=actions>{tools}</div>
<div class=actions><button data-cmd="come">Komm her</button><button data-cmd="follow">Folge mir</button>
<button class=secondary data-cmd="follow white_cap">Folge weißer Kappe</button>
<button class=secondary data-cmd="follow red_hair">Folge roten Haaren</button>
<button class=secondary data-cmd="follow person">Folge jeder Person</button></div>
<div class=actions>
<button class="secondary outline" data-cmd="release">Loslassen</button>
<button class="secondary outline" data-cmd="grip">Greifer zu</button>
<button class="secondary outline" data-cmd="open">Greifer auf</button>
<button class="secondary outline" data-cmd="fistbump">Fistbump</button>
<button class="secondary outline" data-cmd="light on">Licht an</button>
<button class="secondary outline" data-cmd="light off">Licht aus</button></div>
<p id=answer role=status></p>
<script>
let timer = null;
const send = (v, w) => fetch(`/drive?forward=${{v}}&turn=${{w}}`, {{method: "POST"}});
function start(v, w) {{
  stop();
  if (!v && !w) {{ fetch("/stop", {{method: "POST"}}); return; }}
  send(v, w); timer = setInterval(() => send(v, w), 200);
}}
function stop() {{ if (timer) {{ clearInterval(timer); timer = null; send(0, 0); }} }}
for (const b of document.querySelectorAll(".pad3 button")) {{
  b.addEventListener("pointerdown", e => {{ e.preventDefault(); start(+b.dataset.v, +b.dataset.w); }});
  for (const ev of ["pointerup", "pointerleave", "pointercancel"]) b.addEventListener(ev, stop);
}}
const keys = {{ArrowUp: [1, 0], ArrowDown: [-1, 0], ArrowLeft: [0, 1], ArrowRight: [0, -1]}};
addEventListener("keydown", e => {{ if (keys[e.key] && !e.repeat) {{ e.preventDefault(); start(...keys[e.key]); }} }});
addEventListener("keyup", e => {{ if (keys[e.key]) stop(); }});
for (const b of document.querySelectorAll("[data-cmd]"))
  b.addEventListener("click", () => fetch("/cmd", {{method: "POST", body: b.dataset.cmd}})
    .then(r => r.text()).then(t => answer.textContent = t));
</script>""", here="/drive")


def teach_snapshot(robot):
    """Aktuelles Tischbild einfrieren; -> JPEG mit nummerierten Umrissen."""
    import cv2
    robot.tools()  # frische Erkennung
    frame, dets = robot.table_frame, robot.table_dets
    if robot.vision_mode == "off" or frame is None:
        return False
    TEACH.update(frame=frame, dets=dets)
    img = frame.copy()
    for i, d in enumerate(dets):
        cv2.polylines(img, [d["poly"].astype("int32")], True, (0, 200, 0), 2)
        x, y = map(int, d["center"])
        cv2.putText(img, str(i + 1), (x - 8, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 255), 3)
    TEACH["jpg"] = cv2.imencode(".jpg", img)[1].tobytes()
    return True


def teach_page():
    rows = "".join(
        f'<label>Teil {i + 1} <small class=hint>(erkannt: {d["name"]}, {d["conf"]:.2f})</small>'
        f'<select name="{i}"><option value="">ignorieren</option><option value="-">überspringen</option>'
        + "".join(f'<option{" selected" if t == d["name"] else ""}>{t}</option>' for t in TOOLS)
        + "</select></label>"
        for i, d in enumerate(TEACH.get("dets", []))) or "<p class=hint>Keine Teile auf dem Tisch gefunden.</p>"
    return html("Anlernen", f"""<hgroup><h2>Werkzeuge anlernen</h2>
<p>Jedes Teil richtig benennen, dann speichern. Fremdes (Arm, Kabel, Hand) auf „ignorieren“: Clanki merkt sich
das als „kein Werkzeug“ und erkennt Ähnliches künftig nicht mehr als Werkzeug. „überspringen“ speichert nichts.
Am besten mehrmals mit anders hingelegten Werkzeugen. <b>Greifpunkt:</b> ins Bild klicken, wo der Greifer das
Werkzeug packen soll (ein Klick je Werkzeug; nochmal klicken setzt ihn neu). Gut: Gelenk der Zange, Mitte vom Griff,
bei L-Formen nahe der Ecke.</p></hgroup>
<div class=cams><article style="position:relative"><img id=snap src="/teach.jpg" alt="Tischbild mit nummerierten Teilen"
style="cursor:crosshair"><div id=dots></div></article>
<article class=pad><form method=post action="/teach">{rows}<input type=hidden name=grasps id=grasps>
<div class=actions><button>Vorlagen speichern</button>
<a role=button class="secondary outline" href="/teach">neues Bild</a></div></form></article></div>
<script>
const snap = document.getElementById("snap"), dots = document.getElementById("dots"), field = document.getElementById("grasps");
const clicks = [];
snap.addEventListener("click", e => {{
  const r = snap.getBoundingClientRect();
  clicks.push([Math.round((e.clientX - r.left) * snap.naturalWidth / r.width),
               Math.round((e.clientY - r.top) * snap.naturalHeight / r.height)]);
  field.value = clicks.map(c => c.join(",")).join(";");
  const d = document.createElement("div");
  d.style.cssText = `position:absolute;left:${{e.clientX - r.left + snap.offsetLeft - 7}}px;top:${{e.clientY - r.top + snap.offsetTop - 7}}px;` +
    "width:14px;height:14px;border-radius:50%;background:#f33;border:2px solid #fff;pointer-events:none";
  dots.appendChild(d);
}});
</script>""", here="/teach")


def teach_save(robot, form):
    """Formular -> neue Vorlagen; die Erkennung nutzt sie sofort. -> Text fürs Ergebnis."""
    from brain import VISION_OFF_MESSAGE
    if robot.vision_mode == "off":
        return VISION_OFF_MESSAGE
    import table
    import cv2
    dets = TEACH.get("dets", [])
    # "ignorieren" (leer) = als "kein Werkzeug" merken, damit Ähnliches (Arm, Kabel, Hände) nicht mehr als Werkzeug
    # gilt; "überspringen" (-) = gar nichts speichern
    items = [(TEACH["frame"], d["poly"].astype("int32").reshape(-1, 1, 2),
              form.get(str(i)) if form.get(str(i)) in TOOLS else table.NONE)
             for i, d in enumerate(dets) if form.get(str(i), "-") != "-"]
    # Greifpunkt-Klicks dem Teil zuordnen, in dem sie liegen; je Teil zählt der letzte Klick
    clicked = {}
    for c in filter(None, form.get("grasps", "").split(";")):
        x, y = map(float, c.split(","))
        for i, d in enumerate(dets):
            if form.get(str(i)) in TOOLS and cv2.pointPolygonTest(d["poly"], (x, y), False) >= 0:
                clicked[i] = (x, y)
    grasps = [(TEACH["frame"], dets[i]["poly"].astype("int32").reshape(-1, 1, 2), form[str(i)], p, True)
              for i, p in clicked.items()]
    if not items:
        return "Nichts ausgewählt, nichts gespeichert."
    finder = robot.table_source()[0].tool_finder
    with robot._detect_lock:
        counts = table.save_refs(items, embed=finder.embed)
        gcounts = table.save_grasps(grasps, embed=finder.embed) if grasps else {}
        finder.reload()
        robot._tools_cache = None
    msg = f"Gespeichert: {len(items)} Vorlagen. Bestand: " + ", ".join(
        f"{'kein Werkzeug' if n == table.NONE else n} {c}x" for n, c in counts.items())
    if grasps:
        msg += ". Greifpunkte: " + ", ".join(f"{n} {c}x" for n, c in gcounts.items())
    return msg


# --- Greifen: Einmessen von Hand, geführte Griffe, Greiftest (greifen.py rechnet) ---
GREIFEN = {"px": None, "roh": None, "werkzeug": None, "griffe": [], "msg": "", "test": None, "bilder": [], "marken": [],
           "sperr_entwurf": []}


def greifen_frei(robot, brain):
    """Darf die Seite Greifen den Arm bewegen oder lösen? -> Grund oder None."""
    if robot.arm_dev is None:
        return "Kein RoArm angeschlossen."
    if brain is not None and brain.state != "IDLE":
        return "Erst den laufenden Auftrag stoppen."
    if robot.calibrating or getattr(robot, "_arm_jobs", 0) or robot._arm_lock.locked():
        return "Der Arm bewegt sich noch."
    if robot.holding is not None:
        return f"Clanki meint, er hält {robot.holding}. Steuern → „Loslassen“ (bzw. „Greifer auf“)."
    if getattr(robot, "manual_grip", False):
        return "Greifer wurde von Hand geschlossen (manueller Griff). Steuern → „Greifer auf“."
    if robot.arm not in ("home", "unparked"):
        return f"Arm ist nicht in Ruhe (Zustand {robot.arm}). Steuern → „Greifer auf“."
    if robot.v or robot.w:
        return "Erst die Fahrbasis anhalten."
    return None


def greifen_bild(robot):
    """Tischbild mit Einmesspunkten (grün gut, rot neu messen), gesetztem Bildpunkt, erkannten Werkzeugen,
    Clankis Greifpunkt und - bei gelöstem Arm - der Greiferposition laut Arm."""
    import cv2
    import greifen
    img = robot.table_raw_frame().copy()
    e = robot.greifen
    for d in robot.table_dets:
        if d["name"] in TOOLS:
            cv2.polylines(img, [d["poly"].astype("int32")], True, (80, 220, 80), 2)
            x, y = map(int, d["center"])
            cv2.circle(img, (x, y), 5, (80, 220, 80), -1)
            cv2.putText(img, d["name"], (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (80, 220, 80), 2)
    for i, p in enumerate(e.punkte):
        bad = e.fehler and e.fehler[i] > greifen.GUT_MM
        color = (40, 40, 230) if bad else (40, 200, 40)
        cv2.circle(img, (int(p[0]), int(p[1])), 9, color, 3)
        label = f"{i + 1}" + (f" {e.fehler[i]:.0f} mm" if e.fehler else "")
        cv2.putText(img, label, (int(p[0]) + 12, int(p[1]) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    if GREIFEN["px"]:
        cv2.drawMarker(img, tuple(map(int, GREIFEN["px"])), (0, 220, 255), cv2.MARKER_CROSS, 30, 2)
    for u, v in GREIFEN["marken"]:
        cv2.rectangle(img, (int(u) - 14, int(v) - 14), (int(u) + 14, int(v) + 14), (0, 220, 255), 2)
    if e.fertig:
        import numpy as np
        Hi = np.linalg.inv(e.H)
        to_px = lambda x, y: tuple(int(v) for v in greifen._abbilden(Hi, [(x, y)])[0])
        if GREIFEN["roh"]:
            cv2.circle(img, to_px(*GREIFEN["roh"][:2]), 8, (255, 0, 255), 3)
        for i, g in enumerate(e.griffe):  # Kalibriergriffe (blau, Strich = Werkzeuglage)
            cv2.circle(img, to_px(*g[:2]), 6, (255, 120, 0), -1)
            a = math.atan2(g[1], g[0]) + math.radians(g[5])
            cv2.line(img, to_px(g[0] - 25 * math.cos(a), g[1] - 25 * math.sin(a)),
                     to_px(g[0] + 25 * math.cos(a), g[1] + 25 * math.sin(a)), (255, 120, 0), 2)
            cv2.putText(img, f"G{i + 1}", to_px(g[0] + 8, g[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 120, 0), 2)
        import greifen as g_
        for k, zone in enumerate(e.sperrzonen):  # Sperrzonen (rot) samt Abstand
            if len(zone) >= 3:
                hull = g_.sperrzone(zone)[0].reshape(-1, 2)
                pts = np.int32([to_px(*q) for q in hull])
                cv2.polylines(img, [pts], True, (0, 0, 230), 3)
                cv2.putText(img, f"Sperrzone {k + 1}", tuple(int(v) for v in pts.mean(0)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 0, 230), 2)
        for q in GREIFEN["sperr_entwurf"]:
            cv2.drawMarker(img, to_px(*q[:2]), (0, 0, 230), cv2.MARKER_TILTED_CROSS, 18, 2)
        if robot.arm_dev is not None and robot.arm_dev.loose and (p := robot.arm_dev.position()):
            cv2.drawMarker(img, to_px(*p[:2]), (255, 255, 0), cv2.MARKER_TILTED_CROSS, 26, 3)
    return cv2.imencode(".jpg", img)[1].tobytes()


def greifen_status(robot):
    e = robot.greifen
    return {"msg": GREIFEN["msg"], "locker": robot.arm_dev is not None and robot.arm_dev.loose,
            "laeuft": robot.calibrating, "fertig": e.fertig, "versatz": e.versatz,
            "punkte": [round(f, 1) for f in e.fehler] if e.fehler else [None] * len(e.punkte),
            "px": GREIFEN["px"], "werkzeug": GREIFEN["werkzeug"], "griffe": len(e.griffe),
            "werkzeuge": sorted({d["name"] for d in robot.table_dets if d["name"] in TOOLS}),
            "test": GREIFEN["test"], "bilder": [label for label, _ in GREIFEN["bilder"]],
            "sperrzonen": len(e.sperrzonen), "sperr_entwurf": len(GREIFEN["sperr_entwurf"]),
            "hand": len(e.hand), "hand_versatz": e.hand_versatz()[0],
            "arm": robot.arm, "haelt": robot.holding, "manuell": getattr(robot, "manual_grip", False),
            "backe": (getattr(robot.arm_dev, "last_fb", None) or {}).get("t") if robot.arm_dev else None}


def _markieren(robot, img, roh=None, ziel=None, arm_xyz=None):
    """Greifpunkt (lila Kreis), Zielbefehl (rotes Kreuz), gemeldete Armposition (türkises Kreuz) ins Tischbild.
    Kreuze liegen auf Tischhöhe projiziert; ein hoch stehender Greifer erscheint perspektivisch versetzt."""
    import cv2
    import greifen
    import numpy as np
    e = robot.greifen
    if not e.fertig:
        return img
    Hi = np.linalg.inv(e.H)
    to_px = lambda x, y: tuple(int(v) for v in greifen._abbilden(Hi, [(x, y)])[0])
    if roh:
        cv2.circle(img, to_px(*roh[:2]), 9, (255, 0, 255), 3)
    if ziel:
        cv2.drawMarker(img, to_px(*ziel[:2]), (40, 40, 255), cv2.MARKER_CROSS, 34, 3)
    if arm_xyz:
        cv2.drawMarker(img, to_px(*arm_xyz[:2]), (255, 255, 0), cv2.MARKER_TILTED_CROSS, 26, 3)
    return img


def _speichern(robot, e):
    import greifen
    greifen.schreiben(e.daten())
    robot.reload_greifen()


def greifpunkt_setzen(robot, name, xy):
    """Klick auf das Werkzeug im zuletzt erkannten Tischbild = dort greifen (ersetzt den bisherigen Greifpunkt
    dieses Werkzeugs; Clanki findet die Stelle am Aussehen wieder, auch wenn es anders liegt)."""
    import cv2
    import table
    frame, dets = robot.table_frame, [d for d in robot.table_dets if d["name"] == name]
    hit = [d for d in dets if cv2.pointPolygonTest(d["poly"], xy, False) >= 0]
    if frame is None or not hit:
        return f"Klick liegt nicht auf {name}. Erst „zeigen“ (Arm fest und aus dem Bild), dann aufs Werkzeug klicken."
    finder = robot.table_source()[0].tool_finder
    with robot._detect_lock:
        anzahl = table.save_grasps([(frame, hit[0]["poly"].astype("int32").reshape(-1, 1, 2), name, xy, True)],
                                   embed=finder.embed).get(name, 1)
        finder.reload()
        robot._tools_cache = None
    GREIFEN["roh"] = None
    return (f"Greifpunkt für {name} dazugelernt ({anzahl} insgesamt). Liegt das Werkzeug auch mal andersherum "
            f"(gewendet oder gedreht), dort ebenfalls klicken. „zeigen“ prüft den lila Kreis.")


def greifen_aktion(robot, brain, action, data):
    """Ein Schritt auf der Seite Greifen. -> Meldung."""
    import greifen
    import roarm
    arm = robot.arm_dev
    e = greifen.Einmessung(robot.greifen.daten())
    if action == "klick" and data.get("modus") == "greifpunkt":
        return greifpunkt_setzen(robot, data.get("name"), (float(data["x"]), float(data["y"])))
    if action == "klick":
        GREIFEN["px"] = (float(data["x"]), float(data["y"]))
        return "Bildpunkt gesetzt. Arm festhalten, „Arm locker“, Greifermitte auf die Marke, „Punkt übernehmen“."
    if action == "erkennen":
        found = robot.tools()
        return "Erkannt: " + (", ".join(found) or "keine Werkzeuge")
    if action == "punkt_weg":
        if e.punkte:
            e.punkte.pop()
            _speichern(robot, e)
        return f"Letzten Punkt gelöscht, noch {len(e.punkte)}."
    if action == "marken":
        GREIFEN["marken"] = greifen.marken_finden(robot.table_raw_frame())
        return (f"{len(GREIFEN['marken'])} Punkte im Bild gefunden (gelbe Quadrate). Für jeden: Arm festhalten, "
                f"„Arm locker“, Greifermitte drauf, „Punkt übernehmen“ – ohne Klick.")
    if action == "kamera_neu":
        neu = greifen.zuordnen(e.punkte, greifen.marken_finden(robot.table_raw_frame()))
        if neu is None:
            return ("Kamera nicht neu eingemessen: die gespeicherten Punkte passen zu keinem Muster im Bild. Arm in "
                    "Ruhepose? Alle Punkte frei sichtbar? Sonst Punkte neu führen.")
        weg = max(math.dist(a[:2], b[:2]) for a, b in zip(e.punkte, neu))
        e.punkte = neu
        _speichern(robot, e)
        return f"Kamera neu eingemessen ({len(neu)} Punkte, bis {weg:.0f} px verschoben, Restfehler bis " \
               f"{max(robot.greifen.fehler):.1f} mm)."
    if action == "leer":
        import table
        if robot.arm not in ("home", "unparked") or robot.busy():
            return "Erst Arm in Ruhepose (Knopf Ruhepose) und warten, bis er steht."
        bilder = []
        for _ in range(5):
            bilder.append(robot.table_raw_frame().copy())
            time.sleep(0.3)
        table.leeren_tisch_merken(bilder)
        robot._tools_cache, robot.table_dets = None, []
        return ("Leerer Tisch gemerkt. Ab jetzt zählt als Werkzeug nur, was sich davon unterscheidet. Nach Licht- oder "
                "Kamera-Änderung neu merken.")
    if action == "sperr_weg":
        e.sperrzonen = []
        GREIFEN["sperr_entwurf"] = []
        _speichern(robot, e)
        return "Alle Sperrzonen gelöscht."
    if action == "sperr_verwerfen":
        GREIFEN["sperr_entwurf"] = []
        return "Angefangene Sperrzone verworfen."
    if action == "sperr_speichern":
        if len(GREIFEN["sperr_entwurf"]) < 3:
            return "Für eine Sperrzone mindestens 3 Randpunkte übernehmen."
        e.sperrzonen.append(GREIFEN["sperr_entwurf"])
        GREIFEN["sperr_entwurf"] = []
        _speichern(robot, e)
        return (f"Sperrzone {len(e.sperrzonen)} gespeichert (bis {max(q[2] for q in e.sperrzonen[-1]):.0f} mm hoch, "
                f"{greifen.SPERR_ABSTAND:.0f} mm Abstand rundum). Gilt sofort.")
    if action == "hand_merken":
        robot.hand_einmessen_bis = time.monotonic() + 120
        ende = time.monotonic() + 4
        while (schaetzung := robot.hand_target(measured=True, roh=True)) is None and time.monotonic() < ende:
            time.sleep(0.2)
        if schaetzung is None:
            return "Keine Hand gesehen. Person vor die Vorderkamera, Hand ruhig hinhalten, Arm aus dem Bild, nochmal."
        GREIFEN["hand_schaetzung"] = [round(v, 1) for v in schaetzung]
        return (f"Hand gemerkt (Schätzung x {schaetzung[0]:.0f} / y {schaetzung[1]:.0f} / z {schaetzung[2]:.0f} mm). "
                f"Hand ruhig lassen; Arm festhalten, „Arm locker“, Greifer an die Handfläche, „Hand übernehmen“.")
    if action == "hand_weg":
        e.hand = []
        _speichern(robot, e)
        return "Hand-Einmessung gelöscht: Clanki schätzt die Hand wieder ohne Korrektur."
    if action == "greifpunkte_weg":
        import table
        name = data.get("name")
        n = table.delete_grasps(name)
        if robot._table is not None:
            robot._table[0].tool_finder.reload()
        robot._tools_cache = None
        return f"{n} Greifpunkte von {name} gelöscht. Jetzt greift Clanki dort an der dicksten Stelle."
    if action == "punkte_neu":
        _speichern(robot, greifen.Einmessung({"versatz": e.versatz}))
        GREIFEN.update(px=None, roh=None, griffe=[])
        return "Alle Punkte gelöscht. Neu einmessen."
    if action == "griffe_weg":
        GREIFEN.update(roh=None, griffe=[])
        e.versatz, e.griffe = [0.0, 0.0, greifen.HOEHE], []
        _speichern(robot, e)
        return "Geführte Griffe und gespeicherter Versatz verworfen. Neu: zeigen, Arm locker, führen, Greifen."
    if action == "fest":
        if arm is None:
            return "Kein RoArm angeschlossen."
        arm.torque(True)
        return "Motoren fest."
    with DRIVE_CAL_LOCK:
        if reason := greifen_frei(robot, brain):
            return reason
        if action == "locker":
            arm.grip(False)
            arm.torque(False)
            return "Motoren locker: Arm von Hand führen. Gelber Punkt im Bild = Greifer laut Arm."
        if action == "punkt":
            p = arm.position()
            if p is None:
                return "Arm antwortet nicht."
            px = GREIFEN["px"]
            if px is None and GREIFEN["marken"] and e.fertig:
                # der gefundene Punkt, der der Greiferposition (über die bisherige Einmessung) am nächsten liegt
                import numpy as np
                hier = greifen._abbilden(np.linalg.inv(e.H), [p[:2]])[0]
                px = min(GREIFEN["marken"], key=lambda m: math.dist(m, hier))
                if math.dist(px, hier) > 80:
                    return "Kein gefundener Punkt nahe am Greifer. Punkt im Bild anklicken und nochmal übernehmen."
            if px is None:
                return "Erst „Punkte im Bild suchen“ (Arm in Ruhepose) oder die Marke im Bild anklicken."
            e.punkte = [q for q in e.punkte if math.dist(q[:2], px) > 30]  # denselben Punkt neu messen = ersetzen
            e.punkte.append([*px, *p])
            GREIFEN["px"] = None
            _speichern(robot, e)
            e = robot.greifen
            if not e.fertig:
                return f"Punkt {len(e.punkte)} gespeichert (x {p[0]:.0f}, y {p[1]:.0f}, z {p[2]:.0f} mm). " \
                       f"Noch {greifen.MIN_PUNKTE - len(e.punkte)} bis zur ersten Einmessung."
            worst = max(e.fehler)
            return (f"Punkt {len(e.punkte)} gespeichert. Größter Restfehler {worst:.1f} mm"
                    + (" – rote Punkte löschen und neu messen." if worst > greifen.GUT_MM else "."))
        if action == "hand_uebernehmen":
            if not GREIFEN.get("hand_schaetzung"):
                return "Erst „Hand merken“ (Arm aus dem Bild), dann den Greifer an die Hand führen."
            p = arm.position()
            if p is None:
                return "Arm antwortet nicht."
            if (weg := math.dist(p, GREIFEN["hand_schaetzung"])) > greifen.HAND_MAX_ABWEICHUNG:
                GREIFEN["hand_schaetzung"] = None
                return (f"Nicht übernommen: Clankis Schätzung lag {weg / 10:.0f} cm daneben – da hat er wohl etwas anderes "
                        f"für die Hand gehalten. Arm aus dem Bild, nochmal „Hand merken“.")
            e.hand.append([*GREIFEN["hand_schaetzung"], *(round(v, 1) for v in p)])
            GREIFEN["hand_schaetzung"] = None
            _speichern(robot, e)
            hv, streuung = robot.greifen.hand_versatz()
            d = [p[i] - e.hand[-1][i] for i in range(3)]
            return (f"Hand {len(e.hand)} übernommen (Schätzung lag x {d[0]:+.0f} / y {d[1]:+.0f} / z {d[2]:+.0f} mm "
                    f"daneben). Korrektur jetzt x {hv[0]:+.0f} / y {hv[1]:+.0f} / z {hv[2]:+.0f} mm, Streuung "
                    f"{streuung:.0f} mm. 3–5 verschiedene Handpositionen sind gut.")
        if action == "sperr_punkt":
            p = arm.position()
            if p is None:
                return "Arm antwortet nicht."
            GREIFEN["sperr_entwurf"].append([round(v, 1) for v in p])
            return (f"Sperrpunkt {len(GREIFEN['sperr_entwurf'])} übernommen (x {p[0]:.0f} / y {p[1]:.0f} / z {p[2]:.0f} mm). "
                    f"Nächste Ecke/Kante, ab 3 Punkten „Sperrzone speichern“.")
        if action == "zeigen":
            name = data.get("name")
            if not e.fertig:
                return "Erst mindestens vier Punkte einmessen."
            if arm.loose:
                return "Erst „Arm fest“ und den Arm aus dem Bild – sonst sieht die Kamera den Arm statt des Werkzeugs."
            pos = robot.tools().get(name)
            if pos is None:
                return f"{name} gerade nicht erkannt."
            GREIFEN.update(werkzeug=name, roh=e.roh(pos[0] * 1000, pos[1] * 1000), winkel=robot.werkzeug_winkel(name))
            return (f"Lila Kreis = Clankis Greifpunkt an {name}. Arm festhalten, „Arm locker“, Greifer so hinführen, "
                    f"wie er greifen soll, dann „Greifen“.")
        if action == "greifen":
            if GREIFEN["roh"] is None:
                return ("Greifer bleibt offen: erst „zeigen“ (vor jedem Griff, Arm fest und aus dem Bild), "
                        "dann Arm locker, führen, Greifen.")
            if not arm.loose:
                return "Erst „Arm locker“ und den Greifer hinführen."
            robot.calibrating = True
            try:
                with robot._arm_lock:
                    arm.torque(True)
                    time.sleep(0.3)
                    p, _ = arm.settle()
                    if p is None:
                        return "Arm antwortet nicht."
                    quer, entlang, hoehe = greifen.abweichung(GREIFEN["roh"], p)
                    if math.hypot(quer, entlang) > greifen.MAX_ABWEICHUNG or not -15 <= hoehe <= greifen.MAX_ABWEICHUNG:
                        return (f"Nicht übernommen: Greifer steht {entlang:+.0f} mm entlang, {quer:+.0f} mm quer, "
                                f"{hoehe:.0f} mm über dem Tisch – zu weit vom lila Kreis. Richtiges Werkzeug? "
                                f"Arm ist fest; neu „zeigen“ (Arm aus dem Bild) und nochmal führen.")
                    e.griff_dazu(GREIFEN["roh"], p, GREIFEN.get("winkel") or 0.0)
                    _speichern(robot, e)
                    # sichtbar zupacken und probehalber anheben, dann wieder ablegen
                    arm.grip(True)
                    arm.move(p[0], p[1], p[2] + roarm.LIFT_MM, spd=roarm.SPEED_LIFT)
                    time.sleep(0.5)
                    held = arm.holding()
                    arm.move(*p, spd=roarm.SPEED_DOWN)
                    arm.grip(False)
                    arm.rest()
            finally:
                robot.calibrating = False
            GREIFEN["roh"] = None
            n = len(robot.greifen.griffe)
            return (f"Kalibriergriff {n} gespeichert (Werkzeug {e.griffe[-1][5]:+.0f}° gedreht; "
                    f"{entlang:+.0f} mm entlang, {quer:+.0f} mm quer, {hoehe:.0f} mm "
                    f"über dem Tisch, beim Anheben {'gehalten' if held else 'NICHT gehalten'}). "
                    + (f"Empfohlen {greifen.ANZAHL_GRIFFE}, über den Tisch verteilt: Werkzeug woanders hinlegen, "
                       f"„zeigen“, Arm locker, führen, Greifen." if n < greifen.ANZAHL_GRIFFE else
                       "Gilt sofort: der Versatz kommt jetzt von den nächstgelegenen Kalibriergriffen."))
        if action == "anfahren":
            if not e.punkte:
                return "Keine Punkte eingemessen."
            punkte = [list(q) for q in e.punkte]
            robot.calibrating = True

            def fahren():
                try:
                    with robot._arm_lock:
                        for i, (_, _, x, y, z) in enumerate(punkte):
                            GREIFEN["msg"] = f"Punkt {i + 1}/{len(punkte)}: Greifer 15 mm über der Marke …"
                            arm.schwenken(x, y, z + 60, spd=roarm.SPEED_APPROACH, immer=True)  # über die Achse
                            arm.move(x, y, z + 15, spd=roarm.SPEED_DOWN)
                            time.sleep(2.0)
                            arm.move(x, y, z + 60, spd=roarm.SPEED_DOWN)
                        arm.rest()
                    GREIFEN["msg"] = "Alle Punkte angefahren. Stand der Greifer jeweils mittig über der Marke?"
                except Exception as exc:
                    GREIFEN["msg"] = f"Arm-Fehler: {exc}"
                    robot._arm_failed(exc)
                finally:
                    robot.calibrating = False
            threading.Thread(target=fahren, daemon=True).start()
            return "Fahre die Punkte an …"
        if action == "test":
            from brain import PICK_TRIES, PUSH_TRIES
            name = data.get("name")
            if not e.fertig:
                return "Erst einmessen."
            if robot.tools().get(name) is None:
                return f"{name} gerade nicht erkannt."
            if (problem := robot.grasp_problem(name)) in ("wide", "zone"):
                return f"{name}: " + ("zu breit für den Greifer." if problem == "wide" else "liegt in einer Sperrzone.")
            test = GREIFEN["test"] = {"werkzeug": name, "versatz": None, "greifpunkt": None, "ziel": None,
                                      "arm_unten": None, "gehalten": None, "drehungen": []}
            GREIFEN["bilder"] = []
            stamp = time.strftime("%Y%m%d-%H%M%S")
            robot.calibrating = True

            def bild(label):
                import cv2
                p = arm.position()
                if label.startswith("unten") and p:
                    test["arm_unten"] = [round(v, 1) for v in p]
                img = _markieren(robot, robot.table_raw_frame().copy(), test["greifpunkt"], test["ziel"], p)
                text = f"{label}: Arm " + (" / ".join(f"{v:.0f}" for v in p) if p else "?") + " mm"
                cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
                cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                jpeg = cv2.imencode(".jpg", img)[1].tobytes()
                GREIFEN["bilder"].append((label, jpeg))
                os.makedirs(GRASPLOG, exist_ok=True)
                with open(os.path.join(GRASPLOG, f"{stamp}-{name}-{len(GREIFEN['bilder'])}.jpg"), "wb") as f:
                    f.write(jpeg)

            def drehen():
                """Zu schräg: wie im Auftrag drehen (bis PUSH_TRIES Stöße, jeder aus der neu erkannten Lage)."""
                for k in range(PUSH_TRIES):
                    if robot.grasp_problem(name) != "skew":
                        return True
                    lage = robot._werkzeuglage(name)
                    plan = greifen.stoss_plan(*lage) if lage else None
                    if plan is None:
                        return False
                    vorher = robot.skew_deg(name)
                    robot._stoss(arm, plan)
                    robot.tools()  # Arm ist in Ruhepose: neu erkennen
                    nachher = robot.skew_deg(name)
                    test["drehungen"].append([round(vorher or 0), None if nachher is None else round(nachher)])
                    bild(f"gedreht ({k + 1}): {vorher:.0f}° → " + ("?" if nachher is None else f"{nachher:.0f}°"))
                    if nachher is None:
                        break  # Werkzeug nicht mehr erkannt
                return robot.grasp_problem(name) != "skew"

            def run():
                try:
                    with robot._arm_lock:
                        bild("vorher")
                        if not drehen():
                            GREIFEN["msg"] = (f"Greiftest {name}: liegt zu schräg, Drehen hat nicht gereicht "
                                              f"({test['drehungen'] or 'kein Stoß möglich'}).")
                            arm.rest()
                            return
                        test["versuche"] = 0
                        for versuch in range(PICK_TRIES):  # Fehlgriff: Ruhepose, neu erkennen, nochmal (wie "bring")
                            pos = robot.tools().get(name)
                            if pos is None:
                                GREIFEN["msg"] = f"Greiftest {name}: nicht mehr erkannt (Versuch {versuch + 1})."
                                arm.rest()
                                return
                            roh = e.roh(pos[0] * 1000, pos[1] * 1000)
                            winkel = robot.werkzeug_winkel(name)
                            target = e.ziel(pos[0] * 1000, pos[1] * 1000, winkel)
                            test["greifpunkt"] = [round(v, 1) for v in roh]
                            test["ziel"] = [round(v, 1) for v in target]
                            test["versatz"] = [round(v, 1) for v in e.versatz_bei(*roh[:2], winkel)]
                            test["winkel"] = None if winkel is None else round(winkel, 1)
                            test["versuche"] = versuch + 1
                            ok = test["gehalten"] = arm.pick(*target, schritt=bild)
                            test["korrektur"] = getattr(arm, "korrektur", None)
                            if ok:
                                break
                            arm.grip(False)
                            arm.rest()
                            bild(f"Fehlgriff {versuch + 1}")
                        if ok:
                            ablage = target
                            if data.get("umsetzen"):  # Serie: woanders ablegen, jeder Versuch an einer neuen Stelle
                                import random
                                andere = [(q[0] * 1000, q[1] * 1000)
                                          for n, q in robot.tools(max_age=30).items() if n != name]
                                frei = greifen.ablageplatz(e.punkte, andere, random.Random(),
                                                           [greifen.sperrzone(z) for z in e.sperrzonen if len(z) >= 3])
                                if frei:
                                    ablage = (*frei, e.tisch_z(*frei) + e.versatz_bei(*frei)[2])
                            test["ablage"] = [round(v, 1) for v in ablage]
                            time.sleep(1.0)
                            arm.place(*ablage)
                            arm.rest()
                    with open(os.path.join(GRASPLOG, "greiftests.jsonl"), "a") as f:
                        f.write(json.dumps({"zeit": stamp, **test}) + "\n")
                    d = "–"
                    if test["arm_unten"]:
                        d = f"{math.dist(test['arm_unten'][:2], target[:2]):.0f} mm"
                    gedreht = f"{len(test['drehungen'])}× gedreht {test['drehungen']}; " if test["drehungen"] else ""
                    GREIFEN["msg"] = (f"Greiftest {name}: {gedreht}Greifpunkt x {roh[0]:.0f} / y {roh[1]:.0f}, Tisch z "
                                      f"{roh[2]:.0f}; Versatz hier quer {test['versatz'][0]:+.0f} / entlang "
                                      f"{test['versatz'][1]:+.0f} / Höhe {test['versatz'][2]:.0f} → Ziel x {target[0]:.0f} / y {target[1]:.0f} / z "
                                      f"{target[2]:.0f} mm; Arm unten {d} vom Ziel (nachkorrigiert um "
                                      f"{test['korrektur']} mm); Versuch {test['versuche']}/{PICK_TRIES}: "
                                      + ("gehalten." if ok else "daneben (Greifer ganz zu)."))
                    log(GREIFEN["msg"])
                except Exception as exc:
                    GREIFEN["msg"] = f"Arm-Fehler: {exc}"
                    robot._arm_failed(exc)
                finally:
                    robot.calibrating = False
            threading.Thread(target=run, daemon=True).start()
            return f"Greiftest {name} läuft …"
    raise ValueError("Unbekannte Aktion.")


def greifen_page():
    tools = "".join(f'<option>{t}</option>' for t in TOOLS)
    return html("Greifen", f"""<style>
main{{padding-bottom:0}}
.greifen{{display:grid;grid-template-columns:minmax(0,3fr) minmax(300px,2fr);gap:1rem;height:calc(100vh - 6rem)}}
.greifen>.kamera{{overflow:hidden}} .greifen>.kamera img{{width:100%;height:auto;display:block}}
.greifen>.bedienung{{overflow-y:auto;padding-right:.5rem;padding-bottom:6rem}}
#testbilder img{{width:100%;margin-bottom:.5rem}}
@media (max-width:800px){{.greifen{{display:block;height:auto}}
 .greifen>.kamera{{position:sticky;top:0;z-index:5;background:var(--pico-background-color)}}
 .greifen>.kamera img{{max-height:45vh;object-fit:contain}}}}
</style>
<div class=greifen><div class=kamera><img id=bild src="/greifen.jpg" alt="Tischkamera" style="cursor:crosshair">
<small class=hint>lila = Greifpunkt · rotes Kreuz = Zielbefehl · türkis = Arm laut Rückmeldung (auf Tischhöhe projiziert)</small></div>
<div class=bedienung><h2>Greifen einmessen</h2><p id=info class=hint></p>
<p id=msg class=msg role=status style="position:fixed;left:1rem;right:1rem;bottom:1rem;z-index:10;margin:0;
 border:2px solid var(--pico-primary);font-weight:600"></p>
<fieldset><legend>Klick ins Bild setzt</legend>
<label><input type=radio name=modus value=marke checked> Einmess-Marke</label>
<label><input type=radio name=modus value=greifpunkt> Greifpunkt am gewählten Werkzeug</label></fieldset>
<details open><summary><strong>1 · Punkte</strong></summary>
<p class=hint><b>Kamera verrutscht?</b> Arm in Ruhepose, „Kamera neu einmessen“ – fertig, ohne Führen.</p>
<div class=actions><button data-a=kamera_neu>Kamera neu einmessen</button>
<button class=secondary data-a=anfahren>Punkte anfahren (Kontrolle)</button></div>
<p class=hint><b>Erstes Mal / Tisch neu:</b> Arm in Ruhepose, „Punkte im Bild suchen“ (gelbe Quadrate). Für jeden
Punkt: Arm festhalten, „Arm locker“, Greifermitte (zwischen den Backen) genau auf den Punkt, „Punkt übernehmen“.
Ein Punkt, der schon gemessen ist, wird dabei ersetzt. Ohne Einmessung oder bei Zweifel: Punkt vorher im Bild
anklicken. Rote Punkte (Restfehler über 5 mm) neu messen.</p>
<div class=actions><button class=secondary data-a=marken>Punkte im Bild suchen</button>
<button data-a=locker>Arm locker</button><button data-a=punkt>Punkt übernehmen</button>
<button class=secondary data-a=fest>Arm fest</button></div>
<div class=actions><button class="secondary outline" data-a=punkt_weg>Letzten Punkt löschen</button>
<button class="secondary outline" data-a=punkte_neu>Alle Punkte löschen</button></div></details>
<details open><summary><strong>Leerer Tisch</strong></summary>
<p class=hint>Alle Werkzeuge vom Tisch, Arm in Ruhepose, dann merken. Die Erkennung vergleicht danach mit diesem Bild:
Maserung und der Schatten des ruhenden Arms zählen nicht mehr. Nach Licht- oder Kamera-Änderung neu merken.</p>
<div class=actions><button class=secondary data-a=leer>Leeren Tisch merken</button></div></details>
<details open><summary><strong>Greifpunkt festlegen</strong></summary>
<p class=hint>Werkzeug wählen, „zeigen“, oben „Greifpunkt“ wählen und im Bild auf die Stelle klicken, an der gegriffen
werden soll (z. B. Ratsche: am Griff). Jeder Klick kommt dazu: das Werkzeug auch mal gewendet/andersherum hinlegen,
„zeigen“, wieder klicken. Gilt ab sofort für Greiftest und Aufträge.</p>
<div class=actions><button class="secondary outline" data-a=greifpunkte_weg>Greifpunkte dieses Werkzeugs löschen</button></div></details>
<details open><summary><strong>2 · Kalibriergriffe (über den Tisch verteilt, je Platz 2 Lagen)</strong></summary>
<p class=hint>Werkzeug hinlegen, „zeigen“: lila Kreis = Clankis Greifpunkt. Arm festhalten, „Arm locker“, Greifer so
hinführen, wie er das Werkzeug dort greifen soll, „Greifen“. Jeder Griff zählt sofort (blaue Punkte G1…); der
Versatz an einer Stelle kommt von den nächstgelegenen Griffen – nach Ort und Schräglage. Je Platz zwei Lagen:
Werkzeug etwa 20° nach links und 20° nach rechts gedreht (nicht mehr als ~40°, sonst schiebt Clanki es vorher).
Ein neuer Griff an fast derselben Stelle und Lage ersetzt den alten.</p>
<div class=actions><select id=werkzeug>{tools}</select><button class=secondary data-a=zeigen>zeigen</button>
<button data-a=locker>Arm locker</button><button data-a=greifen>Greifen</button></div>
<div class=actions><button class="secondary outline" data-a=griffe_weg>Griffe und Versatz verwerfen</button></div></details>
<details open><summary><strong>Hand einmessen (Übergabe)</strong></summary>
<p class=hint>Eine Person hält die Hand ruhig vor Clanki hin, Arm in Ruhepose: „Hand merken“. Dann Arm festhalten,
„Arm locker“, Greifer an die Handfläche führen, „Hand übernehmen“. 3–5 verschiedene Handpositionen (links, rechts,
näher, weiter, höher). Clanki rechnet die mittlere Abweichung künftig auf jede erkannte Hand drauf.</p>
<div class=actions><button data-a=hand_merken>Hand merken</button><button data-a=locker>Arm locker</button>
<button data-a=hand_uebernehmen>Hand übernehmen</button><button class=secondary data-a=fest>Arm fest</button></div>
<div class=actions><button class="secondary outline" data-a=hand_weg>Hand-Einmessung löschen</button></div></details>
<details open><summary><strong>Sperrzonen</strong></summary>
<p class=hint>Arm festhalten, „Arm locker“, Greifer an die äußeren Ecken/Kanten des Hindernisses führen (an der
höchsten Stelle mindestens einmal), je „Sperrpunkt übernehmen“, dann „Sperrzone speichern“. Die Zone reicht vom Tisch
bis zum höchsten Punkt, rundum und darüber kommen 1,5 cm Abstand dazu. Der Arm fährt nie hinein; ein Werkzeug darin
wird erkannt, aber nicht gegriffen.</p>
<div class=actions><button data-a=locker>Arm locker</button><button data-a=sperr_punkt>Sperrpunkt übernehmen</button>
<button data-a=sperr_speichern>Sperrzone speichern</button><button class=secondary data-a=fest>Arm fest</button></div>
<div class=actions><button class="secondary outline" data-a=sperr_verwerfen>Angefangene verwerfen</button>
<button class="secondary outline" data-a=sperr_weg>Alle Sperrzonen löschen</button></div></details>
<details open><summary><strong>3 · Greiftest</strong></summary>
<p class=hint>Clanki greift das gewählte Werkzeug mit der Einmessung, hebt es an und legt es wieder ab.</p>
<div class=actions><button class=secondary data-a=erkennen>Werkzeuge erkennen</button>
<button data-a=test>Greiftest</button></div>
<pre id=testwerte hidden style="white-space:pre-wrap"></pre><div id=testbilder></div></details></div></div>
<script>
const post = (a, extra = {{}}) => fetch("/greifen", {{method: "POST", headers: {{"Content-Type": "application/json"}},
  body: JSON.stringify({{action: a, name: werkzeug.value, ...extra}})}}).then(r => r.json()).then(show);
function show(s) {{
  msg.textContent = s.msg || "";
  msg.hidden = !s.msg;
  const p = s.punkte.map((f, i) => `${{i + 1}}: ${{f === null ? "–" : f + " mm"}}`).join(" · ");
  info.textContent = `${{s.fertig ? "Eingemessen" : "Nicht eingemessen"}} · Punkte ${{p || "keine"}} · Versatz quer ` +
    `${{s.versatz[0]}} / entlang ${{s.versatz[1]}} / Höhe ${{s.versatz[2]}} mm (Mittel) · Kalibriergriffe ${{s.griffe}}/5` +
    ` · Sperrzonen ${{s.sperrzonen}} · Hand ${{s.hand}}× (${{s.hand_versatz.join(" / ")}} mm)` + (s.sperr_entwurf ? ` (+${{s.sperr_entwurf}} Punkte angefangen)` : "") +
    (s.locker ? " · Motoren LOCKER" : "") + (s.laeuft ? " · Arm fährt" : "") +
    (s.werkzeuge.length ? " · erkannt: " + s.werkzeuge.join(", ") : "");
  testwerte.hidden = !s.test;
  const j = v => v ? v.join(" / ") : "–";
  if (s.test) testwerte.textContent = `Greiftest ${{s.test.werkzeug}}\nGreifpunkt (lila)  x/y/Tisch-z: ${{j(s.test.greifpunkt)}} mm\n` +
    `Versatz hier quer/entlang/Höhe: ${{j(s.test.versatz)}} mm\nZielbefehl (rot)   x/y/z: ${{j(s.test.ziel)}} mm\n` +
    `Arm unten gemeldet x/y/z: ${{j(s.test.arm_unten)}} mm\nGedreht: ${{(s.test.drehungen || []).map(d => d.join("°→") + "°").join(", ") || "–"}}\n` +
    `gehalten: ${{s.test.gehalten === null ? "läuft …" : s.test.gehalten ? "ja" : "nein"}}`;
  if (testbilder.children.length !== s.bilder.length)
    testbilder.innerHTML = s.bilder.map((l, i) => `<figure><img src="/greifen/bild/${{i}}.jpg?t=${{Date.now()}}"><figcaption>${{i + 1}}. ${{l}}</figcaption></figure>`).join("");
}}
for (const b of document.querySelectorAll("[data-a]")) b.addEventListener("click", () => post(b.dataset.a));
bild.addEventListener("click", e => {{
  const r = bild.getBoundingClientRect();
  post("klick", {{x: (e.clientX - r.left) * bild.naturalWidth / r.width, y: (e.clientY - r.top) * bild.naturalHeight / r.height,
    modus: document.querySelector("[name=modus]:checked").value}});
}});
setInterval(() => {{
  const next = new Image();
  next.onload = () => bild.src = next.src;
  next.src = "/greifen.jpg?t=" + Date.now();
  fetch("/greifen/status").then(r => r.json()).then(show);
}}, 800);
</script>""", here="/greifen")


def serve(robot, port, wake=None, stop=None, command=None, abort=None, brain=None, *, host="::", manual_drive=None):
    """Weboberfläche: Stream, Steuern, Anlernen, Greifen."""
    import json
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import parse_qs, urlparse

    if brain is None:  # standalone real_robot.py --http
        from brain import Brain
        brain = Brain(robot)
    if hasattr(robot, "vision_brain"):
        robot.vision_brain = brain
    if getattr(robot, "vision_mode", "auto") == "off":
        robot.set_vision_mode("auto")  # ponytail: Schalter gibt es im Browser nicht mehr; Erkennung läuft immer
    streams = {path: JpegStream(view, robot) for path, view in
               (("/front", compose), ("/table", compose_table), ("/map", compose_map))}

    class Handler(BaseHTTPRequestHandler):
        def _body(self, data, kind, status=200):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, data, status=200):
            self._body(json.dumps(data).encode(), "application/json", status)

        def _html(self, page):
            self._body(page.encode(), "text/html; charset=utf-8")

        def _back(self, to="/"):
            self.send_response(303)
            self.send_header("Location", to)
            self.end_headers()

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/status":
                self._json({"text": status_text(robot, brain)})
            elif path == "/pico.css":  # Pico liegt im Repo: Seiten sehen auch ohne Internet gut aus
                with open(os.path.join(WEB, "pico.min.css"), "rb") as f:
                    self._body(f.read(), "text/css")
            elif path == "/stop":  # auch per GET, z. B. als Lesezeichen
                self._stop()
            elif path == "/wake":
                if wake:
                    wake()
                self._back()
            elif path == "/calibrate":  # Vorderkamera gegen LiDAR kalibrieren
                if not CAL_STATUS["text"].startswith("Kalibrierung: noch"):
                    CAL_STATUS["text"] = "Kalibrierung startet"
                    threading.Thread(target=calibrate, args=(robot,), daemon=True).start()
                self._back()
            elif path == "/map/reset":  # neue Karte, aktuelle Stelle wird (0, 0)
                from slam import Slam
                robot.slam = Slam()
                self._back()
            elif path == "/drive":
                self._html(drive_page())
            elif path == "/teach":
                if teach_snapshot(robot):
                    self._html(teach_page())
                else:
                    self._html(html("Anlernen", note("Kein Tischbild verfügbar.", warn=True), here="/teach"))
            elif path == "/teach.jpg":  # das beim Seitenaufruf eingefrorene Bild
                self._body(TEACH.get("jpg", b""), "image/jpeg")
            elif path == "/greifen":
                self._html(greifen_page())
            elif path == "/greifen.jpg":
                try:
                    self._body(greifen_bild(robot), "image/jpeg")
                except Exception as exc:
                    self._json({"error": str(exc)}, 503)
            elif path == "/greifen/status":
                self._json(greifen_status(robot))
            elif path.startswith("/greifen/bild/"):
                try:
                    self._body(GREIFEN["bilder"][int(path.rsplit("/", 1)[1].split(".")[0])][1], "image/jpeg")
                except (ValueError, IndexError):
                    self._json({"error": "Kein Bild."}, 404)
            elif path in streams:
                self._mjpeg(path)
            else:
                self._html(PAGE)

        def _mjpeg(self, path):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            if path == "/table":
                robot.table_watchers = getattr(robot, "table_watchers", 0) + 1
            try:
                while True:
                    self.wfile.write(streams[path].frame())
                    time.sleep(1 / STREAM_FPS)  # reicht zum Zuschauen und schont WLAN und CPU
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass  # Browser zu
            finally:
                if path == "/table":
                    robot.table_watchers -= 1

        def _stop(self):
            """Stopp aus dem Browser: wie das gesprochene "stopp" - Räder aus, Auftrag abbrechen."""
            robot.drive(0, 0)
            if stop:
                stop()
            else:
                robot.cancel_arm_activity()
            log("Stopp aus dem Browser")
            self._body("Gestoppt".encode(), "text/plain; charset=utf-8")

        def do_POST(self):
            url = urlparse(self.path)
            size = int(self.headers.get("Content-Length", 0))
            if size > 65536:
                self._json({"error": "Anfrage zu groß."}, 413)
                return
            raw = self.rfile.read(size)
            if url.path == "/stop":
                self._stop()
            elif url.path == "/reset":
                if arm := getattr(robot, "arm_dev", None):
                    arm.torque(True)  # auch wenn die Seite Greifen ihn gelöst hatte
                self._body(brain.reset().encode(), "text/plain; charset=utf-8")
            elif url.path == "/drive":
                try:
                    q = {k: float(v[0]) for k, v in parse_qs(url.query).items()}
                    forward, turn = q.get("forward", 0), q.get("turn", 0)
                    if forward not in (-1, 0, 1) or turn not in (-1, 0, 1):
                        raise ValueError("Ungültige Fahrtrichtung.")
                except ValueError as exc:
                    self._json({"error": str(exc)}, 400)
                    return
                speed = brain.follow_settings["speed"]
                v, w = forward * speed, turn * speed * 4
                if manual_drive is not None:
                    if manual_drive(v, w) is False:
                        self._json({"error": "Fahrt derzeit gesperrt."}, 409)
                        return
                else:
                    if (v or w) and abort:
                        abort()  # laufenden Auftrag abbrechen, sonst steuern zwei gleichzeitig
                    robot.drive(v, w)
                self.send_response(204)
                self.end_headers()
            elif url.path == "/cmd" and command:  # Auftrag per Knopf, wie getippt (bring <werkzeug>, come, …)
                self._body(str(command(raw.decode())).encode(), "text/plain; charset=utf-8")
            elif url.path == "/teach":
                form = {k: v[0] for k, v in parse_qs(raw.decode()).items()}
                self._html(html("Anlernen", f"""<h2>Werkzeuge anlernen</h2>{note(teach_save(robot, form))}
<div class=actions><a role=button href="/teach">Nochmal</a></div>""", here="/teach"))
            elif url.path == "/greifen":
                try:
                    data = json.loads(raw or b"{}")
                    with greifen_lock:
                        GREIFEN["msg"] = greifen_aktion(robot, brain, data.get("action"), data)
                except Exception as exc:  # jede Meldung gehört auf die Seite, nicht in einen 500er
                    GREIFEN["msg"] = f"Fehler: {exc}"
                self._json(greifen_status(robot))
            else:
                self._json({"error": "Unbekannt."}, 404)

        def log_message(self, *args):
            pass

    class DualStack(ThreadingHTTPServer):
        address_family = socket.AF_INET6  # "::" nimmt unter Linux IPv6 und IPv4; NetBird-Namen lösen auch auf IPv6 auf

    greifen_lock = threading.Lock()  # Schritte der Seite Greifen nacheinander, auch bei Doppelklick
    server = DualStack((host, port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def refresh_tools():  # Werkzeugerkennung für die Tischansicht, nur solange jemand zuschaut
        while server.fileno() >= 0:
            # nur bei ruhendem Arm: während einer Fahrt hielt sie Arm und Schatten für Zangen (06.12.)
            if (getattr(robot, "table_watchers", 0) > 0 and getattr(robot, "vision_mode", "auto") != "off"
                    and robot.arm == "home" and not robot.busy()):
                robot.tools(max_age=TABLE_REFRESH)
            time.sleep(TABLE_REFRESH)
    threading.Thread(target=refresh_tools, daemon=True).start()
    log(f"Stream: http://<pi>:{server.server_port}/")
    return server


def live(args):
    """Konsole: Person + Freiraum vorn. --show/--full: Fenster am Pi, --http [PORT]: Stream fürs Netz."""
    from lidar import sector
    robot = RealRobot()
    robot.set_vision_mode("on")
    if "--http" in args:
        i = args.index("--http")
        serve(robot, int(args[i + 1]) if i + 1 < len(args) and args[i + 1].isdigit() else 8080)
    show = "--show" in args or "--full" in args
    if show:
        import cv2
        cv2.namedWindow("Clanki", cv2.WINDOW_NORMAL)
        if "--full" in args:
            cv2.setWindowProperty("Clanki", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    last = 0.0
    while True:
        if time.monotonic() - last > 0.5:
            p = robot.person()
            who = f"Person {math.degrees(p[0]):+4.0f} Grad in {p[1]:.2f} m" if p else "keine Person"
            print(f"{who:30s}  frei vorn {sector(robot.scan(), 0):.2f} m", flush=True)
            last = time.monotonic()
        if not show:
            time.sleep(0.1)
            continue
        cv2.imshow("Clanki", compose(robot))
        if cv2.waitKey(30) & 0xFF == ord("q"):
            break
    robot.stop()


def person_in_scan(scan, background, guess, window=math.radians(30), margin=0.85, lo=0.5):
    """(winkel, distanz) des LiDAR-Sektors nahe guess, der deutlich näher als der Hintergrund ist
    (dort steht die Person, nicht Möbel/Wand); der Richtung nach nächstgelegene Kandidat, sonst None."""
    hits = [(abs(math.remainder(a - guess, 2 * math.pi)), a, d) for (a, d), (_, bg) in zip(scan, background)
            if lo <= d < bg * margin and abs(math.remainder(a - guess, 2 * math.pi)) <= window]
    return (min(hits)[1], min(hits)[2]) if hits else None


def background_of(scans):
    """Hintergrund je Sektor = Median über alle Scans (die Person bewegt sich, Möbel nicht)."""
    return [(scans[0][i][0], sorted(s[i][1] for s in scans)[len(scans) // 2]) for i in range(len(scans[0]))]


def fit_front(samples, outlier_deg=8.0):
    """[(x im Bild -1..1 links +, Boxhöhe/Bildhöhe, LiDAR-Winkel rad, LiDAR-Abstand m)]
    -> (Sichtfeld °, Verdrehung °, Abstandsfaktor) per Ausgleichsgerade winkel = k·x + b; None bei zu wenig Daten.
    Robust (RANSAC): die Gerade durch zwei Messungen, zu der die meisten anderen passen (± outlier_deg),
    dann Ausgleich nur über diese. Fehlzuordnungen (Möbel statt Person) kommen oft gehäuft vor und hatten
    die alte Variante (schlechtesten Punkt verwerfen) mitgezogen."""
    import itertools
    if _fit_line(samples) is None:
        return None
    deg = [math.degrees(s[2]) for s in samples]
    best, best_spots = [], 0
    for i, j in itertools.combinations(range(len(samples)), 2):
        dx = samples[j][0] - samples[i][0]
        if abs(dx) < 0.3:
            continue
        k = (deg[j] - deg[i]) / dx
        if k <= 0:  # links im Bild ist links vom Roboter: Steigung muss positiv sein
            continue
        b = deg[i] - k * samples[i][0]
        inl = [s for s, d in zip(samples, deg) if abs(d - (k * s[0] + b)) <= outlier_deg]
        # gezählt werden verschiedene Stellen, nicht Messungen: wer (oder ein Möbelstück) lange an einer Stelle
        # steht, liefert viele gleiche Messungen und würde sonst die Gerade bestimmen
        spots = len({(round(s[0], 1), round(math.degrees(s[2]))) for s in inl})
        if spots > best_spots:
            best, best_spots = inl, spots
    return _fit_line(best)


def _fit_line(samples):
    xs = [x for x, *_ in samples]
    if len(samples) < 8 or max(xs) - min(xs) < 0.8:
        return None
    n, mx = len(samples), sum(xs) / len(samples)
    ys = [math.degrees(a) for _, _, a, _ in samples]
    my = sum(ys) / n
    k = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    ks = sorted(d * h for _, h, _, d in samples)
    return 2 * k, my - k * mx, ks[n // 2]


CAL_STATUS = {"text": ""}  # für die Einblendung im Stream
CHAT = collections.deque(maxlen=4)  # letzte Gesprächszeilen (Du/Clanki) für die Einblendung


def calibrate(robot=None, seconds=25):
    from brain import VISION_OFF_MESSAGE
    own = robot is None
    robot = robot or RealRobot()
    with robot._vision_lock:
        if robot.vision_mode == "off":
            CAL_STATUS["text"] = VISION_OFF_MESSAGE
            return
        if robot.front_calibrating:
            return
        robot.front_calibrating = True
    try:
        _calibrate_front(robot, seconds)
    finally:
        with robot._vision_lock:
            robot.front_calibrating = False
        if own:
            robot.stop()


def _calibrate_front(robot, seconds):
    global FRONT_HFOV, FRONT_OFFSET
    import json
    import vision
    raw, samples, end = [], [], time.monotonic() + seconds
    generation = robot._vision_generation
    brain = getattr(robot, "vision_brain", None)
    def waiting_for_recipient():
        if brain is not None and brain.state == "WAIT_RECIPIENT":
            CAL_STATUS["text"] = "Frontkalibrierung abgebrochen. Die Übergabe wartet auf dieselbe Person."
            return True
        return False

    if waiting_for_recipient():
        return
    print(f"{seconds} s: in 1,5–3 m Abstand langsam von ganz links nach ganz rechts gehen (gern auch zurück), "
          "sonst niemand im Bild.", flush=True)
    while time.monotonic() < end and robot._vision_generation == generation:
        time.sleep(0.15)
        if waiting_for_recipient():
            return
        view = robot.front_view
        if not view:
            continue
        frame, dets, _ = view
        people = [d for d in dets if d["name"] == "person"]
        if len(people) != 1:  # bei mehreren Personen ist die Zuordnung zum LiDAR unsicher
            continue
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = people[0]["box"]
        x = -((x1 + x2) / 2 - w / 2) / (w / 2)  # links positiv, wie der LiDAR
        if y1 < 2 or y2 > h - 2:  # angeschnittene Person: Boxhöhe taugt nicht für den Abstand
            continue
        raw.append((float(x), float((y2 - y1) / h), robot.scan()))
        CAL_STATUS["text"] = f"Kalibrierung: noch {end - time.monotonic():.0f} s, {len(raw)} Bilder"
    # Zuordnung erst hinterher: der Hintergrund (Möbel, Wände) ergibt sich aus allen Scans zusammen
    background = background_of([sc for *_, sc in raw]) if raw else []
    for x, hf, sc in raw:
        m = person_in_scan(sc, background, math.radians(x * FRONT_HFOV / 2 + FRONT_OFFSET))
        if m:
            samples.append((x, hf, *m))
            print(f"  Bild {x:+.2f}  LiDAR {math.degrees(m[0]):+5.1f}° {m[1]:.2f} m", flush=True)
    if robot._vision_generation != generation:
        CAL_STATUS["text"] = "Kalibrierung abgebrochen: Erkennungsmodus geändert."
        return
    fit = fit_front(samples)
    if waiting_for_recipient():
        return
    if not fit:
        CAL_STATUS["text"] = f"Kalibrierung: zu wenig Messungen ({len(samples)}), nochmal"
        print(CAL_STATUS["text"], flush=True)
        return
    FRONT_HFOV, FRONT_OFFSET, vision.PERSON_K = map(float, fit)  # Hailo liefert NumPy-Zahlen, json will float
    vision.CAM_HFOV = math.radians(FRONT_HFOV)
    json.dump({"hfov": FRONT_HFOV, "offset": FRONT_OFFSET, "person_k": vision.PERSON_K}, open(CALIB_FRONT, "w"), indent=1)
    CAL_STATUS["text"] = (f"Kalibriert: Sichtfeld {FRONT_HFOV:.0f} Grad, Verdrehung {FRONT_OFFSET:+.1f} Grad, "
                          f"Abstandsfaktor {vision.PERSON_K:.2f} ({len(samples)} Messungen)")
    print(CAL_STATUS["text"], flush=True)


if __name__ == "__main__" and sys.argv[1:2] == ["calibrate"]:
    calibrate()
elif __name__ == "__main__" and sys.argv[1:2] == ["live"]:
    live(sys.argv[2:])
elif __name__ == "__main__":
    # Selbsttest der Abstands-Fusion (ohne Hardware)
    from lidar import to_bins
    scan = to_bins([(15, 358.0, 1200), (15, 2.0, 1250), (15, 90.0, 400)])  # Person ~vorn in 1,2 m, Wand rechts
    assert abs(fuse(0.0, 2.0, scan) - 1.2) < 1e-9          # LiDAR schlägt die grobe Kameraschätzung
    assert fuse(math.radians(45), 3.0, scan) == 3.0        # dort kein Echo -> Kameraschätzung
    assert abs(fuse(math.radians(-90), 0.6, scan) - 0.4) < 1e-9
    assert fuse(0.0, 6.0, scan) == 6.0                     # 1,2 m passt nicht zu ~6 m: Hindernis davor, ignorieren
    assert abs(fuse(0.0, 3.4, [(0.0, 0.6)], cut=True) - 0.6) < 1e-9  # nah, nur Bauch im Bild: LiDAR gilt
    assert fuse(0.0, 3.4, [(0.0, 0.6)]) == 3.4             # ganze Person im Bild: 0,6 m wäre etwas davor
    # LiDAR-Verfolgung aus der Nähe: folgt der Person, nicht der Wand dahinter, und lässt los, wenn sie weg ist
    room = [(math.radians(a), 3.0) for a in range(-180, 180, 5)]
    assert track((0.0, 0.8), room + [(math.radians(5), 0.7)]) == (math.radians(5), 0.7)
    assert track((0.0, 0.8), room) is None
    assert track((0.0, 2.5), room + [(0.0, 2.5)]) is None  # weit weg: das kann die Kamera
    # Die Kamera blickt zur Übergabeseite: Eine Hand mittig im Bild liegt hinter der Armbasis.
    from types import SimpleNamespace
    fake = SimpleNamespace(_hand=((640, 480), (960, 1280), time.monotonic()), person=lambda: (0.0, 0.6 + HAND_AHEAD),
                           lidar=SimpleNamespace(points=[]))
    x, y, z = RealRobot.hand_target(fake)
    off = math.radians(FRONT_OFFSET)  # kalibrierte Verdrehung der Kamera verschiebt die Mitte etwas
    b = math.radians(BASIS_NULL_GRAD)
    zurueck = lambda x, y: (x * math.cos(b) - y * math.sin(b), x * math.sin(b) + y * math.cos(b))
    x, y = zurueck(x, y)  # in den ursprünglichen Aufbau zurückdrehen
    want = 0.33 - 0.6
    assert x < 0 and abs(x - want * 1000) < 30 and abs(math.atan2(y, -x)) < abs(off) + 0.12, (x, y, z)
    fake._hand = ((1100, 300), (960, 1280), time.monotonic())  # Hand rechts oben im Bild
    x2, y2, z2 = RealRobot.hand_target(fake)
    x2, y2 = zurueck(x2, y2)
    assert y2 > y and z2 >= z, (x2, y2, z2)
    # aktive Hand = die nähere laut LiDAR; fast gleich weit -> None (Unterarm-Regel)
    import numpy as np
    k = np.zeros((17, 3), np.float32)
    for i, (px, py) in {5: (560, 300), 6: (720, 300), 7: (540, 400), 8: (740, 400), 9: (500, 450), 10: (780, 450)}.items():
        k[i] = (px, py, 0.9)
    richtung = lambda px: -(px - 640) / 640 * math.radians(FRONT_HFOV) / 2 + math.radians(FRONT_OFFSET)
    nah = SimpleNamespace(front_person={"kpts": k}, lidar=SimpleNamespace(points=[(richtung(795), 0.5), (richtung(486), 0.8)]))
    assert RealRobot._naechste_hand(nah, (720, 1280))[1] == 1
    nah.lidar.points = [(richtung(795), 0.82), (richtung(486), 0.8)]
    assert RealRobot._naechste_hand(nah, (720, 1280)) is None
    fake._hand = ((640, 480), (960, 1280), time.monotonic() - 5)
    fake.person = lambda: None
    assert RealRobot.hand_target(fake) is None  # alte Sichtung, keine Person: nichts
    # LiDAR: Körper bei 1,0 m (viele Punkte), Hand 0,7 m bei +3° -> Hand gilt, auch ohne Hand im Kamerabild
    body = [(math.radians(a / 2), 1.0) for a in range(-20, 21)]
    assert lidar_hand(body + [(math.radians(3), 0.7)], 0.0)[:2] == (math.radians(3), 0.7)
    fake.person = lambda: (0.0, 1.0)
    fake.lidar.points = body + [(math.radians(3), 0.7)]
    x, y, z = RealRobot.hand_target(fake)
    assert abs(z - min(max(LIDAR_Z + HAND_ABOVE, HAND_Z[0]), HAND_Z[1]) * 1000) < 1, z  # in die Armhöhe geklemmt
    fake.lidar.points = body  # nichts vor dem Körper, keine Hand im Bild -> Standardpose
    assert RealRobot.hand_target(fake) is None
    # Hand folgen: Zittern unter HAND_FOLLOW_MM (hier 30 mm) ignorieren, echte Bewegung (250 mm) anteilig nachfahren,
    # bis das Werkzeug wieder näher als HAND_FOLLOW_MM an der Hand ist; nach Loslassen aufhören
    moves, targets = [], [(300, 0, 100), (330, 0, 100)] * 3 + [(300, 250, 100)] * 30
    follow = SimpleNamespace(arm="handover", _arm_lock=threading.Lock(),
                             arm_dev=SimpleNamespace(schwenken=lambda *t, spd, handover_motion, von: moves.append(t)))
    def next_target():
        if not targets:
            follow.arm = "home"  # losgelassen
            return None
        return targets.pop(0)
    follow.hand_target = next_target
    from roarm import HandoverMotion
    RealRobot._follow_hand(follow, (300, 0, 100), HandoverMotion())
    assert len(moves) >= 2 and all(m[1] > 0 for m in moves), moves  # kein Nachfahren beim Zittern
    assert all(b[1] > a[1] for a, b in zip(moves, moves[1:])) and 250 - moves[-1][1] <= HAND_FOLLOW_MM + 5, moves
    # Kalibrierung: 100°-Kamera, 4° verdreht, Person 1 m hoch im Bild bei Abstand 1/0,5 = 2 m -> Faktor 1,0
    samples = [(x, 0.5, math.radians(x * 50 + 4), 2.0) for x in (-0.9, -0.6, -0.2, 0.1, 0.4, 0.7, 0.8, 0.95)]
    hfov, offset, k = fit_front(samples)
    assert abs(hfov - 100) < 1e-6 and abs(offset - 4) < 1e-6 and abs(k - 1.0) < 1e-9
    assert fit_front(samples[:3]) is None
    bad = samples + [(0.5, 0.5, math.radians(-27.5), 2.9), (-0.3, 0.5, math.radians(-27.5), 2.9)]  # Möbel erwischt
    assert abs(fit_front(bad)[0] - 100) < 1e-6
    # echte Messung 05.12. (120°-Kamera): 8x Möbel bei +52,5° am rechten Rand zogen die alte Anpassung auf 90°/+10,5°
    real = [(.95, 52.5), (.95, 52.5), (.95, 52.5), (.92, 52.5), (.92, 52.5), (.92, 52.5), (.93, 52.5), (.92, 52.5),
            (.91, 32.5), (.84, 32.5), (.85, 32.5), (-.09, 2.5), (-.93, -27.5), (-.91, -27.5), (.35, 17.5), (.85, 52.5),
            (.86, 52.5), (.84, 37.5), (.62, 27.5), (.30, 17.5), (-.08, 2.5), (-.34, -2.5), (-.42, -7.5), (-.52, -7.5),
            (-.13, -27.5), (-.14, -32.5), (-.92, -32.5), (-.82, -27.5), (-.76, -22.5), (-.70, -22.5), (-.63, -22.5)]
    hfov, offset, _ = fit_front([(x, 0.5, math.radians(a), 2.0) for x, a in real])
    assert 60 < hfov < 85 and abs(offset) < 6, (hfov, offset)
    # Person vor Möbeln: Hintergrund 3 m überall, Person bei +20° in 1,5 m, Möbel bei -27,5° immer 2,9 m
    furniture = to_bins([(15, 27.5, 2900)] + [(15, d, 3000) for d in range(0, 360, 5) if d not in (25, 30)])
    with_person = to_bins([(15, 340.0, 1500), (15, 27.5, 2900)] + [(15, d, 3000) for d in range(0, 360, 5) if d not in (25, 30, 340)])
    bg = background_of([furniture, furniture, with_person])
    a, d = person_in_scan(with_person, bg, math.radians(-10))
    assert abs(math.degrees(a) - 20) <= 2.5 and d == 1.5, (math.degrees(a), d)  # Sektor 17,5° oder 22,5°
    print("ok")
