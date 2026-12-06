"""Der echte Roboter hinter dem Robot-Vertrag (robot.py).

Echt: LiDAR (lidar.py), Person = Richtung aus der Vorderkamera + Abstand aus dem LiDAR,
Werkzeuge aus der Tischkamera. Platzhalter bis die Hardware da ist: Fahrbasis, Tisch, Arm
(protokollieren nur und tun so, als bräuchten sie Zeit, damit die Ablaufsteuerung normal läuft).
"""
import collections
import math
import os
import socket
import sys
import threading
import time
from contextlib import contextmanager, nullcontext
from typing import TYPE_CHECKING, NamedTuple

from alignment import ToolPose
from audio_volume import OutputVolume
from base import LEFT, RIGHT
from process_monitor import ProcessMonitor
from web_controls import LIVE_FRAME_SCRIPT, SYSTEM_BODY, VISION_CONTROLS, VOLUME_CONTROL, VOLUME_CSS, VOLUME_SCRIPT
from robot import DETECTION_FPS_DEFAULT, FIST_OFFER_RANGE_MM, TOOLS, valid_scan
from runtime_settings import SettingsWriteError, VISION_MODES

if TYPE_CHECKING:
    from vision import PersonTrack, WhiteCapTracker


class PickObservation(NamedTuple):
    pose: ToolPose
    frame: object
    detection: dict
    problem: str | None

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
CAM_IN_ARM = (0.33, 0.0, 0.61 - 0.114)  # m: Vorderkamera im Arm-System (x = Arm geradeaus, y links, z hoch)
CAM_YAW = 180.0     # Grad: Blickrichtung der Kamera im Arm-System (links positiv)
HAND_AHEAD = 0.30   # m: so weit hält man die Hand vor den Körper (LiDAR misst den Körper); 05.12.: 0.25 lag zu weit weg
REACH = (0.15, 0.40)  # m: waagerechte Reichweite des Arms mit Werkzeug
HAND_Z = (0.00, 0.30)  # m: Höhe über der Arm-Basis, in der übergeben wird
HAND_WAIT = 3.0     # s auf eine Hand warten, sonst Standard-Übergabepose
HAND_ABOVE = 0.05   # m: Werkzeug so weit über der Handfläche halten (fällt beim Loslassen hinein)
HAND_FOLLOW_MM = 30.0  # Hand so weit bewegt -> Arm fährt nach (kleiner = zappeliger)
HAND_SMOOTH = 0.4   # Anteil der neuen Messung beim Glätten der Handposition (kleiner = ruhiger, träger)
HAND_STALE = 0.8    # s; ältere Hand-Sichtung zählt nicht
HAND_LIDAR_WIN = math.radians(12)  # ± um die Richtung der Hand (Kamera) bzw. Person: dort sucht der LiDAR
HAND_LIDAR_AHEAD = 0.10  # m: so weit vor dem Körper zählt der nächste LiDAR-Punkt als hingehaltene Hand
LIDAR_Z = CAM_IN_ARM[2] + 0.10  # m: Höhe der LiDAR-Ebene über der Arm-Basis (10 cm über der Kamera, Konrad 05.12.)
# ponytail: LiDAR waagerecht an der Stelle der Vorderkamera angenommen; sonst eigene Position eintragen
GRIP_CHECK = 0.5    # s: so oft prüfen, ob der Greifer das Werkzeug noch hält
SLAM_HZ = 4.0       # Karten-Updates je Sekunde (jeder Scan = ~10/s fraß ein Viertel der CPU)
DRIVE_V_MAX = 0.3   # m/s: Höchsttempo der echten Fahrbasis (Ablaufsteuerung plant mit bis zu 0,8)
GRIP_DRIVE_SPEED = 0.05  # m/s, nur geradeaus beim Schließen der Backen
DRIVE_W_MAX = 1.0   # rad/s
CORRECT_MAX = 0.04  # m: größte Korrektur aus dem Nachmessen per Kamera (sonst Fehlmessung)
PICK_CAM_MARGIN = 0.15  # rad: Greifer nur so knapp vor "leer" -> zur Sicherheit mit der Kamera nachsehen
PICK_CHECK_M = 0.03  # liegt das Werkzeug nach dem Greifen noch so nah an der alten Stelle: daneben gegriffen
GRASPLOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grasplog")  # jeder Greifversuch: Bilder + Daten
PICK_OFFSET = [0.0, 0.0]
# mm quer zur Armrichtung (links positiv): eine Backe des RoArm-Greifers ist fest, die Mitte zwischen den
# geöffneten Backen liegt neben der Armmitte. Mittig angefahren landet die feste Backe AUF dem Werkzeug und
# schiebt es weg (grasplog 05.12.). Im Greiftest einstellbar, kommt aus calib.json
GRIP_SIDE = [10.0]
GRIP_ALONG = [0.0]  # mm entlang der Armrichtung (vom Arm weg positiv)


def pick_mm(x, y):
    """Werkzeugposition (m, Arm-System) -> Greifbefehl in mm: + Versatz (fest) + seitlich zur Armrichtung."""
    from calibration_web import grip_target
    return tuple(grip_target((x * 1000, y * 1000), PICK_OFFSET, GRIP_SIDE[0], GRIP_ALONG[0]))


def load_table_height():
    """Tischhöhe aus calib.json (Arm einmessen) an den Arm-Treiber geben."""
    import json
    import roarm
    import vision
    if os.path.exists(vision.CALIB):
        with open(vision.CALIB, encoding="utf-8") as f:
            c = json.load(f)
        PICK_OFFSET[:] = c.get("pick_offset_mm", [0.0, 0.0])
        GRIP_SIDE[0] = c.get("grip_side_mm", GRIP_SIDE[0])
        GRIP_ALONG[0] = c.get("grip_along_mm", 0.0)
        roarm.GRAB_TABLE = c.get("grab_table_mm", roarm.GRAB_TABLE)
        z = c.get("z_table_mm")
        if z is not None:
            roarm.set_table_height(z)
            log(f"Tischhöhe {z:.0f} mm: greift bei {roarm.Z_GRAB:.0f} mm, fährt an bei {roarm.Z_ABOVE:.0f} mm")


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
        import calibration_web as cal
        import vision
        load_front_calib()
        self.grasp_settings = cal.grasp_settings(cal.read_record(vision.CALIB)[0])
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
            load_table_height()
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
        self._grip_drive_lock = threading.RLock()
        self._grip_drive_open = self._grip_driving = False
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
        self._alignment_snapshot = {}  # letzte für den Werkzeugauftrag angeforderte Aufnahme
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
        self._corr = None  # (werkzeug, (dx, dy) m): Korrektur aus dem Nachmessen per Kamera
        self.dropped = False  # Greifer ging leer zu, während er etwas halten sollte (Ablaufsteuerung reagiert)
        threading.Thread(target=self._watch_grip, daemon=True).start()
        if self.arm_dev:  # Erst nach der Initialisierung und nur bei freiem Arm parken.
            def initial_rest():
                with cal.LOCK:
                    if (not getattr(getattr(self, "vision_brain", None), "_restarting", False)
                            and self.arm == "home" and not self.busy() and not self.manual_grip
                            and not self._arm_lock.locked()):
                        self._arm_job(self._initial_park, 0)
            threading.Timer(0.5, initial_rest).start()

    def _initial_park(self, arm):
        from roarm import MotionDenied, StartupParkDenied
        try:
            arm.park_at_startup()
        except StartupParkDenied as exc:
            self.arm_park_notice = f"Beim Start nicht geparkt. {exc}"
            self.arm = "unparked"
            log(self.arm_park_notice)
        except (MotionDenied, OSError) as exc:
            raise RuntimeError(f"Parken beim Start abgebrochen. {exc}") from exc

    # --- Wahrnehmung (echt) ---
    def _front_needed(self):
        from brain import VISION_MISSIONS
        if self.vision_mode != "auto":
            return self.vision_mode == "on"
        brain = self.vision_brain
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
        import calibration_web as cal
        if mode not in VISION_MODES:
            raise ValueError("Unbekannter Modus für die Bilderkennung.")
        with cal.LOCK, self._vision_lock:
            if mode == self.vision_mode:
                return
            brain = self.vision_brain
            reset = mode == "off" or self.vision_mode == "off"
            if mode == "off":
                if brain and brain.state in ("ALIGN", "PICK", "HANDOVER", "WAIT_RECIPIENT", "RELEASE", "FISTBUMP"):
                    raise RuntimeError(f"Der Armablauf {brain.state} benötigt noch die Bilderkennung.")
                try:
                    with calibration_access(self, "save"):
                        self._cancel_handover()
                        self.vision_mode = mode
                except cal.CalibrationConflict as exc:
                    raise RuntimeError(str(exc)) from exc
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
            self._alignment_snapshot = {}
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
            frame = grab()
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

    def tool_poses(self):
        import vision
        with self._detect_lock:
            generation = self._vision_generation
            self._alignment_snapshot = {}
            observation = self._observe_table()
            if observation is None:
                self._tools_cache = None
                return {}
            v, frame, dets = observation
            positions = self._positions(v, frame, dets)
            poses = v.tool_poses(dets)
            snapshot = {name: PickObservation(poses[name], frame, det, self._check_detection(v.H, det))
                        for name, det in vision._best_tools(dets).items() if name in poses}
            with self._vision_lock:
                if generation != self._vision_generation or self.vision_mode == "off":
                    return {}
                self._tools_cache = time.monotonic(), positions
                self._alignment_snapshot = snapshot
            return poses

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
                model = vision.Vision(("table",))
                self._table = (model, lambda: model.rectify_table(grab()))
            return self._table

    def table_raw_frame(self):
        return self.table_camera()()

    def table_view_frame(self):
        frame = self.table_raw_frame()
        with self._table_lock:
            if self._table is not None:
                model = self._table[0]
            else:
                if self._table_view is None:
                    import vision
                    self._table_view = vision.Vision(())
                model = self._table_view
        return model.rectify_table(frame)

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
        import calibration_web as cal
        import roarm
        # Speichern wartet auf eine kurze reine Rückfrage. Sie ist keine Armbewegung.
        with cal.LOCK:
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
        hd = vision.main_hand(dets, self.front_person)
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
            if (self.arm == "fistbump" or ARMCAL["loose"] or ARMCAL.get("control_running")
                    or ARMCAL.get("teach_running") or ARMCAL.get("auto") or ARMTEST["running"]):
                v, w = 0.0, 0.0
            v = max(-DRIVE_V_MAX, min(DRIVE_V_MAX, v))
            w = max(-DRIVE_W_MAX, min(DRIVE_W_MAX, w))
            if (round(v, 2), round(w, 2)) != (round(self.v, 2), round(self.w, 2)):
                log(f"fahren v={v:.2f} m/s w={w:.2f} rad/s")
            self.v, self.w = v, w
            if self.base:
                self.base.drive(v, w)

    @contextmanager
    def _grip_drive_window(self):
        with self._grip_drive_lock:
            self._grip_drive_open = True
        try:
            yield
        finally:
            with self._grip_drive_lock:
                self._grip_drive_open = False
                self.stop_grip_drive()

    def stop_grip_drive(self):
        with self._grip_drive_lock:
            if self._grip_driving:
                self._grip_driving = False
                self.drive(0, 0)

    def drive_during_grip(self, v, w):
        from direct_motion import _motion_clear

        with self._grip_drive_lock:
            if not (v or w):
                self.stop_grip_drive()
                return True
            if (not self._grip_drive_open or w or self.base is None
                    or not _motion_clear(self.measured_scan(), turning=False, reverse=v < 0)):
                self.stop_grip_drive()
                return False
            self.drive(math.copysign(min(abs(v), GRIP_DRIVE_SPEED), v), 0)
            self._grip_driving = bool(self.v)
            return self._grip_driving

    def arm_nudge(self, name, nudge):
        # ponytail: Die Kapselbewegung braucht kalibrierte Kontaktpunkte und eine geprüfte Tischhöhe am RoArm.
        log(f"{name}: Ausrichtstoß am echten Arm noch nicht eingemessen.")
        return False

    def cancel_nudge(self):
        # Es gibt keinen laufenden physischen Stoß. Vor dem nächsten Auftrag neu messen.
        with self._detect_lock:
            self._alignment_snapshot = {}

    def arm_pick(self, name, x, y):
        import calibration_web as cal

        def job(a):
            if motion.stopped.is_set() or (mode.lock_target and not self._recipient_ready(mode)):
                self.holding, self.arm = None, "home"
                self._attempt = None
                return
            def check_before_grip():
                if motion.stopped.is_set() or (mode.lock_target and not self._recipient_ready(mode)):
                    return False
                self._measure_grip(name, (x, y), corr)
                return not motion.stopped.is_set() and (not mode.lock_target or self._recipient_ready(mode))

            options = {"at_bottom": check_before_grip}
            brain = getattr(self, "vision_brain", None)
            if brain is not None and brain.follow_settings.get("drive_while_gripping"):
                options["grip_window"] = self._grip_drive_window
            self._grip_ok = a.pick(*target_mm, **options)
            log(f"Greifer hält etwas: {'ja' if self._grip_ok else 'nein'}")
            if self._grip_ok and not mode.lock_target and not motion.stopped.is_set():
                # aus dem Kamerabild und gleich dahin, wo übergeben wird: zur Hand, wenn sie schon zu sehen ist
                import roarm
                t = self.hand_target()
                if motion.stopped.is_set():
                    return
                if t:
                    log(f"Direkt zur Hand: x {t[0]:.0f}, y {t[1]:.0f}, z {t[2]:.0f} mm")
                    a.move(*t, spd=roarm.SPEED_CARRY, handover_motion=motion)
                else:
                    a.handover(handover_motion=motion)
        # Von der Freigabe und Zielrechnung bis zur Reservierung darf kein Profilwechsel dazwischenkommen.
        with cal.LOCK, self._detect_lock, self._vision_lock:
            picked = self._alignment_snapshot.pop(name, None)
            self._alignment_snapshot.clear()
            if (self.vision_mode == "off" or not picked or picked.problem or (x, y) != picked.pose.grasp_xy
                    or self.arm != "home" or self.holding is not None or self.manual_grip
                    or self.busy() or self._arm_lock.locked() or self.v or self.w):
                return False
            self.holding, self.arm = name, "holding"
            self._pick_xy, self._grip_ok = (x, y), False
            self._attempt = (picked.frame, picked.detection)
            corr = self._corr[1] if self._corr and self._corr[0] == name else (0.0, 0.0)
            target_mm = pick_mm(x + corr[0], y + corr[1])
            mode = self._follow_mode
            motion = self._begin_handover()
            log(f"Arm greift {name} bei ({x:.2f}, {y:.2f}) m")
            if corr != (0.0, 0.0):
                log(f"Korrigiere um {corr[0] * 1000:+.0f} / {corr[1] * 1000:+.0f} mm (Kamera)")
            self._arm_job(job, 2.5)
            return True

    def _measure_grip(self, name, target, applied):
        """Greifer steht unten: Tischbild gegen das Bild vor dem Griff -> wo steht der Greifer wirklich?
        Ergebnis als Korrektur für den nächsten Versuch an diesem Werkzeug (nur genutzt, wenn er danebengreift)."""
        import cv2
        import vision
        try:
            before = self._attempt[0] if self._attempt else None
            v, grab = self.table_source()
            if before is None or v.H is None:
                return
            after = grab()
            c = vision.gripper_center(before, after, v.H, target)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            os.makedirs(GRASPLOG, exist_ok=True)
            cv2.imwrite(f"{GRASPLOG}/{stamp}-unten.jpg", after)
            if c is None:
                log("Greifer im Bild nicht gefunden, keine Korrektur")
                return
            # Seiten- und Längsversatz der Backen gehören zum erwarteten Mittelpunkt.
            command = pick_mm(*target)
            want = ((command[0] - PICK_OFFSET[0]) / 1000, (command[1] - PICK_OFFSET[1]) / 1000)
            err = (want[0] - c[0], want[1] - c[1])
            log(f"Greifer steht {err[0] * 1000:+.0f} / {err[1] * 1000:+.0f} mm neben dem Greifpunkt")
            total = (applied[0] + err[0], applied[1] + err[1])
            if math.hypot(*total) <= CORRECT_MAX:
                self._corr = (name, total)
        except Exception as e:
            log(f"Nachmessen fehlgeschlagen: {e}")

    def _check_detection(self, H, det):
        import vision
        return vision.tool_grasp_check(H, det, **self.grasp_settings)

    def grasp_problem(self, name):
        """Griffprüfung am angelernten Greifpunkt der für den Auftrag gemessenen Kontur."""
        with self._detect_lock:
            picked = getattr(self, "_alignment_snapshot", {}).get(name)
            if picked is not None:
                return picked.problem
            dets = [d for d in self.table_dets if d["name"] == name]
            if not dets or not self._table or self._table[0].H is None:
                return None
            return self._check_detection(self._table[0].H, max(dets, key=lambda d: d["conf"]))

    def pick_ok(self):
        """Hat das Greifen geklappt? Greifer nicht ganz zu UND das Werkzeug liegt nicht mehr an seiner Stelle
        (Tischkamera). Ohne echten Arm: ja."""
        if not self.arm_dev:
            return True
        ok = self._grip_ok
        fb = getattr(self.arm_dev, "last_fb", None) or {}
        import roarm
        # Kamera nur, wenn der Greiferwinkel knapp ist (dünnes Werkzeug?) - sonst 1-2 s gespart
        if ok and fb.get("t") is not None and fb["t"] > roarm.EMPTY_T - PICK_CAM_MARGIN:
            pos = self.tools().get(self.holding)
            if pos is not None and math.dist(pos, self._pick_xy) < PICK_CHECK_M:
                log(f"{self.holding} liegt noch da: daneben gegriffen")
                ok = False
        if ok:
            self._corr = None  # hat geklappt: Korrektur nicht auf andere Griffe übertragen
            threading.Thread(target=self._learn, args=(self.holding, ok), daemon=True).start()
        else:
            self._learn(self.holding, ok)  # sofort: der nächste Versuch soll die Fehlstelle schon meiden
        return ok

    def _learn(self, name, ok):
        """Aus dem Griff lernen: Greifstelle als gut/schlecht merken (nächster Versuch meidet Fehlstellen).
        Dazu Protokoll in grasplog/ (Bild davor/danach + Daten)."""
        attempt = self._attempt
        if not attempt or attempt[0] is None:
            return
        import json
        import cv2
        import table
        frame, d = attempt
        contour = d["poly"].astype("int32").reshape(-1, 1, 2)
        try:
            finder = self.table_source()[0].tool_finder
            with self._detect_lock:
                if ok:  # nur gute Stellen: Fehlgriffe lagen meist an der Position, nicht an der Stelle am Werkzeug
                    table.save_grasps([(frame, contour, name, d["center"], True)], embed=finder.embed)
                # ponytail: keine Erkennungs-Vorlagen mehr automatisch - zerlegte Werkzeuge lernten Bruchstücke
                # als "Zange" an. Vorlagen nur noch über die Anlern-Seite.
                finder.reload()
            os.makedirs(GRASPLOG, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            cv2.imwrite(f"{GRASPLOG}/{stamp}-vorher.jpg", frame)
            if self.table_frame is not None:
                cv2.imwrite(f"{GRASPLOG}/{stamp}-nachher.jpg", self.table_frame)
            fb = getattr(self.arm_dev, "last_fb", None) or {}
            with open(f"{GRASPLOG}/versuche.jsonl", "a") as f:
                f.write(json.dumps({"zeit": stamp, "werkzeug": name, "ok": ok, "greifer_ok": self._grip_ok,
                                    "punkt_px": [round(float(v), 1) for v in d["center"]],
                                    "winkel": round(float(d["angle"]), 3),
                                    "gelernt_sim": None if d.get("grasp_sim") is None else round(float(d["grasp_sim"]), 3),
                                    "arm_m": [round(float(v), 4) for v in self._pick_xy],
                                    "greifer_t": fb.get("t"), "greifer_last": fb.get("torH")}) + "\n")
            log(f"Gelernt aus Griff: {name} {'gut' if ok else 'daneben'}")
        except Exception as e:
            log(f"Lernen aus Griff fehlgeschlagen: {e}")

    def hand_target(self, *, measured=False):
        """Hingehaltene Hand -> Übergabepunkt (x, y, z) in mm im Arm-System, oder None.
        Waagerecht: nächster LiDAR-Punkt am Körper in Richtung der Hand (Kamera) bzw. der Person - liegt er
        deutlich vor dem Körper, ist es die Hand (genauer als die Kamera allein). Sonst Körper minus HAND_AHEAD.
        Höhe: aus dem Kamerabild der Hand (der LiDAR sieht nur eine Ebene), ohne Hand im Bild HAND_Z_DEFAULT.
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
            if t and here and math.dist(t, here) <= HAND_FOLLOW_MM:
                pass  # steht schon an der Hand (direkt nach dem Greifen hingefahren)
            elif t:
                log(f"Hand gesehen: reiche nach x {t[0]:.0f}, y {t[1]:.0f}, z {t[2]:.0f} mm")
                a.move(*t, spd=roarm.SPEED_CARRY, handover_motion=motion)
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
            if t and (last is None or math.dist(t, last) > HAND_FOLLOW_MM):
                with self._arm_lock:
                    try:
                        if (motion.stopped.is_set() or self.arm != "handover" or getattr(self, "vision_mode", "auto") == "off"
                                or (selection is not None and not self._recipient_ready(selection))):
                            break
                        if not getattr(self, "_arm_jobs", 0):  # z. B. ausstehendes Loslassen zuerst ausführen
                            self.arm_dev.move(*t, spd=roarm.SPEED_CARRY, handover_motion=motion)
                            last = t
                    except Exception as exc:
                        self._arm_failed(exc)
                        return
            motion.stopped.wait(0.15)

    def arm_release(self, *, require_recipient=False):
        import calibration_web as cal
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

        with cal.LOCK:
            if not self.arm_dev:
                self.holding, self.arm = None, "home"
                self.manual_grip = False
            self._arm_job(release, 1.5)

    def _lock_empty_arm(self, *, recover=False):
        import calibration_web as cal
        with cal.LOCK:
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
                brain = getattr(self, "vision_brain", None)
                allow_drive = closed and brain is not None and brain.follow_settings.get("drive_while_gripping")
                with self._grip_drive_window() if allow_drive else nullcontext():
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
        import calibration_web as cal
        with cal.LOCK:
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
                with cal.LOCK:
                    self._arm_jobs -= 1
        try:
            threading.Thread(target=run, daemon=True).start()
        except RuntimeError as exc:
            with cal.LOCK:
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
        return (getattr(self, "_arm_jobs", 0) > 0 or time.monotonic() < self._busy_until or ARMCAL["loose"]
                or bool(ARMCAL.get("auto") or ARMCAL.get("teach_running") or ARMCAL.get("control_running"))
                or ARMTEST["running"])

    def _hold(self, s):
        self._busy_until = time.monotonic() + s

    def cancel_arm_activity(self):
        if ARMCAL.get("auto"):
            AUTOCAL_STOP.set()
        self._cancel_handover()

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
TABLE_VIEW_TIMEOUT = 3.0  # s; eine Einzelbild-Anfrage hält die Tischansicht kurz aktiv
STREAM_WIDTH = 800   # px; Stream-Bilder verkleinert (JPEG-Kodieren in voller Größe kostete viel CPU)
STREAM_FPS = 7
LIVE_GRIPPER_INTERVAL = 1 / 6
LIVE_GRIPPER_MAX_AGE = 0.5
LIVE_GRIPPER_VIEW_TIMEOUT = 1.0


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
ARMCAL = {"pairs": [], "arm": None, "loose": False, "msg": ""}  # Arm einmessen: [(Pixel, Arm-mm)]
DRIVE_CAL_LOCK = threading.Lock()  # Basisfahrt und Reservierung für eine Einmessbewegung schließen sich aus.


def armcal_image(robot):
    """Aktuelles Tischbild mit den schon geklickten Kreuzen."""
    import cv2
    img = robot.table_raw_frame().copy()
    for i, ((px, py), _) in enumerate(ARMCAL["pairs"]):
        cv2.drawMarker(img, (int(px), int(py)), (0, 0, 255), cv2.MARKER_CROSS, 30, 3)
        cv2.putText(img, str(i + 1), (int(px) + 10, int(py) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    return cv2.imencode(".jpg", img)[1].tobytes()


def _show_control_action(robot, face):
    brain = getattr(robot, "vision_brain", None)
    if brain is not None:
        brain.show_reaction(face)


def armcal_action(robot, action, query):
    """Ein Schritt der Einmessung; -> Meldung. Reihenfolge je Kreuz: Arm drauf, übernehmen, im Bild klicken."""
    import calibration_web as cal
    import vision
    arm = robot.arm_dev
    if arm is None:
        return "Kein Arm gefunden. USB stecken und Clanki neu starten."
    if action == "loose":
        arm.torque(False)
        if not ARMCAL["loose"]:
            _show_control_action(robot, "releasing")
        ARMCAL["loose"] = True
        position = getattr(arm, "teach_return_xyz", None)
        message = "Motoren locker. Den Arm von Hand zum gewünschten Punkt führen."
        if position is not None:
            message += " Freigabeposition (X / Y / Z): " + " / ".join(f"{n:.1f}" for n in position) + " mm."
        return message
    if action == "arm":
        p = arm.position()
        if not p:
            return "Arm antwortet nicht."
        ARMCAL["arm"] = p
        return f"Arm bei x {p[0]:.0f}, y {p[1]:.0f}, z {p[2]:.0f} mm übernommen. Jetzt im Bild auf dasselbe Kreuz klicken."
    if action == "click":
        if ARMCAL["arm"] is None:
            return "Erst „Arm-Position übernehmen“, dann ins Bild klicken."
        ARMCAL["pairs"].append(((float(query["x"]), float(query["y"])), ARMCAL["arm"]))
        ARMCAL["arm"] = None
        if len(ARMCAL["pairs"]) < 4:
            return f"Kreuz {len(ARMCAL['pairs'])} gespeichert. Weiter mit Kreuz {len(ARMCAL['pairs']) + 1}."
        from table_calibration import corner_order
        pairs = ARMCAL["pairs"]
        ordered = [pairs[i] for i in corner_order([a for _, a in pairs])]
        size = table_image_size(robot)
        with cal.LOCK:
            old, rev = cal.read_record(vision.CALIB)
            draft = calibration_state(old, rev, size)["draft"]
            draft.update(raw_pixels=[list(p) for p, _ in ordered], arm_mm=[list(a) for _, a in ordered])
            try:
                new = cal.build_record(old, draft, size)
            except ValueError as exc:
                ARMCAL["pairs"] = []
                return f"Einmessung prüfen: {exc}"
            apply_calibration(robot, new)
        ARMCAL["pairs"] = []
        if ARMCAL["loose"]:
            arm.torque(True)
            ARMCAL["loose"] = False
            _show_control_action(robot, "holding")
        return f"Vier Kreuze gespeichert, Tischhöhe {new['z_table_mm']:.0f} mm."
    if action == "auto":
        if ARMCAL.get("auto"):
            return "Läuft schon."
        if ARMCAL["loose"] or ARMTEST["running"]:
            return "Zum automatischen Einmessen Motoren festsetzen und Greiftest beenden."
        AUTOCAL_STOP.clear()
        ARMCAL["auto"] = True
        try:
            threading.Thread(target=autocal, args=(robot,), daemon=True).start()
        except RuntimeError:
            ARMCAL["auto"] = False
            raise
        return "Automatisch einmessen startet. Arm fährt gleich los, Bereich frei halten."
    if action == "reset":
        arm.torque(True)
        if ARMCAL["loose"]:
            _show_control_action(robot, "holding")
        ARMCAL.update(pairs=[], arm=None, loose=False)
        return "Motoren wieder fest."
    return ""


AUTOCAL_Z = 25.0    # mm über der Tischfläche fährt der Greifer beim automatischen Einmessen
AUTOCAL_STOP = threading.Event()
AUTOCAL_REACH = (130.0, 420.0)  # mm: nur Punkte in dieser Entfernung von der Arm-Basis anfahren
AUTOCAL_SETTLE = 1.0  # s nach dem Öffnen warten (Arm wackelt nach), bevor das zweite Bild kommt
AUTOCAL_MAX_MM = 8.0  # schlechter im Mittel: nicht speichern, alte Einmessung bleibt


def autocal(robot):
    """Automatisch einmessen: Arm fährt ein 3x3-Raster ab; an jedem Punkt Bild mit Greifer zu und auf - dazwischen
    bewegt sich nur die Backe, so findet die Kamera den Greifer (Arm, Schatten, Ruhepose stören nicht). Daraus
    Ausgleichs-Homographie samt festem Versatz Backe -> Greifermitte. Tischhöhe bleibt aus der letzten Einmessung
    (sieht die Kamera nicht). Speichert nur, wenn genau genug. Läuft im Hintergrund; Fortschritt in ARMCAL["msg"]."""
    import calibration_web as cal
    from table_calibration import RadialLens, record_from_auto
    import numpy as np
    import vision
    import roarm
    a = robot.arm_dev
    ARMCAL["auto"] = True
    commanded = False

    def checkpoint(wait_seconds=0):
        if AUTOCAL_STOP.wait(wait_seconds):
            raise InterruptedError("Einmessung gestoppt.")

    try:
        with cal.LOCK:
            c, revision = cal.read_record(vision.CALIB)
        z_table = c.get("z_table_mm")
        if z_table is None:
            ARMCAL["msg"] = "Für die automatische Messfahrt zuerst Arm-Z an den vier Tischmarken übernehmen und speichern."
            return
        if c.get("arm_mm"):  # Raster im Bereich der letzten Einmessung, etwas nach innen
            xy = np.array([p[:2] for p in c["arm_mm"]])
            lo, hi = xy.min(0), xy.max(0)
            lo, hi = lo + 0.15 * (hi - lo), hi - 0.15 * (hi - lo)
        else:
            lo, hi = np.array([150.0, -150.0]), np.array([350.0, 150.0])
        targets = [(x, y) for x in np.linspace(lo[0], hi[0], 3) for y in np.linspace(lo[1], hi[1], 3)
                   if AUTOCAL_REACH[0] <= math.hypot(x, y) <= AUTOCAL_REACH[1]]
        grab = robot.table_raw_frame
        pix, used, image_size = [], [], None
        with robot._arm_lock:
            for k, (x, y) in enumerate(targets):
                checkpoint()
                ARMCAL["msg"] = f"Automatisch einmessen: Punkt {k + 1} von {len(targets)} …"
                robot.manual_grip = True
                commanded = True
                a.grip(True)
                if k == 0:
                    _show_control_action(robot, "curious")
                # zügig auf sichere Höhe, dann langsam runter (mit Höchsttempo schoss er bis in den Tisch)
                checkpoint()
                a.move(x, y, z_table + roarm.ABOVE_TABLE)
                checkpoint()
                a.move(x, y, z_table + AUTOCAL_Z, spd=roarm.SPEED_DOWN)
                checkpoint()
                # erst knipsen, wenn der Arm wirklich steht (Antwort der Firmware kam teils vor dem Stillstand)
                p, dt = a.settle((x, y, z_table + AUTOCAL_Z))
                log(f"Einmessen Punkt {k + 1}: Ziel ({x:.0f}, {y:.0f}), steht bei "
                    f"{p and tuple(round(v) for v in p)}, gewartet {'-' if dt is None else f'{dt:.1f} s'}")
                if dt is None:
                    continue  # nicht zur Ruhe gekommen oder nicht angekommen: Punkt auslassen
                checkpoint(0.3)  # Kamera: ein frisches Bild nach dem Stillstand
                closed = grab().copy()
                if image_size is not None and closed.shape[1::-1] != image_size:
                    raise ValueError("Bildgröße hat sich während der Einmessung geändert.")
                image_size = closed.shape[1::-1]
                checkpoint()
                a.grip(False)
                robot.manual_grip = False
                checkpoint(AUTOCAL_SETTLE)  # Arm wackelt nach dem Öffnen kurz nach
                a.settle()
                checkpoint(0.3)
                jaw = vision.jaw_pixel(closed, grab().copy())
                if jaw:
                    pix.append(jaw)
                    used.append([x, y, z_table])
            checkpoint()
            a.rest()
        checkpoint()
        if len(pix) < 6:
            ARMCAL["msg"] = f"Greifer nur an {len(pix)} von {len(targets)} Punkten im Bild gefunden. Sieht die Kamera den Tisch?"
            return
        lens = RadialLens(image_size, c.get("table_camera", {}).get("curvature", 0.0))
        H, err, (off_a, off_b) = vision.fit_table_jaw(lens.corrected(pix), [u[:2] for u in used])
        good = sorted(err)[:max(3, len(err) - 2)]
        if H is None or np.mean(good) > AUTOCAL_MAX_MM:
            ARMCAL["msg"] = (f"Nicht genau genug (im Mittel {np.mean(good):.0f} mm), alte Einmessung bleibt. "
                             "Kamera fest? Nochmal versuchen oder von Hand einmessen.")
            return
        # Ablagezone: keine feste - die Erkennung sucht die helle Platte selbst (table.find_zone). Aus dem Raster
        # wurde sie zu klein bzw. lief über falsch erkannte Punkte auf den Boden
        with cal.LOCK:
            checkpoint()
            if cal.read_record(vision.CALIB)[1] != revision:
                raise ValueError("Einmessung wurde inzwischen geändert. Bitte neu starten.")
            # H gehört zur Auflösung des entzerrten Bildes, die Backe lag über der Platte.
            new = record_from_auto(c, H, used, image_size, observation_height_m=AUTOCAL_Z / 1000)
            apply_calibration(robot, new)
        ARMCAL["msg"] = (f"Fertig: {len(pix)} Punkte, Abweichung im Mittel {np.mean(good):.1f} mm "
                         f"(höchstens {max(err):.0f} mm, Ausreißer zählen nicht). Backe sitzt {off_a} mm vor und "
                         f"{off_b} mm links der Greifermitte. Gespeichert in calib.json.")
    except InterruptedError:
        if not AUTOCAL_STOP.is_set():
            ARMCAL["msg"] = "Die Verbindung zum Arm wurde beim Einmessen unterbrochen."
        else:
            ARMCAL["msg"] = "Automatische Einmessung gestoppt. Das bisherige Profil ist weiter aktiv."
            if commanded:
                # Die Firmware kann einen bereits übertragenen Schritt noch zu Ende fahren.
                with robot._arm_lock:
                    try:
                        _, settled = a.settle()
                        if settled is None:
                            raise RuntimeError("Stillstand nach Stopp unbestätigt.")
                    except (OSError, ValueError, RuntimeError) as exc:
                        robot._arm_failed(exc)
                        ARMCAL["msg"] += " Armstellung vor der nächsten Bewegung prüfen."
    except Exception as e:
        ARMCAL["msg"] = f"Automatisch einmessen fehlgeschlagen: {e}"
    finally:
        ARMCAL["auto"] = False


ARMTEST = {"msg": "", "running": False}

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
MISSION_STATUS = {
    "FIND_PERSON": "Sucht eine Person",
    "DRIVE": "Fahrt zum Ziel",
    "FOLLOW": "Folgemodus aktiv",
    "ALIGN": "Prüft die Werkzeugausrichtung",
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
        detail = getattr(robot, "arm_park_notice", None) or "Der Arm steht außerhalb der Parkposition."
        return f"{detail} Arbeitsraum vor Ort prüfen. Erneut parken erst beim nächsten Start."
    if robot.arm == "blocked":
        detail = getattr(robot, "arm_block_reason", None) or "Der letzte Armauftrag konnte nicht bestätigt werden."
        return f"{detail} Arm und Greifer vor Ort prüfen. Eine mögliche Last abstützen, dann „Loslassen“ wählen."
    return ""


def operator_controls(robot, brain, commands_available):
    """Zeigt die nächste explizite Backen- und Motoraktion, ohne einen Aktor abzufragen."""
    state, arm = brain.state, robot.arm
    loose = ARMCAL["loose"]
    release = (getattr(robot, "manual_grip", False) or robot.holding is not None
               or arm in ("blocked", "holding", "handover", "fistbump")
               or state in ("HANDOVER", "WAIT_RECIPIENT", "RELEASE", "FIST_WAIT", "FISTBUMP"))
    has_device = getattr(robot, "arm_dev", None) is not None
    torque_reason = (calibration_blocks(robot)["reset" if loose else "loose"] or "") if has_device else "Kein Arm verbunden."
    grip_reason = ""
    if not commands_available:
        grip_reason = "Ablaufsteuerung nicht verbunden."
    elif hasattr(robot, "arm_dev") and not has_device:
        grip_reason = "Kein Arm verbunden."
    elif loose:
        grip_reason = "Zum Greifen oder Loslassen die Motoren festsetzen."
    elif state == "WAIT_RECIPIENT":
        grip_reason = "Die Übergabe wartet auf dieselbe Person."
    elif brain.grip_pending or state == "RELEASE" or (state == "HANDOVER" and getattr(brain, "release_wanted", False)):
        grip_reason = "Greiferbefehl wird ausgeführt."
    elif state not in ("IDLE", "HANDOVER", "FIST_WAIT", "FISTBUMP"):
        grip_reason = "Für die manuelle Bedienung den laufenden Auftrag stoppen."
    elif robot.v or robot.w:
        grip_reason = "Zuerst die Fahrbasis anhalten."
    elif state == "IDLE" and robot.busy():
        grip_reason = "Armbewegung läuft noch."
    return {"grip_action": "release" if release else "grip", "grip_label": "Loslassen" if release else "Greifen",
            "grip_available": not grip_reason, "grip_reason": grip_reason, "motors_loose": loose,
            "torque_available": not torque_reason, "torque_reason": torque_reason,
            "reason": grip_reason or torque_reason, "status": arm_recovery_status(robot) or brain.operator_status}


def status_text(robot, brain):
    """Aktivität für die Kopfzeile aus vorhandenen Zuständen, ohne Geräteabfragen."""
    if ARMCAL.get("auto"):
        return "Arm wird eingemessen"
    if ARMCAL["loose"]:
        return "Arm entriegelt"
    if ARMTEST["running"]:
        return "Greiftest läuft"
    if brain is not None and (status := MISSION_STATUS.get(brain.state)):
        return status
    if getattr(robot, "base", None) and robot.base.moving:
        return "Fährt"
    if robot.arm == "handover":
        return "Arm in Übergabe"
    if robot.busy():
        return "Bewegungsablauf läuft"
    if robot.arm == "unparked":
        return "Arm nicht geparkt"
    if robot.arm == "blocked":
        return "Arm gesperrt"
    if brain is not None:
        return IDLE_STATUS.get(brain.face, "Bereit")
    return "Diagnose aktiv"


def pi_temperature():
    """CPU-Temperatur als Grad Celsius oder None, falls kein Messwert verfügbar ist."""
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", encoding="ascii") as sensor:
            return round(int(sensor.read()) / 1000, 1)
    except (OSError, ValueError):
        return None


def drive_temperatures(robot):
    drive_base = getattr(robot, "base", None)
    if drive_base is None:
        return {"state": "disconnected", "celsius": [None, None]}
    return drive_base.servo_temperatures()


WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
CSS = """
nav{position:sticky;top:0;z-index:5;background-color:var(--pico-background-color);padding-inline:1rem;
    border-bottom:1px solid var(--pico-muted-border-color);flex-wrap:wrap}
.clanki-brand{display:flex;align-items:center;flex-wrap:wrap;gap:.45rem}
.clanki-status{display:inline-flex;align-items:center;gap:.3rem;color:var(--pico-muted-color);
    font-size:.8rem;line-height:1.2}
.clanki-status::before{content:"";flex:none;width:.45rem;height:.45rem;border-radius:50%;background:#c0a463}
.clanki-status[data-connection=live]::before{background:#65bd9d}
.clanki-status[data-connection=offline]{color:#ffb5ab}
.clanki-status[data-connection=offline]::before{background:#ff8c80}
.clanki-header-controls{display:flex;align-items:center;flex-wrap:wrap;gap:.35rem}
.clanki-header-controls button{margin:0;white-space:nowrap}
.clanki-header-button{padding:.25rem .55rem;font-size:.79rem}
.clanki-header-note{color:var(--pico-muted-color);font-size:.77rem;line-height:1.35;max-inline-size:min(19rem,100%)}
.clanki-header-note:empty{display:none}
.pi-temperature{display:inline-flex;align-items:center;padding:.15rem .4rem;border:1px solid
    var(--pico-muted-border-color);border-radius:.35rem;color:var(--pico-color);font-size:.77rem;
    line-height:1.2;font-variant-numeric:tabular-nums;white-space:nowrap;cursor:help}
.pi-temperature-info{display:none;position:absolute;inset-block-start:100%;inset-inline-start:.5rem;
    max-inline-size:calc(100vw - 1rem);padding:.5rem .65rem;border:1px solid var(--pico-muted-border-color);
    border-radius:.35rem;background:var(--pico-background-color);color:var(--pico-color);
    font-size:.8rem;line-height:1.45;box-shadow:0 .25rem .75rem #0005}
.pi-temperature:is(:hover,:focus) > .pi-temperature-info{display:block;white-space:normal}
.drive-temperature-item{max-inline-size:100%}
.drive-temperatures{display:flex;align-items:baseline;flex-wrap:wrap;gap:.12rem .45rem;border:1px solid
    var(--pico-muted-border-color);border-radius:.35rem;padding:.15rem .4rem;font-size:.77rem;line-height:1.35}
.drive-temperatures dl{display:flex;flex-wrap:wrap;gap:.1rem .55rem;margin:0}
.drive-temperatures dl>div{display:inline-flex;align-items:baseline;gap:.18rem;white-space:nowrap}
.drive-temperatures dt,.drive-temperatures dd{margin:0}
.drive-temperatures dt{color:var(--pico-muted-color)}
.drive-temperatures dd{font-variant-numeric:tabular-nums}
.drive-temperatures [hidden]{display:none}
nav ul{flex-wrap:wrap}
nav a{white-space:nowrap}
.grasp-actions{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:.35rem}
.grasp-actions>button{margin:0;padding-inline:.35rem;min-inline-size:0;font-size:.86rem}
.stop{background:#c62828;border-color:#c62828;color:#fff;font-weight:700;padding:.35rem 1.1rem;margin:0}
nav strong{font-size:1.2rem}
main{padding-block:1rem}
.cams{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,420px),1fr));gap:1rem}
.cams article{margin:0;padding:0;overflow:hidden}
.cams header{display:flex;justify-content:space-between;align-items:center;margin:0;padding:.5rem 1rem}
.cams img{display:block;width:100%;background:#000}
.pad{padding:1rem!important}
.actions{display:flex;flex-wrap:wrap;gap:.75rem;margin-block:1rem;align-items:center}
.actions [role=button],.actions button{margin:0}
.msg{padding:.75rem 1rem;border-radius:var(--pico-border-radius);background:var(--pico-card-sectioning-background-color)}
.warn{background:#5a1d1d;color:#ffd7d7}
img.shot{width:100%;border-radius:var(--pico-border-radius)}
.pixel{image-rendering:pixelated}
.hint{color:var(--pico-muted-color)}
"""


STATUS_SCRIPT = """<script>
(() => {
    const status = document.getElementById("clanki-status");
    const temperature = document.getElementById("pi-temperature");
    const temperatureDetail = document.getElementById("pi-temperature-detail");
    const driveReadings = document.querySelectorAll("[data-drive-temperature]");
    const driveMessage = document.getElementById("drive-temperature-message");
    const torque = document.getElementById("header-arm-torque");
    const armMessage = document.getElementById("header-arm-state");
    const armResult = document.getElementById("header-arm-result");
    const reset = document.getElementById("header-reset");
    const resetResult = document.getElementById("header-reset-result");
    const decimal = new Intl.NumberFormat("de-DE", {maximumFractionDigits: 1});
    let online = false;
    let instance = null;
    let armState = null;
    let armRequest = null;
    let torquePending = false;
    let restart = null;

    function show(connection, text) {
        status.dataset.connection = connection;
        if (status.textContent !== text) status.textContent = text;
    }

    function showTemperature(celsius) {
        const available = Number.isFinite(celsius);
        temperature.textContent = available ? `${Math.round(celsius)} °C` : "— °C";
        temperatureDetail.textContent = available ? `Aktuell ${decimal.format(celsius)} °C` : "Keine aktuelle Messung";
    }

    function showDriveTemperatures(sample) {
        const values = Array.isArray(sample?.celsius) ? sample.celsius : [];
        driveReadings.forEach((element, index) => {
            const value = values[index];
            element.textContent = Number.isFinite(value) ? `${decimal.format(value)} °C` : "— °C";
        });
        driveMessage.hidden = values.some(Number.isFinite);
        driveMessage.textContent = sample?.state === "disconnected" ? "Fahrbasis nicht verbunden" : "Keine aktuelle Messung";
    }

    function updateButtons() {
        const available = online && !torquePending && !restart;
        reset.disabled = !available;
        torque.disabled = !available || armState?.torque_available !== true;
        torque.textContent = armState ? (armState.motors_loose ? "Motoren festsetzen" : "Motoren lösen") : "Armmotoren";
        torque.title = armState?.torque_reason || (armState?.motors_loose === false ? "Arm vor dem Lösen festhalten." : "");
    }

    function clearArm(message) {
        armRequest = null;
        armState = null;
        armMessage.textContent = message;
        updateButtons();
    }

    async function refreshArm() {
        if (!online || torquePending || restart || armRequest) return;
        const request = fetch("/operator-controls", {cache: "no-store", signal: AbortSignal.timeout(2500)});
        armRequest = request;
        try {
            const response = await request;
            if (!response.ok) throw new Error();
            const state = await response.json();
            if (request !== armRequest) return;
            if (typeof state.motors_loose !== "boolean" || typeof state.torque_available !== "boolean") throw new Error();
            armState = state;
            armMessage.textContent = state.torque_reason || (state.motors_loose ? "Gelöst" : "Festgesetzt");
        } catch {
            if (request !== armRequest) return;
            armState = null;
            armMessage.textContent = "Armstatus momentan nicht erreichbar.";
        } finally {
            if (request === armRequest) {
                armRequest = null;
                updateButtons();
            }
        }
    }

    torque.addEventListener("click", async () => {
        if (torque.disabled || !armState) return;
        const action = armState.motors_loose ? "reset" : "loose";
        if (action === "loose" && !window.confirm("Armmotoren lösen? Den Arm zuerst festhalten.")) return;
        torquePending = true;
        armRequest = null;
        armResult.textContent = "Befehl wird gesendet …";
        updateButtons();
        try {
            const response = await fetch("/armcal/control", {
                method: "POST",
                headers: {"Content-Type": "application/json"},
                body: JSON.stringify({action}),
                signal: AbortSignal.timeout(15000),
            });
            const data = await response.json();
            if (!response.ok) throw new Error(data.error || "Serverfehler " + response.status);
            armResult.textContent = data.message || "Armbefehl bestätigt.";
        } catch (error) {
            armResult.textContent = "Armbefehl nicht bestätigt. " + error.message;
        } finally {
            torquePending = false;
            clearArm(online ? "Armstatus wird geladen …" : "Armstatus nicht erreichbar.");
            void refreshArm();
        }
    });

    function updateRestart() {
        if (!restart || !restart.waiting) return;
        if (!online) restart.sawOffline = true;
        const returned = restart.instance && instance ? instance !== restart.instance : restart.sawOffline;
        if (online && returned) {
            resetResult.textContent = "Clanki ist nach dem Neustart wieder erreichbar.";
            restart = null;
        } else if (Date.now() >= restart.deadline) {
            resetResult.textContent = "Neustart konnte nicht bestätigt werden. Der Verbindungsstatus steht oben.";
            restart = null;
        }
        updateButtons();
    }

    reset.addEventListener("click", async () => {
        if (reset.disabled || !window.confirm("Clanki neu starten? Beim Start kann der Arm in seine Ruheposition fahren.")) return;
        restart = {instance, waiting: false, sawOffline: false, deadline: Date.now() + 90000};
        resetResult.textContent = "Neustart wird angefordert …";
        clearArm("Armstatus wird geladen …");
        try {
            const response = await fetch("/restart", {
                method: "POST",
                headers: {"Content-Type": "application/json"},
                body: JSON.stringify({confirm: true}),
                signal: AbortSignal.timeout(8000),
            });
            const data = await response.json();
            if (!response.ok || data.ok !== true) {
                resetResult.textContent = data.error || "Neustart abgelehnt (HTTP " + response.status + ").";
                restart = null;
                return;
            }
            resetResult.textContent = data.message || "Neustart angefordert. Warte auf Clanki …";
            restart.waiting = true;
        } catch {
            resetResult.textContent = "Neustartantwort fehlt. Warte auf Clankis Status …";
            restart.waiting = true;
        } finally {
            updateRestart();
            updateButtons();
            if (!restart) void refreshArm();
        }
    });

    async function refresh() {
        try {
            const response = await fetch("/status", {
                cache: "no-store",
                signal: AbortSignal.timeout(2500),
            });
            if (!response.ok) throw new Error("Status nicht erreichbar");
            const {text, cpu_celsius, drive_temperatures, instance: currentInstance} = await response.json();
            if (typeof text !== "string" || !text) throw new Error("Status fehlt");
            online = true;
            instance = typeof currentInstance === "string" && currentInstance ? currentInstance : null;
            show("live", text);
            showTemperature(cpu_celsius);
            showDriveTemperatures(drive_temperatures);
        } catch {
            online = false;
            if (restart) restart.sawOffline = true;
            show("offline", "Verbindung verloren");
            showTemperature(null);
            showDriveTemperatures(null);
            clearArm("Armstatus nicht erreichbar.");
        } finally {
            updateRestart();
            updateButtons();
            void refreshArm();
            setTimeout(refresh, 1000);
        }
    }

    refresh();
})();
</script>"""


def html(title, body, here=""):
    """Seitenrahmen für alle Browser-Seiten: Pico.css (liegt in web/, geht ohne Internet) + Navigation."""
    links = [("/", "Stream"), ("/drive", "Steuern"), ("/teach", "Anlernen"),
             ("/armcal", "Einmessen & Feinjustierung"), ("/system", "Taskmanager")]
    nav = "".join(f'<li><a href="{u}"{" aria-current=page" if u == here else ""}>{t}</a></li>' for u, t in links)
    return f"""<!doctype html><html lang=de data-theme=dark><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>{title} · Clanki</title>
<link rel=stylesheet href="/pico.css?v=3"><style>{CSS}{VOLUME_CSS}</style>
<nav class=container-fluid aria-label="Clanki-Navigation">
<ul><li class=clanki-brand><strong>Clanki</strong>
<span id=clanki-status class=clanki-status role=status aria-atomic=true data-connection=pending>Verbinde …</span>
</li><li class=clanki-header-controls>
<button id="header-arm-torque" type="button" class="secondary outline clanki-header-button"
 aria-describedby="header-arm-state" disabled>Armmotoren</button>
<span id="header-arm-state" class=clanki-header-note role=status>Armstatus wird geladen …</span>
<span id="header-arm-result" class=clanki-header-note role=status></span>
</li><li><span class=pi-temperature tabindex=0 aria-describedby=pi-temperature-info>
<span id=pi-temperature>— °C</span>
<span id=pi-temperature-info class=pi-temperature-info role=tooltip>
<strong>Raspberry Pi · CPU-Temperatur</strong><br>
<span id=pi-temperature-detail>Keine aktuelle Messung</span><br>
Drosselung ab 80 °C · Standardlimit 85 °C
</span></span></li><li class=drive-temperature-item><div class=drive-temperatures role=group aria-label="Temperaturen der Fahrservos">
<span>Fahrservos</span><dl>
<div><dt title="Servo {LEFT}">Links</dt><dd data-drive-temperature>— °C</dd></div>
<div><dt title="Servo {RIGHT}">Rechts</dt><dd data-drive-temperature>— °C</dd></div>
</dl><span id=drive-temperature-message hidden></span></div></li>
<li>{VOLUME_CONTROL}</li></ul><ul>{nav}
<li class=clanki-header-controls><button class=stop onclick="fetch('/stop',{{method:'POST'}}).then(r=>r.text()).then(t=>this.textContent=t)"
>Stopp</button><button id="header-reset" type="button" class="secondary outline clanki-header-button"
 aria-describedby="header-reset-result" disabled>Reset</button>
<span id="header-reset-result" class=clanki-header-note role=status></span></li></ul></nav>
<main class=container-fluid>{body}</main>{STATUS_SCRIPT}{VOLUME_SCRIPT}{LIVE_FRAME_SCRIPT}"""


def note(text, warn=False):
    return f'<p class="msg{" warn" if warn else ""}">{text}</p>' if text else ""


def _grab_table():
    import roarm
    return roarm.GRAB_TABLE




def armtest_run(robot, name):
    from brain import VISION_OFF_MESSAGE
    if robot.vision_mode == "off":
        return VISION_OFF_MESSAGE
    if robot.arm_dev is None:
        return "Kein Arm gefunden."
    if ARMTEST["running"]:
        return "Läuft schon."
    with robot._detect_lock:
        observation = robot._observe_table()
        if observation is None or observation[0].H is None:
            return "Für den Greiftest die Tischkamera einmessen und ein aktuelles Bild aufnehmen."
        v, _, dets = observation
        candidates = [d for d in dets if d["name"] == name]
        if not candidates:
            return f"{name} gerade nicht erkannt."
        det = max(candidates, key=lambda d: d["conf"])
        pos = v.tools([det]).get(name)
        problem = robot._check_detection(v.H, det)
    if pos is None or problem == "unmeasured":
        return f"{name}: Greifpunkt nicht sicher messbar."
    if problem:
        return f"{name}: " + ("zu breit für die eingestellte Öffnung." if problem == "wide"
                               else "außerhalb der eingestellten Schräglage.")
    x, y = pick_mm(*pos)

    with robot._vision_lock:
        if robot.vision_mode == "off":
            return VISION_OFF_MESSAGE
        if ARMTEST["running"]:
            return "Läuft schon."
        ARMTEST["running"] = True

    def run():
        try:
            with robot._arm_lock:
                a = robot.arm_dev
                ok = a.pick(x, y)
                _show_control_action(robot, "picking")
                time.sleep(1.0)
                a.place(x, y)
                _show_control_action(robot, "releasing")
                a.rest()
            held = "Greifer hielt es" if ok else "Greifer war leer (ganz zu), also daneben gegriffen"
            ARMTEST["msg"] = f"Fertig: {name} bei x {x:.0f}, y {y:.0f} mm gegriffen und abgelegt. {held}."
        except Exception as e:
            ARMTEST["msg"] = f"Arm-Fehler: {e}"
            robot._arm_failed(e)
        finally:
            ARMTEST["running"] = False
    try:
        threading.Thread(target=run, daemon=True).start()
    except RuntimeError:
        ARMTEST["running"] = False
        raise
    return f"Greife {name} bei x {x:.0f}, y {y:.0f} mm …"


def armcal_page():
    manual = """<p>Zum Führen den Arm festhalten und die Motoren lösen. Je Ecke die Spitze auf die Marke setzen und die Armposition übernehmen. Danach die Motoren wieder festsetzen.</p>
<div class=actions><button type=button data-cal-action=loose>Motoren lösen</button>
<button type=button data-cal-action=reset>Motoren festsetzen</button>
<button type=button data-cal-action=auto>Automatisch einmessen</button></div>
<small>Beim automatischen Einmessen fährt der Arm neun Messpunkte an. Dafür den Bereich freihalten.</small>
<p role=status id=cal-arm-status></p>"""
    grip = """<p>Beim Test greift der Arm mit den gespeicherten Werten,
hebt das Werkzeug an und legt es wieder ab. Neben dem Arm bleiben.</p>
<button type=button data-cal-action=tools>Werkzeuge erkennen</button>
<div class=actions id=cal-grip-tools></div><p role=status id=cal-grip-status></p>"""
    with open(os.path.join(WEB, "calibration.html"), encoding="utf-8") as f:
        body = f.read().replace("{{MANUAL}}", manual).replace("{{GREIFTEST}}", grip)
    return html("Einmessen & Feinjustierung", body, here="/armcal")


def table_image_size(robot):
    frame = robot.table_raw_frame()
    if frame is None:
        raise RuntimeError("Die Tischkamera liefert noch kein Bild.")
    return list(frame.shape[1::-1])


def calibration_image_size(robot, record):
    import cv2
    try:
        return table_image_size(robot)
    except (RuntimeError, OSError, ImportError, IndexError, SystemExit, cv2.error):
        size = record.get("table_camera", {}).get("image_size")
        if not size:
            raise RuntimeError("Tischkamera nicht erreichbar. Zum ersten Einmessen ein Kamerabild laden.")
        return size


def calibration_state(record, revision, size):
    from calibration_web import state
    mechanics = {"pick_offset_mm": list(PICK_OFFSET), "grip_side_mm": GRIP_SIDE[0], "grab_table_mm": _grab_table()}
    return state(record, revision, size, mechanics)


def apply_calibration(robot, record):
    import vision
    from calibration_web import grasp_settings, write_record
    with robot._detect_lock, robot._table_lock:
        write_record(vision.CALIB, record)
        if robot._table is not None:
            robot._table[0].reload_calib()
        if (table_view := getattr(robot, "_table_view", None)) is not None:
            table_view.reload_calib()
        load_table_height()
        robot.grasp_settings = grasp_settings(record)
        robot.table_dets, robot.table_frame = [], None
        robot._tools_cache = robot._corr = robot._attempt = None
        robot._alignment_snapshot = {}


def calibration_status(robot):
    import calibration_web as cal
    with cal.LOCK:
        message = " ".join(filter(None, (ARMCAL["msg"], arm_recovery_status(robot))))
        return {"message": message, "loose": ARMCAL["loose"], "auto": bool(ARMCAL.get("auto")),
                "grip_running": ARMTEST["running"], "grip_message": ARMTEST["msg"],
                "teach_running": bool(ARMCAL.get("teach_running")),
                "arm_available": robot.arm_dev is not None,
                "blocked": calibration_blocks(robot),
                "tools": sorted({d["name"] for d in robot.table_dets if d["name"] in TOOLS})}


def calibration_blocks(robot):
    """Je Bedienhandlung der konkrete Sperrgrund, auch für die Statusanzeige."""
    import calibration_web as cal
    with cal.LOCK:
        brain = getattr(robot, "vision_brain", None)
        state = getattr(brain, "state", "IDLE")
        moving = None
        if ARMCAL.get("auto"):
            moving = "Die automatische Einmessung läuft."
        elif ARMCAL.get("teach_running"):
            moving = "Der Arm fährt einen eingelernten Punkt an."
        elif ARMTEST["running"]:
            moving = "Der Greiftest läuft."
        elif robot.arm == "fistbump":
            moving = "Das Fistbump-Angebot läuft. Mit Stopp beenden."
        elif getattr(robot, "_arm_jobs", 0) or time.monotonic() < robot._busy_until:
            moving = "Eine Armbewegung läuft noch. Ihr Ende abwarten."
        elif ARMCAL.get("control_running") or robot._arm_lock.locked():
            moving = "Ein Arm- oder Greiferbefehl wird gerade ausgeführt."
        missing = "Kein RoArm angeschlossen." if robot.arm_dev is None else None
        physical = moving or missing
        if not physical:
            if getattr(robot, "v", 0) or getattr(robot, "w", 0):
                physical = "Die Fahrbasis bewegt sich. Zuerst stoppen."
            elif getattr(brain, "grip_pending", False):
                physical = "Ein manueller Greiferbefehl steht aus."
            elif state != "IDLE":
                physical = f"Der Auftrag {state} läuft. Zuerst den Auftrag stoppen."
            elif robot.arm == "blocked":
                physical = arm_recovery_status(robot)
            elif robot.holding is not None:
                physical = f"Der Greifer hält {robot.holding}. Vor Armbewegungen die Übergabe abschließen."
            elif getattr(robot, "manual_grip", False):
                physical = "Manueller Griff geschlossen. Vor Armbewegungen die Last sichern und den Greifer öffnen."
            elif robot.arm not in ("home", "unparked"):
                physical = "Der Arm ist noch im Übergabe- oder Greifablauf."
        loose = "Motoren sind zur Handführung gelöst." if ARMCAL["loose"] else None
        park = arm_recovery_status(robot) if robot.arm == "unparked" else None
        vision_off = "Die Bilderkennung ist ausgeschaltet." if getattr(robot, "vision_mode", None) == "off" else None
        measuring = "Der Werkzeugauftrag verwendet noch die Einmessung." if state in ("ALIGN", "PICK", "WAIT_RECIPIENT") else None
        return {"save": moving or measuring, "position": moving or missing, "tools": vision_off,
                "loose": physical or loose, "reset": physical or (None if loose else "Keine Handführung aktiv."),
                "move_point": physical or loose, "auto": physical or loose or park,
                "grip": physical or loose or park or vision_off}


@contextmanager
def calibration_access(robot, action):
    """Reserviert Profilwechsel und explizite Bedienhandlungen gegen einen parallel startenden Arm-/Fahrbefehl."""
    import calibration_web as cal
    physical = action in ("loose", "reset", "auto", "grip", "move_point")
    with cal.LOCK:
        with DRIVE_CAL_LOCK:
            if physical and getattr(getattr(robot, "vision_brain", None), "_restarting", False):
                raise cal.CalibrationConflict("Clanki startet neu.")
            reason = calibration_blocks(robot)[action]
            if reason:
                raise cal.CalibrationConflict(reason)
            if physical:
                ARMCAL["control_running"] = True
        try:
            # Der Handfolger belegt denselben Lock wie eine Fahrt, Positionsabfragen halten cal.LOCK.
            if action in ("save", "position"):
                if not robot._arm_lock.acquire(blocking=False):
                    raise cal.CalibrationConflict("Der Arm führt gerade eine Bewegung aus.")
                try:
                    yield
                finally:
                    robot._arm_lock.release()
            else:
                yield
        finally:
            if physical:
                ARMCAL["control_running"] = False


def workspace_api(robot, payload):
    import calibration_web as cal
    import vision
    from arm_workspace import Workspace
    with cal.LOCK:
        record, _ = cal.read_record(vision.CALIB)
        current = cal.workspace_state(record)
        if payload is None:
            return current
        if payload.get("revision") != current["revision"]:
            raise cal.CalibrationConflict("Sperrbereiche wurden inzwischen geändert. Bitte neu laden.")
        if any(not isinstance(payload.get(key), dict) for key in cal.WORKSPACE_FIELDS):
            raise ValueError("Sperrbereiche und Greifereinstellungen fehlen.")
        for key in cal.WORKSPACE_FIELDS:
            if not current[key].keys() <= payload[key].keys():
                raise ValueError("Unvollständige Einstellungen für den Arbeitsraum.")
        updated = {**record, **{key: payload[key] for key in cal.WORKSPACE_FIELDS}}
        geometry = Workspace.from_record(updated)
        limits = cal.grasp_settings(updated)
        updated.update(arm_workspace=geometry.as_dict(), grasp_settings=limits)
        with calibration_access(robot, "save"):
            cal.write_record(vision.CALIB, updated)
            if robot.arm_dev is not None:
                robot.arm_dev.set_workspace(geometry)
            with robot._detect_lock:
                robot.grasp_settings = limits
                robot._alignment_snapshot = {}
                robot._tools_cache = robot._corr = robot._attempt = None
        return cal.workspace_state(updated)


def move_teach_point(robot, point):
    import calibration_web as cal
    from arm_workspace import Workspace
    import roarm
    import vision
    if robot.arm_dev is None or ARMCAL["loose"]:
        raise cal.CalibrationConflict("Zum Anfahren den Arm anschließen und die Motoren festsetzen.")
    if not isinstance(point, list) or len(point) != 3:
        raise ValueError("X, Y und Z des Zielpunkts in mm eingeben.")
    target = tuple(cal.finite(v) for v in point)
    workspace = Workspace.from_record(cal.read_record(vision.CALIB)[0])
    workspace.check_target(target)
    if roarm.Z_FLOOR is not None and target[2] < roarm.Z_FLOOR:
        raise ValueError("Der Punkt liegt unter der eingemessenen Mindesthöhe.")
    if not robot._arm_lock.acquire(blocking=False):
        raise cal.CalibrationConflict("Eine Armbewegung läuft noch. Punktfahrt nach ihrem Ende starten.")
    ARMCAL.update(teach_running=True, msg="Der Arm fährt den ausgewählten Punkt an.")

    def run():
        try:
            arm = robot.arm_dev
            start = arm.check_stationary()
            workspace.check_path(start, target)
            if not arm.move(*target, spd=roarm.SPEED_LIFT, exact=True):
                raise RuntimeError("Keine Fahrtbestätigung.")
            _show_control_action(robot, "curious")
            actual, settled = arm.settle(target, near_mm=3.)
            if settled is None or actual is None:
                raise RuntimeError("Zielposition nicht bestätigt.")
            ARMCAL["msg"] = "Punkt angefahren. Gemessen: " + " / ".join(f"{n:.1f}" for n in actual) + " mm."
        except Exception as exc:
            ARMCAL["msg"] = f"Punktfahrt abgebrochen: {exc}"
        finally:
            ARMCAL["teach_running"] = False
            robot._arm_lock.release()
    try:
        threading.Thread(target=run, daemon=True).start()
    except RuntimeError:
        ARMCAL["teach_running"] = False
        robot._arm_lock.release()
        raise


def calibration_api(robot, path, payload=None):
    import calibration_web as cal
    import vision
    if path == "/armcal/workspace":
        return workspace_api(robot, payload)
    if path == "/armcal/status":
        return calibration_status(robot)
    if path == "/armcal/position":
        with calibration_access(robot, "position"):
            p = robot.arm_dev.position()
        if p is None:
            raise RuntimeError("Der Arm liefert keine Position.")
        return {"arm_mm": list(p[:3])}
    if path == "/armcal/control":
        action = payload.get("action")
        if action not in ("tools", "move_point", "grip", "loose", "reset", "auto"):
            raise ValueError("Unbekannte Aktion.")
        with calibration_access(robot, action):
            if action == "tools":
                robot.tools()
            elif action == "move_point":
                move_teach_point(robot, payload.get("point_mm"))
            elif action == "grip" and payload.get("name") in TOOLS:
                if ARMCAL["loose"]:
                    raise cal.CalibrationConflict("Für den Greiftest die Motoren festsetzen.")
                ARMTEST["msg"] = armtest_run(robot, payload["name"])
            elif action in ("loose", "reset", "auto"):
                ARMCAL["msg"] = armcal_action(robot, action, {})
            else:
                raise ValueError("Unbekannte Aktion.")
        return calibration_status(robot)

    old, _ = cal.read_record(vision.CALIB)
    rev = cal.camera_revision(old)
    if path == "/armcal/state":
        return calibration_state(old, rev, calibration_image_size(robot, old))
    if payload.get("revision") != rev:
        raise cal.CalibrationConflict("Die gespeicherte Einmessung hat sich geändert. Bitte neu laden.")
    size = calibration_image_size(robot, old)
    draft = payload.get("draft")
    if path == "/armcal/preview":
        new = cal.build_record(old, draft, size)
        position = robot.arm_dev.pos if robot.arm_dev else None
        return cal.preview(new, size, payload, position)
    if path != "/armcal/save":
        raise ValueError("Unbekannte Aktion.")
    with calibration_access(robot, "save"):
        latest, _ = cal.read_record(vision.CALIB)
        if cal.camera_revision(latest) != rev:
            raise cal.CalibrationConflict("Einmessung wurde parallel geändert. Bitte neu laden.")
        new = cal.build_record(latest, draft, size)
        apply_calibration(robot, new)
        return calibration_state(new, cal.camera_revision(new), size)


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
        robot._alignment_snapshot = {}
        robot._tools_cache = None
    msg = f"Gespeichert: {len(items)} Vorlagen. Bestand: " + ", ".join(
        f"{'kein Werkzeug' if n == table.NONE else n} {c}x" for n, c in counts.items())
    if grasps:
        msg += ". Greifpunkte: " + ", ".join(f"{n} {c}x" for n, c in gcounts.items())
    return msg


PAGE = html("Stream", """<div class=cams>
<article><header><strong>Vorn</strong></header><img data-live-src="/front.jpg" alt="Vorderkamera"></article>
<article><header><strong>Tisch</strong></header><img data-live-src="/table.jpg" alt="Tischkamera"></article>
<article><header><strong>Karte</strong><a href="/map/reset" class=secondary>neu anfangen</a></header>
<img class=pixel data-live-src="/map.jpg" alt="Karte"></article></div>
<div class=actions><a role=button href="/wake">Clanki ansprechen</a>
<a role=button class=secondary href="/calibrate">Kalibrierung starten</a>
<small class=hint>25 s in 1,5–3 m Abstand quer vor dem Roboter gehen, sonst niemand im Bild</small></div>""" + VISION_CONTROLS, here="/")


def drive_page(settings=None):
    """Handsteuerung: Steuerkreuz (gedrückt halten = fahren, loslassen = stehen) + Aufträge per Knopf."""
    from brain import FOLLOW_LIMITS
    from brain import NAMES
    tools = "".join(f'<option value="{t}">{NAMES.get(t, t).split(" ", 1)[-1]}</option>' for t in TOOLS)
    target_options = "".join(
        f'<option value="{key}"{" selected" if settings and settings["target"] == key else ""}>{name}</option>'
        for key, name in (("white_cap", "Weiße Kappe"), ("person", "Alle Personen"), ("red_hair", "Rote Haare (Test)"))
    )
    sliders = []
    for key, label, unit, step in (
        ("speed", "Tempo", "m/s", 0.05),
        ("detection_fps", "Erkennungsrate", "Bilder/s", 1),
        ("search_angle", "Maximaler Suchwinkel", "°", 1),
        ("stop_distance", "Stoppabstand", "m", 0.1),
        ("distance_tolerance", "Abstandstoleranz ±", "m", 0.05),
        ("center_tolerance", "Toleranz um die Bildmitte", "% der Bildbreite", 5),
    ):
        low, high = FOLLOW_LIMITS[key]
        value = f"{settings[key]:g}" if settings is not None else ""
        sliders.append(f'<label>{label} <output for="{key}">{value}</output> {unit}'
                       f'<input id="{key}" data-setting type="range" min="{low:g}" max="{high:g}" '
                       f'step="{step}" value="{value}"></label>')
        if key == "distance_tolerance":
            sliders.append('<small class=hint><output id="still-range" for="stop_distance distance_tolerance"></output></small>')
    return html("Steuern", f"""<hgroup><h2>Steuern</h2><p>Pfeil gedrückt halten (Maus, Finger oder Pfeiltasten),
loslassen hält an. Manuelle Fahrt übernimmt laufende Fahraufträge.</p></hgroup>
<div class=cams><article><div class=drive-front><img data-live-src="/front.jpg" alt="Vorderkamera">
<span id="center-guides" aria-hidden="true"></span></div></article>
<article class=pad><div class=pad3>
<span></span><button data-v=1 data-w=0 aria-label="vorwärts">▲</button><span></span>
<button data-v=0 data-w=1 aria-label="links drehen">◀</button><button class=stop data-v=0 data-w=0 aria-label="Stopp">■</button>
<button data-v=0 data-w=-1 aria-label="rechts drehen">▶</button>
<span></span><button data-v=-1 data-w=0 aria-label="rückwärts">▼</button><span></span></div>
<label><input id="drive_while_gripping" type="checkbox" data-setting{" checked" if settings and settings.get("drive_while_gripping") else ""}>
Beim Greifen fahren</label>
<small class=hint>Beim Schließen der Backen geradeaus bis 0,05 m/s bei freiem LiDAR-Fahrweg.</small>
{"".join(sliders)}
<small class=hint>Bei 20 % markieren die Linien im Kamerabild 40 und 60 % der Bildbreite.</small>
<label>Zielperson <select id=target data-setting>{target_options}</select></label>
<div class=actions><button data-cmd="come">Komm her</button><button data-cmd="follow">Folgen</button></div>
<fieldset id="arm-light"><legend>Armbeleuchtung</legend>
<div class=actions><button type="button" data-light=on disabled>Licht ein</button>
<button type="button" data-light=off class=secondary disabled>Licht aus</button>
<button type="button" id="light-refresh" class="secondary outline">Status aktualisieren</button></div>
<small id="light-status" role=status>Lichtstatus wird geladen …</small></fieldset>
<fieldset><legend>Greifer und Armmotoren</legend>
<div class=grasp-actions><button type=button id=operator-grip aria-describedby=control-state disabled>Greifer</button>
<button type=button id=operator-torque class=secondary aria-describedby=control-state disabled>Armmotoren</button></div>
<small id=control-state role=status>Armstatus wird geladen …</small>
<p id=control-result role=status></p></fieldset>
<h4>Aufträge</h4><form id=grasp-order>
<label>Werkzeugauftrag <select name=tool required><option value="" selected disabled>Werkzeug auswählen</option>{tools}</select></label>
<button type=submit>Werkzeug holen</button></form>
<div class=actions><button type=button data-cmd="fistbump">Fistbump anbieten</button>
</div>
<p>Fistbump am echten Arm: Leeren Greifer mit freien Backen schließen, Hand zeigen und das Angebot starten.
Nach „Fistbump bereit“ kannst du den stillstehenden Greifer antippen.</p>
<p id=msg class=msg></p><p id=arm-status role=status></p></article></div>
<style>.pad3{{display:grid;grid-template-columns:repeat(3,4.5rem);gap:.5rem;justify-content:center;margin-bottom:1rem}}
.pad3 button{{height:4.5rem;font-size:1.6rem;margin:0;touch-action:none}}
.drive-front{{position:relative}}
#center-guides{{position:absolute;inset-block:0;left:50%;transform:translateX(-50%);border-inline:1px dashed #fffc;
    filter:drop-shadow(0 0 1px #000);pointer-events:none}}</style>
<script>
const controls = document.querySelectorAll("[data-setting]");
const msg = document.getElementById("msg");
const standoff = document.getElementById("stop_distance");
const tolerance = document.getElementById("distance_tolerance");
const stillRange = document.getElementById("still-range");
const horizontalCenter = document.getElementById("center_tolerance");
const guides = document.getElementById("center-guides");
const metres = new Intl.NumberFormat("de-DE", {{minimumFractionDigits: 2, maximumFractionDigits: 2}});
let pending = {{}}, request = null;
function showStillRange() {{
  const center = standoff.valueAsNumber, radius = tolerance.valueAsNumber;
  const text = `Abstandsbereich von ${{metres.format(center - radius)}} bis ${{metres.format(center + radius)}} m`;
  if (stillRange.value !== text) stillRange.value = text;
}}
showStillRange();
function showValue(control, value = control.value) {{
  const output = control.parentElement.querySelector("output");
  if (output) output.value = value;
  if (control === horizontalCenter) guides.style.width = value + "%";
}}
showValue(horizontalCenter);
async function exchangeSettings() {{
  let changes;
  try {{
    do {{
      changes = pending;
      pending = {{}};
      const options = Object.keys(changes).length
        ? {{method: "POST", headers: {{"Content-Type": "application/json"}}, body: JSON.stringify(changes)}}
        : {{cache: "no-store"}};
      const response = await fetch("/follow-settings", options);
      if (!response.ok) throw new Error("Fahreinstellungen konnten nicht übernommen werden.");
      const values = await response.json();
      controls.forEach(control => {{
        if (!(control.id in pending)) {{
          if (control.type === "checkbox") control.checked = values[control.id] === true;
          else control.value = values[control.id];
          showValue(control, values[control.id]);
        }}
      }});
      showStillRange();
    }} while (Object.keys(pending).length);
    return true;
  }} catch (error) {{
    pending = {{...changes, ...pending}};
    msg.textContent = error.message;
    return false;
  }}
}}
function syncSettings() {{
  if (!request) request = exchangeSettings().finally(() => {{ request = null; }});
  return request;
}}
controls.forEach(control => control.addEventListener("input", () => {{
  showValue(control);
  if (control === standoff || control === tolerance) showStillRange();
  pending[control.id] = control.type === "checkbox" ? control.checked :
    control.type === "range" ? control.valueAsNumber : control.value;
  syncSettings();
}}));
setInterval(() => {{ if (!document.hidden) syncSettings(); }}, 2000);
let timer = null, cur = null, commandTicket = 0;
document.querySelector("nav button.stop").addEventListener("click", () => {{ commandTicket++; stopDrive(); }});
async function send(v, w) {{
  try {{
    const response = await fetch(`/drive?forward=${{v}}&turn=${{w}}`, {{method: "POST"}});
    if (!response.ok && (v || w)) {{
      const state = await response.json();
      if (cur) msg.textContent = state.error || "Fahrt derzeit gesperrt.";
    }}
  }} catch {{
    if (cur) msg.textContent = "Fahrbefehl konnte nicht übertragen werden.";
  }}
}}
function go(b) {{
  commandTicket++;  // Manuell fahren oder stoppen verwirft einen noch auf Einstellungen wartenden Auftrag.
  const v = Number(b.dataset.v), w = Number(b.dataset.w);
  stopDrive();
  if (!v && !w) {{ fetch("/stop", {{method: "POST"}}); return; }}
  cur = b; send(v, w); timer = setInterval(() => send(v, w), 200);
}}
function stopDrive() {{ if (timer) clearInterval(timer); timer = null; if (cur) send(0, 0); cur = null; }}
document.querySelectorAll(".pad3 button").forEach(b => {{
  b.addEventListener("pointerdown", e => {{ e.preventDefault(); b.setPointerCapture(e.pointerId); go(b); }});
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(t => b.addEventListener(t, stopDrive));
}});
const pads = [...document.querySelectorAll(".pad3 button")].filter(b => b.dataset.v !== undefined);
const byKey = {{ArrowUp: pads[0], ArrowLeft: pads[1], ArrowRight: pads[3], ArrowDown: pads[4]}};
addEventListener("keydown", e => {{
  if (byKey[e.key] && !e.repeat && !e.target.closest?.("input, select, textarea, [contenteditable]")) {{
    e.preventDefault();
    go(byKey[e.key]);
  }}
}});
addEventListener("keyup", e => {{ if (byKey[e.key]) stopDrive(); }});
addEventListener("blur", stopDrive);
async function submitCommand(command) {{
  const ticket = ++commandTicket;
  if ((request || Object.keys(pending).length) && !await syncSettings()) return;
  if (ticket !== commandTicket) return;
  const response = await fetch("/cmd", {{method: "POST", body: command}});
  msg.textContent = await response.text();
}}
document.querySelectorAll("[data-cmd]").forEach(b => b.addEventListener("click", () => submitCommand(b.dataset.cmd)));
const graspOrder = document.getElementById("grasp-order");
graspOrder.addEventListener("submit", e => {{
  e.preventDefault();
  const tool = graspOrder.elements.tool.value;
  if (tool) submitCommand("bring " + tool);
}});
const lightButtons = document.querySelectorAll("#arm-light [data-light]");
const lightRefresh = document.getElementById("light-refresh");
const lightStatus = document.getElementById("light-status");
async function armLight(enabled) {{
  if (lightRefresh.disabled) return;
  const write = typeof enabled === "boolean";
  lightRefresh.disabled = true;
  lightButtons.forEach(b => b.disabled = true);
  lightStatus.textContent = write ? "Lichtbefehl wird gesendet …" : "Lichtstatus wird geladen …";
  try {{
    const options = {{cache: "no-store", signal: AbortSignal.timeout(10000)}};
    if (write) Object.assign(options, {{method: "POST", headers: {{"Content-Type": "application/json"}},
                                      body: JSON.stringify({{enabled}})}});
    const response = await fetch("/arm/light", options);
    const state = await response.json();
    if (!response.ok) throw new Error(state.error || "Serverfehler " + response.status);
    if (typeof state.available !== "boolean" || (state.enabled !== null && typeof state.enabled !== "boolean"))
      throw new Error("Ungültige Antwort vom Roboter.");
    lightButtons.forEach(b => b.disabled = !state.available);
    if (!state.available) lightStatus.textContent = "Armbeleuchtung nicht verfügbar.";
    else if (state.enabled === null) lightStatus.textContent = "Lichtstatus unbekannt.";
    else lightStatus.textContent = state.enabled ? "Zuletzt wurde „Licht ein“ gesendet." : "Zuletzt wurde „Licht aus“ gesendet.";
  }} catch (error) {{
    lightStatus.textContent = (write ? "Lichtbefehl nicht bestätigt. " : "Lichtstatus nicht verfügbar. ") + error.message;
  }} finally {{ lightRefresh.disabled = false; }}
}}
lightButtons.forEach(b => b.addEventListener("click", () => armLight(b.dataset.light === "on")));
lightRefresh.addEventListener("click", () => armLight());
armLight();

const armStatus = document.getElementById("arm-status");
const gripButton = document.getElementById("operator-grip");
const torqueButton = document.getElementById("operator-torque");
const controlState = document.getElementById("control-state");
const controlResult = document.getElementById("control-result");
let stateTimer, stateVersion = 0, armCommandPending = false;
async function showArmStatus() {{
  if (armCommandPending) return;
  const version = ++stateVersion;
  try {{
    const r = await fetch("/operator-controls", {{cache: "no-store", signal: AbortSignal.timeout(6000)}});
    if (!r.ok) throw new Error();
    const state = await r.json();
    if (version !== stateVersion) return;
    if (!["grip", "release"].includes(state.grip_action) || typeof state.grip_label !== "string"
        || typeof state.motors_loose !== "boolean") throw new Error();
    gripButton.dataset.action = state.grip_action;
    gripButton.textContent = state.grip_label;
    gripButton.disabled = state.grip_available !== true;
    torqueButton.dataset.action = state.motors_loose ? "reset" : "loose";
    torqueButton.textContent = state.motors_loose ? "Motoren festsetzen" : "Motoren lösen";
    torqueButton.disabled = state.torque_available !== true;
    const motors = state.motors_loose ? "Armmotoren gelöst." : state.torque_available ? "Arm vor dem Lösen festhalten." : "";
    const gripReason = state.grip_reason || "", torqueReason = state.torque_reason || "";
    gripButton.title = gripReason; torqueButton.title = torqueReason;
    const reasons = gripReason && torqueReason && gripReason !== torqueReason
      ? ["Greifer · " + gripReason, "Armmotoren · " + torqueReason] : [gripReason || torqueReason || state.reason];
    const note = [motors, ...reasons].filter(Boolean).join(" ");
    if (controlState.textContent !== note) controlState.textContent = note;
    if (armStatus.textContent !== state.status) armStatus.textContent = state.status || "";
  }} catch {{
    if (version !== stateVersion) return;
    gripButton.disabled = torqueButton.disabled = true;
    controlState.textContent = "Armstatus momentan nicht erreichbar.";
    armStatus.textContent = "";
  }} finally {{
    if (version === stateVersion) stateTimer = setTimeout(showArmStatus, 750);
  }}
}}
[gripButton, torqueButton].forEach(button => button.addEventListener("click", async event => {{
  if (button.disabled || armCommandPending || event.detail > 1) return;
  const action = button.dataset.action;
  armCommandPending = true;
  ++commandTicket; ++stateVersion; clearTimeout(stateTimer);
  gripButton.disabled = torqueButton.disabled = true;
  controlResult.textContent = "Befehl wird gesendet …";
  try {{
    const gripper = button === gripButton;
    const options = {{method: "POST", body: gripper ? action : JSON.stringify({{action}}), signal: AbortSignal.timeout(15000)}};
    if (!gripper) options.headers = {{"Content-Type": "application/json"}};
    const r = await fetch(gripper ? "/cmd" : "/armcal/control", options);
    if (gripper) {{
      const text = await r.text();
      if (!r.ok) throw new Error(text || "Serverfehler " + r.status);
      controlResult.textContent = text;
    }} else {{
      const result = await r.json();
      if (!r.ok) throw new Error(result.error || "Serverfehler " + r.status);
      controlResult.textContent = result.message;
    }}
  }} catch (error) {{ controlResult.textContent = "Befehl nicht bestätigt. " + error.message; }}
  finally {{ armCommandPending = false; showArmStatus(); }}
}}));
showArmStatus();
</script>""", here="/drive")


def serve(robot, port, wake=None, stop=None, command=None, abort=None, brain=None, *, host="::", manual_drive=None,
          restart=None):
    """Weboberfläche mit Live-Einzelbildern und MJPEG-Ansichten."""
    import cv2
    import json
    import calibration_web as cal
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from uuid import uuid4

    instance = uuid4().hex

    if brain is None:  # standalone real_robot.py --http: dieselben Reglereinstellungen für die Handsteuerung
        from brain import Brain
        brain = Brain(robot)

    if hasattr(robot, "vision_brain"):
        robot.vision_brain = brain
    monitor = ProcessMonitor()
    output_volume = OutputVolume()
    streams = {path: JpegStream(view, robot) for path, view in
               (("/front", compose), ("/table", compose_table), ("/map", compose_map))}
    snapshots = {f"{path}.jpg": stream for path, stream in streams.items()}
    table_requested_at = -math.inf
    gripper_requested_at = -math.inf
    gripper_requested = threading.Event()
    gripper_sample = None

    class Stream(BaseHTTPRequestHandler):
        def _json(self, data, status=200):
            body = json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self, data, kind, status=200):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json_object(self, limit):
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= limit:
                raise ValueError("Größe der Anfrage ungültig.")
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise ValueError("Ein JSON-Objekt wird erwartet.")
            return payload

        def _volume(self, post=False):
            if post and self.headers.get_content_type() != "application/json":
                self._json({"error": "Die Lautstärke als JSON senden."}, 415)
                return
            try:
                if post:
                    payload = self._json_object(64)
                    percent = payload.get("percent")
                    if set(payload) != {"percent"} or type(percent) is not int or not 0 <= percent <= 100:
                        raise ValueError("Die Lautstärke muss eine ganze Zahl zwischen 0 und 100 sein.")
                    result = output_volume.set_percent(percent)
                else:
                    result = output_volume.snapshot()
            except ValueError as exc:
                self._json({"error": str(exc)}, 400)
            except RuntimeError as exc:
                self._json({"error": str(exc)}, 503)
            else:
                self._json(result)

        def _arm_light(self, post=False):
            try:
                if post:
                    payload = self._json_object(1024)
                    if set(payload) != {"enabled"} or type(payload["enabled"]) is not bool:
                        raise ValueError("Für enabled wird true oder false erwartet.")
                    brain.apply_arm_light(payload["enabled"])
                result, status = robot.arm_light_state(), 200
            except ValueError as exc:
                result, status = {"error": str(exc)}, 400
            except (OSError, RuntimeError) as exc:
                result, status = {"error": str(exc)}, 503
            self._json(result, status)

        def _calibration(self, path, post=False):
            try:
                payload = None
                if post:
                    limit = 1024 * 1024 if path == "/armcal/workspace" else 65536
                    payload = self._json_object(limit)
                if path == "/armcal/raw.jpg":
                    frame = robot.table_raw_frame()
                    if frame is None:
                        raise RuntimeError("Die Tischkamera liefert noch kein Bild.")
                    self._body(cv2.imencode(".jpg", frame)[1].tobytes(), "image/jpeg")
                    return
                result = calibration_api(robot, path, payload)
                data = json.dumps(result, allow_nan=False).encode()
            except cal.CalibrationConflict as exc:
                data, status = json.dumps({"error": str(exc)}).encode(), 409
            except (KeyError, ValueError, TypeError, IndexError, OverflowError) as exc:
                data, status = json.dumps({"error": str(exc)}).encode(), 400
            except (RuntimeError, OSError, SystemExit, cv2.error, ImportError) as exc:
                data, status = json.dumps({"error": str(exc)}).encode(), 503
            else:
                status = 200
            self._body(data, "application/json; charset=utf-8", status)

        def do_GET(self):
            nonlocal table_requested_at, gripper_requested_at
            from urllib.parse import parse_qs, urlparse
            url = urlparse(self.path)
            if brain._restarting and (url.path.startswith(("/armcal/", "/armtest/"))
                                     or url.path in ("/wake", "/calibrate", "/teach", "/map/reset")):
                self._json({"error": "Clanki startet neu."}, 409)
                return
            snapshot = snapshots.get(url.path)
            if snapshot is not None:
                if url.path == "/table.jpg":
                    table_requested_at = time.monotonic()
                try:
                    try:
                        jpeg = snapshot.jpeg()
                    except (OSError, RuntimeError, cv2.error):
                        self._json({"error": "Kein Kamerabild verfügbar."}, 503)
                    else:
                        self._body(jpeg, "image/jpeg")
                except ConnectionError:
                    pass  # Der Browser hat die Anfrage abgebrochen.
                return
            if url.path == "/volume":
                self._volume()
                return
            if url.path == "/status":
                self._json({"text": status_text(robot, brain), "cpu_celsius": pi_temperature(), "instance": instance,
                            "drive_temperatures": drive_temperatures(robot)})
                return
            if url.path == "/vision":
                self._json(robot.vision_status())
                return
            if url.path == "/system/status":
                self._json(monitor.snapshot())
                return
            if url.path == "/system":
                self._body(html("Taskmanager", SYSTEM_BODY, here="/system").encode(),
                           "text/html; charset=utf-8")
                return
            if url.path == "/follow-settings":
                self._json(brain.follow_settings)
                return
            if url.path == "/arm/light":
                self._arm_light()
                return
            if url.path == "/operator-status":
                status = command("armstatus") if command else "Ablaufsteuerung nicht verbunden."
                self._body(status.encode(), "text/plain; charset=utf-8")
                return
            if url.path == "/operator-controls":
                self._json(operator_controls(robot, brain, command is not None))
                return
            if url.path == "/armcal/live-position":
                gripper_requested_at = time.monotonic()
                gripper_requested.set()
                arm = getattr(robot, "arm_dev", None)
                sample = gripper_sample
                if arm is None:
                    result = {"state": "disconnected", "arm": None}
                else:
                    age = time.monotonic() - sample[1] if sample is not None and sample[0] is arm else math.inf
                    if age <= LIVE_GRIPPER_MAX_AGE:
                        result = {"state": "ok", "arm": sample[2], "age_ms": round(age * 1000)}
                    else:
                        result = {"state": "unavailable", "arm": None}
                self._json(result)
                return
            if url.path in ("/armcal/state", "/armcal/status", "/armcal/raw.jpg", "/armcal/position", "/armcal/workspace"):
                self._calibration(url.path)
                return
            if url.path in ("/calibration.css", "/calibration.js", "/workspace.js", "/setup3d.js"):
                kind = "text/css" if url.path.endswith(".css") else "text/javascript"
                with open(os.path.join(WEB, url.path[1:]), "rb") as f:
                    self._body(f.read(), kind + "; charset=utf-8")
                return
            if url.path.startswith("/armcal"):
                if url.path == "/armcal.jpg":
                    body, kind = armcal_image(robot), "image/jpeg"
                elif url.path == "/armcal":
                    body, kind = armcal_page().encode(), "text/html; charset=utf-8"
                else:  # /armcal/<schritt>: ausführen, dann zurück zur Seite
                    try:
                        action = url.path.split("/")[-1]
                        with cal.LOCK:
                            if action == "arm":
                                access = "position"
                            elif action == "click":
                                access = "reset" if ARMCAL["loose"] and len(ARMCAL["pairs"]) == 3 else "save"
                            elif action in ("auto", "reset", "loose"):
                                access = action
                            else:
                                raise ValueError("Unbekannte Aktion.")
                            with calibration_access(robot, access):
                                ARMCAL["msg"] = armcal_action(robot, action, {k: v[0] for k, v in parse_qs(url.query).items()})
                    except (ValueError, RuntimeError) as exc:
                        ARMCAL["msg"] = str(exc)
                    self.send_response(303)
                    self.send_header("Location", "/armcal")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.end_headers()
                self.wfile.write(body)
                return
            if url.path.startswith("/armtest"):
                try:
                    if url.path == "/armtest/offset":
                        params = {k: v[0] for k, v in parse_qs(url.query).items()}
                        with calibration_access(robot, "save"):
                            import vision
                            record, _ = cal.read_record(vision.CALIB)
                            record["pick_offset_mm"] = [cal.finite(params.get(k, 0)) for k in ("dx", "dy")]
                            if "ds" in params:
                                record["grip_side_mm"] = cal.finite(params["ds"])
                            if "dz" in params:
                                record["grab_table_mm"] = cal.finite(params["dz"])
                            apply_calibration(robot, record)
                            ARMTEST["msg"] = "Greiferwerte gespeichert."
                    elif url.path[len("/armtest/"):] in TOOLS:
                        calibration_api(robot, "/armcal/control", {"action": "grip", "name": url.path.rsplit("/", 1)[1]})
                except (ValueError, RuntimeError) as exc:
                    ARMTEST["msg"] = str(exc)
                self.send_response(303)
                self.send_header("Location", "/armcal#greiftest")
                self.end_headers()
                return
            if url.path == "/pico.css":  # Pico liegt im Repo: Seiten sehen auch ohne Internet gut aus
                self.send_response(200)
                self.send_header("Content-Type", "text/css")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                with open(os.path.join(WEB, "pico.min.css"), "rb") as f:
                    self.wfile.write(f.read())
                return
            if self.path == "/stop":  # Stopp-Knopf (auch per GET, z. B. als Lesezeichen)
                self._stop()
                return
            if self.path == "/wake" and wake:  # wie das Wake-Word, für laute Umgebungen
                wake()
                self.send_response(303)
                self.send_header("Location", "/")
                self.end_headers()
                return
            if self.path == "/calibrate":  # Kalibrierung im laufenden Stream starten
                if not CAL_STATUS["text"].startswith("Kalibrierung: noch"):
                    CAL_STATUS["text"] = "Kalibrierung startet"
                    threading.Thread(target=calibrate, args=(robot,), daemon=True).start()
                self.send_response(303)
                self.send_header("Location", "/")
                self.end_headers()
                return
            if url.path == "/drive":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(drive_page(brain.follow_settings).encode())
                return
            if self.path in ("/teach", "/teach.jpg"):
                if self.path == "/teach.jpg":  # das beim Seitenaufruf eingefrorene Bild
                    body, kind = TEACH.get("jpg", b""), "image/jpeg"
                else:  # Seite und Bild aus demselben eingefrorenen Moment
                    if teach_snapshot(robot):
                        body = teach_page().encode()
                    else:
                        from brain import VISION_OFF_MESSAGE
                        message = VISION_OFF_MESSAGE if robot.vision_mode == "off" else "Kein Tischbild verfügbar."
                        body = html("Anlernen", note(message), here="/teach").encode()
                    kind = "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/map/reset":  # neue Karte, aktuelle Stelle wird (0, 0)
                from slam import Slam
                robot.slam = Slam()
                self.send_response(303)
                self.send_header("Location", "/")
                self.end_headers()
                return
            stream = streams.get(self.path)
            if stream is None:  # Übersichtsseite mit beiden Bildern
                self._body(PAGE.encode(), "text/html; charset=utf-8")
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            robot.table_watchers += self.path == "/table"
            try:
                while True:
                    self.wfile.write(stream.frame())
                    time.sleep(1 / STREAM_FPS)  # reicht zum Zuschauen und schont WLAN und CPU
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass  # Browser zu
            finally:
                robot.table_watchers -= self.path == "/table"

        def _stop(self):
            """Stopp aus dem Browser: wie das gesprochene "stopp" - Räder aus, Auftrag abbrechen."""
            robot.drive(0, 0)
            if stop:
                stop()
            elif hasattr(robot, "cancel_arm_activity"):
                robot.cancel_arm_activity()
            log("Stopp aus dem Browser")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write("Gestoppt".encode())

        def _restart(self):
            if self.headers.get_content_type() != "application/json":
                self._json({"error": "Neustart als JSON bestätigen."}, 415)
                return
            try:
                body = self._json_object(64)
                if set(body) != {"confirm"} or body["confirm"] is not True:
                    raise ValueError("Neustart bestätigen.")
            except ValueError as exc:
                self._json({"error": str(exc)}, 400)
                return
            if restart is None:
                self._json({"error": "Clanki läuft außerhalb des Systemdienstes."}, 503)
                return

            reason = None
            with brain._control_lock:
                if brain._restarting:
                    reason = "Clanki startet bereits neu."
                elif not cal.LOCK.acquire(blocking=False):
                    reason = "Eine Einmessung oder Geräteabfrage läuft noch."
                else:
                    try:
                        with DRIVE_CAL_LOCK:
                            base = getattr(robot, "base", None)
                            if ARMCAL["loose"]:
                                reason = "Vor dem Neustart die Armmotoren festsetzen."
                            elif (brain.state != "IDLE" or brain._dispatch_active or not brain.q.empty()
                                  or brain.grip_pending or robot.busy() or robot.v or robot.w
                                  or (base is not None and base.moving)
                                  or robot.arm not in ("home", "unparked") or robot.holding is not None
                                  or getattr(robot, "manual_grip", False)
                                  or (getattr(robot, "_arm_lock", None) is not None and robot._arm_lock.locked())):
                                reason = "Für den Neustart den Auftrag beenden, die Basis stoppen und den Greifer leeren."
                            else:
                                brain._restarting = True
                    finally:
                        cal.LOCK.release()
            if reason:
                self._json({"error": reason}, 409)
                return
            try:
                self._json({"ok": True, "message": "Clanki startet neu."})
            finally:
                restart()

        def do_POST(self):
            from urllib.parse import parse_qs, urlparse
            url = urlparse(self.path)
            if url.path == "/restart":
                self._restart()
                return
            if brain._restarting and url.path != "/stop":
                self._json({"error": "Clanki startet neu."}, 409)
                return
            if url.path == "/volume":
                self._volume(post=True)
                return
            if url.path == "/arm/light":
                self._arm_light(post=True)
                return
            if self.path == "/vision":
                try:
                    length = int(self.headers.get("Content-Length", 0))
                    if not 1 <= length <= 16:
                        raise ValueError("Ungültige Modusangabe.")
                    robot.set_vision_mode(self.rfile.read(length).decode("ascii").strip())
                except ValueError as e:
                    self._json({"error": str(e)}, 400)
                except SettingsWriteError as e:
                    self._json({"error": str(e)}, 503)
                except RuntimeError as e:
                    self._json({"error": str(e)}, 409)
                else:
                    self._json(robot.vision_status())
                return
            if url.path == "/follow-settings":
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 < size <= 1024:
                        raise ValueError("Ungültige Länge der Einstellungen.")
                    updates = json.loads(self.rfile.read(size))
                    if not isinstance(updates, dict) or not updates:
                        raise ValueError("Mindestens eine Einstellung angeben.")
                    settings = brain.set_follow_settings(**updates)
                except ValueError as exc:
                    self._json({"error": str(exc)}, 400)
                    return
                except SettingsWriteError as exc:
                    self._json({"error": str(exc)}, 503)
                    return
                except OSError:
                    self._json({"error": "Die Einstellung gilt. Der Stoppbefehl konnte nicht gesendet werden."}, 503)
                    return
                self._json(settings)
                return
            if self.path in ("/armcal/preview", "/armcal/save", "/armcal/control", "/armcal/workspace"):
                self._calibration(self.path, post=True)
                return
            if self.path == "/stop":
                self._stop()
                return
            if url.path == "/drive":
                try:
                    q = {k: float(v[0]) for k, v in parse_qs(url.query).items()}
                    if "forward" in q or "turn" in q:  # Steuerkreuz: Tempo bei jedem neuen Fahrimpuls lesen
                        forward, turn = q.get("forward", 0), q.get("turn", 0)
                        if forward not in (-1, 0, 1) or turn not in (-1, 0, 1):
                            raise ValueError("Ungültige Fahrtrichtung.")
                        speed = brain.follow_settings["speed"]
                        v, w = forward * speed, turn * speed * 4
                    else:  # direkte Angabe in m/s und rad/s für bestehende Aufrufer
                        v, w = q.get("v", 0.0), q.get("w", 0.0)
                        if not math.isfinite(v) or not math.isfinite(w):
                            raise ValueError("Ungültiges Tempo.")
                except ValueError as exc:
                    self._json({"error": str(exc)}, 400)
                    return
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
                return
            if self.path == "/cmd" and command:  # Auftrag per Knopf, wie getippt (bring <werkzeug>, come, …)
                line = self.rfile.read(int(self.headers.get("Content-Length", 0))).decode()
                answer = command(line)
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                self.wfile.write(str(answer).encode())
                return
            form = {k: v[0] for k, v in parse_qs(self.rfile.read(int(self.headers["Content-Length"])).decode()).items()}
            msg = teach_save(robot, form) if self.path == "/teach" else "?"
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(html("Anlernen", f"""<h2>Werkzeuge anlernen</h2>{note(msg)}
<div class=actions><a role=button href="/teach">Nochmal</a>
<a role=button class="secondary outline" href="/">Zum Stream</a></div>""", here="/teach").encode())

        def log_message(self, *args):
            pass

    class DualStack(ThreadingHTTPServer):
        address_family = socket.AF_INET6  # "::" nimmt unter Linux IPv6 und IPv4; NetBird-Namen lösen auch auf IPv6 auf

    server = DualStack((host, port), Stream)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def refresh_tools():
        while server.fileno() >= 0:
            if getattr(robot, "vision_mode", "auto") == "on" and (
                    robot.table_watchers > 0 or time.monotonic() - table_requested_at < TABLE_VIEW_TIMEOUT):
                robot.tools(max_age=TABLE_REFRESH)
            time.sleep(TABLE_REFRESH)
    threading.Thread(target=refresh_tools, daemon=True).start()

    def refresh_gripper():
        from arm_workspace import elbow_position

        nonlocal gripper_sample
        while server.fileno() >= 0:
            if not gripper_requested.wait(timeout=LIVE_GRIPPER_VIEW_TIMEOUT):
                continue
            now = time.monotonic()
            if now - gripper_requested_at > LIVE_GRIPPER_VIEW_TIMEOUT:
                gripper_requested.clear()
                continue
            arm = getattr(robot, "arm_dev", None)
            if arm is not None:
                # Die Hintergrundmessung belegt weder den Kalibrierlock noch den Bewegungslock.
                # Während eines Armablaufs nur vorhandene Rückmeldungen nutzen. Auch Handführung ist messbar.
                idle = not (robot._arm_lock.locked() or getattr(robot, "_arm_jobs", 0) or ARMCAL.get("auto")
                            or ARMCAL.get("teach_running") or ARMCAL.get("control_running") or ARMTEST["running"])
                sample = arm.live_position(LIVE_GRIPPER_INTERVAL, refresh=idle)
                if sample is not None:
                    stamp, position = sample
                    gripper_sample = (arm, stamp, {"xyz_mm": position, "elbow_mm": elbow_position(position)})
            time.sleep(max(0.0, now + LIVE_GRIPPER_INTERVAL - time.monotonic()))

    threading.Thread(target=refresh_gripper, daemon=True).start()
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
    want = CAM_IN_ARM[0] - 0.6
    assert x < 0 and abs(x - want * 1000) < 30 and abs(math.atan2(y, -x)) < abs(off) + 0.12, (x, y, z)
    fake._hand = ((1100, 300), (960, 1280), time.monotonic())  # Hand rechts oben im Bild
    x2, y2, z2 = RealRobot.hand_target(fake)
    assert y2 > y and z2 >= z, (x2, y2, z2)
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
    # Hand folgen: kleine Zitterbewegung (10 mm) ignorieren, echte Bewegung (80 mm) nachfahren, nach Loslassen aufhören
    moves, targets = [], [(300, 0, 100), (305, 5, 100)] + [(380, 0, 100)] * 8
    follow = SimpleNamespace(arm="handover", _arm_lock=threading.Lock(),
                             arm_dev=SimpleNamespace(move=lambda *t, spd, handover_motion: moves.append(t)))
    def next_target():
        if not targets:
            follow.arm = "home"  # losgelassen
            return None
        return targets.pop(0)
    follow.hand_target = next_target
    from roarm import HandoverMotion
    RealRobot._follow_hand(follow, (300, 0, 100), HandoverMotion())
    assert len(moves) >= 1 and all(m[0] > 330 for m in moves) and abs(moves[-1][0] - 380) < 25, moves
    # Greifbefehl: seitlicher Versatz steht immer quer zur Armrichtung (geradeaus -> y, zur Seite -> x)
    side, GRIP_SIDE[0] = GRIP_SIDE[0], 10.0
    assert all(abs(a - b) < 1e-6 for a, b in zip(pick_mm(0.3, 0.0), (300 + PICK_OFFSET[0], 10 + PICK_OFFSET[1])))
    gx, gy = pick_mm(0.0, -0.3)  # Arm zeigt nach rechts: "links davon" ist +x
    assert abs(gx - (10 + PICK_OFFSET[0])) < 1e-6 and abs(gy - (-300 + PICK_OFFSET[1])) < 1e-6, (gx, gy)
    GRIP_SIDE[0] = side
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
