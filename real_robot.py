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

from robot import TABLE_LEVELS, TOOLS

# Kalibrierknopf: welche Kamera wo steckt; pi0/pi1 = Flachbandkabel, 0/1/… = USB (/dev/videoN)
FRONT_CAM = os.environ.get("CLANKI_FRONT_CAM", "pi0")
TABLE_CAM = os.environ.get("CLANKI_TABLE_CAM", "pi1")
# Kalibrierknopf: waagerechtes Sichtfeld der Vorderkamera in Grad; 120°-Weitwinkel (diagonal) ≈ 110° waagerecht
FRONT_HFOV = float(os.environ.get("CLANKI_FRONT_HFOV", 110 if FRONT_CAM.startswith("pi") else 70))
CALIB_FRONT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_front.json")  # aus `calibrate`
FRONT_OFFSET = 0.0  # Grad; Verdrehung Kamera gegen LiDAR (links positiv), kommt aus calib_front.json
PERSON_STALE = 0.8   # s; ältere Personenerkennung zählt nicht (bei 5 Bildern/s kommt alle 0,2 s eine)
# Ziel = eine Person (wer weckt oder im Web-UI angeklickt wird), in Kartenkoordinaten. Der LiDAR hält sie fest,
# auch außerhalb des Kamerabilds; die Kamera schaltet nur auf und springt ein, wenn der LiDAR sie nicht findet.
TRACK_STEP = 0.4     # Kalibrierknopf: m, so weit darf die Person zwischen zwei Scans springen
TRACK_SPEED = 1.5    # m/s Gehtempo: je länger ohne Treffer, desto weiter wird gesucht
TRACK_LOST = 3.0     # s ohne Treffer, dann ist das Ziel weg (Ablaufsteuerung sucht neu)
GROUP_GAP = 0.15     # Kalibrierknopf: m Lücke zwischen LiDAR-Echos, ab der eine neue Gruppe anfängt
PERSON_WIDTH = 0.6   # Kalibrierknopf: breitere Echo-Gruppen sind Wand/Möbel, keine Person (Bein ~0,1, Rumpf ~0,4)
CAM_MATCH = 0.8      # m: Kamera-Person so nah am Ziel ist das Ziel; andere Personen im Bild zählen nicht
CLICK_WIN = math.radians(15)  # Klick im Web-UI: Person höchstens so weit neben der Klickrichtung
FUSE_WIDTH = math.radians(10)  # Kalibrierknopf: LiDAR-Sektor um die Kamera-Richtung, aus dem der Abstand kommt


def fuse(bearing, cam_dist, scan, width=FUSE_WIDTH, ratio=2.0, cut=False):
    """Abstand zur Person: LiDAR in Kamera-Richtung (genau), aber nur Echos, die grob zur Kameraschätzung
    passen (Faktor ratio). Sonst stand etwas zwischen Roboter und Person -> grobe Kameraschätzung.
    cut: Person oben/unten abgeschnitten (nah) -> Kameraschätzung ist nur Obergrenze, näher ist immer plausibel."""
    lo = 0.0 if cut else cam_dist / ratio
    near = [d for a, d in scan if abs(math.remainder(a - bearing, 2 * math.pi)) <= width / 2
            and lo <= d <= cam_dist * ratio]
    return min(near) if near else cam_dist


def to_world(pose, bearing, dist):
    x, y, th = pose
    return x + dist * math.cos(th + bearing), y + dist * math.sin(th + bearing)


def to_robot(pose, xy):
    x, y, th = pose
    return math.remainder(math.atan2(xy[1] - y, xy[0] - x) - th, 2 * math.pi), math.dist(xy, (x, y))


def groups(points, pose):
    """LiDAR-Punkte [(winkel, distanz)] -> Mitten (x, y) der Echo-Gruppen, die schmal genug für eine Person sind."""
    xy = [to_world(pose, a, d) for a, d in sorted(points) if d > 0]
    out, cur = [], xy[:1]
    for p in xy[1:] + [None]:
        if p and math.dist(cur[-1], p) <= GROUP_GAP:
            cur.append(p)
            continue
        if cur and math.dist(cur[0], cur[-1]) <= PERSON_WIDTH:
            out.append((sum(q[0] for q in cur) / len(cur), sum(q[1] for q in cur) / len(cur)))
        cur = [p]
    return out


def track(target, points, pose, reach):
    """Ziel (x, y) in der Karte im neuen Scan wiederfinden: nächste personenschmale Echo-Gruppe in Reichweite, oder None.
    ponytail: gehen zwei Personen dicht aneinander vorbei, kann er tauschen; dann hilft nur neu aufschalten."""
    near = [g for g in groups(points, pose) if math.dist(g, target) <= reach]
    return min(near, key=lambda g: math.dist(g, target), default=None)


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
# Konrad 05.12. nachmittags (neuer Tisch): Kamera 33 cm vor dem Arm, 61 cm über dem Tisch (Tisch 11,4 cm unter der
# Arm-Basis), Arm zeigt zur Kamera, beide schauen nach vorn
CAM_IN_ARM = (0.33, 0.0, 0.61 - 0.114)  # m: Vorderkamera im Arm-System (x = Arm geradeaus, y links, z hoch)
CAM_YAW = 0.0       # Grad: Blickrichtung der Kamera im Arm-System (links positiv)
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
FRONT_FPS = 5.0     # Personen-/Handerkennung je Sekunde (die Kamera liefert bis zu 30; 5 reicht fürs Folgen)
DRIVE_V_MAX = 0.3   # m/s: Höchsttempo der echten Fahrbasis (Ablaufsteuerung plant mit bis zu 0,8)
DRIVE_W_MAX = 1.0   # rad/s
TABLE_SECONDS = 0.0  # so lange "fährt" der Tisch; 0, solange es keinen Hubtisch gibt (dann echte Rückmeldung)
CORRECT_MAX = 0.04  # m: größte Korrektur aus dem Nachmessen per Kamera (sonst Fehlmessung)
PICK_CAM_MARGIN = 0.15  # rad: Greifer nur so knapp vor "leer" -> zur Sicherheit mit der Kamera nachsehen
PICK_CHECK_M = 0.03  # liegt das Werkzeug nach dem Greifen noch so nah an der alten Stelle: daneben gegriffen
GRASPLOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grasplog")  # jeder Greifversuch: Bilder + Daten
PICK_OFFSET = [0.0, 0.0]
# mm quer zur Armrichtung (links positiv): eine Backe des RoArm-Greifers ist fest, die Mitte zwischen den
# geöffneten Backen liegt neben der Armmitte. Mittig angefahren landet die feste Backe AUF dem Werkzeug und
# schiebt es weg (grasplog 05.12.). Im Greiftest einstellbar, kommt aus calib.json
GRIP_SIDE = [10.0]


def pick_mm(x, y):
    """Werkzeugposition (m, Arm-System) -> Greifbefehl in mm: + Versatz (fest) + seitlich zur Armrichtung."""
    a = math.atan2(y, x)
    return (x * 1000 + PICK_OFFSET[0] - GRIP_SIDE[0] * math.sin(a),
            y * 1000 + PICK_OFFSET[1] + GRIP_SIDE[0] * math.cos(a))  # mm (x vom Arm weg, y nach links): Korrektur fürs Greifen, aus calib.json


def load_table_height():
    """Tischhöhe aus calib.json (Arm einmessen) an den Arm-Treiber geben."""
    import json
    import roarm
    import vision
    if os.path.exists(vision.CALIB):
        c = json.load(open(vision.CALIB))
        PICK_OFFSET[:] = c.get("pick_offset_mm", [0.0, 0.0])
        GRIP_SIDE[0] = c.get("grip_side_mm", GRIP_SIDE[0])
        roarm.GRAB_TABLE = c.get("grab_table_mm", roarm.GRAB_TABLE)
        z = c.get("z_table_mm")
        if z is not None:
            roarm.set_table_height(z)
            log(f"Tischhöhe {z:.0f} mm: greift bei {roarm.Z_GRAB:.0f} mm, fährt an bei {roarm.Z_ABOVE:.0f} mm")


def log(text):
    print(f"[robot] {text}", file=sys.stderr, flush=True)


class RealRobot:
    def __init__(self, lidar=None):
        from lidar import Lidar
        load_front_calib()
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
        self.level, self.arm, self.holding = "low", "home", None
        self.v = self.w = 0.0
        self._busy_until = 0.0
        self._people, self._people_stamp = [], 0.0  # alle Personen im letzten Kamerabild
        self._target, self._target_t, self.target_by = None, 0.0, None  # Ziel (x, y) in der Karte, zuletzt gesehen, von wem
        self._target_lock = threading.Lock()
        self._hand = None  # ((x, y) Pixel, (h, w) Bild, zeitpunkt) der ausgestreckten Hand (Vorderkamera)
        self.front_person = None  # Erkennung der Hauptperson (das Ziel), für die Anzeige
        self._arm_lock = threading.Lock()
        if self.arm_dev:  # Arm beim Start aus dem Kamerabild
            threading.Timer(0.5, lambda: self._arm_job(lambda a: a.rest(), 0)).start()
        self._front = self._table = None
        self._table_lock = threading.Lock()
        self._detect_lock = threading.Lock()
        self.table_frame = None
        self.table_watchers = 0  # offene /table-Streams; nur dann läuft die teure Erkennung für die Anzeige
        self.front_view = None
        self.table_dets = []
        self._tools_cache = None  # (zeitpunkt, ergebnis) der letzten Erkennung
        threading.Thread(target=self._watch_front, daemon=True).start()
        from slam import Slam
        self.slam = Slam()
        self._goal = None  # (x, y, zeitpunkt) in der Karte, von route()
        threading.Thread(target=self._map, daemon=True).start()
        self._corr = None  # (werkzeug, (dx, dy) m): Korrektur aus dem Nachmessen per Kamera
        self.dropped = False  # Greifer ging leer zu, während er etwas halten sollte (Ablaufsteuerung reagiert)
        threading.Thread(target=self._watch_grip, daemon=True).start()

    # --- Wahrnehmung (echt) ---
    def scan(self):
        return self.lidar.scan()

    def _seen(self, pose):
        """Personen im Kamerabild -> [(winkel, (x, y))]; Abstand aus dem LiDAR, wo er passt."""
        if time.monotonic() - self._people_stamp > PERSON_STALE:
            return []
        scan, out = self.scan(), []
        for b, d, cut in self._people:
            b += math.radians(FRONT_OFFSET)
            out.append((b, to_world(pose, b, fuse(b, d, scan, cut=cut))))
        return out

    def person(self):
        """Das Ziel (winkel, distanz) im Roboter oder None. Ohne Ziel wird die nächste Person im Bild zum Ziel."""
        with self._target_lock:
            now, pose = time.monotonic(), self.slam.pose
            seen = [xy for _, xy in self._seen(pose)]
            if self._target is None:
                if seen:
                    self._target, self._target_t, self.target_by = min(seen, key=lambda p: math.dist(p, pose[:2])), now, "Kamera"
            else:
                reach = TRACK_STEP + TRACK_SPEED * (now - self._target_t)
                hit = track(self._target, self.lidar.points, pose, reach)
                by = "LiDAR"
                if hit is None:
                    hit = min((p for p in seen if math.dist(p, self._target) <= CAM_MATCH),
                              key=lambda p: math.dist(p, self._target), default=None)
                    by = "Kamera"
                if hit:
                    self._target, self._target_t, self.target_by = hit, now, by
                elif now - self._target_t > TRACK_LOST:
                    self._target = self.target_by = None
            return to_robot(pose, self._target) if self._target else None

    def lock_person(self, bearing=None):
        """Neues Ziel. Ohne Richtung (Aufwecken): die nächste Person, die die Kamera sieht.
        Mit Richtung (Klick ins Kamerabild): die Person dort. -> False, wenn dort niemand ist (Ziel bleibt)."""
        with self._target_lock:
            if bearing is None:
                self._target = self.target_by = None
                return True
            pose = self.slam.pose
            near = [(abs(math.remainder(b - bearing, 2 * math.pi)), xy) for b, xy in self._seen(pose)]
            near = [n for n in near if n[0] <= CLICK_WIN]
            if not near:
                return False
            self._target, self._target_t, self.target_by = min(near)[1], time.monotonic(), "Klick"
            return True

    def tools(self, max_age=0):
        """Tischkamera auf Anfrage (~1–2 s auf dem Pi): name -> (x, y) in Arm-Koordinaten.
        max_age > 0: ein höchstens so altes Ergebnis wiederverwenden (fürs Gespräch; Greifen will frisch)."""
        if max_age and self._tools_cache and time.monotonic() - self._tools_cache[0] < max_age:
            return dict(self._tools_cache[1])
        found = self._detect_tools()
        self._tools_cache = (time.monotonic(), found)
        return dict(found)

    def _detect_tools(self):
        try:
            v, grab = self.table_source()
            frame = grab()
            with self._detect_lock:  # Stream-Auffrischung, Anfragen und Anlernen teilen sich das Modell
                p = self.arm_dev.pos if self.arm_dev else None
                # Arm selbst aus der Erkennung rechnen - nur wenn er gerade über dem Tisch ist (nicht in Ruhepose)
                v.arm_xy = (p[0] / 1000, p[1] / 1000) if p and self.arm != "home" and math.hypot(*p[:2]) > 80 else None
                all_dets = v.detect(frame)
            self.table_dets, self.table_frame = all_dets, frame  # Anzeige zeigt alles, auch "unknown"
            dets = [d for d in all_dets if d["name"] in TOOLS]
        except Exception as e:  # keine Kamera, kein Problem: dann liegt eben nichts auf dem Tisch
            log(f"Tischkamera: {e}")
            return {}
        if v.H is not None:
            return v.tools(dets)
        # ponytail: Platzhalter-Abbildung ohne calib.json, bis die Tischmarken eingemessen sind
        h, w = frame.shape[:2]
        return {d["name"]: (0.12 + 0.23 * (1 - d["center"][1] / h), 0.15 - 0.3 * d["center"][0] / w) for d in dets}

    def table_source(self):
        """Tischkamera einmal öffnen (Lese-Thread hält das neueste Bild), dann gemeinsam nutzen."""
        with self._table_lock:  # Stream und Erkennung greifen gleichzeitig zu; nur einmal öffnen
            if self._table is None:
                import vision
                self._table = (vision.Vision(("table",)), vision.open_source(["--cam", TABLE_CAM]))
        return self._table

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
        import roarm
        while True:
            time.sleep(GRIP_CHECK)
            if self.arm not in ("holding", "handover") or not self.arm_dev or self.dropped:
                continue
            if not self._arm_lock.acquire(blocking=False):
                continue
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
        try:
            import vision
            vision.CAM_HFOV = math.radians(FRONT_HFOV)
            v, grab = vision.Vision(("front",)), vision.open_source(["--cam", FRONT_CAM])
        except Exception as e:
            log(f"Vorderkamera nicht verfügbar, sehe keine Personen: {e}")
            return
        while True:
            time.sleep(max(0.0, 1 / FRONT_FPS - (time.monotonic() - getattr(self, "_front_t", 0.0))))
            self._front_t = time.monotonic()
            frame = grab()
            try:
                dets = v.detect(frame)
            except Exception as e:  # Hailo kann bei PCIe-Aussetzern hängen: neu verbinden statt still sterben
                log(f"Personenerkennung ausgefallen, verbinde neu: {e}")
                time.sleep(1)
                try:
                    v = vision.Vision(("front",))
                except Exception as e:
                    log(f"Neuverbindung gescheitert: {e}")
                continue
            # Hauptperson = das Ziel (person()), ohne Ziel die nächste: Abstand je erkannter Person per LiDAR in ihrer
            # Richtung. Danach zählt nur noch sie - alle anderen fliegen raus (keine Hand-, Karten- oder Anzeige-Arbeit)
            scan, off, target = self.scan(), math.radians(FRONT_OFFSET), self._target
            people = [vision.person_of(d, frame.shape) for d in dets if d["name"] == "person"]
            self._people, self._people_stamp = people, time.monotonic()  # alle, fürs Aufschalten und den Klick
            dist = lambda q: fuse(q[0] + off, q[1], scan, cut=q[2])
            if target:
                dist = lambda q, near=dist: math.dist(to_world(self.slam.pose, q[0] + off, near(q)), target)
            chosen = vision.choose_person(dets, frame.shape, dist)
            if chosen and target and dist(chosen[1]) > CAM_MATCH:
                chosen = None  # im Bild ist nur jemand anderes
            dets = [d for d in dets if d["name"] != "person" or (chosen and d is chosen[0])]
            self.front_view = (frame, dets, v)  # nur für die Live-Anzeige
            if chosen:
                self.front_person = chosen[0]  # für die Anzeige
            hd = vision.main_hand(dets, chosen[0] if chosen else None)
            if hd:
                self._hand = (hd, frame.shape[:2], time.monotonic())

    # --- Aktoren (Platzhalter) ---
    # ponytail: Fahrbasis, Tisch und RoArm-M2 fehlen noch; hier deren Ansteuerung einsetzen
    def drive(self, v, w):
        # ponytail: feste Grenzen für die ersten Fahrten auf der echten Basis; anheben, wenn sie sicher fährt
        v = max(-DRIVE_V_MAX, min(DRIVE_V_MAX, v))
        w = max(-DRIVE_W_MAX, min(DRIVE_W_MAX, w))
        if (round(v, 2), round(w, 2)) != (round(self.v, 2), round(self.w, 2)):
            log(f"fahren v={v:.2f} m/s w={w:.2f} rad/s")
        self.v, self.w = v, w
        if self.base:
            self.base.drive(v, w)

    def table(self, level):
        assert level in TABLE_LEVELS, level
        log(f"Tisch -> {level}")
        self.level = level
        self._hold(TABLE_SECONDS)

    def arm_pick(self, name, x, y):
        log(f"Arm greift {name} bei ({x:.2f}, {y:.2f}) m")
        self.holding, self.arm = name, "holding"
        self._pick_xy, self._grip_ok = (x, y), True
        # Nach einem Fehlgriff: um die per Kamera gemessene Abweichung des Greifers korrigieren
        corr = self._corr[1] if self._corr and self._corr[0] == name else (0.0, 0.0)
        if corr != (0.0, 0.0):
            log(f"Korrigiere um {corr[0] * 1000:+.0f} / {corr[1] * 1000:+.0f} mm (Kamera)")
        # Was die Tischkamera vor dem Griff sah: daraus wird nach dem Griff gelernt (pick_ok)
        dets = [d for d in self.table_dets if d["name"] == name]
        self._attempt = (self.table_frame, max(dets, key=lambda d: d["conf"])) if dets else None

        def job(a):
            self._grip_ok = a.pick(*pick_mm(x + corr[0], y + corr[1]),
                                   at_bottom=lambda: self._measure_grip(name, (x, y), corr))
            log(f"Greifer hält etwas: {'ja' if self._grip_ok else 'nein'}")
            if self._grip_ok:
                # aus dem Kamerabild und gleich dahin, wo übergeben wird: zur Hand, wenn sie schon zu sehen ist
                import roarm
                t = self.hand_target()
                if t:
                    log(f"Direkt zur Hand: x {t[0]:.0f}, y {t[1]:.0f}, z {t[2]:.0f} mm")
                    a.move(*t, spd=roarm.SPEED_CARRY)
                else:
                    a.handover()
        self._arm_job(job, 2.5)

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
            # gewollt steht die Armmitte um GRIP_SIDE neben dem Greifpunkt (feste Backe), das ist kein Fehler
            ang = math.atan2(target[1], target[0])
            want = (target[0] - GRIP_SIDE[0] / 1000 * math.sin(ang), target[1] + GRIP_SIDE[0] / 1000 * math.cos(ang))
            err = (want[0] - c[0], want[1] - c[1])
            log(f"Greifer steht {err[0] * 1000:+.0f} / {err[1] * 1000:+.0f} mm neben dem Greifpunkt")
            total = (applied[0] + err[0], applied[1] + err[1])
            if math.hypot(*total) <= CORRECT_MAX:
                self._corr = (name, total)
        except Exception as e:
            log(f"Nachmessen fehlgeschlagen: {e}")

    def grasp_problem(self, name):
        """Vor dem Griff (nach tools()): kann der Greifer das Werkzeug dort packen? -> None, "skew", "wide"."""
        import vision
        dets = [d for d in self.table_dets if d["name"] == name]
        H = self._table[0].H if self._table else None
        if not dets or H is None:
            return None
        d = max(dets, key=lambda d: d["conf"])
        return vision.grasp_check(H, d["poly"], d["center"], d["angle"])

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
        if not self._attempt or self._attempt[0] is None:
            return
        import json
        import cv2
        import table
        frame, d = self._attempt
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

    def hand_target(self):
        """Hingehaltene Hand -> Übergabepunkt (x, y, z) in mm im Arm-System, oder None.
        Waagerecht: nächster LiDAR-Punkt am Körper in Richtung der Hand (Kamera) bzw. der Person - liegt er
        deutlich vor dem Körper, ist es die Hand (genauer als die Kamera allein). Sonst Körper minus HAND_AHEAD.
        Höhe: aus dem Kamerabild der Hand (der LiDAR sieht nur eine Ebene), ohne Hand im Bild HAND_Z_DEFAULT.
        Ergebnis in die Reichweite des Arms geklemmt."""
        cam = self._hand if self._hand and time.monotonic() - self._hand[2] <= HAND_STALE else None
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
        elif cam:
            d = max((near[2] if near else p[1] if p else 0.8) - HAND_AHEAD, 0.2)
            cz = CAM_IN_ARM[2] + d * math.tan(elev)
        else:
            return None  # weder Hand im Bild noch vor dem Körper: Standard-Übergabepose
        # Kamera-System (x Blickrichtung, y links, z hoch) -> um CAM_YAW drehen -> an CAM_IN_ARM verschieben
        yaw = math.radians(CAM_YAW) + bearing
        x = CAM_IN_ARM[0] + d * math.cos(yaw)
        y = CAM_IN_ARM[1] + d * math.sin(yaw)
        r = math.hypot(x, y)
        k = min(max(r, REACH[0]), REACH[1]) / r if r else 0
        return x * k * 1000, y * k * 1000, min(max(cz + HAND_ABOVE, HAND_Z[0]), HAND_Z[1]) * 1000

    def arm_handover(self):
        log("Arm reicht rüber")
        self.arm = "handover"

        def job(a):
            end = time.monotonic() + HAND_WAIT
            while (t := self.hand_target()) is None and time.monotonic() < end:
                time.sleep(0.1)  # kurz auf eine ausgestreckte Hand warten
            here = a.position()
            if t and here and math.dist(t, here) <= HAND_FOLLOW_MM:
                pass  # steht schon an der Hand (direkt nach dem Greifen hingefahren)
            elif t:
                log(f"Hand gesehen: reiche nach x {t[0]:.0f}, y {t[1]:.0f}, z {t[2]:.0f} mm")
                a.move(*t, spd=roarm.SPEED_CARRY)
            else:
                log("Keine Hand gesehen: Standard-Übergabepose")
                a.handover()
            threading.Thread(target=self._follow_hand, args=(t,), daemon=True).start()
        import roarm
        self._arm_job(job, 1.5)

    def _follow_hand(self, last):
        """Solange übergeben wird: der Hand laufend folgen (Werkzeug über der Handfläche halten).
        Endet, sobald losgelassen wird (arm_release setzt arm um; der Arm-Lock lässt die laufende Fahrt fertig)."""
        import roarm
        smooth = last
        while self.arm == "handover" and self.arm_dev:
            t = self.hand_target()
            if t:  # glätten: Erkennungs-Zittern soll den Arm nicht jedes Mal ruckeln lassen
                smooth = t if smooth is None else tuple(HAND_SMOOTH * a + (1 - HAND_SMOOTH) * b for a, b in zip(t, smooth))
                t = smooth
            if t and (last is None or math.dist(t, last) > HAND_FOLLOW_MM):
                with self._arm_lock:
                    if self.arm != "handover":
                        break
                    self.arm_dev.move(*t, spd=roarm.SPEED_CARRY)
                last = t
            time.sleep(0.15)

    def arm_release(self):
        log("Greifer auf, Arm in Ruhepose")
        self.holding, self.arm = None, "home"
        self._arm_job(lambda a: a.release(), 1.5)

    def _arm_job(self, job, fake_seconds):
        """Echter Arm: Bewegung im Hintergrund, busy() bis fertig. Ohne Arm: so tun als ob."""
        if not self.arm_dev:
            self._hold(fake_seconds)
            return
        self._busy_until = float("inf")

        def run():
            try:
                with self._arm_lock:  # nie zwei Befehlsfolgen gleichzeitig am Arm (Hand folgen vs. loslassen)
                    job(self.arm_dev)
            except Exception as e:
                log(f"Arm-Fehler: {e}")
            finally:
                self._busy_until = 0.0
        threading.Thread(target=run, daemon=True).start()

    def busy(self):
        return time.monotonic() < self._busy_until

    def _hold(self, s):
        self._busy_until = time.monotonic() + s

    def stop(self):
        self.drive(0, 0)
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
    if robot.front_view:
        frame, dets, v = robot.front_view
        img = frame.copy()
        main = robot.front_person if any(d is robot.front_person for d in dets) else None
        vision.draw(img, dets, v, main)
    else:
        img = np.zeros((480, 640, 3), np.uint8)
    who = f"Ziel ({robot.target_by}) {math.degrees(p[0]):+4.0f} Grad in {p[1]:.2f} m" if p else "kein Ziel"
    if p and abs(p[0] - math.radians(FRONT_OFFSET)) < vision.CAM_HFOV / 2:  # Ziel im Bild markieren
        x = int(img.shape[1] / 2 * (1 - (p[0] - math.radians(FRONT_OFFSET)) / (vision.CAM_HFOV / 2)))
        cv2.line(img, (x, 0), (x, img.shape[0]), (0, 220, 255), 3)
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
        v, grab = robot.table_source()
        img = grab().copy()
    except Exception as e:
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.putText(img, f"Tischkamera: {e}"[:60], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return img
    vision.draw(img, robot.table_dets, v)
    names = ", ".join(d["name"] for d in robot.table_dets) or "keine Werkzeuge"
    cv2.putText(img, names, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 220, 80), 2)
    return img


TEACH = {}  # eingefrorenes Bild + Erkennungen fürs Anlernen im Browser
ARMCAL = {"pairs": [], "arm": None, "loose": False, "msg": ""}  # Arm einmessen: [(Pixel, Arm-mm)]


def armcal_image(robot):
    """Aktuelles Tischbild mit den schon geklickten Kreuzen."""
    import cv2
    img = robot.table_source()[1]().copy()
    for i, ((px, py), _) in enumerate(ARMCAL["pairs"]):
        cv2.drawMarker(img, (int(px), int(py)), (0, 0, 255), cv2.MARKER_CROSS, 30, 3)
        cv2.putText(img, str(i + 1), (int(px) + 10, int(py) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    return cv2.imencode(".jpg", img)[1].tobytes()


def armcal_action(robot, action, query):
    """Ein Schritt der Einmessung; -> Meldung. Reihenfolge je Kreuz: Arm drauf, übernehmen, im Bild klicken."""
    import json
    import cv2
    import numpy as np
    import roarm
    import vision
    arm = robot.arm_dev
    if arm is None:
        return "Kein Arm gefunden. USB stecken und Clanki neu starten."
    if action == "loose":
        arm.torque(False)
        ARMCAL["loose"] = True
        return "Motoren locker. Greiferspitze auf Kreuz %d führen." % (len(ARMCAL["pairs"]) + 1)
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
        pix = [p for p, _ in ARMCAL["pairs"]]
        arm_xy = [(a[0] / 1000, a[1] / 1000) for _, a in ARMCAL["pairs"]]  # Robot-Vertrag: Meter
        H, _ = cv2.findHomography(np.float32(pix), np.float32(arm_xy))
        if H is None:
            ARMCAL["pairs"] = []
            return "Rechnung ging nicht (Kreuze auf einer Linie?). Bitte neu, Kreuze weit auseinander."
        z_table = float(np.mean([a[2] for _, a in ARMCAL["pairs"]]))
        # Rückprobe: wie weit liegen die 4 Kreuze nach der Umrechnung daneben?
        err = max(math.dist(vision.to_table(H, p), a) for p, a in zip(pix, arm_xy)) * 1000
        old = json.load(open(vision.CALIB)) if os.path.exists(vision.CALIB) else {}
        # Feinjustierung aus dem Greiftest (Versatz, Greifhöhe) behalten, nur die Einmessung ersetzen
        old.update({"H": H.tolist(), "pixels": pix, "arm_mm": [a for _, a in ARMCAL["pairs"]], "z_table_mm": z_table})
        json.dump(old, open(vision.CALIB, "w"), indent=1)
        v = robot.table_source()[0]
        v.H, v.roi = vision.load_calib()
        roarm.set_table_height(z_table)
        arm.torque(True)
        ARMCAL.update(pairs=[], loose=False)
        return (f"Fertig: Tischhöhe {z_table:.0f} mm, Abweichung an den Kreuzen höchstens {err:.1f} mm. "
                "Motoren wieder fest. Gespeichert in calib.json.")
    if action == "auto":
        if ARMCAL.get("auto"):
            return "Läuft schon."
        threading.Thread(target=autocal, args=(robot,), daemon=True).start()
        return "Automatisch einmessen startet. Arm fährt gleich los, Bereich frei halten."
    if action == "reset":
        arm.torque(True)
        ARMCAL.update(pairs=[], arm=None, loose=False)
        return "Abgebrochen, Motoren wieder fest."
    return ""


AUTOCAL_Z = 25.0    # mm über der Tischfläche fährt der Greifer beim automatischen Einmessen
AUTOCAL_REACH = (130.0, 420.0)  # mm: nur Punkte in dieser Entfernung von der Arm-Basis anfahren
AUTOCAL_SETTLE = 1.0  # s nach dem Öffnen warten (Arm wackelt nach), bevor das zweite Bild kommt
AUTOCAL_MAX_MM = 8.0  # schlechter im Mittel: nicht speichern, alte Einmessung bleibt


def autocal(robot):
    """Automatisch einmessen: Arm fährt ein 3x3-Raster ab; an jedem Punkt Bild mit Greifer zu und auf - dazwischen
    bewegt sich nur die Backe, so findet die Kamera den Greifer (Arm, Schatten, Ruhepose stören nicht). Daraus
    Ausgleichs-Homographie samt festem Versatz Backe -> Greifermitte. Tischhöhe bleibt aus der letzten Einmessung
    (sieht die Kamera nicht). Speichert nur, wenn genau genug. Läuft im Hintergrund; Fortschritt in ARMCAL["msg"]."""
    import json
    import cv2
    import numpy as np
    import vision
    import roarm
    a = robot.arm_dev
    ARMCAL["auto"] = True
    try:
        c = json.load(open(vision.CALIB)) if os.path.exists(vision.CALIB) else {}
        z_table = c.get("z_table_mm")
        if z_table is None:
            ARMCAL["msg"] = "Erst einmal von Hand einmessen: die Tischhöhe kann die Kamera nicht messen."
            return
        if c.get("arm_mm"):  # Raster im Bereich der letzten Einmessung, etwas nach innen
            xy = np.array([p[:2] for p in c["arm_mm"]])
            lo, hi = xy.min(0), xy.max(0)
            lo, hi = lo + 0.15 * (hi - lo), hi - 0.15 * (hi - lo)
        else:
            lo, hi = np.array([150.0, -150.0]), np.array([350.0, 150.0])
        targets = [(x, y) for x in np.linspace(lo[0], hi[0], 3) for y in np.linspace(lo[1], hi[1], 3)
                   if AUTOCAL_REACH[0] <= math.hypot(x, y) <= AUTOCAL_REACH[1]]
        v, grab = robot.table_source()
        pix, used = [], []
        with robot._arm_lock:
            for k, (x, y) in enumerate(targets):
                ARMCAL["msg"] = f"Automatisch einmessen: Punkt {k + 1} von {len(targets)} …"
                a.grip(True)
                # zügig auf sichere Höhe, dann langsam runter (mit Höchsttempo schoss er bis in den Tisch)
                a.move(x, y, z_table + roarm.ABOVE_TABLE)
                a.move(x, y, z_table + AUTOCAL_Z, spd=roarm.SPEED_DOWN)
                # erst knipsen, wenn der Arm wirklich steht (Antwort der Firmware kam teils vor dem Stillstand)
                p, dt = a.settle((x, y, z_table + AUTOCAL_Z))
                log(f"Einmessen Punkt {k + 1}: Ziel ({x:.0f}, {y:.0f}), steht bei "
                    f"{p and tuple(round(v) for v in p)}, gewartet {'-' if dt is None else f'{dt:.1f} s'}")
                if dt is None:
                    continue  # nicht zur Ruhe gekommen oder nicht angekommen: Punkt auslassen
                time.sleep(0.3)  # Kamera: ein frisches Bild nach dem Stillstand
                closed = grab().copy()
                a.grip(False)
                time.sleep(AUTOCAL_SETTLE)  # Arm wackelt nach dem Öffnen kurz nach
                a.settle()
                time.sleep(0.3)
                jaw = vision.jaw_pixel(closed, grab().copy())
                if jaw:
                    pix.append(jaw)
                    used.append([x, y, z_table])
            a.rest()
        if len(pix) < 6:
            ARMCAL["msg"] = f"Greifer nur an {len(pix)} von {len(targets)} Punkten im Bild gefunden. Sieht die Kamera den Tisch?"
            return
        H, err, (off_a, off_b) = vision.fit_table_jaw(pix, [u[:2] for u in used])
        good = sorted(err)[:max(3, len(err) - 2)]
        if H is None or np.mean(good) > AUTOCAL_MAX_MM:
            ARMCAL["msg"] = (f"Nicht genau genug (im Mittel {np.mean(good):.0f} mm), alte Einmessung bleibt. "
                             "Kamera fest? Nochmal versuchen oder von Hand einmessen.")
            return
        # Ablagezone: keine feste - die Erkennung sucht die helle Platte selbst (table.find_zone). Aus dem Raster
        # wurde sie zu klein bzw. lief über falsch erkannte Punkte auf den Boden
        c.update({"H": H.tolist(), "pixels": None, "arm_mm": used, "auto": True})
        json.dump(c, open(vision.CALIB, "w"), indent=1)
        v.H, v.roi = vision.load_calib()
        ARMCAL["msg"] = (f"Fertig: {len(pix)} Punkte, Abweichung im Mittel {np.mean(good):.1f} mm "
                         f"(höchstens {max(err):.0f} mm, Ausreißer zählen nicht). Backe sitzt {off_a} mm vor und "
                         f"{off_b} mm links der Greifermitte. Gespeichert in calib.json.")
    except Exception as e:
        ARMCAL["msg"] = f"Automatisch einmessen fehlgeschlagen: {e}"
    finally:
        ARMCAL["auto"] = False


ARMTEST = {"msg": "", "running": False}

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
CSS = """
nav{padding-inline:1rem;border-bottom:1px solid var(--pico-muted-border-color);flex-wrap:wrap}
nav ul{flex-wrap:wrap}
nav a{white-space:nowrap}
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


def html(title, body, here=""):
    """Seitenrahmen für alle Browser-Seiten: Pico.css (liegt in web/, geht ohne Internet) + Navigation."""
    links = [("/", "Stream"), ("/drive", "Fahren"), ("/teach", "Anlernen"), ("/armcal", "Einmessen"),
             ("/armtest", "Greiftest")]
    nav = "".join(f'<li><a href="{u}"{" aria-current=page" if u == here else ""}>{t}</a></li>' for u, t in links)
    return f"""<!doctype html><html lang=de data-theme=dark><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>{title} · Clanki</title>
<link rel=stylesheet href="/pico.css"><style>{CSS}</style>
<nav class=container-fluid><ul><li><strong>Clanki</strong></li></ul><ul>{nav}
<li><button class=stop onclick="fetch('/stop',{{method:'POST'}}).then(r=>r.text()).then(t=>this.textContent=t)"
>Stopp</button></li></ul></nav>
<main class=container-fluid>{body}</main>"""


def note(text, warn=False):
    return f'<p class="msg{" warn" if warn else ""}">{text}</p>' if text else ""


def _grab_table():
    import roarm
    return roarm.GRAB_TABLE


def armtest_page(robot):
    tools = robot.tools() if robot.arm_dev else {}
    links = "".join(f'<a role=button href="/armtest/{n}">{n}</a>' for n in tools) or \
        "<small class=hint>Keine Werkzeuge erkannt (liegen sie im Bereich der 4 Kreuze?)</small>"
    busy = " aria-busy=true" if ARMTEST["running"] else ""
    return html("Greiftest", f"""<hgroup><h2{busy}>Greiftest</h2>
<p>Clanki greift das Werkzeug, hebt es an, legt es an derselben Stelle ab und fährt in die Grundstellung.</p></hgroup>
{note("<b>Neben dem Arm bleiben</b>, notfalls Strom am Arm trennen.", warn=True)}{note(ARMTEST["msg"])}
<div class=actions>{links}<a role=button class="secondary outline" href="/armtest">neu erkennen</a></div>
<div class=cams><article><img src="/table" alt="Tischkamera"></article>
<article class=pad><form action="/armtest/offset"><h4>Feinjustierung</h4>
<div class=grid><label>vom Arm weg (mm)<input name=dx type=number value="{PICK_OFFSET[0]:.0f}"></label>
<label>nach links (mm)<input name=dy type=number value="{PICK_OFFSET[1]:.0f}"></label>
<label>seitlich zum Arm (mm)<input name=ds type=number value="{GRIP_SIDE[0]:.0f}"></label>
<label>Greifhöhe (mm)<input name=dz type=number value="{_grab_table():.0f}"></label></div>
<small class=hint>Zu weit links: „nach links“ verkleinern (z. B. -20). Zu weit vorn: „vom Arm weg“ verkleinern.
Zu hoch: Greifhöhe (über dem Tisch) verkleinern. Schiebt die feste Backe das Werkzeug weg: „seitlich zum Arm“
ändern (links von der Armrichtung positiv) - gilt in jeder Armstellung, auch schräg.</small><button style="margin-top:1rem">Speichern</button></form>
</article></div>""", here="/armtest")


def armtest_run(robot, name):
    if robot.arm_dev is None:
        return "Kein Arm gefunden."
    if ARMTEST["running"]:
        return "Läuft schon."
    pos = robot.tools().get(name)
    if pos is None:
        return f"{name} gerade nicht erkannt."
    x, y = pick_mm(*pos)

    def run():
        ARMTEST["running"] = True
        try:
            a = robot.arm_dev
            ok = a.pick(x, y)
            time.sleep(1.0)
            a.place(x, y)
            a.rest()
            held = "Greifer hielt es" if ok else "Greifer war leer (ganz zu), also daneben gegriffen"
            ARMTEST["msg"] = f"Fertig: {name} bei x {x:.0f}, y {y:.0f} mm gegriffen und abgelegt. {held}."
        except Exception as e:
            ARMTEST["msg"] = f"Arm-Fehler: {e}"
        finally:
            ARMTEST["running"] = False
    threading.Thread(target=run, daemon=True).start()
    return f"Greife {name} bei x {x:.0f}, y {y:.0f} mm …"


def armcal_page():
    n = len(ARMCAL["pairs"]) + 1
    k = min(n, 4)
    loose = "" if ARMCAL["loose"] else (
        note("<b>Vorher den Arm festhalten</b>, er fällt sonst herunter!", warn=True)
        + '<div class=actions><a role=button class=contrast href="/armcal/loose">Motoren locker</a></div>')
    auto = (f"""<meta http-equiv=refresh content=2><article class=pad aria-busy=true>{ARMCAL["msg"]}</article>"""
            if ARMCAL.get("auto") else "")
    return html("Arm einmessen", f"""{auto}<hgroup><h2>Arm einmessen</h2><p>Automatisch: der Arm fährt selbst 9 Punkte ab,
die Kamera findet jeweils den Greifer (ca. 1 Minute, keine Kreuze nötig; Tischhöhe bleibt aus der letzten
Einmessung). Oder von Hand mit 4 Kreuzen.</p></hgroup>
<div class=actions><a role=button href="/armcal/auto">Automatisch einmessen</a></div>
<h4>Von Hand: Kreuz {k} von 4</h4>
<progress value="{n - 1}" max=4></progress>{note(ARMCAL["msg"])}{loose}
<ol><li>Greiferspitze genau auf Kreuz {k} führen</li>
<li><a role=button href="/armcal/arm">Arm-Position übernehmen</a></li>
<li>Im Bild auf dasselbe Kreuz klicken</li></ol>
<img class=shot src="/armcal.jpg?{n}" alt="Tischbild" style="cursor:crosshair" onclick="var r=this.getBoundingClientRect();
location='/armcal/click?x='+Math.round((event.clientX-r.left)*this.naturalWidth/r.width)+'&y='+Math.round((event.clientY-r.top)*this.naturalHeight/r.height)">
<div class=actions><a role=button class="secondary outline" href="/armcal/reset">Abbrechen / neu anfangen</a></div>""",
                here="/armcal")


def teach_snapshot(robot):
    """Aktuelles Tischbild einfrieren; -> JPEG mit nummerierten Umrissen."""
    import cv2
    robot.tools()  # frische Erkennung
    frame, dets = robot.table_frame, robot.table_dets
    TEACH.update(frame=frame, dets=dets)
    img = frame.copy()
    for i, d in enumerate(dets):
        cv2.polylines(img, [d["poly"].astype("int32")], True, (0, 200, 0), 2)
        x, y = map(int, d["center"])
        cv2.putText(img, str(i + 1), (x - 8, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 255), 3)
    TEACH["jpg"] = cv2.imencode(".jpg", img)[1].tobytes()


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
    msg = f"Gespeichert: {len(items)} Vorlagen. Bestand: " + ", ".join(
        f"{'kein Werkzeug' if n == table.NONE else n} {c}x" for n, c in counts.items())
    if grasps:
        msg += ". Greifpunkte: " + ", ".join(f"{n} {c}x" for n, c in gcounts.items())
    return msg


PAGE = html("Stream", """<div class=cams>
<article><header><strong>Vorn</strong><small class=hint>Person anklicken = ihr folgen</small></header>
<img src="/front" alt="Vorderkamera" style="cursor:crosshair"
 onclick="fetch('/lock?x=' + event.offsetX / this.clientWidth)"></article>
<article><header><strong>Tisch</strong></header><img src="/table" alt="Tischkamera"></article>
<article><header><strong>Karte</strong><a href="/map/reset" class=secondary>neu anfangen</a></header>
<img class=pixel src="/map" alt="Karte"></article></div>
<div class=actions><a role=button href="/wake">Clanki ansprechen</a>
<a role=button class=secondary href="/calibrate">Kalibrierung starten</a>
<small class=hint>25 s in 1,5–3 m Abstand quer vor dem Roboter gehen, sonst niemand im Bild</small></div>""", here="/")


def drive_page():
    """Handsteuerung: Steuerkreuz (gedrückt halten = fahren, loslassen = stehen) + Aufträge per Knopf."""
    tools = "".join(f'<button class=secondary data-cmd="bring {t}">{t}</button>' for t in TOOLS)
    return html("Fahren", f"""<hgroup><h2>Fahren</h2><p>Pfeil gedrückt halten (Maus, Finger oder Pfeiltasten),
loslassen hält an. Ein Fahrbefehl bricht einen laufenden Auftrag ab.</p></hgroup>
<div class=cams><article><img src="/front" alt="Vorderkamera"></article>
<article class=pad><div class=pad3>
<span></span><button data-v=1 data-w=0 aria-label="vorwärts">▲</button><span></span>
<button data-v=0 data-w=1 aria-label="links drehen">◀</button><button class=stop data-v=0 data-w=0>■</button>
<button data-v=0 data-w=-1 aria-label="rechts drehen">▶</button>
<span></span><button data-v=-1 data-w=0 aria-label="rückwärts">▼</button><span></span></div>
<label>Tempo <output id=sv>0.15</output> m/s<input id=speed type=range min=0.05 max=0.3 step=0.05 value=0.15
oninput="sv.value=this.value"></label>
<h4>Aufträge</h4><div class=actions>{tools}</div>
<div class=actions><button data-cmd="come">Komm her</button><button data-cmd="release">Loslassen</button>
<button class=secondary data-cmd="table handover">Tisch hoch</button>
<button class=secondary data-cmd="table low">Tisch runter</button></div>
<p id=msg class=msg></p></article></div>
<style>.pad3{{display:grid;grid-template-columns:repeat(3,4.5rem);gap:.5rem;justify-content:center;margin-bottom:1rem}}
.pad3 button{{height:4.5rem;font-size:1.6rem;margin:0;touch-action:none}}</style>
<script>
let timer = null, cur = null;
const send = (v, w) => fetch(`/drive?v=${{v}}&w=${{w}}`, {{method: "POST"}});
function go(b) {{
  const s = +speed.value, v = b.dataset.v * s, w = b.dataset.w * s * 4;
  stopDrive(); cur = b; send(v, w); timer = setInterval(() => send(v, w), 200);
}}
function stopDrive() {{ if (timer) clearInterval(timer); timer = null; if (cur) send(0, 0); cur = null; }}
document.querySelectorAll(".pad3 button").forEach(b => {{
  b.addEventListener("pointerdown", e => {{ e.preventDefault(); b.setPointerCapture(e.pointerId); go(b); }});
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(t => b.addEventListener(t, stopDrive));
}});
const pads = [...document.querySelectorAll(".pad3 button")].filter(b => b.dataset.v !== undefined);
const byKey = {{ArrowUp: pads[0], ArrowLeft: pads[1], ArrowRight: pads[3], ArrowDown: pads[4]}};
addEventListener("keydown", e => {{ if (byKey[e.key] && !e.repeat) {{ e.preventDefault(); go(byKey[e.key]); }} }});
addEventListener("keyup", e => {{ if (byKey[e.key]) stopDrive(); }});
addEventListener("blur", stopDrive);
document.querySelectorAll("[data-cmd]").forEach(b => b.addEventListener("click", () =>
  fetch("/cmd", {{method: "POST", body: b.dataset.cmd}}).then(r => r.text()).then(t => msg.textContent = t)));
</script>""", here="/drive")


def serve(robot, port, wake=None, stop=None, command=None, abort=None):
    """MJPEG-Stream von compose() unter http://<pi>:port/ (im Browser öffnen)."""
    import cv2
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Stream(BaseHTTPRequestHandler):
        def do_GET(self):
            from urllib.parse import parse_qs, urlparse
            url = urlparse(self.path)
            if url.path.startswith("/armcal"):
                if url.path == "/armcal.jpg":
                    body, kind = armcal_image(robot), "image/jpeg"
                elif url.path == "/armcal":
                    body, kind = armcal_page().encode(), "text/html; charset=utf-8"
                else:  # /armcal/<schritt>: ausführen, dann zurück zur Seite
                    ARMCAL["msg"] = armcal_action(robot, url.path.split("/")[-1],
                                                  {k: v[0] for k, v in parse_qs(url.query).items()})
                    self.send_response(303)
                    self.send_header("Location", "/armcal")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.end_headers()
                self.wfile.write(body)
                return
            if url.path == "/armtest/offset":  # Versatz speichern (calib.json) und sofort nutzen
                import json
                import vision
                q = {k: v[0] for k, v in parse_qs(url.query).items()}
                try:
                    import roarm
                    PICK_OFFSET[:] = [float(q.get("dx", 0)), float(q.get("dy", 0))]
                    c = json.load(open(vision.CALIB)) if os.path.exists(vision.CALIB) else {}
                    c["pick_offset_mm"] = PICK_OFFSET
                    if "ds" in q:
                        GRIP_SIDE[0] = c["grip_side_mm"] = float(q["ds"])
                    if "dz" in q:
                        roarm.GRAB_TABLE = c["grab_table_mm"] = float(q["dz"])
                        if "z_table_mm" in c:
                            roarm.set_table_height(c["z_table_mm"])
                    json.dump(c, open(vision.CALIB, "w"), indent=1)
                    ARMTEST["msg"] = (f"Gespeichert: {PICK_OFFSET[0]:+.0f} mm weg, {PICK_OFFSET[1]:+.0f} mm links, "
                                      f"{GRIP_SIDE[0]:+.0f} mm seitlich zum Arm, "
                                      f"Greifhöhe {roarm.GRAB_TABLE:.0f} mm über dem Tisch (z {roarm.Z_GRAB:.0f}).")
                except ValueError:
                    ARMTEST["msg"] = "Versatz: bitte Zahlen in mm."
                self.send_response(303)
                self.send_header("Location", "/armtest")
                self.end_headers()
                return
            if url.path.startswith("/armtest"):
                name = url.path[len("/armtest/"):]
                if name:
                    ARMTEST["msg"] = armtest_run(robot, name)
                    self.send_response(303)
                    self.send_header("Location", "/armtest")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(armtest_page(robot).encode())
                return
            if self.path == "/pico.css":  # Pico liegt im Repo: Seiten sehen auch ohne Internet gut aus
                self.send_response(200)
                self.send_header("Content-Type", "text/css")
                self.send_header("Cache-Control", "max-age=86400")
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
            if self.path == "/drive":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(drive_page().encode())
                return
            if self.path in ("/teach", "/teach.jpg"):
                if self.path == "/teach.jpg":  # das beim Seitenaufruf eingefrorene Bild
                    body, kind = TEACH.get("jpg", b""), "image/jpeg"
                else:  # Seite und Bild aus demselben eingefrorenen Moment
                    teach_snapshot(robot)
                    body, kind = teach_page().encode(), "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.end_headers()
                self.wfile.write(body)
                return
            if url.path == "/lock":  # Klick ins Vorderbild (x = 0..1 der Bildbreite): dieser Person folgen
                import vision
                try:
                    bearing = vision.bearing(float(parse_qs(url.query)["x"][0]), 1.0) + math.radians(FRONT_OFFSET)
                    found = robot.lock_person(bearing)
                except (KeyError, ValueError):
                    found = False
                self.send_response(204 if found else 404)
                self.end_headers()
                return
            if self.path == "/map/reset":  # neue Karte, aktuelle Stelle wird (0, 0)
                from slam import Slam
                robot.slam = Slam()
                robot.lock_person()  # Ziel steht in alten Kartenkoordinaten
                self.send_response(303)
                self.send_header("Location", "/")
                self.end_headers()
                return
            view = {"/front": compose, "/table": compose_table, "/map": compose_map}.get(self.path)
            if view is None:  # Übersichtsseite mit beiden Bildern
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(PAGE.encode())
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            robot.table_watchers += view is compose_table
            try:
                while True:
                    img = view(robot)
                    if img.shape[1] > STREAM_WIDTH:
                        img = cv2.resize(img, (STREAM_WIDTH, img.shape[0] * STREAM_WIDTH // img.shape[1]),
                                         interpolation=cv2.INTER_AREA)
                    jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg)
                                     + jpg + b"\r\n")
                    time.sleep(1 / STREAM_FPS)  # reicht zum Zuschauen und schont WLAN und CPU
            except (BrokenPipeError, ConnectionResetError):
                pass  # Browser zu
            finally:
                robot.table_watchers -= view is compose_table

        def _stop(self):
            """Stopp aus dem Browser: wie das gesprochene "stopp" - Räder aus, Auftrag abbrechen."""
            robot.drive(0, 0)
            if stop:
                stop()
            log("Stopp aus dem Browser")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write("Gestoppt".encode())

        def do_POST(self):
            if self.path == "/stop":
                self._stop()
                return
            if self.path.startswith("/drive"):  # Handsteuerung: v m/s, w rad/s (RealRobot begrenzt beides)
                from urllib.parse import parse_qs, urlparse
                q = {k: float(v[0]) for k, v in parse_qs(urlparse(self.path).query).items()}
                v, w = q.get("v", 0.0), q.get("w", 0.0)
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
            from urllib.parse import parse_qs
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

    threading.Thread(target=DualStack(("::", port), Stream).serve_forever, daemon=True).start()

    def refresh_tools():
        while True:
            if robot.table_watchers > 0:
                robot.tools()
            time.sleep(TABLE_REFRESH)
    threading.Thread(target=refresh_tools, daemon=True).start()
    log(f"Stream: http://<pi>:{port}/")


def live(args):
    """Konsole: Person + Freiraum vorn. --show/--full: Fenster am Pi, --http [PORT]: Stream fürs Netz."""
    from lidar import sector
    robot = RealRobot()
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
    """Person läuft in 1,5–3 m quer vor dem Roboter: misst Sichtfeld, Verdrehung Kamera/LiDAR und Abstandsfaktor.
    Mit robot läuft es im laufenden Stream (Ergebnis gilt sofort), sonst eigenständig."""
    global FRONT_HFOV, FRONT_OFFSET
    import json
    import vision
    own = robot is None
    robot, raw, samples, end = robot or RealRobot(), [], [], time.monotonic() + seconds
    print(f"{seconds} s: in 1,5–3 m Abstand langsam von ganz links nach ganz rechts gehen (gern auch zurück), "
          "sonst niemand im Bild.", flush=True)
    while time.monotonic() < end:
        time.sleep(0.15)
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
    if own:
        robot.stop()
    fit = fit_front(samples)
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
    # LiDAR-Verfolgung in der Karte: personenschmale Echo-Gruppe, nicht die Wand; eigene Drehung rausgerechnet
    def blob(x, y, r=0.15):  # Rumpf als Punktbogen aus Sicht des Roboters im Ursprung
        b, d = math.atan2(y, x), math.hypot(x, y)
        return [(b + k * r / d / 4, d) for k in range(-4, 5)]
    wall = [(math.atan2(y / 100, 3.0), math.hypot(3.0, y / 100)) for y in range(-300, 300, 3)]  # Wand x = 3 m
    def scene(*blobs):  # wie ein echter Scan: Personen verdecken die Wand dahinter
        pts = [p for bl in blobs for p in bl]
        return pts + [w for w in wall if not any(abs(w[0] - p[0]) < 0.02 for p in pts)]
    me = (2.0, 0.0)
    near = track(me, scene(blob(2.1, 0.1), blob(1.5, -1.0)), (0, 0, 0), 0.4)
    assert near and math.dist(near, (2.1, 0.1)) < 0.05, near  # die nahe Person, nicht die andere
    assert track((2.9, 0.0), wall, (0, 0, 0), 0.4) is None     # Wand ist keine Person
    assert track(me, scene(blob(1.5, -1.0)), (0, 0, 0), 0.4) is None  # weg -> loslassen
    turned = (0.0, 0.0, math.radians(90))                     # Roboter hat sich nach links gedreht
    seen = [(a - turned[2], d) for a, d in blob(2.1, 0.1)]    # dieselbe Person, jetzt rechts im Scan
    assert math.dist(track(me, seen, turned, 0.4), (2.1, 0.1)) < 0.05
    b, d = to_robot(turned, to_world(turned, 0.3, 2.0))
    assert abs(b - 0.3) < 1e-9 and abs(d - 2.0) < 1e-9
    # Hand -> Übergabepunkt. Kamera vor dem Arm, gleiche Blickrichtung: Hand mittig im Bild, 0,6 m vor der Kamera
    # -> geradeaus vor dem Arm, in die Reichweite geklemmt; Hand rechts im Bild -> Arm nach rechts (y < 0)
    from types import SimpleNamespace
    fake = SimpleNamespace(_hand=((640, 480), (960, 1280), time.monotonic()), person=lambda: (0.0, 0.6 + HAND_AHEAD),
                           lidar=SimpleNamespace(points=[]))
    x, y, z = RealRobot.hand_target(fake)
    off = math.radians(FRONT_OFFSET)  # kalibrierte Verdrehung der Kamera verschiebt die Mitte etwas
    assert abs(math.hypot(x, y) - REACH[1] * 1000) < 1 and abs(math.atan2(y, x)) < abs(off) + 0.05, (x, y, z)
    fake._hand = ((1100, 300), (960, 1280), time.monotonic())  # Hand rechts oben im Bild
    x2, y2, z2 = RealRobot.hand_target(fake)
    assert y2 < y and z2 >= z, (x2, y2, z2)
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
                             arm_dev=SimpleNamespace(move=lambda *t, spd: moves.append(t)))
    def next_target():
        if not targets:
            follow.arm = "home"  # losgelassen
            return None
        return targets.pop(0)
    follow.hand_target = next_target
    RealRobot._follow_hand(follow, (300, 0, 100))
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
