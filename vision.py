"""Vision: Vorderkamera = Person (Hailo-8 auf dem Pi, sonst YOLOE), Tischkamera = Werkzeuge (table.py: OpenCV + DINOv2).

  uv run vision.py [--front | --table] [--cam N|pi0|pi1|URL | --image bild.jpg]   Live-Ansicht mit Overlay
  uv run vision.py teach bild1.jpg bild2.jpg …    Werkzeuge anlernen (ins Werkzeug klicken)
  uv run vision.py test                           Selbsttest der Geometrie
"""
import contextlib
import math
import os
import sys
import threading
import time
from itertools import combinations

import cv2
import numpy as np

from robot import TOOLS

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(HERE, "calib.json")
PERSON_CONF = 0.4  # Kalibrierknopf: Mindestkonfidenz Person
CAP_PERSON_CONF = 0.25  # Kalibrierknopf: beim Kappenfolgen prüft das Kopfmerkmal auch schwächere Personenboxen
PERSON_PROMPT = "person"  # YOLOE-Rückfall ohne Hailo (Laptop/PC)
HAILO_HEF = "/usr/share/hailo-models/yolov8s_h8.hef"  # Pi 5 + AI HAT+ (Hailo-8), aus Paket hailo-models
CAM_HFOV = math.radians(70)  # Kalibrierknopf: horizontales Sichtfeld der Vorderkamera
PERSON_K = 1.0  # Kalibrierknopf: Personen-Boxhöhe (Anteil Bildhöhe) × Abstand in m; grob, LiDAR ist genauer

MIN_AXIS_RATIO = 1.2  # Kalibrierknopf: Mindestverhältnis Länge/Breite für die Ausrichtung

POSE_HEF = "/usr/share/hailo-models/yolov8s_pose_h8.hef"  # Person + 17 Körperpunkte (Handgelenke!) auf dem Hailo
KPT_CONF = 0.5  # Kalibrierknopf: Körperpunkt gilt als gesehen
# COCO-Körperpunkte
SHOULDERS, ELBOWS, WRISTS, HIPS = (5, 6), (7, 8), (9, 10), (11, 12)


def _pose_distances(logits):
    """DFL: erwarteter Abstand je Boxseite aus den 16 Rasterstufen."""
    p = np.exp(logits - logits.max(-1, keepdims=True))
    return (p / p.sum(-1, keepdims=True) * np.arange(16)).sum(-1)


def decode_pose(outs, in_w, in_h, conf):
    """Rohausgaben YOLOv8-Pose (je Raster: Box-Verteilung 64, Score 1 (schon 0..1), Körperpunkte 51)
    -> [(score, [x1, y1, x2, y2], kpts 17x3 (x, y, sichtbar 0..1))] in Eingabe-Pixeln, nach NMS."""
    grids = {}
    for v in outs.values():
        grids.setdefault(v.shape[0], {})[v.shape[2]] = v
    anchors, logits, pose_heads = [], [], {}
    for g, d in grids.items():
        stride = in_w / g
        score = d[1].reshape(-1)
        keep = (score >= conf).nonzero()[0]
        if not len(keep):
            continue
        anchor = np.empty((len(keep), 5))  # x, y, Schrittweite, Konfidenz, Zeile im Modellkopf
        anchor[:, 1], anchor[:, 0] = np.divmod(keep, g)
        anchor[:, 2], anchor[:, 3], anchor[:, 4] = stride, score[keep], keep
        anchors.append(anchor)
        logits.append(d[64].reshape(-1, 4, 16)[keep])
        pose_heads[stride] = d[51].reshape(-1, 17, 3)
    if not anchors:
        return []
    # Alle zulässigen Rasterzellen gemeinsam auswerten. Bei unterschiedlichen Ausgabetypen
    # den Softmax pro Kopf in dessen ursprünglicher Genauigkeit berechnen.
    anchors = np.concatenate(anchors)
    grid_xy, stride, score = anchors[:, :2], anchors[:, 2:3], anchors[:, 3]
    if len({head.dtype for head in logits}) == 1:
        dist = _pose_distances(np.concatenate(logits))
    else:
        dist = np.concatenate([_pose_distances(head) for head in logits])
    dist *= stride
    centers = (grid_xy + 0.5) * stride
    boxes = np.empty_like(dist)
    boxes[:, :2] = centers - dist[:, :2]
    boxes[:, 2:] = centers + dist[:, 2:]
    xywh = boxes.copy()
    xywh[:, 2:] -= boxes[:, :2]
    idx = np.asarray(cv2.dnn.NMSBoxes(xywh.tolist(), score.tolist(), conf, 0.5), dtype=np.intp).ravel()
    if not len(idx):
        return []
    # Die 17 Körperpunkte erst für die nach NMS verbliebenen Personen decodieren.
    points = [pose_heads[step][int(row)] for _, _, step, _, row in anchors[idx]]
    k = np.asarray(points, dtype=np.float32)
    k[..., :2] = (k[..., :2] * 2 + grid_xy[idx, None]) * stride[idx, None]
    k[..., 2] = 1 / (1 + np.exp(-k[..., 2]))
    return [(float(score[i]), boxes[i], points) for i, points in zip(idx, k)]


HAND_WECHSEL = 0.3  # Kalibrierknopf: so viel weniger hängend muss die andere Hand sein, damit gewechselt wird
HAND_HAENGT = 0.85  # Kalibrierknopf: Unterarm zeigt so steil nach unten = hängende Hand, die verliert immer


def haende(kpts, conf=KPT_CONF):
    """Sichtbare Hände einer Person: {seite: ((x, y) Hand in Pixeln, haengt)}; haengt = 1 Unterarm senkrecht nach
    unten ... -1 nach oben (ohne sichtbaren Ellbogen 0,5). Die Hand liegt ein Stück hinter dem Handgelenk."""
    k = np.asarray(kpts)
    out = {}
    for i, (w, e) in enumerate(zip(WRISTS, ELBOWS)):
        if k[w, 2] < conf:
            continue
        if k[e, 2] >= conf:
            v = k[w, :2] - k[e, :2]
            out[i] = ((float((k[w, :2] + 0.35 * v)[0]), float((k[w, :2] + 0.35 * v)[1])),
                      float(v[1] / (np.linalg.norm(v) + 1e-6)))
        else:
            out[i] = ((float(k[w, 0]), float(k[w, 1])), 0.5)
    return out


def hand(kpts, conf=KPT_CONF, seite=None):
    """Hingehaltene Hand einer Person: ((x, y) in Pixeln, seite 0/1) oder None.
    Gewählt wird die Hand, deren Unterarm (Ellbogen -> Handgelenk) am wenigsten nach unten hängt: eine hängende
    Hand zeigt senkrecht nach unten, eine hingehaltene hat den Ellbogen gebeugt (Unterarm waagerecht oder zur Kamera,
    im Bild kurz). Die frühere Regel „höheres Handgelenk“ nahm oft die hängende (06.12.). Ohne sichtbaren Ellbogen
    zählt die Höhe. seite = bisher gewählte Hand: bei ihr bleiben, solange sie nicht hängt und die andere nicht
    deutlich (HAND_WECHSEL) weniger hängt. Die Hand liegt ein Stück hinter dem Handgelenk in Unterarm-Richtung."""
    k = np.asarray(kpts)
    kandidaten = {}
    for i, (w, e) in enumerate(zip(WRISTS, ELBOWS)):
        if k[w, 2] < conf:
            continue
        if k[e, 2] >= conf:
            v = k[w, :2] - k[e, :2]
            haengt = float(v[1] / (np.linalg.norm(v) + 1e-6))  # 1 = senkrecht nach unten, -1 = nach oben
            tip = k[w, :2] + 0.35 * v
        else:
            haengt, tip = 0.5, k[w, :2]
        kandidaten[i] = (haengt, float(k[w, 1]), (float(tip[0]), float(tip[1])))
    if not kandidaten:
        return None
    best = min(kandidaten, key=lambda i: kandidaten[i][:2])
    if (seite in kandidaten and best != seite and kandidaten[seite][0] < HAND_HAENGT
            and kandidaten[seite][0] - kandidaten[best][0] < HAND_WECHSEL):
        best = seite
    return kandidaten[best][2], best


def person_of(d, shape):
    """Personen-Erkennung -> (winkel, distanz geschätzt, abgeschnitten). Abgeschnitten (Box stößt oben/unten an den
    Bildrand, also nah dran): die Distanz aus der Boxhöhe ist nur eine Obergrenze."""
    h, w = shape[:2]
    x1, y1, x2, y2 = d["box"]
    cut = y1 <= 0.02 * h or y2 >= 0.98 * h
    return float(bearing((x1 + x2) / 2, w)), float(PERSON_K / max((y2 - y1) / h, 1e-3)), cut


def head_image_offset(d, width):
    """Horizontale Kopfposition relativ zur Bildmitte, links positiv. Die Personenbox kann schräg im Bild liegen."""
    x1, y1, x2, y2 = d["box"]
    x = (x1 + x2) / 2
    if d.get("kpts") is not None:
        face = np.asarray(d["kpts"])[:3]  # Nase und Augen
        seen = face[(face[:, 2] >= KPT_CONF) & (face[:, 0] >= x1) & (face[:, 0] <= x2)
                    & (face[:, 1] >= y1) & (face[:, 1] <= y2)]
        if len(seen):
            x = float(seen[:, 0].mean())
    return max(-1.0, min(1.0, 1 - 2 * x / width))


def choose_person(dets, shape, dist=None):
    """Hauptperson unter mehreren: mit dist (Funktion (winkel, distanz, abgeschnitten) -> Abstand in m, z. B. per
    LiDAR) die nächste, sonst die mit der höchsten Box. -> (erkennung, (winkel, distanz, abgeschnitten)) oder None."""
    people = [(d, person_of(d, shape)) for d in dets if d["name"] == "person"]
    if not people:
        return None
    if dist:
        return min(people, key=lambda q: dist(q[1]))
    return max(people, key=lambda q: q[0]["box"][3] - q[0]["box"][1])


class PersonTrack:
    """Bestätigt eine Sichtung anhand der letzten Position in der Karte und der Kleidung am Oberkörper."""

    def __init__(self):
        self.position = self.shirt = None
        self.stamp = 0.0
        self.box = None
        self.head_heading = 0.0
        self.head_rate = 0.0
        self.missing = False
        self.ambiguous = False

    def accepts(self, frame, detection, target, pose, stamp):
        x1, y1, x2, y2 = detection["box"]
        width, height = x2 - x1, y2 - y1
        h, w = frame.shape[:2]
        # Kleiner zentraler Ausschnitt am Oberkörper; Kamera und Erkennung laufen bereits.
        shirt = frame[max(0, round(y1 + 0.30 * height)):min(h, round(y1 + 0.51 * height)),
                      max(0, round(x1 + 0.32 * width)):min(w, round(x1 + 0.68 * width))]
        if not shirt.size:
            return False
        samples = cv2.resize(shirt, (8, 8), interpolation=cv2.INTER_NEAREST)
        color = np.median(samples.reshape(-1, 3), axis=0)
        x, y, yaw = pose
        direction, distance = yaw + target[0], target[1]
        head_angle = head_image_offset(detection, w) * CAM_HFOV / 2
        position = x + distance * math.cos(direction), y + distance * math.sin(direction)
        if self.position is not None:
            dx, dy = self.position[0] - x, self.position[1] - y
            elapsed = max(0.0, stamp - self.stamp)
            # Längere Lücken erlauben keinen beliebig weiten Sprung oder Seitenwechsel.
            max_step = 0.45 + min(0.85, 1.4 * elapsed)
            angle_change = math.remainder(direction - math.atan2(dy, dx), math.tau)
            # Im aktuellen Kamerabild kann dieselbe Person nach einer Drehung die Seite wechseln.
            gap = self.missing or elapsed > CAP_BOX_GAP or _overlap(self.box, detection["box"]) == 0
            if gap:
                # Nur kurz extrapolieren. Nach einer längeren Lücke muss die Kamera das Ziel neu bestätigen.
                expected = math.remainder(self.head_heading + self.head_rate * min(elapsed, 0.5) - yaw, math.tau)
                residual = abs(math.remainder(expected - head_angle, math.tau))
                box_width = (self.box[2] - self.box[0]) / w * CAM_HFOV
                window = max(math.radians(6), min(math.radians(15), 0.8 * box_width))
                if residual > window or (expected * head_angle < 0 and residual > math.radians(4)):
                    return False
            if (math.dist(position, self.position) > max_step or abs(angle_change) > math.radians(25)
                    or np.max(np.abs(color - self.shirt)) > 52):
                return False
            if not gap and elapsed > 0.03:
                rate = math.remainder(yaw + head_angle - self.head_heading, math.tau) / elapsed
                self.head_rate = max(-0.5, min(0.5, rate))
            elif gap:
                self.head_rate = 0.0
        else:
            self.shirt = color
        self.position, self.stamp = position, stamp
        self.head_heading, self.box, self.missing = yaw + head_angle, tuple(detection["box"]), False
        return True


CAP_CONFIRM_AGE = 3.0  # s: schwächere Kappensichtungen nur kurz seit einem eindeutigen Farbtreffer zulassen
CAP_BOX_GAP = 0.8      # s: nach einer längeren Lücke muss die Kamera das Ziel neu erkennen
CAP_BOX_IOU = 0.4      # Mindestüberlappung zur Box im vorigen Bild (Schnittfläche / Vereinigungsfläche)
CAP_FACE_DRIFT = 0.25  # Kalibrierknopf: maximale Abweichung gleicher Gesichtspunkte als Anteil des Augenabstands


def _overlap(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    common = width * height
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - common
    return common / union if union > 0 else 0


def _same_pose(a, b):
    """Zwei Boxen im selben Bild: dieselbe Nase und dieselben Augen trotz unterschiedlich großer Körperboxen."""
    if _overlap(a["box"], b["box"]) < CAP_BOX_IOU or a.get("kpts") is None or b.get("kpts") is None:
        return False
    left, right = np.asarray(a["kpts"])[:5], np.asarray(b["kpts"])[:5]
    if left.shape != (5, 3) or right.shape != (5, 3):
        return False
    visible = (left[:, 2] >= KPT_CONF) & (right[:, 2] >= KPT_CONF)
    if not visible[:3].all():  # COCO: Nase, linkes Auge, rechtes Auge
        return False
    for face, box in ((left, a["box"]), (right, b["box"])):
        core = face[:3, :2]
        if not ((core >= box[:2]) & (core <= box[2:])).all():
            return False
    eye_span = min(np.linalg.norm(face[1, :2] - face[2, :2]) for face in (left, right))
    if eye_span < 4:  # so nah beieinander liefern die Augen keinen zuverlässigen Maßstab
        return False
    offsets = left[visible, :2] - right[visible, :2]  # auch beide Ohren prüfen, soweit auf beiden Posen sichtbar
    return bool((np.linalg.norm(offsets, axis=1) <= CAP_FACE_DRIFT * eye_span).all())


def distinct_person(matches):
    """Einzelne Person trotz doppelter Pose, sonst (None, mehrdeutig)."""
    if any(not _same_pose(a, b) for a, b in combinations(matches, 2)):
        return None, True
    return max(matches, key=lambda d: d.get("conf", 0), default=None), False


class WhiteCapTracker:
    """Ein starker Treffer erfasst das Ziel. Ein schwacher braucht zusätzlich dieselbe aktuelle Personenbox."""

    def __init__(self):
        self.box = None
        self.seen = self.confirmed = -math.inf

    def choose(self, frame, dets, stamp):
        from follow_appearance import white_cap_evidence
        continuing = (self.box is not None and stamp - self.seen <= CAP_BOX_GAP
                      and stamp - self.confirmed <= CAP_CONFIRM_AGE)
        strong, nearby = [], []
        for det in dets:
            if det["name"] != "person":
                continue
            level = white_cap_evidence(frame, det)
            if level == 2:
                strong.append(det)
            if continuing and _overlap(self.box, det["box"]) >= CAP_BOX_IOU:
                nearby.append((det, level))
        if strong:
            candidates = strong + [det for det, level in nearby if level == 1]
            eligible = strong
        else:
            candidates = [det for det, _ in nearby]
            eligible = [det for det, level in nearby if level]
        if not eligible:
            return None, False
        # Paarweise prüfen, damit eine dritte Box zwei verschiedene Köpfe nicht verbinden kann.
        if any(not _same_pose(a, b) for a, b in combinations(candidates, 2)):
            self.box = None
            return None, True
        chosen = max(eligible, key=lambda d: (_overlap(self.box, d["box"]) if continuing else 0, d.get("conf", 0)))
        if strong:
            self.confirmed = stamp
        self.box, self.seen = chosen["box"], stamp
        return chosen, False


def main_hand(dets, person=None, seite=None):
    """Hingehaltene Hand der Hauptperson (person = ihre Erkennung, sonst die mit der höchsten Box): ((x, y), seite)
    oder None; seite = bisher gewählte Hand (siehe hand)."""
    if person is None:
        chosen = choose_person([d for d in dets if d.get("kpts") is not None], (1, 1))
        person = chosen[0] if chosen else None
    if person is None or person.get("kpts") is None:
        return None
    return hand(person["kpts"], seite=seite)


def person_detector():
    """-> Funktion frame -> [(konfidenz, [x1, y1, x2, y2], körperpunkte 17x3 oder None)].
    Auf dem Pi der Hailo-Chip (Pose-Modell, sonst Personenmodell), sonst YOLOE auf der CPU (ohne Körperpunkte)."""
    if os.path.exists(POSE_HEF):
        from picamera2.devices import Hailo
        hailo = Hailo(POSE_HEF)
        in_h, in_w = hailo.get_input_shape()[:2]

        def detect(frame, conf=PERSON_CONF):
            h, w = frame.shape[:2]
            outs = hailo.run(cv2.cvtColor(cv2.resize(frame, (in_w, in_h)), cv2.COLOR_BGR2RGB))
            sx, sy = w / in_w, h / in_h
            return [(c, [b[0] * sx, b[1] * sy, b[2] * sx, b[3] * sy], k * (sx, sy, 1))
                    for c, b, k in decode_pose(outs, in_w, in_h, conf)]
        return detect
    if os.path.exists(HAILO_HEF):
        from picamera2.devices import Hailo
        hailo = Hailo(HAILO_HEF)
        in_h, in_w = hailo.get_input_shape()[:2]

        def detect(frame, conf=PERSON_CONF):
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(cv2.resize(frame, (in_w, in_h)), cv2.COLOR_BGR2RGB)
            people = hailo.run(rgb)[0]  # Klasse 0 = person (COCO); Zeilen: y0, x0, y1, x1, score (0..1)
            return [(float(d[4]), [d[1] * w, d[0] * h, d[3] * w, d[2] * h], None) for d in people if d[4] >= conf]
        return detect

    from ultralytics import YOLOE
    path = os.path.join(HERE, "models/clanki-front.pt")
    model = YOLOE(path) if os.path.exists(path) else None
    if model is None or list(model.names.values()) != [PERSON_PROMPT]:
        # Prompt einbacken: lädt Basismodell + Textencoder (~270 MB) einmalig nach models/
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with contextlib.chdir(os.path.dirname(path)):
            model = YOLOE("yoloe-26s-seg.pt")
            model.set_classes([PERSON_PROMPT], model.get_text_pe([PERSON_PROMPT]))
            model.save(path)

    def detect(frame, conf=PERSON_CONF):
        r = model.predict(frame, conf=conf, verbose=False)[0]
        return [(float(c), b, None) for c, b in zip(r.boxes.conf, r.boxes.xyxy.tolist())]
    return detect


class Vision:
    def __init__(self, cameras=("front", "table")):
        """Am Roboter je Kamera eine Instanz; beide zusammen nur zum Testen an einer Webcam."""
        self.reload_calib()
        self.person_detector = person_detector() if "front" in cameras else None
        if "table" in cameras:
            from table import ToolFinder
            self.tool_finder = ToolFinder()
        else:
            self.tool_finder = None

    def reload_calib(self):
        """H = Tischbild-Pixel -> Arm-Koordinaten in m (Einmessung aus greifen.py). Die Ablagezone sucht
        table.segment selbst (helle Fläche)."""
        import greifen
        self.H, self.roi = greifen.Einmessung.laden(CALIB).H_m(), None

    def detect(self, frame, person_conf=PERSON_CONF):
        """-> [{name, conf, box, center, angle, poly}] in Pixeln. angle = Längsachse in rad."""
        out = []
        if self.person_detector:
            out += [{"name": "person", "conf": c, "box": b, "center": ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2),
                     "angle": 0.0, "poly": None, "kpts": k} for c, b, k in self.person_detector(frame, person_conf)]
        if self.tool_finder:
            out += [d for d in self.tool_finder.detect(frame, self.roi)
                    if not self.near_arm(d["poly"]) and not self.on_arm(d["poly"])]
        return out

    def on_arm(self, poly, share=0.5):
        """Liegt das Teil überwiegend im Streifen Sockel -> Greifer (arm_xy = aktuelle Greiferposition in m, setzt
        RealRobot vor jeder Erkennung)? Dann ist es der Arm selbst."""
        if self.H is None or getattr(self, "arm_xy", None) is None:
            return False
        pts = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), self.H).reshape(-1, 2)
        g = np.array(self.arm_xy, float)
        length = float(np.linalg.norm(g))
        if length < 1e-3:
            return False
        u = g / length
        along = pts @ u
        across = np.abs(pts @ np.array([-u[1], u[0]]))
        inside = (along > -0.02) & (along < length + ARM_TIP_EXTRA) & (across < ARM_HALF_W)
        return float(inside.mean()) > share

    def near_arm(self, poly):
        """Teil liegt überwiegend am Arm-Sockel (Arm-Basis = (0, 0) der Tisch-Kalibrierung): Sockel/Arm, kein
        Werkzeug. Überwiegend = Median der Umrisspunkte; ein Werkzeug, das nur mit einem Ende bis an die Basis
        reicht, zählt (06.12.: mit dem kleinsten Abstand flog es raus)."""
        if self.H is None:
            return False
        pts = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), self.H).reshape(-1, 2)
        return float(np.median(np.hypot(*pts.T))) < ARM_ZONE_M

    def tools(self, dets):
        """Tischkamera: name -> Greifpunkt (x, y) in Arm-Koordinaten, m (bestes Exemplar je Werkzeug). Greifpunkt =
        angeklickte Stelle (Anlernen), sonst dickste Stelle nahe dem Schwerpunkt (table.ToolFinder.detect)."""
        if self.H is None:
            return {}
        return {name: to_table(self.H, det["center"]) for name, det in _best_tools(dets).items()}

    @staticmethod
    def person(dets, shape, dist=None):
        """Vorderkamera: (winkel, distanz, abgeschnitten) der Hauptperson oder None (siehe choose_person)."""
        chosen = choose_person(dets, shape, dist)
        return chosen[1] if chosen else None


# --- Geometrie (ohne Modell testbar) ---
GRASP_THICK = 0.8  # Kalibrierknopf: Greifpunkt-Kandidaten = Stellen mit mind. so viel der maximalen Dicke


def _best_tools(dets):
    """Bestes Exemplar je Werkzeug im selben Bild, bei Gleichstand wie beim Greiftest das erste."""
    best = {}
    for d in dets:
        name = d["name"]
        if name not in ("person", "unknown") and (name not in best or d["conf"] > best[name]["conf"]):
            best[name] = d
    return best


def grasp(poly, at=None):
    """Greifpunkt auf dem Werkzeug: unter den dicksten Stellen (meist der Griff) die dem Schwerpunkt nächste.
    Die Mitte des umschließenden Rechtecks läge bei L-förmigen Werkzeugen in der Luft.
    at = schon bekannter Greifpunkt (angelernt, table.taught_grasp): dann nur noch der Winkel dort.
    Winkel = Längsachse des Werkzeugs rund um den Greifpunkt (der Greifer schließt quer dazu)."""
    pts = np.asarray(poly, dtype=np.float32).reshape(-1, 2)
    x0, y0 = np.floor(pts.min(0)) - 2
    w, h = (np.ceil(pts.max(0)) - (x0, y0) + 3).astype(int)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [np.round(pts - (x0, y0)).astype(np.int32)], 255)
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    ys, xs = np.nonzero(dist >= GRASP_THICK * dist.max())
    m = cv2.moments(mask, binaryImage=True)
    cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    i = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
    gx, gy = float(xs[i]), float(ys[i])
    if at is not None:
        gx, gy = at[0] - x0, at[1] - y0
    # Achse: Hauptrichtung der Werkzeugpixel in der Umgebung des Greifpunkts
    r = max(4 * dist.max(), 10)
    yy, xx = np.nonzero(mask)
    near = (xx - gx) ** 2 + (yy - gy) ** 2 <= r * r
    cov = np.cov(np.stack([xx[near] - gx, yy[near] - gy]))
    vx, vy = np.linalg.eigh(cov)[1][:, -1]
    gx, gy = _quer_mittig(mask, gx, gy, -vy, vx, 2 * dist.max() + 20, max_breite=2 * dist.max() + 3)
    return (gx + x0, gy + y0), math.atan2(vy, vx) % math.pi


def _quer_mittig(mask, gx, gy, nx, ny, reichweite, max_breite):
    """Greifpunkt quer zur Werkzeugachse (Richtung n, in der die Backen schließen) in die Mitte des Werkzeugs
    schieben; entlang der Achse bleibt er (Konrad 06.12.: immer in der Breite zentriert). Liegt er knapp
    daneben (Klick am Rand), zählt das nächstgelegene Stück Werkzeug auf dieser Linie. Ist der Querschnitt breiter
    als die dickste Stelle (max_breite), läuft die Linie an einer Ecke in einen anderen Teil: dann nicht schieben."""
    h, w = mask.shape
    ts = np.arange(-int(reichweite), int(reichweite) + 1)
    px, py = np.round(gx + ts * nx).astype(int), np.round(gy + ts * ny).astype(int)
    ok = (px >= 0) & (px < w) & (py >= 0) & (py < h)
    innen = np.zeros(len(ts), bool)
    innen[ok] = mask[py[ok], px[ok]] > 0
    if not innen.any():
        return gx, gy
    k = int(np.argmin(np.where(innen, np.abs(ts), np.inf)))  # nächster Werkzeugpunkt auf der Querlinie
    lo = hi = k
    while lo > 0 and innen[lo - 1]:
        lo -= 1
    while hi < len(ts) - 1 and innen[hi + 1]:
        hi += 1
    if ts[hi] - ts[lo] > max_breite:
        return gx, gy
    t = (ts[lo] + ts[hi]) / 2
    return gx + t * nx, gy + t * ny


ARM_ZONE_M = 0.10  # so nah an der Arm-Basis ist alles Sockel/Arm (wurde sonst als Ratsche erkannt)
ARM_HALF_W = 0.05  # m: halbe Breite des Streifens Sockel -> Greifer, in dem der Arm von oben liegt (Kalibrierknopf)
ARM_TIP_EXTRA = 0.06  # m: Streifen reicht so weit über die Greifermitte hinaus (Backen)

# Greifer ohne drehbares Handgelenk, Backen schließen seitlich (quer zur Richtung Arm-Basis -> Greifpunkt):
# das Werkzeug muss dort ungefähr in Armrichtung liegen und schmal genug sein. Grenzen: greifen.py


def grasp_check(H, poly, center, angle):
    """Kann der Greifer hier überhaupt zupacken? -> None, "skew" (zu schräg) oder "wide" (zu breit)."""
    import greifen
    p = np.array(to_table(H, center))
    q = np.array(to_table(H, (center[0] + 10 * math.cos(angle), center[1] + 10 * math.sin(angle))))
    axis = math.atan2(*(q - p)[::-1])
    if greifen.schraeg_deg(*p, axis) > greifen.MAX_SCHRAEG:
        return "skew"
    radial = math.atan2(p[1], p[0])
    max_opening_mm = greifen.MAX_OEFFNUNG
    metric = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), H)
    # Breite quer zur Armrichtung durch den Greifpunkt, in mm auf dem Tisch
    mm = metric.reshape(-1, 2) * 1000
    across = np.array([-math.sin(radial), math.cos(radial)])
    def inside(t):
        return cv2.pointPolygonTest(mm, tuple(map(float, p * 1000 + t * across)), False) >= 0

    if not inside(0):
        return None  # Greifpunkt knapp neben der Kontur (Rundung): nicht blockieren
    lo = hi = 0
    while inside(lo - 1):
        lo -= 1
        if -lo > max_opening_mm:
            return "wide"
    while inside(hi + 1):
        hi += 1
        if hi - lo > max_opening_mm:
            return "wide"
    return None


def bearing(px, width):
    return -(px - width / 2) / (width / 2) * CAM_HFOV / 2  # links positiv, wie im Robot-Vertrag


def to_table(H, px):
    x, y = cv2.perspectiveTransform(np.array([[px]], dtype=np.float32), H)[0, 0]
    return float(x), float(y)


# --- Kommandozeile ---
def open_source(args, *, timestamped=False, frame_rate=None, max_age=None):
    """grab() liefert ein Bild, mit timestamped ein Paar (Bild, Aufnahmezeit).
    frame_rate() steuert die exklusive Frontquelle. Tischkamera und CLI lesen wie bisher."""
    if "--image" in args:
        img = cv2.imread(args[args.index("--image") + 1])
        stamp = time.monotonic()
        return lambda: (img.copy(), stamp) if timestamped else img.copy()
    src = args[args.index("--cam") + 1] if "--cam" in args else "0"
    if src.startswith("pi"):  # Pi-Kameramodul am Flachbandkabel: pi0 / pi1
        from picamera2 import Picamera2
        cam = Picamera2(int(src[2:]))
        # Sensormodus mit dem vollen Bildfeld: sonst nimmt picamera2 für 1280x720 einen beschnittenen
        # 1080p-Modus und vom 120°-Weitwinkel bleibt nur die Mitte (IMX219: 1640x1232 ist voll, gebinnt)
        full = [m for m in cam.sensor_modes if m["crop_limits"][2:] == cam.sensor_resolution]
        mode = min(full, key=lambda m: m["size"][0] * m["size"][1] if m["size"][0] >= 1280 else 1e12, default=None)
        size = (1280, round(1280 * mode["size"][1] / mode["size"][0] / 2) * 2) if mode else (1280, 720)
        period = round(1_000_000 / frame_rate()) if frame_rate else None
        controls = {"FrameDurationLimits": (period, period)} if period else {}
        cam.configure(cam.create_video_configuration(main={"size": size, "format": "RGB888"}, controls=controls,
                                                     queue=not timestamped or frame_rate is not None,
                                                     sensor={"output_size": mode["size"]} if mode else {}))
        cam.start()
        if not timestamped:
            return cam.capture_array

        last_sensor_ns = 0

        def pi_grab():
            nonlocal period, last_sensor_ns
            if frame_rate:
                new_period = round(1_000_000 / frame_rate())
                if new_period != period:
                    cam.set_controls({"FrameDurationLimits": (new_period, new_period)})
                    period = new_period
            request = cam.capture_request()
            try:
                sensor_ns = request.get_metadata().get("SensorTimestamp", 0)  # libcamera: CLOCK_BOOTTIME
                now = time.monotonic()
                boot_ns = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
                if not sensor_ns or sensor_ns <= last_sensor_ns or sensor_ns > boot_ns:
                    return None, now
                last_sensor_ns = sensor_ns
                age = (boot_ns - sensor_ns) / 1e9
                stamp = now - age
                if max_age is not None and age > max_age:
                    return None, stamp
                return request.make_array("main"), stamp  # RGB888 im Speicher: BGR für OpenCV
            finally:
                request.release()
        return pi_grab
    if src.isdigit():
        cap = cv2.VideoCapture(int(src))
    elif src.startswith("/dev/"):  # fester Name (/dev/v4l/by-id/…): Nummern verschieben sich mit Flachbandkameras
        cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
    else:  # Stream-URL: nicht puffern, geduldig warten, bis der Sender läuft
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "fflags;nobuffer|flags;low_delay")
        wait = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 30 * 60_000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 30 * 60_000]
        cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG, wait)
    if not cap.isOpened():
        sys.exit("Kamera nicht gefunden (--cam N probieren)")
    # Eigener Lese-Thread hält nur das neueste Bild: ist die Erkennung langsamer als die Kamera,
    # werden alte Bilder verworfen statt sich zu stauen (sonst wächst die Verzögerung immer weiter).
    latest, fresh = [None], threading.Event()
    demand = threading.Event() if frame_rate and timestamped else None

    def reader():
        while True:
            if demand is not None:
                # Treiberpuffer leeren, aber nur angeforderte Bilder in ein Python-Array holen.
                if not cap.grab():
                    time.sleep(0.05)
                    continue
                stamp = time.monotonic()
                if not demand.is_set():
                    continue
                ok, frame = cap.retrieve()
            else:
                ok, frame = cap.read()
                stamp = time.monotonic() if timestamped else None
            if ok:
                latest[0] = (frame, stamp) if timestamped else frame
                if demand is not None:
                    demand.clear()
                fresh.set()
            else:
                time.sleep(0.05)

    threading.Thread(target=reader, daemon=True).start()

    def grab():
        if demand is not None:
            demand.set()
        fresh.wait()
        fresh.clear()
        return latest[0]
    return grab


def draw(frame, dets, vision, main=None):
    """main = Erkennung der Hauptperson (dick umrahmt, ihre Hand wird markiert)."""
    for d in dets:
        if d is main:
            b = [int(v) for v in d["box"]]
            cv2.rectangle(frame, (b[0], b[1]), (b[2], b[3]), (0, 255, 255), 3)
        color = (60, 200, 255) if d["name"] == "person" else (80, 220, 80)
        if d["poly"] is not None and len(d["poly"]):
            cv2.polylines(frame, [np.int32(d["poly"])], True, color, 2)
        cx, cy = map(int, d["center"])
        dx, dy = 40 * math.cos(d["angle"]), 40 * math.sin(d["angle"])
        cv2.line(frame, (int(cx - dx), int(cy - dy)), (int(cx + dx), int(cy + dy)), color, 2)
        cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
        label = f"{d['name']} {d['conf']:.2f}"
        if vision.H is not None and d["name"] != "person":
            x, y = to_table(vision.H, d["center"])
            label += f" ({x:.2f},{y:.2f}) m"
        cv2.putText(frame, label, (int(d["box"][0]), int(d["box"][1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        if d.get("kpts") is not None:  # Körperpunkte, Handgelenke rot
            for i, (x, y, v) in enumerate(d["kpts"]):
                if v >= KPT_CONF:
                    cv2.circle(frame, (int(x), int(y)), 4, (0, 0, 255) if i in WRISTS else color, -1)
    p = vision.person(dets, frame.shape)
    if p:
        cv2.putText(frame, f"Person: {math.degrees(p[0]):+.0f} Grad, {'<' if p[2] else '~'}{p[1]:.1f} m", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (60, 200, 255), 2)
    hd = main_hand(dets, main)
    if hd:
        hd = hd[0]
        cv2.circle(frame, (int(hd[0]), int(hd[1])), 18, (0, 255, 255), 3)
        cv2.putText(frame, "Hand", (int(hd[0]) + 22, int(hd[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)


def live(args):
    cameras = ("front",) if "--front" in args else ("table",) if "--table" in args else ("front", "table")
    vision, grab = Vision(cameras), open_source(args)
    os.makedirs(os.path.join(HERE, "snaps"), exist_ok=True)
    while True:
        frame = grab()
        if frame is None:
            break
        raw = frame.copy()
        t = time.perf_counter()
        dets = vision.detect(frame)
        draw(frame, dets, vision)
        cv2.putText(frame, f"{(time.perf_counter() - t) * 1000:.0f} ms", (10, frame.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)
        cv2.imshow("Clanki Vision (s = Bild speichern, q = Ende)", frame)
        key = cv2.waitKey(0 if "--image" in args else 1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):  # Rohbild speichern, um Prompts/Schwellwerte offline zu testen
            path = os.path.join(HERE, "snaps", f"{time.strftime('%H%M%S')}.jpg")
            cv2.imwrite(path, raw)
            print("gespeichert:", path, flush=True)


def teach(args):
    from table import teach
    names = args[args.index("--names") + 1].split(",") if "--names" in args else TOOLS
    teach([a for a in args[1:] if a.endswith((".jpg", ".png"))], names)


def selftest():
    # Greifpunkt/Winkel: waagerechter Balken -> Winkel 0, senkrechter -> 90°
    (cx, cy), a = grasp([(0, 0), (100, 0), (100, 10), (0, 10)])
    assert (round(cx), round(cy)) == (50, 5) and min(a, math.pi - a) < 0.01, a
    _, a = grasp([(0, 0), (10, 0), (10, 100), (0, 100)])
    assert abs(a - math.pi / 2) < 0.01, a
    # L-Form (Stiel waagerecht 200x10, Griff senkrecht 30x150 rechts): Punkt muss auf dem Werkzeug liegen, im Griff
    L = [(0, 0), (200, 0), (200, -60), (230, -60), (230, 90), (200, 90), (200, 10), (0, 10)]
    (gx, gy), a = grasp(L)
    assert cv2.pointPolygonTest(np.float32(L), (gx, gy), False) > 0, (gx, gy)
    assert 200 <= gx <= 230 and abs(a - math.pi / 2) < 0.2, (gx, gy, a)
    assert abs(a - math.pi / 2) < 0.01, a
    # angelernter Greifpunkt am Stiel des L: Punkt bleibt, Winkel folgt dem Stiel (waagerecht), nicht dem Griff
    (gx, gy), a = grasp(L, at=(60, 5))
    assert abs(gx - 60) < 1 and abs(gy - 5) < 1 and min(a, math.pi - a) < 0.1, (gx, gy, a)
    # Klick am Rand des Stiels (y 9 von 0..10): quer zentriert auf y 5, entlang bleibt x 60
    (gx, gy), _ = grasp(L, at=(60, 9))
    assert abs(gx - 60) < 1 and abs(gy - 5) < 1, (gx, gy)
    (gx, gy), _ = grasp(L, at=(60, 13))  # knapp daneben geklickt
    assert abs(gx - 60) < 1 and abs(gy - 5) < 1, (gx, gy)
    # Ausschnitt-Abbildung (für Greifpunkte): eine markierte Stelle landet im Ausschnitt an der berechneten Stelle
    from table import crop
    frame = np.full((300, 400, 3), 255, np.uint8)
    tool = np.int32([[50, 200], [300, 80], [310, 100], [60, 220]]).reshape(-1, 1, 2)
    cv2.fillPoly(frame, [tool], (60, 60, 60))
    cv2.circle(frame, (250, 110), 4, (0, 0, 255), -1)
    img, A = crop(frame, tool, transform=True)
    px, py = (A @ (250, 110, 1.0)).round().astype(int)
    assert img[py, px, 2] > 200 and img[py, px, 0] < 80, img[py, px]
    # Greifbarkeit: Arm-Koordinaten = Pixel / 1000 (1 px = 1 mm), Arm-Basis bei (0, 0), Greifpunkt bei x = 300
    H1 = np.diag([1e-3, 1e-3, 1.0])
    stick = [(250, -5), (350, -5), (350, 5), (250, 5)]  # zeigt vom Arm weg, 10 mm breit
    assert grasp_check(H1, stick, (300, 0), 0.0) is None
    assert grasp_check(H1, stick, (300, 0), math.pi / 2) == "skew"  # quer zum Arm
    block = [(270, -40), (330, -40), (330, 40), (270, 40)]  # 80 mm breit
    assert grasp_check(H1, block, (300, 0), 0.0) == "wide"
    # Arm-Sockel (an der Arm-Basis) ist kein Werkzeug, ein Werkzeug 30 cm entfernt schon
    from types import SimpleNamespace
    near = lambda poly: Vision.near_arm(SimpleNamespace(H=H1), poly)
    assert near([(-30, -30), (30, -30), (30, 30), (-30, 30)]) and not near(stick)
    assert not near([(60, -5), (260, -5), (260, 5), (60, 5)])  # Werkzeug reicht mit einem Ende bis 6 cm an die Basis
    # Hand: rechter Arm ausgestreckt (Handgelenk weit von der Schulter), linker hängt -> rechte Hand, etwas
    # hinter dem Handgelenk in Unterarm-Richtung
    k = np.zeros((17, 3), np.float32)
    for i, (x, y) in {5: (100, 100), 6: (160, 100), 11: (105, 220), 12: (155, 220), 7: (95, 160), 9: (95, 210),
                      8: (200, 110), 10: (250, 115)}.items():
        k[i] = (x, y, 0.9)
    (hx, hy), seite = hand(k)
    assert hx > 250 and abs(hy - 116.75) < 1 and seite == 1, (hx, hy)
    # hängende Hand verliert auch, wenn sie höher wäre; hingehaltene vor dem Bauch (Unterarm zur Seite) gewinnt
    k[9] = (60, 170, 0.9)  # linker Unterarm schräg nach unten (~0,27): rechter, fast waagerecht (~0,10), gewinnt
    assert hand(k)[1] == 1
    # Hysterese: links nur etwas weniger hängend als die gewählte rechte -> bei rechts bleiben
    k[9] = (145, 163, 0.9)  # Unterarm fast waagerecht: hängt ~0,06 < rechts ~0,10
    assert hand(k)[1] == 0 and hand(k, seite=1)[1] == 1
    k[9] = (95, 112, 0.9)  # linker Unterarm zeigt nach oben: deutlich weniger hängend -> wechseln
    assert hand(k, seite=1)[1] == 0
    k[9] = (95, 210, 0.9)
    assert hand(k, seite=0)[1] == 1  # gewählte linke hängt jetzt senkrecht: wechselt sofort
    k[9:11, 2] = 0.1  # keine Handgelenke sichtbar
    assert hand(k) is None
    # Hauptperson: ohne Abstandsmessung die größte Box, mit LiDAR-Abstand die nächste
    far_big = {"name": "person", "box": [100, 50, 200, 450], "kpts": None}   # groß im Bild (nah an der Kamera?)
    near_small = {"name": "person", "box": [400, 200, 450, 400], "kpts": None}
    assert choose_person([far_big, near_small], (480, 640))[0] is far_big
    lidar_m = lambda p: 0.8 if p[0] < 0 else 2.5  # LiDAR: rechts im Bild (Winkel < 0) steht jemand bei 0,8 m
    assert choose_person([far_big, near_small], (480, 640), lidar_m)[0] is near_small
    # Personenrichtung: links im Bild = positiver Winkel
    assert bearing(0, 640) > 0 > bearing(640, 640) and bearing(320, 640) == 0
    print("ok")


if __name__ == "__main__":
    args = sys.argv[1:]
    {"teach": teach, "test": lambda a: selftest()}.get(args[0] if args else "", live)(args)
