"""Vision: Vorderkamera = Person (Hailo-8 auf dem Pi, sonst YOLOE), Tischkamera = Werkzeuge (table.py: OpenCV + DINOv2).

  uv run vision.py [--cam N|pi0|pi1|URL | --image bild.jpg]   Live-Ansicht mit Overlay
  uv run vision.py calib [--cam N]                Tisch kalibrieren (4 Marken anklicken)
  uv run vision.py teach bild1.jpg bild2.jpg …    Werkzeuge anlernen (ins Werkzeug klicken)
  uv run vision.py test                           Selbsttest der Geometrie
"""
import contextlib
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

from robot import TOOLS

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB = os.path.join(HERE, "calib.json")
PERSON_CONF = 0.4  # Kalibrierknopf: Mindestkonfidenz Person
PERSON_PROMPT = "person"  # YOLOE-Rückfall ohne Hailo (Laptop/PC)
HAILO_HEF = "/usr/share/hailo-models/yolov8s_h8.hef"  # Pi 5 + AI HAT+ (Hailo-8), aus Paket hailo-models
CAM_HFOV = math.radians(70)  # Kalibrierknopf: horizontales Sichtfeld der Vorderkamera
PERSON_K = 1.0  # Kalibrierknopf: Personen-Boxhöhe (Anteil Bildhöhe) × Abstand in m; grob, LiDAR ist genauer

# Arm-Koordinaten (m) der 4 Marken auf dem Tisch, gemessen ab Arm-Basis, x nach vorn, y nach links.
# Reihenfolge beim Anklicken: vorne-links, vorne-rechts, hinten-rechts, hinten-links (vom Arm aus gesehen).
TABLE_MARKS = [(0.35, 0.15), (0.35, -0.15), (0.12, -0.15), (0.12, 0.15)]


POSE_HEF = "/usr/share/hailo-models/yolov8s_pose_h8.hef"  # Person + 17 Körperpunkte (Handgelenke!) auf dem Hailo
KPT_CONF = 0.5  # Kalibrierknopf: Körperpunkt gilt als gesehen
# COCO-Körperpunkte
SHOULDERS, ELBOWS, WRISTS, HIPS = (5, 6), (7, 8), (9, 10), (11, 12)


def decode_pose(outs, in_w, in_h, conf):
    """Rohausgaben YOLOv8-Pose (je Raster: Box-Verteilung 64, Score 1 (schon 0..1), Körperpunkte 51)
    -> [(score, [x1, y1, x2, y2], kpts 17x3 (x, y, sichtbar 0..1))] in Eingabe-Pixeln, nach NMS."""
    grids = {}
    for v in outs.values():
        grids.setdefault(v.shape[0], {})[v.shape[2]] = v
    found = []
    for g, d in grids.items():
        stride = in_w / g
        score = d[1].reshape(-1)
        keep = np.nonzero(score >= conf)[0]
        if not len(keep):
            continue
        gy, gx = np.divmod(keep, g)
        dfl = d[64].reshape(-1, 4, 16)[keep]  # Abstand je Seite als Verteilung über 16 Stufen (DFL)
        p = np.exp(dfl - dfl.max(-1, keepdims=True))
        dist = (p / p.sum(-1, keepdims=True) * np.arange(16)).sum(-1) * stride
        cx, cy = (gx + 0.5) * stride, (gy + 0.5) * stride
        boxes = np.stack([cx - dist[:, 0], cy - dist[:, 1], cx + dist[:, 2], cy + dist[:, 3]], 1)
        k = d[51].reshape(-1, 17, 3)[keep].astype(np.float32)
        k[..., 0] = (k[..., 0] * 2 + gx[:, None]) * stride
        k[..., 1] = (k[..., 1] * 2 + gy[:, None]) * stride
        k[..., 2] = 1 / (1 + np.exp(-k[..., 2]))
        found += [(float(score[i]), boxes[j], k[j]) for j, i in enumerate(keep)]
    if not found:
        return []
    xywh = [[float(b[0]), float(b[1]), float(b[2] - b[0]), float(b[3] - b[1])] for _, b, _ in found]
    idx = cv2.dnn.NMSBoxes(xywh, [f[0] for f in found], conf, 0.5)
    return [found[i] for i in np.array(idx).reshape(-1)]


def hand(kpts, conf=KPT_CONF):
    """Hingehaltene Hand einer Person: (x, y) in Pixeln oder None. Von den sichtbaren Handgelenken das höhere
    (eine hängende Hand ist auf Hüfthöhe; zur Kamera ausgestreckt wirkt der Arm im Bild verkürzt, daher nicht
    nach Armlänge im Bild wählen). Die Hand liegt ein Stück hinter dem Handgelenk in Unterarm-Richtung."""
    k = np.asarray(kpts)
    best = None
    for w, e in zip(WRISTS, ELBOWS):
        if k[w, 2] < conf:
            continue
        tip = k[w, :2] + 0.35 * (k[w, :2] - k[e, :2]) if k[e, 2] >= conf else k[w, :2]
        if best is None or k[w, 1] < best[0]:
            best = (k[w, 1], (float(tip[0]), float(tip[1])))
    return best[1] if best else None


def person_of(d, shape):
    """Personen-Erkennung -> (winkel, distanz geschätzt, abgeschnitten). Abgeschnitten (Box stößt oben/unten an den
    Bildrand, also nah dran): die Distanz aus der Boxhöhe ist nur eine Obergrenze."""
    h, w = shape[:2]
    x1, y1, x2, y2 = d["box"]
    cut = y1 <= 0.02 * h or y2 >= 0.98 * h
    return float(bearing((x1 + x2) / 2, w)), float(PERSON_K / max((y2 - y1) / h, 1e-3)), cut


def choose_person(dets, shape, dist=None):
    """Hauptperson unter mehreren: mit dist (Funktion (winkel, distanz, abgeschnitten) -> Abstand in m, z. B. per
    LiDAR) die nächste, sonst die mit der höchsten Box. -> (erkennung, (winkel, distanz, abgeschnitten)) oder None."""
    people = [(d, person_of(d, shape)) for d in dets if d["name"] == "person"]
    if not people:
        return None
    if dist:
        return min(people, key=lambda q: dist(q[1]))
    return max(people, key=lambda q: q[0]["box"][3] - q[0]["box"][1])


def main_hand(dets, person=None):
    """Hingehaltene Hand der Hauptperson (person = ihre Erkennung, sonst die mit der höchsten Box), oder None."""
    if person is None:
        chosen = choose_person([d for d in dets if d.get("kpts") is not None], (1, 1))
        person = chosen[0] if chosen else None
    if person is None or person.get("kpts") is None:
        return None
    return hand(person["kpts"])


def person_detector():
    """-> Funktion frame -> [(konfidenz, [x1, y1, x2, y2], körperpunkte 17x3 oder None)].
    Auf dem Pi der Hailo-Chip (Pose-Modell, sonst Personenmodell), sonst YOLOE auf der CPU (ohne Körperpunkte)."""
    if os.path.exists(POSE_HEF):
        from picamera2.devices import Hailo
        hailo = Hailo(POSE_HEF)
        in_h, in_w = hailo.get_input_shape()[:2]

        def detect(frame):
            h, w = frame.shape[:2]
            outs = hailo.run(cv2.cvtColor(cv2.resize(frame, (in_w, in_h)), cv2.COLOR_BGR2RGB))
            sx, sy = w / in_w, h / in_h
            return [(c, [b[0] * sx, b[1] * sy, b[2] * sx, b[3] * sy], k * (sx, sy, 1))
                    for c, b, k in decode_pose(outs, in_w, in_h, PERSON_CONF)]
        return detect
    if os.path.exists(HAILO_HEF):
        from picamera2.devices import Hailo
        hailo = Hailo(HAILO_HEF)
        in_h, in_w = hailo.get_input_shape()[:2]

        def detect(frame):
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(cv2.resize(frame, (in_w, in_h)), cv2.COLOR_BGR2RGB)
            people = hailo.run(rgb)[0]  # Klasse 0 = person (COCO); Zeilen: y0, x0, y1, x1, score (0..1)
            return [(float(d[4]), [d[1] * w, d[0] * h, d[3] * w, d[2] * h], None) for d in people if d[4] >= PERSON_CONF]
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

    def detect(frame):
        r = model.predict(frame, conf=PERSON_CONF, verbose=False)[0]
        return [(float(c), b, None) for c, b in zip(r.boxes.conf, r.boxes.xyxy.tolist())]
    return detect


class Vision:
    def __init__(self, cameras=("front", "table")):
        """Am Roboter je Kamera eine Instanz; beide zusammen nur zum Testen an einer Webcam."""
        self.H, self.roi = load_calib()
        self.person_detector = person_detector() if "front" in cameras else None
        if "table" in cameras:
            from table import ToolFinder
            self.tool_finder = ToolFinder()
        else:
            self.tool_finder = None

    def detect(self, frame):
        """-> [{name, conf, box, center, angle, poly}] in Pixeln. angle = Längsachse in rad."""
        out = []
        if self.person_detector:
            out += [{"name": "person", "conf": c, "box": b, "center": ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2),
                     "angle": 0.0, "poly": None, "kpts": k} for c, b, k in self.person_detector(frame)]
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
        """Teil liegt am Arm-Sockel (Arm-Basis = (0, 0) der Tisch-Kalibrierung): Sockel/Arm, kein Werkzeug."""
        if self.H is None:
            return False
        pts = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), self.H).reshape(-1, 2)
        return float(np.hypot(*pts.T).min()) < ARM_ZONE_M

    def tools(self, dets):
        """Tischkamera: name -> (x, y) in Arm-Koordinaten (bestes Exemplar je Werkzeug)."""
        best = {}
        for d in sorted(dets, key=lambda d: d["conf"]):
            if d["name"] not in ("person", "unknown"):
                best[d["name"]] = d
        if self.H is None:
            return {}
        return {n: fixed_grasp(self.H, d["poly"], FIXED_GRASP_MM[n]) if n in FIXED_GRASP_MM
                else to_table(self.H, d["center"]) for n, d in best.items()}

    @staticmethod
    def person(dets, shape, dist=None):
        """Vorderkamera: (winkel, distanz, abgeschnitten) der Hauptperson oder None (siehe choose_person)."""
        chosen = choose_person(dets, shape, dist)
        return chosen[1] if chosen else None


# --- Geometrie (ohne Modell testbar) ---
GRASP_THICK = 0.8  # Kalibrierknopf: Greifpunkt-Kandidaten = Stellen mit mind. so viel der maximalen Dicke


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
    return (gx + x0, gy + y0), math.atan2(vy, vx) % math.pi


ARM_ZONE_M = 0.10  # so nah an der Arm-Basis ist alles Sockel/Arm (wurde sonst als Ratsche erkannt)
ARM_HALF_W = 0.05  # m: halbe Breite des Streifens Sockel -> Greifer, in dem der Arm von oben liegt (Kalibrierknopf)
ARM_TIP_EXTRA = 0.06  # m: Streifen reicht so weit über die Greifermitte hinaus (Backen)

# Greifer ohne drehbares Handgelenk, Backen schließen seitlich (quer zur Richtung Arm-Basis -> Greifpunkt):
# das Werkzeug muss dort ungefähr in Armrichtung liegen und schmal genug sein. Kalibrierknöpfe:
MAX_SKEW = math.radians(45)  # so schräg zur Armrichtung geht noch
GRIP_MAX_MM = 60.0           # Öffnungsweite des Greifers (nachmessen!)


def grasp_check(H, poly, center, angle):
    """Kann der Greifer hier überhaupt zupacken? -> None, "skew" (zu schräg) oder "wide" (zu breit)."""
    p = np.array(to_table(H, center))
    q = np.array(to_table(H, (center[0] + 10 * math.cos(angle), center[1] + 10 * math.sin(angle))))
    radial = math.atan2(p[1], p[0])
    axis = math.atan2(*(q - p)[::-1])
    if abs(math.remainder(axis - radial, math.pi)) > MAX_SKEW:
        return "skew"
    # Breite quer zur Armrichtung durch den Greifpunkt, in mm auf dem Tisch
    mm = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), H).reshape(-1, 2) * 1000
    across = np.array([-math.sin(radial), math.cos(radial)])
    inside = [cv2.pointPolygonTest(mm, tuple(map(float, p * 1000 + t * across)), False) >= 0 for t in range(-150, 151)]
    if not inside[150]:
        return None  # Greifpunkt knapp neben der Kontur (Rundung): nicht blockieren
    lo = hi = 150
    while lo > 0 and inside[lo - 1]:
        lo -= 1
    while hi < 300 and inside[hi + 1]:
        hi += 1
    return "wide" if hi - lo > GRIP_MAX_MM else None


HEAD_SHARE = 0.25   # Anteil der Länge an jedem Ende, aus dem die Breite verglichen wird (Ratschenkopf ist breiter)
# Kalibrierknopf: feste Griffstelle in mm vom Kopfende (aus den Lehr-Runden 05.12.: Konrad schob im Mittel auf
# 120,5 ± 5 mm; der angelernte Punkt sprang zwischen 91 und 116 mm). Werkzeuge ohne Eintrag: angelernter Punkt.
FIXED_GRASP_MM = {"ratchet": 121.0}


def tool_frame(pts_mm):
    """Werkzeugumriss (N x 2, mm im Arm-System) -> (Kopfende, Längsachse zum Griff hin, Querachse).
    Kopf = das breitere Ende (Ratschenkopf vs. Griff)."""
    p = np.asarray(pts_mm, float)
    c = p.mean(0)
    u = np.linalg.eigh(np.cov((p - c).T))[1][:, -1]
    n = np.array([-u[1], u[0]])
    a, b = (p - c) @ u, (p - c) @ n
    lo, hi = a.min(), a.max()
    k = HEAD_SHARE * (hi - lo)
    w_lo, w_hi = np.ptp(b[a < lo + k]), np.ptp(b[a > hi - k])
    if w_hi > w_lo:  # Kopf auf der +u-Seite: umdrehen, damit u immer vom Kopf zum Griff zeigt
        u, n, lo = -u, -n, -hi
    return c + lo * u, u, n


def fixed_grasp(H, poly, mm_from_head):
    """Feste Griffstelle: mm_from_head entlang der Längsachse ab dem Kopfende -> (x, y) in m im Arm-System."""
    mm = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), H).reshape(-1, 2) * 1000
    head, u, _ = tool_frame(mm)
    return tuple(float(v) for v in (head + mm_from_head * u) / 1000)


PUSH_IN = 0.015    # m: so weit vom Werkzeugende nach innen ansetzen (ganz außen rutscht der Greifer vorbei)
PUSH_CLEAR = 0.025  # m: Greifermitte so weit neben der Werkzeugkante absetzen (halbe Backenbreite + Luft)
PUSH_JAW = 0.012    # m: halbe Dicke des geschlossenen Greifers (Kalibrierknopf)
PUSH_GAIN = 1.2     # Kalibrierknopf: Schubweg = Bogen am Ende × GAIN (dreht sich um einen Punkt nahe der Mitte)
PUSH_MAX = 0.06     # m: höchstens so weit auf einmal schubsen
REACH_M = (0.13, 0.42)  # m: Reichweite des Arms auf dem Tisch


def push_plan(H, poly, angle_px, center_px):
    """Werkzeug liegt zu schräg zur Armrichtung: ein Ende quer zur Längsachse schubsen, damit es sich zur Armrichtung
    dreht. -> (start, ende) in m im Arm-System (Greifermitte zieht dazwischen über den Tisch) oder None."""
    p = np.array(to_table(H, center_px))
    q = np.array(to_table(H, (center_px[0] + 10 * math.cos(angle_px), center_px[1] + 10 * math.sin(angle_px))))
    a = (q - p) / np.linalg.norm(q - p)
    delta = math.remainder(math.atan2(a[1], a[0]) - math.atan2(p[1], p[0]), math.pi)  # Schräglage, ±90°
    mm = cv2.perspectiveTransform(np.float32(poly).reshape(-1, 1, 2), H).reshape(-1, 2).astype(float)
    c = mm.mean(0)
    n = np.array([-a[1], a[0]])
    along, across = (mm - c) @ a, (mm - c) @ n
    # das weiter vom Schwerpunkt entfernte Ende: längerer Hebel, und der Schwerpunkt dreht kaum mit
    s = along.min() if -along.min() > along.max() else along.max()
    s -= math.copysign(PUSH_IN, s)
    end = c + s * a
    half = float(np.abs(across[np.abs(along - s) < 0.01]).max(initial=0.01))
    # Ende bewegt sich bei Drehung um dtheta um dtheta*s quer: dtheta = -delta
    d = -delta * s
    way = min(abs(d) * PUSH_GAIN, PUSH_MAX)
    direction = math.copysign(1.0, d) * n
    start = end - direction * (half + PUSH_CLEAR)
    stop = end + direction * (way - half - PUSH_JAW)  # Greifer schiebt die Kante, nicht die Mitte
    if not all(REACH_M[0] <= np.linalg.norm(x) <= REACH_M[1] for x in (start, stop)):
        return None
    return tuple(map(float, start)), tuple(map(float, stop))


GRIP_DIFF = 35      # Graustufen: so viel Unterschied zum Bild vor dem Griff = Arm
TIP_AHEAD = 0.02    # m: Greiferspitze liegt so weit vor der Greifermitte (Kalibrierknopf)


def gripper_center(before, after, H, target, near=0.10):
    """Wo steht der Greifer wirklich? Bild vor dem Griff (Arm weg) gegen Bild mit dem Greifer unten: was sich
    geändert hat, ist der Arm; sein von der Arm-Basis am weitesten entfernter Punkt (nahe target) ist die
    Greiferspitze, die Greifermitte liegt TIP_AHEAD dahinter. -> (x, y) in m im Arm-System oder None."""
    g0 = cv2.GaussianBlur(cv2.cvtColor(before, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    g1 = cv2.GaussianBlur(cv2.cvtColor(after, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    mask = cv2.morphologyEx(((cv2.absdiff(g0, g1) > GRIP_DIFF) * 255).astype(np.uint8), cv2.MORPH_OPEN,
                            np.ones((5, 5), np.uint8))
    ys, xs = np.nonzero(mask)
    if len(xs) < 50:
        return None
    pts = cv2.perspectiveTransform(np.float32(np.stack([xs, ys], 1)).reshape(-1, 1, 2), H).reshape(-1, 2)
    pts = pts[np.hypot(*(pts - target).T) < near]  # nur der Greifer-Bereich, nicht der ganze Arm
    if len(pts) < 20:
        return None
    r = np.hypot(*pts.T)
    tip = pts[r >= np.percentile(r, 98)].mean(0)  # äußerste 2 %: robuster als ein einzelnes Pixel
    u = tip / np.linalg.norm(tip)
    return tuple(float(v) for v in tip - TIP_AHEAD * u)


def jaw_pixel(closed, opened):
    """Wo ist der Greifer im Bild? Zwischen Bild "Greifer zu" und "Greifer auf" bewegt sich nur die schwenkende Backe:
    Schwerpunkt der größten geänderten Fläche. -> (x, y) Pixel oder None."""
    g0 = cv2.GaussianBlur(cv2.cvtColor(closed, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    g1 = cv2.GaussianBlur(cv2.cvtColor(opened, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    mask = cv2.morphologyEx(((cv2.absdiff(g0, g1) > 30) * 255).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, _, stats, cent = cv2.connectedComponentsWithStats(mask)
    if n < 2:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return tuple(float(v) for v in cent[i]) if stats[i, cv2.CC_STAT_AREA] >= 300 else None


def fit_table_jaw(pix, targets_mm, search=40, step=2):
    """Einmessen aus Backen-Pixeln: die Backe sitzt um einen festen Versatz (radial a, seitlich b, im Arm-eigenen
    System) neben der angefahrenen Greifermitte. a, b werden mitgesucht. -> (H, Abweichung je Punkt mm, (a, b))."""
    best = None
    for a in range(-search, search + 1, step):
        for b in range(-search, search + 1, step):
            arm = []
            for x, y in targets_mm:
                r = math.hypot(x, y)
                u = (x / r, y / r)
                arm.append(((x + a * u[0] - b * u[1]) / 1000, (y + a * u[1] + b * u[0]) / 1000))
            H, err = fit_table(pix, arm)
            if H is None:
                continue
            score = float(np.mean(sorted(err)[:max(3, len(err) - 2)]))  # die zwei schlechtesten zählen nicht
            if best is None or score < best[0]:
                best = (score, H, err, (a, b))
    return (None, [], (0, 0)) if best is None else best[1:]


def fit_table(pix, arm_xy):
    """Pixel <-> Arm-Koordinaten (m) -> (Homographie, Abweichung je Punkt in mm). Ausgleich über alle Punkte,
    grobe Ausreißer (Greifer falsch erkannt) per RANSAC raus."""
    H, inl = cv2.findHomography(np.float32(pix), np.float32(arm_xy), cv2.RANSAC, 0.015)
    if H is None:
        return None, []
    err = [math.dist(to_table(H, p), a) * 1000 for p, a in zip(pix, arm_xy)]
    return H, err


def bearing(px, width):
    return -(px - width / 2) / (width / 2) * CAM_HFOV / 2  # links positiv, wie im Robot-Vertrag


def to_table(H, px):
    x, y = cv2.perspectiveTransform(np.array([[px]], dtype=np.float32), H)[0, 0]
    return float(x), float(y)


def make_calib(pixels):
    H, _ = cv2.findHomography(np.array(pixels, dtype=np.float32), np.array(TABLE_MARKS, dtype=np.float32))
    return H


def load_calib():
    """-> (Homographie, Tischzone in Pixeln) oder (None, None)."""
    if not os.path.exists(CALIB):
        return None, None
    c = json.load(open(CALIB))
    return np.array(c["H"], dtype=np.float64), c["pixels"]


# --- Kommandozeile ---
def open_source(args):
    if "--image" in args:
        img = cv2.imread(args[args.index("--image") + 1])
        return lambda: img.copy()
    src = args[args.index("--cam") + 1] if "--cam" in args else "0"
    if src.startswith("pi"):  # Pi-Kameramodul am Flachbandkabel: pi0 / pi1
        from picamera2 import Picamera2
        cam = Picamera2(int(src[2:]))
        # Sensormodus mit dem vollen Bildfeld: sonst nimmt picamera2 für 1280x720 einen beschnittenen
        # 1080p-Modus und vom 120°-Weitwinkel bleibt nur die Mitte (IMX219: 1640x1232 ist voll, gebinnt)
        full = [m for m in cam.sensor_modes if m["crop_limits"][2:] == cam.sensor_resolution]
        mode = min(full, key=lambda m: m["size"][0] * m["size"][1] if m["size"][0] >= 1280 else 1e12, default=None)
        size = (1280, round(1280 * mode["size"][1] / mode["size"][0] / 2) * 2) if mode else (1280, 720)
        cam.configure(cam.create_video_configuration(main={"size": size, "format": "RGB888"},
                                                     sensor={"output_size": mode["size"]} if mode else {}))
        cam.start()
        return cam.capture_array  # "RGB888" liegt als BGR im Speicher, passt direkt für OpenCV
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

    def reader():
        while True:
            ok, frame = cap.read()
            if ok:
                latest[0] = frame
                fresh.set()

    threading.Thread(target=reader, daemon=True).start()

    def grab():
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
        cv2.circle(frame, (int(hd[0]), int(hd[1])), 18, (0, 255, 255), 3)
        cv2.putText(frame, "Hand", (int(hd[0]) + 22, int(hd[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)


def live(args):
    vision, grab = Vision(), open_source(args)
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


def calib(args):
    frame = open_source(args)()
    clicks = []
    names = ["vorne-links", "vorne-rechts", "hinten-rechts", "hinten-links"]
    cv2.namedWindow("Kalibrierung")
    cv2.setMouseCallback("Kalibrierung", lambda e, x, y, *_: e == cv2.EVENT_LBUTTONDOWN and clicks.append((x, y)))
    while len(clicks) < 4:
        img = frame.copy()
        for c in clicks:
            cv2.circle(img, c, 6, (0, 0, 255), -1)
        cv2.putText(img, f"Klick Marke {names[len(clicks)]} {TABLE_MARKS[len(clicks)]}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imshow("Kalibrierung", img)
        if cv2.waitKey(30) & 0xFF == ord("q"):
            return
    json.dump({"H": make_calib(clicks).tolist(), "pixels": clicks}, open(CALIB, "w"), indent=1)
    print(f"gespeichert: {CALIB}")


def teach(args):
    from table import teach
    names = args[args.index("--names") + 1].split(",") if "--names" in args else TOOLS
    teach([a for a in args[1:] if a.endswith((".jpg", ".png"))], names)


def selftest():
    # Homographie: Pixel-Quadrat -> Tischmarken, Mittelpunkt landet in der Mitte
    H = make_calib([(100, 100), (300, 100), (300, 300), (100, 300)])
    x, y = to_table(H, (200, 200))
    assert abs(x - 0.235) < 1e-3 and abs(y) < 1e-3, (x, y)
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
    assert (gx, gy) == (60, 5) and min(a, math.pi - a) < 0.1, (gx, gy, a)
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
    # feste Griffstelle: Ratsche (Kopf breiter) liegt quer -> Punkt 121 mm vom Kopfende auf der Achse, Kopf links
    rat = [(100, -15), (130, -15), (130, -6), (240, -6), (240, 6), (130, 6), (130, 15), (100, 15)]
    x, y = fixed_grasp(H1, rat, FIXED_GRASP_MM["ratchet"])
    assert abs(x - 0.221) < 0.002 and abs(y) < 0.002, (x, y)
    x, y = fixed_grasp(H1, [(340 - a, b) for a, b in rat], FIXED_GRASP_MM["ratchet"])  # gespiegelt: Kopf rechts
    assert abs(x - 0.119) < 0.002, x
    # Schubsen: Stab 140 x 20 mm um (250, 0), 50° schräg zur Armrichtung -> ein Ende so schubsen, dass er sich
    # zur Armrichtung dreht; gerader Stab braucht keins
    for skew in (math.radians(50), math.radians(-50), math.radians(130)):
        a = np.array([math.cos(skew), math.sin(skew)])
        n = np.array([-a[1], a[0]])
        bar = [tuple(np.array([250, 0]) + s * 70 * a + t * 10 * n) for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        start, stop = push_plan(H1, bar, skew, (250, 0))
        d = np.subtract(stop, start)
        tip = np.array([0.25, 0]) + 0.07 * a * np.sign((np.array(start) - (0.25, 0)) @ a)  # geschubstes Ende
        turned = tip + d - (0.25, 0)  # Schwerpunkt bleibt etwa: neue Achse
        before_deg = abs(math.remainder(skew, math.pi))
        after_deg = abs(math.remainder(math.atan2(turned[1], turned[0]), math.pi))
        assert after_deg < before_deg and abs(d @ a) < 1e-6, (skew, before_deg, after_deg)
        assert np.linalg.norm(d) <= PUSH_MAX + PUSH_CLEAR + 0.02
    # Arm-Sockel (an der Arm-Basis) ist kein Werkzeug, ein Werkzeug 30 cm entfernt schon
    from types import SimpleNamespace
    near = lambda poly: Vision.near_arm(SimpleNamespace(H=H1), poly)
    assert near([(-30, -30), (30, -30), (30, 30), (-30, 30)]) and not near(stick)
    # Hand: rechter Arm ausgestreckt (Handgelenk weit von der Schulter), linker hängt -> rechte Hand, etwas
    # hinter dem Handgelenk in Unterarm-Richtung
    k = np.zeros((17, 3), np.float32)
    for i, (x, y) in {5: (100, 100), 6: (160, 100), 11: (105, 220), 12: (155, 220), 7: (95, 160), 9: (95, 210),
                      8: (200, 110), 10: (250, 115)}.items():
        k[i] = (x, y, 0.9)
    hx, hy = hand(k)
    assert hx > 250 and abs(hy - 116.75) < 1, (hx, hy)
    k[9:11, 2] = 0.1  # keine Handgelenke sichtbar
    assert hand(k) is None
    # Greifer nachmessen: Arm als dicker Strich von der Basis (Pixel 100,200 = Arm (0,0)) bis zur Spitze bei
    # Arm (0,30 | 0,05); 1 px = 1 mm. Greifermitte = Spitze minus TIP_AHEAD in Armrichtung
    Hg = np.array([[1e-3, 0, -0.1], [0, 1e-3, -0.2], [0, 0, 1]])
    before = np.full((400, 500, 3), 255, np.uint8)
    after = before.copy()
    cv2.line(after, (100, 200), (400, 250), (30, 30, 30), 16)
    gx, gy = gripper_center(before, after, Hg, (0.29, 0.05))
    tip = np.array([0.30, 0.05])
    want = tip - TIP_AHEAD * tip / np.linalg.norm(tip)
    assert math.dist((gx, gy), want) < 0.01, ((gx, gy), want)
    assert gripper_center(before, before, Hg, (0.29, 0.05)) is None  # kein Arm im Bild
    # Hauptperson: ohne Abstandsmessung die größte Box, mit LiDAR-Abstand die nächste
    far_big = {"name": "person", "box": [100, 50, 200, 450], "kpts": None}   # groß im Bild (nah an der Kamera?)
    near_small = {"name": "person", "box": [400, 200, 450, 400], "kpts": None}
    assert choose_person([far_big, near_small], (480, 640))[0] is far_big
    lidar_m = lambda p: 0.8 if p[0] < 0 else 2.5  # LiDAR: rechts im Bild (Winkel < 0) steht jemand bei 0,8 m
    assert choose_person([far_big, near_small], (480, 640), lidar_m)[0] is near_small
    # Automatisches Einmessen: Backe zwischen "zu" und "auf" finden; Umrechnung + Backen-Versatz aus 8 Punkten
    closed, opened = before.copy(), before.copy()
    cv2.rectangle(opened, (300, 100), (330, 140), (20, 20, 20), -1)
    jx, jy = jaw_pixel(closed, opened)
    assert abs(jx - 315) < 2 and abs(jy - 120) < 2, (jx, jy)
    assert jaw_pixel(closed, closed) is None
    Hs = np.array([[1.2e-3, 1e-4, -0.1], [-2e-4, 1.1e-3, -0.25], [1e-6, 2e-6, 1.0]])
    targets = [(x, y) for x in (150, 250, 350) for y in (-150, 0, 150) if (x, y) != (150, 0)]
    a0, b0 = 20, -14  # Backe 2 cm vor und 1,4 cm rechts der Greifermitte
    jaw_arm = [((x + a0 * x / math.hypot(x, y) - b0 * y / math.hypot(x, y)) / 1000,  # b: links positiv
                (y + a0 * y / math.hypot(x, y) + b0 * x / math.hypot(x, y)) / 1000) for x, y in targets]
    pix = [tuple(cv2.perspectiveTransform(np.float32([[p]]), np.linalg.inv(Hs))[0, 0]) for p in jaw_arm]
    Hf, err, (a1, b1) = fit_table_jaw(pix, targets)
    assert (a1, b1) == (a0, b0) and max(err) < 0.5, (a1, b1, err)
    # Personenrichtung: links im Bild = positiver Winkel
    assert bearing(0, 640) > 0 > bearing(640, 640) and bearing(320, 640) == 0
    print("ok")


if __name__ == "__main__":
    args = sys.argv[1:]
    {"calib": calib, "teach": teach, "test": lambda a: selftest()}.get(args[0] if args else "", live)(args)
