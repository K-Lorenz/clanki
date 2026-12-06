"""Greifen am Tisch: Tischkamera-Pixel -> Arm-mm, Greifziel mit Versatz, Schräglage.

Eingemessen wird von Hand (Seite /greifen):
  1. Punkte: Marke auf den Tisch, im Bild anklicken, Arm locker, Greifermitte (zwischen den Backen) auf die
     Marke führen, übernehmen. 5–6 Punkte über den Tisch verteilt -> Homographie (Pixel -> x/y) + Tischebene (z).
  2. Griffe: Clanki zeigt seinen Greifpunkt, man führt den Greifer so hin, wie er greifen soll, „Greifen“.
     3 Griffe -> Versatz quer / entlang der Armrichtung und Greifhöhe über dem Tisch (Mittelwert).

Gespeichert unter "greifen" in calib.json:
  {"punkte": [[u, v, x, y, z], ...], "griffe": [[x, y, quer, entlang, hoehe, winkel], ...], "versatz": [quer, entlang, hoehe]}
  (Pixel, mm). Versatz an einer Stelle = nach Abstand gewichtetes Mittel der nächsten Kalibriergriffe
  (an derselben Stelle genau deren Wert); "versatz" = Mittel aller, nur ohne Griffe in Gebrauch.

  uv run greifen.py      Selbsttest
"""
import json
import math
import os
import threading

import numpy as np

CALIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib.json")
LOCK = threading.RLock()  # Einmessung lesen/schreiben und Bedienhandlungen am Arm

MIN_PUNKTE = 4        # weniger: keine Homographie
GUT_MM = 5.0          # Kalibrierknopf: Restfehler je Punkt darüber = rot, neu messen
MAX_SCHRAEG = 45.0    # Kalibrierknopf: Grad zwischen Werkzeugachse und Armrichtung, bis zu denen gegriffen wird
HAND_MAX_ABWEICHUNG = 250.0  # Kalibrierknopf: mm; weiter daneben ist die Schätzung beim Einmessen Unsinn (andere Person, Ding)
HAND_MAX_KORREKTUR = 200.0   # Kalibrierknopf: mm; größere Korrekturen werden begrenzt
SPERR_ABSTAND = 15.0  # Kalibrierknopf: mm Sicherheitsabstand rund um (und über) jede Sperrzone
SPERR_SCHRITT = 5.0   # mm: so dicht wird eine Fahrstrecke gegen die Zonen geprüft
MAX_OEFFNUNG = 60.0   # Kalibrierknopf: mm Öffnungsweite des Greifers
HOEHE = 10.0          # Kalibrierknopf: mm Greifhöhe über dem Tisch, bis Griffe eingelernt sind
ANZAHL_GRIFFE = 5     # empfohlene Kalibriergriffe, über den Tisch verteilt
NACHBARN = 3          # so viele nächste Kalibriergriffe gehen in den Versatz an einer Stelle ein
GLEICHE_STELLE = 5.0  # mm: so nah an einem Kalibriergriff gilt genau dessen Versatz
ERSETZEN_MM = 20.0    # mm: ein neuer Griff so nah an einem alten (und ähnlich gedreht) ersetzt ihn
ERSETZEN_GRAD = 10.0  # Grad: ... und höchstens so viel anders gedreht
MM_JE_GRAD = 2.0      # Kalibrierknopf: 1° Unterschied in der Schräglage zählt wie so viele mm Abstand
MAX_ABWEICHUNG = 60.0  # Kalibrierknopf: mm; weiter weg vom gezeigten Greifpunkt = falsches Werkzeug/Fehlbedienung


def lesen(path=CALIB):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def schreiben(daten, path=CALIB):
    """Nur den Abschnitt "greifen" ersetzen; der Rest von calib.json bleibt."""
    with LOCK:
        record = lesen(path)
        record["greifen"] = daten
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(record, f, indent=2)
        os.replace(tmp, path)


def passen(punkte):
    """[(u, v, x, y, z)] -> (H Pixel->mm, Ebene (a, b, c) mit z = a x + b y + c, Fehler je Punkt in mm).
    Fehler = Abstand des Punkts zu seiner eigenen Abbildung (x/y) bzw. Ebene (z), zusammen."""
    import cv2
    p = np.asarray(punkte, float)
    if len(p) < MIN_PUNKTE:
        return None, None, []
    H, _ = cv2.findHomography(p[:, :2], p[:, 2:4])  # kleinste Quadrate über alle Punkte
    if H is None or not np.isfinite(H).all():
        return None, None, []
    A = np.c_[p[:, 2:4], np.ones(len(p))]
    ebene = np.linalg.lstsq(A, p[:, 4], rcond=None)[0]
    xy = _abbilden(H, p[:, :2])
    fehler = np.hypot(np.hypot(*(xy - p[:, 2:4]).T), A @ ebene - p[:, 4])
    return H, ebene, [float(f) for f in fehler]


def _abbilden(H, pts):
    q = np.c_[np.asarray(pts, float), np.ones(len(pts))] @ H.T
    return q[:, :2] / q[:, 2:]


def radial(x, y):
    """Einheitsvektoren entlang der Armrichtung (vom Arm weg) und quer dazu (links positiv)."""
    r = math.hypot(x, y) or 1.0
    return np.array([x / r, y / r]), np.array([-y / r, x / r])


class Einmessung:
    def __init__(self, daten=None):
        daten = daten or {}
        self.punkte = [list(map(float, p)) for p in daten.get("punkte", [])]
        self.versatz = list(map(float, daten.get("versatz", [0.0, 0.0, HOEHE])))
        # alte Griffe ohne Winkel zählen als radial gelegt (0°)
        self.griffe = [list(map(float, g)) + [0.0] * (6 - len(g)) for g in daten.get("griffe", [])]
        self.sperrzonen = [[list(map(float, p)) for p in z] for z in daten.get("sperrzonen", [])]  # [[x, y, z], ...]
        self.hand = [list(map(float, p)) for p in daten.get("hand", [])]  # [[geschätzt x, y, z, wirklich x, y, z]] mm
        self.H, self.ebene, self.fehler = passen(self.punkte)

    @classmethod
    def laden(cls, path=CALIB):
        return cls(lesen(path).get("greifen"))

    @property
    def fertig(self):
        return self.H is not None

    def daten(self):
        return {"punkte": self.punkte, "griffe": self.griffe, "versatz": self.versatz, "sperrzonen": self.sperrzonen,
                "hand": self.hand}

    def hand_versatz(self):
        """Korrektur der geschätzten Handposition (Vorderkamera + LiDAR) aus der Hand-Einmessung:
        ([dx, dy, dz] mm, Streuung mm). Ohne Einmessung keine Korrektur."""
        if not self.hand:
            return [0.0, 0.0, 0.0], 0.0
        d = np.array([p[3:6] for p in self.hand]) - np.array([p[0:3] for p in self.hand])
        d = d[np.linalg.norm(d, axis=1) <= HAND_MAX_ABWEICHUNG]  # alte Ausreißer zählen nicht
        if not len(d):
            return [0.0, 0.0, 0.0], 0.0
        mittel = d.mean(0)
        if (n := float(np.linalg.norm(mittel))) > HAND_MAX_KORREKTUR:
            mittel *= HAND_MAX_KORREKTUR / n
        return [round(float(v), 1) for v in mittel], float(np.linalg.norm(d - d.mean(0), axis=1).max())

    def H_m(self):
        """Pixel -> Arm in Metern (für vision.to_table)."""
        return None if self.H is None else np.diag([0.001, 0.001, 1.0]) @ self.H

    def arm_mm(self, px):
        return tuple(float(v) for v in _abbilden(self.H, [px])[0])

    def tisch_z(self, x, y):
        a, b, c = self.ebene
        return float(a * x + b * y + c)

    def tiefster_tisch(self):
        return min(p[4] for p in self.punkte) if self.punkte else None

    def roh(self, x, y):
        """Greifpunkt auf dem Werkzeug ohne Versatz: (x, y, Tischhöhe) in mm."""
        return x, y, self.tisch_z(x, y)

    def ziel(self, x, y, winkel=None):
        """Greifpunkt (mm, Arm) -> Greifbefehl (x, y, z) mm mit Versatz quer/entlang zur Armrichtung + Höhe.
        winkel = Schräglage des Werkzeugs (winkel_grad), None = nur nach Ort."""
        return self.befehl(x, y, self.versatz_bei(x, y, winkel)[2], winkel)

    def versatz_bei(self, x, y, winkel=None):
        """[quer, entlang, hoehe] an der Stelle (x, y) bei Schräglage winkel: gewichtetes Mittel (1/Abstand²) der
        NACHBARN nächsten Kalibriergriffe, Abstand aus Ort und Winkel (MM_JE_GRAD); bei fast gleichem Ort und
        Winkel genau deren Wert; ohne Griffe der gespeicherte Mittelwert."""
        if not self.griffe:
            return list(self.versatz)
        g = np.array(self.griffe)
        d = np.hypot(g[:, 0] - x, g[:, 1] - y)
        if winkel is not None:
            d = np.hypot(d, MM_JE_GRAD * (g[:, 5] - winkel))
        nah = np.argsort(d)[:NACHBARN]
        if d[nah[0]] < GLEICHE_STELLE:
            return [float(v) for v in g[nah[0], 2:5]]
        w = 1 / d[nah] ** 2
        return [float(v) for v in (g[nah, 2:5] * w[:, None]).sum(0) / w.sum()]

    def griff_dazu(self, roh, gefuehrt, winkel=0.0):
        """Geführten Kalibriergriff speichern (ersetzt einen alten an fast derselben Stelle und Schräglage).
        -> (quer, entlang, hoehe)."""
        a = abweichung(roh, gefuehrt)
        self.griffe = [q for q in self.griffe
                       if math.dist(q[:2], roh[:2]) > ERSETZEN_MM or abs(q[5] - winkel) > ERSETZEN_GRAD]
        self.griffe.append([round(float(roh[0]), 1), round(float(roh[1]), 1), *(round(v, 1) for v in a),
                            round(float(winkel), 1)])
        self.versatz = [round(float(v), 1) for v in np.array(self.griffe)[:, 2:5].mean(0)]
        return a

    def befehl(self, x, y, hoehe, winkel=None):
        """Greifermitte soll bei (x, y) in hoehe mm über dem Tisch stehen -> Armbefehl (Versatz quer/entlang)."""
        entlang, quer = radial(x, y)
        dq, de, _ = self.versatz_bei(x, y, winkel)
        gx, gy = np.array([x, y]) + de * entlang + dq * quer
        return float(gx), float(gy), self.tisch_z(x, y) + hoehe



def abweichung(roh, gefuehrt):
    """Ein geführter Griff relativ zu Clankis Greifpunkt: (quer, entlang, Höhe über Tisch) in mm."""
    (x, y, z), g = roh, gefuehrt
    entlang, quer = radial(x, y)
    d = np.array(g[:2]) - (x, y)
    return float(d @ quer), float(d @ entlang), float(g[2] - z)


MARKE_DUNKLER = 80    # Kalibrierknopf: so viel dunkler als der Tisch drumherum zählt als aufgemalter Punkt
MARKE_FLAECHE = (20, 2000)  # Kalibrierknopf: px² eines Punkts im Bild (Werkzeuge sind größer)
MAX_KANDIDATEN = 8    # mehr Kandidaten machen die Zuordnung langsam (Permutationen)
MAX_VERSCHIEBUNG = 200  # px: so weit darf die Kamera seit der letzten Einmessung verrutscht sein


def marken_finden(frame):
    """Aufgemalte schwarze Punkte auf dem hellen Tisch -> [(u, v)] Bildmitten, kompakteste zuerst."""
    import cv2
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
    bg = cv2.resize(cv2.medianBlur(small, 21), gray.shape[::-1])  # Tischhelligkeit je Stelle
    dark = ((cv2.subtract(bg, gray) > MARKE_DUNKLER) & (bg > 150)).astype(np.uint8)
    n, _, stats, centers = cv2.connectedComponentsWithStats(dark)
    found = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if MARKE_FLAECHE[0] <= area <= MARKE_FLAECHE[1] and max(w, h) <= 2.5 * min(w, h):
            found.append((area / (w * h), tuple(float(c) for c in centers[i])))
    return [c for _, c in sorted(found, reverse=True)[:MAX_KANDIDATEN]]


def zuordnen(punkte, kandidaten):
    """Gespeicherte Einmesspunkte [u, v, x, y, z] den im Bild gefundenen Punkten zuordnen (Kamera verrutscht).
    Jede Zuordnung muss mit einer Homographie aufgehen (Restfehler ≤ GUT_MM); unter denen gewinnt die mit der
    kleinsten Verschiebung gegenüber den alten Bildpunkten - sonst passt ein symmetrisches Muster (4 Ecken + Mitte)
    auch um 180° gedreht. -> neue Punktliste oder None."""
    from itertools import permutations
    n = len(punkte)
    if n < MIN_PUNKTE or len(kandidaten) < n:
        return None
    alt = np.array([p[:2] for p in punkte])
    best = None
    for wahl in permutations(range(len(kandidaten)), n):
        neu = np.array([kandidaten[i] for i in wahl])
        weg = float(np.hypot(*(neu - alt).T).max())
        if weg > MAX_VERSCHIEBUNG or (best and weg >= best[0]):
            continue
        versuch = [[*neu[k], *punkte[k][2:]] for k in range(n)]
        H, _, fehler = passen(versuch)
        if H is not None and max(fehler) <= GUT_MM:
            best = (weg, versuch)
    return best[1] if best else None


ABLAGE_RAND = 100.0    # Kalibrierknopf: mm Abstand zum Rand des eingemessenen Bereichs (~ halbe Werkzeuglänge; 40 legte die Ratsche über die Kante)
ABLAGE_REICHWEITE = (150.0, 380.0)  # Kalibrierknopf: mm von der Arm-Basis
ABLAGE_ABSTAND = 80.0  # Kalibrierknopf: mm zu anderen Werkzeugen


def ablageplatz(punkte, belegt, rng, zonen=()):
    """Zufällige freie Stelle (x, y) mm zum Ablegen: im eingemessenen Bereich (konvexe Hülle der Punkte, ABLAGE_RAND
    eingerückt), in Reichweite, weit genug von belegt [(x, y)] und außerhalb der Sperrzonen. -> (x, y) oder None."""
    import cv2
    hull = cv2.convexHull(np.float32([p[2:4] for p in punkte]))
    xy = np.array([p[2:4] for p in punkte])
    lo, hi = xy.min(0), xy.max(0)
    for _ in range(500):
        x, y = rng.uniform(lo[0], hi[0]), rng.uniform(lo[1], hi[1])
        if (cv2.pointPolygonTest(hull, (float(x), float(y)), True) >= ABLAGE_RAND
                and ABLAGE_REICHWEITE[0] <= math.hypot(x, y) <= ABLAGE_REICHWEITE[1]
                and all(math.dist((x, y), b) >= ABLAGE_ABSTAND for b in belegt)
                and gesperrt(zonen, (x, y, -1e6)) is None):
            return float(x), float(y)
    return None


STOSS_HOEHE = 2.0      # Kalibrierknopf: mm über dem Tisch drückt der geschlossene Greifer gegen das Werkzeug (8 war zu hoch, 06.12.)
STOSS_VOM_ENDE = 20.0  # Kalibrierknopf: mm vor dem Werkzeugende ansetzen (am Ende rutscht er ab)
STOSS_ANLAUF = 25.0    # Kalibrierknopf: mm neben dem Werkzeug absenken, dann von dort schieben
STOSS_MAX = 40.0       # Kalibrierknopf: mm Schubweg je Stoß
STOSS_ZIEL = MAX_SCHRAEG - 10.0  # so schräg darf es nach dem Stoß noch sein (10° Reserve unter der Greifgrenze)


def stoss_plan(greifpunkt, achse, enden):
    """Werkzeug um den Greifpunkt Richtung Armrichtung drehen: am weiter entfernten Ende seitlich schieben.
    greifpunkt (x, y) mm, achse rad (ohne Richtung), enden = Abstände der beiden Werkzeugenden vom Greifpunkt
    entlang der Achse (negativ/positiv). -> (start (x, y), ende (x, y), drehung_grad) oder None, wenn nicht nötig."""
    g = np.array(greifpunkt, float)
    fehler = math.remainder(achse - math.atan2(g[1], g[0]), math.pi)  # Abweichung von der Armrichtung, ±90°
    if abs(math.degrees(fehler)) <= MAX_SCHRAEG:
        return None
    drehung = -(fehler - math.copysign(math.radians(STOSS_ZIEL), fehler))  # nur so weit wie nötig
    t = max(enden, key=abs)  # weiter entferntes Ende: größte Wirkung je mm Schub
    u = np.array([math.cos(achse), math.sin(achse)]) * math.copysign(1, t)
    d = abs(t) - STOSS_VOM_ENDE
    if d <= 0:
        return None
    n = np.array([-u[1], u[0]]) * math.copysign(1, drehung)  # Bewegungsrichtung der Ansatzstelle
    ansatz = g + d * u
    weg = min(abs(d * drehung), STOSS_MAX)
    start, ende = ansatz - STOSS_ANLAUF * n, ansatz + weg * n
    return tuple(map(float, start)), tuple(map(float, ende)), math.degrees(drehung)


def sperrzone(punkte):
    """Angefahrene Randpunkte [[x, y, z], ...] (mm) -> (konvexe Hülle in x/y, Oberkante z). Die Zone reicht vom Tisch
    bis zur Oberkante; darüber (mit SPERR_ABSTAND) darf der Arm hinweg."""
    import cv2
    p = np.float32(punkte)
    return cv2.convexHull(np.ascontiguousarray(p[:, :2])), float(p[:, 2].max())


def gesperrt(zonen, ziel, start=None):
    """Berührt der Greifer auf dem Weg start -> ziel (gerade Strecke; ohne start nur das Ziel) eine Sperrzone samt
    SPERR_ABSTAND? zonen = [sperrzone(...)]. -> Index der Zone oder None."""
    import cv2
    b = np.array(ziel, float)

    def drin(p, hull, oben):
        return p[2] < oben + SPERR_ABSTAND and cv2.pointPolygonTest(hull, (float(p[0]), float(p[1])), True) > -SPERR_ABSTAND

    for k, (hull, oben) in enumerate(zonen):
        a = np.array(start, float) if start is not None else b
        if drin(a, hull, oben):
            a = b  # steht schon drin (z. B. nach dem Anlernen): heraus darf er, nur das Ziel zählt
        n = max(1, int(np.linalg.norm(b - a) / SPERR_SCHRITT))
        if any(drin(a + s * (b - a), hull, oben) for s in np.linspace(0, 1, n + 1)):
            return k
    return None


def drehen(daten, grad):
    """Gespeicherte Einmessung in ein um grad gedrehtes Arm-Koordinatensystem umrechnen (Basis-Nullpunkt per T:110
    verschoben): alle Arm-x/y um -grad drehen. Bildpunkte, Höhen, Versatz quer/entlang und Winkel zur Armrichtung
    bleiben. -> neue Daten."""
    a = math.radians(-grad)
    rot = lambda x, y: [round(x * math.cos(a) - y * math.sin(a), 2), round(x * math.sin(a) + y * math.cos(a), 2)]
    d = json.loads(json.dumps(daten))
    d["punkte"] = [[u, v, *rot(x, y), z] for u, v, x, y, z in d.get("punkte", [])]
    d["griffe"] = [[*rot(g[0], g[1]), *g[2:]] for g in d.get("griffe", [])]
    d["sperrzonen"] = [[[*rot(x, y), z] for x, y, z in zone] for zone in d.get("sperrzonen", [])]
    d["hand"] = [[*rot(h[0], h[1]), h[2], *rot(h[3], h[4]), h[5]] for h in d.get("hand", [])]
    return d


def winkel_grad(x, y, achse):
    """Schräglage mit Vorzeichen: Werkzeugachse gegen Armrichtung am Greifpunkt, -90..90° (links positiv)."""
    return math.degrees(math.remainder(achse - math.atan2(y, x), math.pi))


def schraeg_deg(x, y, achse):
    """Winkel zwischen Werkzeugachse (rad, Arm-System, ohne Richtung) und Armrichtung am Greifpunkt, 0..90°."""
    return abs(math.degrees(math.remainder(achse - math.atan2(y, x), math.pi)))


def selftest():
    import tempfile
    # Kamera senkrecht über dem Tisch, gespiegelt: 1 px = 0,5 mm, Tisch leicht schräg (z = -90 + 0,01 x)
    def kamera(x, y):
        return 640 - (y / 0.5), 360 + (x - 200) / 0.5
    soll = [(60, -180), (360, -180), (360, 180), (60, 180), (200, 0), (300, 60)]
    punkte = [[*kamera(x, y), x, y, -90 + 0.01 * x] for x, y in soll]
    e = Einmessung({"punkte": punkte})
    assert e.fertig and max(e.fehler) < 0.01, e.fehler
    x, y = e.arm_mm(kamera(250, 40))
    assert abs(x - 250) < 0.01 and abs(y - 40) < 0.01, (x, y)
    assert abs(e.tisch_z(300, 0) - -87) < 0.01
    # Ausreißer wird sichtbar
    schief = [list(p) for p in punkte]
    schief[4][2] += 20
    assert max(Einmessung({"punkte": schief}).fehler) > GUT_MM
    # Versatz: geführt 10 mm vom Arm weg und 5 mm links (bei Punkt auf der x-Achse), 12 mm über dem Tisch
    griffe = [((x, 0.0, e.tisch_z(x, 0)), (x + 10, 5.0, e.tisch_z(x, 0) + 12)) for x in (200, 250, 300)]
    for roh, g in griffe:
        e.griff_dazu(roh, g)
    v = e.versatz
    assert v == [5.0, 10.0, 12.0] and len(e.griffe) == 3, (v, e.griffe)
    assert abweichung(*griffe[0]) == (5.0, 10.0, 12.0)
    # ortsabhängig: an der Stelle eines Griffs genau dessen Wert, dazwischen gewichtet
    lokal = Einmessung(e.daten())
    lokal.griffe = [[200, 0, 0, 0, 10, 0], [300, 0, 10, 20, 10, 0]]
    assert lokal.versatz_bei(301, 0) == [10, 20, 10] and lokal.versatz_bei(200, 2) == [0, 0, 10]
    mitte = lokal.versatz_bei(250, 0)
    assert abs(mitte[0] - 5) < 1e-9 and abs(mitte[1] - 10) < 1e-9, mitte
    lokal.griff_dazu((302, 1, -90), (310, 1, -80))  # fast dieselbe Stelle und Lage: ersetzt den Griff bei 300
    assert len(lokal.griffe) == 2 and lokal.griffe[-1][:2] == [302, 1]
    # Schräglage: an derselben Stelle zwei Lagen (-20°/+20°) mit verschiedenem Versatz
    lage = Einmessung({"griffe": [[250, 0, -6, 0, 5, -20], [250, 0, 6, 0, 5, 20], [100, 100, 0, 0, 0]]})
    assert lage.griffe[2][5] == 0.0  # alter Griff ohne Winkel
    assert lage.versatz_bei(250, 0, 20)[0] == 6 and lage.versatz_bei(250, 0, -20)[0] == -6
    assert abs(lage.versatz_bei(250, 0, 0)[0]) < 1e-9  # genau dazwischen
    lage.griff_dazu((250, 0, -90), (250, 4, -85), winkel=21)  # ersetzt nur den +20°-Griff
    assert sorted(round(g[5]) for g in lage.griffe) == [-20, 0, 21]
    assert abs(winkel_grad(200, 0, math.radians(30)) - 30) < 1e-9 and abs(winkel_grad(0, 200, 0.0) - -90) < 1e-9
    # auf der y-Achse (Arm zeigt nach links): entlang = +y, quer (links davon) = -x
    gx, gy, gz = e.ziel(0, 200)
    assert abs(gx - -5) < 1e-6 and abs(gy - 210) < 1e-6 and abs(gz - (-90 + 12)) < 1e-6, (gx, gy, gz)
    assert schraeg_deg(200, 0, 0.0) == 0 and abs(schraeg_deg(200, 0, math.pi) - 0) < 1e-9
    assert abs(schraeg_deg(0, 200, 0.0) - 90) < 1e-9 and abs(schraeg_deg(200, 200, 0.0) - 45) < 1e-9
    assert not Einmessung({"punkte": punkte[:3]}).fertig
    # Kamera verrutscht um (15, -10) px; vier Ecken + Mitte sind symmetrisch, dazu zwei Störkandidaten
    rahmen = [(60, -180), (360, -180), (360, 180), (60, 180), (210, 0)]
    alt = [[*kamera(x, y), x, y, -90.0] for x, y in rahmen]
    kandidaten = [(pu + 15, pv - 10) for pu, pv, *_ in alt][::-1] + [(900, 100), (300, 500)]
    neu = zuordnen(alt, kandidaten)
    assert neu and all(abs(n[0] - a[0] - 15) < 1e-6 and abs(n[1] - a[1] + 10) < 1e-6 for n, a in zip(neu, alt)), neu
    assert zuordnen(alt, kandidaten[:3]) is None
    import random
    rng = random.Random(1)
    belegt = [(160.0, 60.0)]
    for _ in range(20):
        x, y = ablageplatz(alt, belegt, rng)
        assert 60 + ABLAGE_RAND <= x <= 360 - ABLAGE_RAND and abs(y) <= 180 - ABLAGE_RAND, (x, y)
        assert 150 <= math.hypot(x, y) <= 380 and math.dist((x, y), belegt[0]) >= ABLAGE_ABSTAND
    assert ablageplatz(alt, [(x, y) for x in range(0, 400, 20) for y in range(-200, 200, 20)], rng) is None
    # Stoß: Werkzeug bei (250, 0) quer (90°) zur Armrichtung, Enden 60/-100 mm -> am -100-Ende ansetzen
    assert stoss_plan((250, 0), math.radians(10), (-80, 80)) is None  # fast radial: nichts tun
    start, ende, drehung = stoss_plan((250, 0), math.radians(90), (60, -100))
    assert abs(abs(drehung) - (90 - STOSS_ZIEL)) < 1e-6
    assert abs(start[0] - 250) > 0 and abs(ende[1] - -80) < 1e-6, (start, ende)  # Ansatz 80 mm vom Greifpunkt auf der Achse
    assert abs(math.dist(start, ende) - (STOSS_ANLAUF + min(80 * math.radians(abs(drehung)), STOSS_MAX))) < 1e-6
    # Drehrichtung: Ansatzstelle bewegt sich so, dass die Achse zur Armrichtung (x) hin dreht
    winkel_vorher = math.atan2(-80, 0)
    nach = (ende[0] - 250, ende[1])
    assert abs(math.remainder(math.atan2(nach[1], nach[0]), math.pi)) < abs(math.remainder(winkel_vorher, math.pi))
    # Sperrzone: Klotz 40 x 40 mm bei (300, 100), 60 mm hoch (Tisch bei -90)
    klotz = [sperrzone([[280, 80, -30], [320, 80, -30], [320, 120, -30], [280, 120, -35]])]
    assert gesperrt(klotz, (300, 100, -80)) == 0                      # mitten drin
    assert gesperrt(klotz, (300, 130, -80)) == 0                      # 10 mm daneben: im Abstand
    assert gesperrt(klotz, (300, 140, -80)) is None                   # 20 mm daneben: frei
    assert gesperrt(klotz, (300, 100, 0)) is None                     # weit darüber
    assert gesperrt(klotz, (400, 100, -80), start=(200, 100, -80)) == 0  # Strecke quer hindurch
    assert gesperrt(klotz, (400, 100, 0), start=(200, 100, 0)) is None   # darüber hinweg
    assert gesperrt(klotz, (200, -100, 10), start=(300, 100, -60)) is None  # steht drin: heraus erlaubt
    assert gesperrt(klotz, (310, 100, -70), start=(300, 100, -60)) == 0     # ... aber nicht zu einem Ziel drin
    # Basis-Nullpunkt gedreht: Punkte drehen mit, Abbildung Pixel -> Arm dreht sich genauso
    vorher = Einmessung({"punkte": punkte, "griffe": [[250, 0, 3, 4, 5, 10]], "sperrzonen": [[[300, 0, 0]]] * 1,
                         "hand": [[-300, 0, 100, -310, 5, 90]]})
    nachher = Einmessung(drehen(vorher.daten(), 90))
    bild_u, bild_v = punkte[4][:2]
    x0, y0 = vorher.arm_mm((bild_u, bild_v))
    x1, y1 = nachher.arm_mm((bild_u, bild_v))
    assert abs(x1 - y0) < 0.1 and abs(y1 + x0) < 0.1, ((x0, y0), (x1, y1))  # um -90° gedreht
    assert nachher.griffe[0][:2] == [0.0, -250.0] and nachher.griffe[0][2:] == [3, 4, 5, 10]
    assert nachher.sperrzonen[0][0] == [0.0, -300.0, 0] and nachher.hand[0][:2] == [0.0, 300.0]
    assert max(nachher.fehler) < 0.01
    hand = Einmessung({"hand": [[300, 0, 100, 320, 10, 90], [350, 50, 120, 372, 58, 112]]})
    hv, st = hand.hand_versatz()
    assert hv == [21.0, 9.0, -9.0] and st < 2, (hv, st)
    assert Einmessung().hand_versatz() == ([0.0, 0.0, 0.0], 0.0)
    unsinn = Einmessung({"hand": [[-1842, 2279, -254, -140, 356, 333], [300, 0, 100, 320, 10, 90]]})
    assert unsinn.hand_versatz()[0] == [20.0, 10.0, -10.0]  # 2-m-Ausreißer zählt nicht
    import cv2
    bild = np.full((720, 1280, 3), 225, np.uint8)
    for pu, pv in [(400, 100), (900, 620), (640, 360)]:
        cv2.circle(bild, (pu, pv), 7, (20, 20, 20), -1)
    cv2.rectangle(bild, (100, 300), (300, 340), (20, 20, 20), -1)  # Werkzeug: zu groß
    gefunden = sorted((round(pu), round(pv)) for pu, pv in marken_finden(bild))
    assert gefunden == [(400, 100), (640, 360), (900, 620)], gefunden
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "calib.json")
        with open(path, "w") as f:
            json.dump({"andere": 1}, f)
        schreiben(e.daten(), path)
        assert lesen(path)["andere"] == 1 and Einmessung.laden(path).versatz == v
    print("ok")


if __name__ == "__main__":
    selftest()
