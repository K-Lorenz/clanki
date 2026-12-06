"""Greifen am Tisch: Tischkamera-Pixel -> Arm-mm, Greifziel mit Versatz, Schräglage.

Eingemessen wird von Hand (Seite /greifen):
  1. Punkte: Marke auf den Tisch, im Bild anklicken, Arm locker, Greifermitte (zwischen den Backen) auf die
     Marke führen, übernehmen. 5–6 Punkte über den Tisch verteilt -> Homographie (Pixel -> x/y) + Tischebene (z).
  2. Griffe: Clanki zeigt seinen Greifpunkt, man führt den Greifer so hin, wie er greifen soll, „Greifen“.
     3 Griffe -> Versatz quer / entlang der Armrichtung und Greifhöhe über dem Tisch (Mittelwert).

Gespeichert unter "greifen" in calib.json:
  {"punkte": [[u, v, x, y, z], ...], "versatz": [quer, entlang, hoehe]}  (Pixel, mm)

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
MAX_OEFFNUNG = 60.0   # Kalibrierknopf: mm Öffnungsweite des Greifers
HOEHE = 10.0          # Kalibrierknopf: mm Greifhöhe über dem Tisch, bis Griffe eingelernt sind
ANZAHL_GRIFFE = 3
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
        self.H, self.ebene, self.fehler = passen(self.punkte)

    @classmethod
    def laden(cls, path=CALIB):
        return cls(lesen(path).get("greifen"))

    @property
    def fertig(self):
        return self.H is not None

    def daten(self):
        return {"punkte": self.punkte, "versatz": self.versatz}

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

    def ziel(self, x, y):
        """Greifpunkt (mm, Arm) -> Greifbefehl (x, y, z) mm mit Versatz quer/entlang zur Armrichtung + Höhe."""
        entlang, quer = radial(x, y)
        dq, de, h = self.versatz
        gx, gy = np.array([x, y]) + de * entlang + dq * quer
        return float(gx), float(gy), self.tisch_z(x, y) + h

    def versatz_aus(self, griffe):
        """[(roh (x, y, z), geführt (x, y, z))] -> ([quer, entlang, hoehe], Streuung mm). Je Griff die Abweichung
        im Arm-Richtungssystem des Greifpunkts, dann Mittelwert."""
        w = np.array([abweichung(roh, g) for roh, g in griffe])
        mittel = w.mean(0)
        streuung = float(np.hypot(*(w[:, :2] - mittel[:2]).T).max()) if len(w) > 1 else 0.0
        return [round(float(v), 1) for v in mittel], streuung


def abweichung(roh, gefuehrt):
    """Ein geführter Griff relativ zu Clankis Greifpunkt: (quer, entlang, Höhe über Tisch) in mm."""
    (x, y, z), g = roh, gefuehrt
    entlang, quer = radial(x, y)
    d = np.array(g[:2]) - (x, y)
    return float(d @ quer), float(d @ entlang), float(g[2] - z)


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
    v, streuung = e.versatz_aus(griffe)
    assert v == [5.0, 10.0, 12.0] and streuung < 0.01, (v, streuung)
    assert abweichung(*griffe[0]) == (5.0, 10.0, 12.0)
    e.versatz = v
    # auf der y-Achse (Arm zeigt nach links): entlang = +y, quer (links davon) = -x
    gx, gy, gz = e.ziel(0, 200)
    assert abs(gx - -5) < 1e-6 and abs(gy - 210) < 1e-6 and abs(gz - (-90 + 12)) < 1e-6, (gx, gy, gz)
    assert schraeg_deg(200, 0, 0.0) == 0 and abs(schraeg_deg(200, 0, math.pi) - 0) < 1e-9
    assert abs(schraeg_deg(0, 200, 0.0) - 90) < 1e-9 and abs(schraeg_deg(200, 200, 0.0) - 45) < 1e-9
    assert not Einmessung({"punkte": punkte[:3]}).fertig
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "calib.json")
        with open(path, "w") as f:
            json.dump({"andere": 1}, f)
        schreiben(e.daten(), path)
        assert lesen(path)["andere"] == 1 and Einmessung.laden(path).versatz == v
    print("ok")


if __name__ == "__main__":
    selftest()
