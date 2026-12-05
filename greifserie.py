"""Greif-Serie am echten Arm: trifft der Greifer an der Ratsche immer dieselbe Stelle, egal wo sie liegt?

Ablauf je Runde: Tischbild -> Ratsche erkennen -> greifen -> an einer zufälligen Stelle P ablegen -> Ruhepose
-> neues Tischbild. Die gegriffene Stelle liegt danach bei P: wo P auf der neu erkannten Ratsche liegt, ist die
Stelle, die der Greifer getroffen hat. Gemessen im Ratschen-System (mm ab dem Kopfende entlang der Längsachse,
quer dazu), unabhängig von Lage und Kalibrierung der Kamera. Die Ratsche wandert so von selbst über den Tisch.

Läuft ohne den Clanki-Dienst (Arm + Kamera gehören sonst ihm):
  systemctl --user stop clanki; .venv/bin/python greifserie.py 15; systemctl --user start clanki
  uv run greifserie.py test   # Selbsttest der Geometrie, ohne Hardware
Ergebnis: grasplog/serie-<zeit>/ (Bilder je Runde + runden.jsonl) und Auswertung auf der Konsole."""
import json
import math
import os
import random
import sys
import time

import numpy as np

TOOL = "ratchet"
PLACE_X = (180.0, 310.0)  # mm: Ablagestellen (Kalibrierknopf), im eingemessenen Bereich der Platte
PLACE_Y = (-100.0, 100.0)
GATE_MM = 8.0             # Quality Gate: jede getroffene Stelle höchstens so weit vom Mittel aller Treffer
HEAD_SHARE = 0.25         # Anteil der Länge an jedem Ende, aus dem die Breite verglichen wird (Kopf ist breiter)


def ratchet_frame(pts_mm):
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


def local(frame, q):
    """Punkt q (mm, Arm-System) -> (entlang ab Kopfende, quer) in mm im Ratschen-System."""
    head, u, n = frame
    d = np.asarray(q, float) - head
    return float(d @ u), float(d @ n)


def summary(rows):
    """Auswertung: Streuung der getroffenen Stellen im Ratschen-System + Gate."""
    hits = np.array([r["treffer"] for r in rows if r.get("treffer")])
    aims = np.array([r["ziel"] for r in rows if r.get("ziel")])
    out = {"runden": len(rows), "gehalten": sum(bool(r.get("gehalten")) for r in rows), "gemessen": len(hits)}
    if len(aims):
        out["ziel_mittel"] = aims.mean(0).round(1).tolist()
        out["ziel_streuung"] = aims.std(0).round(1).tolist()
    if len(hits):
        m = hits.mean(0)
        dev = np.hypot(*(hits - m).T)
        out.update(treffer_mittel=m.round(1).tolist(), treffer_streuung=hits.std(0).round(1).tolist(),
                   treffer_max_abw=round(float(dev.max()), 1), gate_mm=GATE_MM,
                   gate=bool(dev.max() <= GATE_MM and out["gehalten"] == out["runden"]))
    return out


def run(rounds, radial=0.0):
    import cv2
    import base
    import roarm
    import vision
    import real_robot as rr
    from lidar import Lidar
    rr.load_table_height()
    lid = Lidar()
    arm = roarm.find_port(exclude=[lid.port] + ([base.find_port()] if base.find_port() else []))
    if not arm:
        sys.exit("Kein RoArm gefunden")
    v = vision.Vision(("table",))
    grab = vision.open_source(["--cam", rr.TABLE_CAM])
    out = os.path.join(rr.GRASPLOG, "serie-" + time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out)
    print(f"Serie nach {out}, GRIP_SIDE {rr.GRIP_SIDE[0]} mm, Versatz {rr.PICK_OFFSET} mm, "
          f"Greifhöhe {roarm.Z_GRAB:.0f} mm, radial {radial:+.0f} mm", flush=True)

    def detect(tag):
        arm.rest()
        time.sleep(1.0)
        for _ in range(3):  # ein paar Bilder verwerfen: der Lese-Thread hält sonst eins aus der Fahrt
            frame = grab()
        frame = frame.copy()
        cv2.imwrite(f"{out}/{tag}.jpg", frame)
        v.arm_xy = None
        dets = [d for d in v.detect(frame) if d["name"] == TOOL]
        if not dets:
            return frame, None, None
        d = max(dets, key=lambda d: d["conf"])
        mm = cv2.perspectiveTransform(np.float32(d["poly"]).reshape(-1, 1, 2), v.H).reshape(-1, 2) * 1000
        return frame, d, ratchet_frame(mm)

    rows, place = [], None
    frame, d, rf = detect("r00-vorher")
    for k in range(1, rounds + 1):
        row = {"runde": k}
        if d is None:
            print(f"Runde {k}: Ratsche nicht erkannt, Serie endet", flush=True)
            break
        g = np.array(vision.to_table(v.H, d["center"])) * 1000
        row.update(ziel=local(rf, g), ziel_arm_mm=g.round(1).tolist(), conf=round(float(d["conf"]), 3),
                   gelernt_sim=None if d.get("grasp_sim") is None else round(float(d["grasp_sim"]), 3), problem=vision.grasp_check(v.H, d["poly"], d["center"], d["angle"]),
                   laenge_mm=round(float(np.ptp([local(rf, p)[0] for p in cv2.perspectiveTransform(
                       np.float32(d["poly"]).reshape(-1, 1, 2), v.H).reshape(-1, 2) * 1000])), 1))
        bottom = {}

        def at_bottom():
            bottom["img"] = grab().copy()
        u = g / np.linalg.norm(g)
        cx, cy = rr.pick_mm(*((g + radial * u) / 1000))  # radial: Versuchsweise näher zum Arm (-) / weiter weg (+)
        held = arm.pick(cx, cy, at_bottom=at_bottom)
        fb = arm.last_fb or {}
        row.update(gehalten=held, greifer_t=fb.get("t"), greifer_last=fb.get("torH"))
        if "img" in bottom:
            cv2.imwrite(f"{out}/r{k:02d}-unten.jpg", bottom["img"])
            c = vision.gripper_center(frame, bottom["img"], v.H, g / 1000)
            if c is not None:  # zweite, unabhängige Messung: Greifer im Bild unten (vor dem Zugreifen)
                row["unten_kamera"] = local(rf, np.array(c) * 1000)
        if held:
            place = (random.uniform(*PLACE_X), random.uniform(*PLACE_Y))
            q = np.array(place) * (1 + radial / math.hypot(*place))  # gleicher Ausgleich wie beim Greifen
            px, py = rr.pick_mm(q[0] / 1000, q[1] / 1000)
            arm.place(px, py)
            row["abgelegt_mm"] = [round(place[0], 1), round(place[1], 1)]
        frame, d, rf = detect(f"r{k:02d}-nachher")
        if held and rf is not None:
            row["treffer"] = local(rf, place)  # die gegriffene Stelle liegt jetzt bei P
        rows.append(row)
        print(json.dumps(row), flush=True)
        with open(f"{out}/runden.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
    arm.grip(False)
    arm.rest()
    s = summary(rows)
    json.dump(s, open(f"{out}/ergebnis.json", "w"), indent=1)
    print(json.dumps(s, indent=1))


HE_X = (170.0, 220.0, 270.0, 320.0)  # mm: Raster zum Einmessen per Ratsche (Greifpunkt, Arm-System)
HE_Y = (-90.0, -30.0, 30.0, 90.0)
HE_MAX_MM = 5.0                      # schlechter im Mittel: nicht speichern
HE_OUTLIER_MM = 20.0                 # Punkt weicht so weit vom Zwischenstand ab: verrutscht, nicht verwenden


def handeye(save=True):
    """Kamera -> Greifpunkt einmessen mit der Ratsche: einmal greifen, dann an jedem Rasterpunkt ablegen, aus der
    Ruhepose den angelernten Griffpunkt im Bild suchen und am selben Befehl wieder aufnehmen (dort hat er sie
    gerade losgelassen, der Griff sitzt). Paare Bildpunkt <-> Greifpunkt -> neue Homographie für calib.json.
    Misst also genau das, was beim Greifen zählt: wo die Backen auf Greifhöhe schließen."""
    import cv2
    import base
    import roarm
    import vision
    import real_robot as rr
    from lidar import Lidar
    rr.load_table_height()
    lid = Lidar()
    arm = roarm.find_port(exclude=[lid.port] + ([base.find_port()] if base.find_port() else []))
    v = vision.Vision(("table",))
    grab = vision.open_source(["--cam", rr.TABLE_CAM])
    out = os.path.join(rr.GRASPLOG, "einmessen-" + time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out)
    print(f"Einmessen nach {out}, Greifhöhe {roarm.Z_GRAB:.0f} mm", flush=True)

    def look(tag):
        arm.rest()
        time.sleep(1.0)
        for _ in range(3):
            frame = grab()
        frame = frame.copy()
        cv2.imwrite(f"{out}/{tag}.jpg", frame)
        v.arm_xy = None
        dets = [d for d in v.detect(frame) if d["name"] == TOOL]
        return max(dets, key=lambda d: d["conf"])["center"] if dets else None

    pix, pts, rows = [], [], []

    def fitted():  # Zwischenstand der neuen Einmessung, sobald genug Punkte da sind
        return vision.fit_table(pix, [(x / 1000, y / 1000) for x, y in pts])[0] if len(pix) >= 4 else None

    def regrasp(tag):
        """Ratsche dort greifen, wo die Kamera sie sieht: mit dem Zwischenstand, sonst alte Einmessung radial
        durchprobieren (sie lag 40-55 mm zu weit draußen)."""
        Hn = fitted()
        for r in ((0, 0) if Hn is not None else (-45, -35, -55, -25, -45, -35)):
            g = look(tag)
            if g is None:
                return False
            t = np.array(vision.to_table(Hn if Hn is not None else v.H, g)) * 1000
            t = t + r * t / np.linalg.norm(t)
            ok = arm.pick(*rr.pick_mm(*(t / 1000)))
            print(f"Greifen ({'Zwischenstand' if Hn is not None else f'alt, radial {r:+d} mm'}): "
                  f"{'gehalten' if ok else 'daneben'}", flush=True)
            if ok:
                return True
        return False

    # Raster abfahren (Schlangenlinie, kurze Wege). Vor jedem Ablegen prüfen, ob sie noch im Greifer ist (sie
    # rutscht manchmal nach dem Anheben raus), sonst per Kamera neu greifen
    if not regrasp("start"):
        arm.grip(False)
        arm.rest()
        sys.exit("Ratsche nicht zu greifen, Einmessen abgebrochen")
    grid = [(x, y) for i, x in enumerate(HE_X) for y in (HE_Y if i % 2 == 0 else HE_Y[::-1])]
    held = True
    for k, t in enumerate(grid, 1):
        if not arm.holding() and not regrasp(f"p{k:02d}-neu"):
            print("Ratsche nicht wieder zu greifen, Raster endet hier", flush=True)
            held = False
            break
        c = rr.pick_mm(t[0] / 1000, t[1] / 1000)
        arm.place(*c)
        g = look(f"p{k:02d}")
        row = {"punkt": k, "greifpunkt_mm": t, "befehl_mm": [round(c[0], 1), round(c[1], 1)],
               "bild_px": None if g is None else [round(float(g[0]), 1), round(float(g[1]), 1)]}
        if g is not None:
            old = np.array(vision.to_table(v.H, g)) * 1000
            row["alt_abw_mm"] = (old - t).round(1).tolist()  # wohin die alte Einmessung gegriffen hätte
            Hn = fitted()
            if Hn is not None:
                row["zwischen_abw_mm"] = round(float(np.hypot(*(np.array(vision.to_table(Hn, g)) * 1000 - t))), 1)
            if row.get("zwischen_abw_mm", 0) <= HE_OUTLIER_MM:
                pix.append(g)
                pts.append(t)
            else:  # passt nicht zum Rest: vermutlich unterwegs verrutscht
                row["ausreisser"] = True
        held = arm.pick(*c) or arm.pick(*c)
        row["wieder_gegriffen"] = held
        print(json.dumps(row), flush=True)
        rows.append(row)
        with open(f"{out}/punkte.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
    if held and arm.holding():  # zum Schluss in die Mitte legen, für die nächste Serie
        arm.place(*rr.pick_mm(0.24, 0.0))
    arm.grip(False)
    arm.rest()

    # 3. Ausgleich
    if len(pix) < 6:
        sys.exit(f"Nur {len(pix)} Punkte, zu wenig")
    H, err = vision.fit_table(pix, [(x / 1000, y / 1000) for x, y in pts])
    res = {"punkte": len(pix), "abw_mittel_mm": round(float(np.mean(err)), 1), "abw_max_mm": round(float(np.max(err)), 1),
           "alt_abw_mittel_mm": round(float(np.mean([math.hypot(*r["alt_abw_mm"]) for r in rows if "alt_abw_mm" in r])), 1)}
    print(json.dumps(res), flush=True)
    json.dump(res, open(f"{out}/ergebnis.json", "w"), indent=1)
    if save and H is not None and res["abw_mittel_mm"] <= HE_MAX_MM:
        c = json.load(open(vision.CALIB))
        json.dump(c, open(f"{out}/calib-vorher.json", "w"), indent=1)
        c.update(H=H.tolist(), handeye=time.strftime("%Y-%m-%d %H:%M"))
        json.dump(c, open(vision.CALIB, "w"), indent=1)
        print("Gespeichert in calib.json (alte Fassung im Einmess-Ordner)", flush=True)
    else:
        print("Nicht gespeichert", flush=True)


PROBE_STEP = 2.0   # mm je Schritt beim Ertasten der Tischfläche
PROBE_LAG = 3.0     # mm: bleibt der Arm so weit über dem Befehl, steht er auf
PROBE_DEPTH = 40.0  # mm: höchstens so weit unter der eingemessenen Tischhöhe suchen


def probe(points=((180, -90), (240, 0), (300, -90), (310, 40), (220, -40)), closed=True):
    """Tischhöhe ertasten: Greifer zu, an jedem Punkt in kleinen Schritten absenken (am Tischschutz vorbei), bis die
    gemeldete Höhe nicht mehr folgt. -> [(x, y, z_kontakt)]"""
    import base
    import roarm
    import real_robot as rr
    from lidar import Lidar
    rr.load_table_height()
    lid = Lidar()
    arm = roarm.find_port(exclude=[lid.port] + ([base.find_port()] if base.find_port() else []))
    z0 = roarm.Z_GRAB - roarm.GRAB_TABLE  # eingemessene Tischfläche
    print(f"Tisch laut calib.json: {z0:.1f} mm, Greifer {'zu' if closed else 'offen'}", flush=True)
    arm.grip(closed)
    out = []
    for x, y in points:
        arm.move(x, y, z0 + 40)
        z, hit = z0 + 20, None
        arm.move(x, y, z, spd=roarm.SPEED_DOWN)
        while z > z0 - PROBE_DEPTH:
            z -= PROBE_STEP
            arm.s.reset_input_buffer()
            arm.send(T=104, x=x, y=y, z=z, t=arm.t, spd=0.2)
            arm.wait()
            time.sleep(0.3)
            p = arm.position()
            if p and p[2] - z > PROBE_LAG:
                hit = p[2]
                break
        arm.move(x, y, z0 + 40)
        print(f"({x}, {y}): {'kein Kontakt' if hit is None else f'Tisch bei {hit:.1f} mm ({hit - z0:+.1f})'}",
              flush=True)
        out.append((x, y, hit))
    arm.rest()
    return out


def selftest():
    # Ratsche: Kopf 30 mm breit (Kreis r 15 um 0,0), Griff 12 mm breit bis 200 mm, beliebig gedreht/verschoben
    head = [(15 * math.cos(t), 15 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 40)]
    handle = [(x, s * 6) for x in np.linspace(15, 200, 40) for s in (-1, 1)]
    shape = np.array(head + handle)
    for ang in (0.3, 2.0, -2.5):
        R = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
        moved = shape @ R.T + (250, -40)
        rf = ratchet_frame(moved)
        a, b = local(rf, np.array([120.0, 0.0]) @ R.T + (250, -40))
        assert abs(a - 135) < 2 and abs(b) < 1, (ang, a, b)  # Kopfende liegt bei -15
    rows = [{"gehalten": True, "treffer": (130 + e, e / 2), "ziel": (130, 0)} for e in (-3, 0, 3)]
    s = summary(rows)
    assert s["gate"] and s["treffer_max_abw"] < GATE_MM, s
    s = summary(rows + [{"gehalten": True, "treffer": (150, 0)}])
    assert not s["gate"], s
    print("ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["test"]:
        selftest()
    elif sys.argv[1:2] == ["tisch"]:
        probe(closed=sys.argv[2:] != ["offen"])
    elif sys.argv[1:] == ["einmessen"]:
        handeye()
    else:
        run(int(sys.argv[1]) if sys.argv[1:] else 10, float(sys.argv[2]) if sys.argv[2:] else 0.0)
