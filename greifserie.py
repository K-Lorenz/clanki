"""Greif-Serie am echten Arm: trifft der Greifer an der Ratsche immer dieselbe Stelle, egal wo sie liegt?

Ablauf je Runde: Tischbild -> Ratsche erkennen, Griffstelle (fest 121 mm vom Kopfende, vision.FIXED_GRASP_MM) ->
Arm mit Seitenversatz (grip_side_mm) darüber absenken -> zugreifen -> flach über den Tisch an eine zufällige Stelle
ziehen (angehoben fällt sie oft raus) -> loslassen, Ruhepose, neues Bild. Die gegriffene Stelle liegt jetzt am
Ablagebefehl: wo der auf der neu erkannten Ratsche liegt, ist die getroffene Stelle (mm ab Kopfende). Gate: siehe
summary(). Mit "lehren" wartet der Arm vor dem Zugreifen auf den Menschen (Browser, Port 8081).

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
PLACE_X = (150.0, 250.0)  # mm: Ablagestellen (Kalibrierknopf); weiter draußen ragt der Kopf unten aus dem Bild
PLACE_Y = (-110.0, 110.0)
GATE_MM = 8.0             # Quality Gate: jede getroffene Stelle höchstens so weit vom Mittel aller Treffer
SLIDE_Z = 3.0             # mm über Greifhöhe: so wird die Ratsche zur neuen Stelle gezogen (nicht angehoben)
SLIDE_STEP = 10.0         # mm je Teilstrecke beim Ziehen
def ratchet_frame(pts_mm):
    import vision
    return vision.tool_frame(pts_mm)


def local(frame, q):
    """Punkt q (mm, Arm-System) -> (entlang ab Kopfende, quer) in mm im Ratschen-System."""
    head, u, n = frame
    d = np.asarray(q, float) - head
    return float(d @ u), float(d @ n)


def fresh(grab, n=3):
    """Ein Bild nach dem Stillstand: die ersten verwerfen (der Lese-Thread hält sonst eins aus der Fahrt)."""
    time.sleep(0.5)
    for _ in range(n):
        frame = grab()
    return frame.copy()


def summary(rows):
    """Auswertung + Gate: alles gehalten, und die gegriffene Stelle liegt entlang der Ratsche höchstens GATE_MM vom
    Mittel (quer zählt nicht: die Klappbacke schiebt das Werkzeug beim Zugreifen seitlich an die feste Backe)."""
    hits = np.array([r["treffer"] for r in rows if r.get("treffer")])
    aims = np.array([r["ziel"] for r in rows if r.get("ziel")])
    out = {"runden": len(rows), "gehalten": sum(bool(r.get("gehalten")) for r in rows), "gemessen": len(hits)}
    if len(aims):
        out["ziel_mittel"] = aims.mean(0).round(1).tolist()
        out["ziel_streuung"] = aims.std(0).round(1).tolist()
    if len(hits):
        dev = np.abs(hits[:, 0] - hits[:, 0].mean())
        out.update(treffer_mittel=hits.mean(0).round(1).tolist(), treffer_streuung=hits.std(0).round(1).tolist(),
                   treffer_max_abw=round(float(dev.max()), 1), gate_mm=GATE_MM,
                   gate=bool(dev.max() <= GATE_MM and out["gehalten"] == out["runden"]))
    return out


TEACH_PORT = 8081
JOG_LIFT = 15.0  # mm: bei jedem Verschieben so weit anheben und neu absenken
RATINGS = ["gut", "feste Backe zu weit weg", "feste Backe auf dem Werkzeug", "zu weit Richtung Kopf",
           "zu weit Richtung Griffende", "zu hoch", "zu tief"]


class Teach:
    """Lehr-Pause im Browser (http://<pi>:8081): vor dem Zugreifen wartet der Arm. Man sieht ein frisches Bild,
    verschiebt den Arm per Knopf (danach neues Bild), bewertet die Lage und gibt Zugreifen/Überspringen frei.
    Der Webserver legt nur Befehle in eine Schlange; den Arm bewegt allein die Serie (ein Thread am Arm)."""

    def __init__(self, port=TEACH_PORT):
        import http.server
        import queue
        import threading
        self.q, self.seq, self.jpg, self.state = queue.Queue(), 0, b"", {"hinweis": "wartet auf die erste Runde …"}
        ui = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                from urllib.parse import parse_qs, urlparse
                url = urlparse(self.path)
                if url.path == "/bild.jpg":
                    return self._send(ui.jpg, "image/jpeg")
                if url.path == "/cmd":
                    ui.command({k: v[0] for k, v in parse_qs(url.query).items()})
                    self.send_response(303)
                    self.send_header("Location", "/")
                    self.end_headers()
                    return
                self._send(ui.page().encode(), "text/html; charset=utf-8")

            def _send(self, body, ctype):
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass

        srv = http.server.ThreadingHTTPServer(("", port), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print(f"Lehr-Seite: http://<pi>:{port}", flush=True)

    def command(self, cmd):
        """Vom Browser: Befehl einreihen und warten, bis die Serie genau diesen ausgeführt hat (dann zeigt die
        Seite das neue Bild)."""
        import threading
        cmd["_fertig"] = threading.Event()
        self.q.put(cmd)
        cmd["_fertig"].wait(timeout=15)

    def page(self):
        import html
        st = self.state
        chips = "".join(f'<a class="chip{" on" if t in st.get("bewertungen", []) else ""}" '
                        f'href="/cmd?a=rate&t={html.escape(t)}">{t}</a>' for t in RATINGS)
        own = [t for t in st.get("bewertungen", []) if t not in RATINGS]
        cards = [("Runde", st.get("runde", "–")),
                 ("Ziel ab Kopfende", st.get("ziel", "–")),
                 ("Verschoben", st.get("verschoben", "–")),
                 ("Höhe", st.get("hoehe", "–"))]
        cards = "".join(f"<div class=card><small>{a}</small><b>{b}</b></div>" for a, b in cards)
        waiting = st.get("wartet", False)
        return f"""<!doctype html><html lang=de><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>Greifen lehren</title>
<style>
:root{{--bg:#101214;--panel:#1a1d21;--line:#2a2f35;--text:#e8eaed;--mut:#9aa0a6;--go:#2e7d32;--warn:#a33}}
*{{box-sizing:border-box}}body{{margin:0;font:15px/1.4 system-ui,sans-serif;background:var(--bg);color:var(--text)}}
header{{padding:12px 16px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between;align-items:center}}
header span{{color:var(--mut)}}main{{display:grid;grid-template-columns:minmax(0,1fr) 340px;gap:16px;padding:16px}}
@media(max-width:900px){{main{{grid-template-columns:1fr}}}}
.view img{{width:100%;border-radius:10px;display:block;background:#000}}
.legend{{color:var(--mut);font-size:13px;margin-top:6px}}.dot{{display:inline-block;width:10px;height:10px;
border-radius:50%;margin:0 4px 0 10px;vertical-align:middle}}
.panel{{display:flex;flex-direction:column;gap:16px}}section{{background:var(--panel);border-radius:10px;padding:14px}}
h4{{margin:0 0 10px;font-size:13px;text-transform:uppercase;letter-spacing:.05em;color:var(--mut)}}
.cards{{display:grid;grid-template-columns:1fr 1fr;gap:8px}}.card{{background:#22262b;border-radius:8px;padding:8px 10px}}
.card small{{display:block;color:var(--mut);font-size:12px}}.card b{{font-size:16px}}
.pad{{display:grid;grid-template-columns:repeat(3,56px);grid-template-rows:repeat(3,56px);gap:6px;justify-content:center}}
.pad a,.btn{{display:flex;align-items:center;justify-content:center;background:#2a2f35;color:var(--text);
text-decoration:none;border-radius:8px;font-size:20px;user-select:none}}.pad a:active{{background:#3a414a}}
.row{{display:flex;gap:6px;justify-content:center;margin-top:10px;flex-wrap:wrap}}
.row a,.row button{{padding:8px 12px;font-size:14px;border-radius:8px;border:0;background:#2a2f35;color:var(--text);
text-decoration:none;cursor:pointer}}.row .sel{{background:#3d6fb6}}
.chip{{display:inline-block;margin:3px;padding:6px 10px;border-radius:999px;background:#2a2f35;color:var(--text);
text-decoration:none;font-size:13px}}.chip.on{{background:#3d6fb6}}
form{{display:flex;gap:6px;margin-top:8px}}input{{flex:1;padding:8px;border-radius:8px;border:1px solid var(--line);
background:#22262b;color:var(--text)}}
.go{{background:var(--go)!important;font-size:17px!important;padding:12px!important;flex:1}}
.quiet{{color:var(--mut)!important;background:none!important;font-size:13px!important}}
.status{{color:var(--mut)}}
</style>
<header><b>Greifen lehren</b><span>{html.escape(st.get("hinweis", ""))}</span></header>
<main><div class=view><img src="/bild.jpg?{self.seq}" alt="Greifer vor dem Zugreifen">
<div class=legend><span class=dot style="background:#e33"></span>Ziel (angelernter Griffpunkt)
<span class=dot style="background:#0dd"></span>Arm laut Rückmeldung<span class=dot style="background:#2b2"></span>erkannte Ratsche</div>
</div>
<div class=panel>
<section><div class=cards>{cards}</div></section>
<section><div class=row style="margin:0">{'<a class=go href="/cmd?a=grip">Zugreifen</a><a href="/cmd?a=skip">Überspringen</a>'
 if waiting and not st.get("locker") else '<span class=status>erst „Fest + übernehmen“</span>' if st.get("locker") else '<span class=status>Arm fährt / wartet auf die nächste Runde …</span>'}</div>
<div class=row><a class=quiet href="/cmd?a=stop">Serie beenden</a></div></section>
<section><h4>Arm bewegen <small style="text-transform:none">(wie im Bild, Pfeiltasten gehen auch)</small></h4>
<div class=pad><span></span><a data-d="0,-1">↑</a><span></span><a data-d="-1,0">←</a><span></span><a data-d="1,0">→</a>
<span></span><a data-d="0,1">↓</a><span></span></div>
<div class=row id=steps><a data-s=1>1 mm</a><a data-s=2>2 mm</a><a data-s=5>5 mm</a></div>
<div class=row><a href="/cmd?a=jog&z=2">Höhe +2</a><a href="/cmd?a=jog&z=-2">Höhe −2</a></div></section>
<section><h4>Von Hand führen</h4>{'<p class=status style="margin:0 0 8px">Motoren sind <b>aus</b>. Greifer an die '
 'richtige Stelle führen, festhalten, dann übernehmen.</p><div class=row style="margin:0">'
 '<a class=go href="/cmd?a=fix">Fest + übernehmen</a></div>' if st.get("locker") else
 '<p class=status style="margin:0 0 8px"><b>Arm vorher festhalten</b> – ohne Motoren fällt er herunter.</p>'
 '<div class=row style="margin:0"><a href="/cmd?a=loose" style="background:#8a5a00">Arm locker</a></div>'}</section>
<section><h4>Lage bewerten</h4>{chips}
{"".join(f'<span class="chip on">{html.escape(t)}</span>' for t in own)}
<form action=/cmd><input type=hidden name=a value=rate><input name=t placeholder="Notiz, z. B. Backe 3 mm zu weit links">
<button class=btn style="padding:0 12px">+</button></form></section>
</div></main>
<script>
const s=()=>localStorage.getItem('step')||'2';
function mark(){{document.querySelectorAll('#steps a').forEach(a=>a.classList.toggle('sel',a.dataset.s==s()))}}
document.querySelectorAll('#steps a').forEach(a=>a.onclick=()=>{{localStorage.setItem('step',a.dataset.s);mark()}});
mark();
const jog=d=>location='/cmd?a=jog&d='+d+'&s='+s();
document.querySelectorAll('.pad a').forEach(a=>a.onclick=()=>jog(a.dataset.d));
const K={{ArrowUp:'0,-1',ArrowDown:'0,1',ArrowLeft:'-1,0',ArrowRight:'1,0'}};
document.onkeydown=e=>{{if(e.target.tagName!='INPUT'&&K[e.key]){{e.preventDefault();jog(K[e.key])}}}};
{'' if waiting else 'setTimeout(()=>location.reload(),2000);'}
</script></html>"""

    def show(self, frame, **state):
        import cv2
        self.jpg = cv2.imencode(".jpg", frame)[1].tobytes()
        self.state = state
        self.seq += 1
        ev, self.done_event = getattr(self, "done_event", None), None
        if ev:
            ev.set()

    def pause(self, arm, grab, H, d, g, cmd, z, out, k, ziel=0.0):
        """Arm steht unten, Greifer offen. Warten auf den Menschen. -> (aktion, verschiebung [längs, quer, z] mm,
        bewertungen, letzte Armposition). aktion: grip / skip / stop. ziel = Griffstelle ab Kopfende (Anzeige).
        Verschoben wird in Bildrichtung (Steuerkreuz wie im Bild), gespeichert längs/quer zur Armrichtung."""
        import cv2
        import roarm
        u = g / np.linalg.norm(g)
        left = np.array([-u[1], u[0]])
        delta, ratings, n, hand = np.zeros(3), [], 0, False
        Hi = np.linalg.inv(H)

        def px(mm):
            return tuple(float(v) for v in cv2.perspectiveTransform(np.float32([[np.asarray(mm) / 1000]]), Hi)[0, 0])

        def target():
            return np.array(cmd) + delta[0] * u + delta[1] * left

        def snap(note, locker=False):
            nonlocal n
            p = arm.position() if locker else arm.settle()[0]
            img = fresh(grab)
            cv2.imwrite(f"{out}/r{k:02d}-lehren-{n:02d}.jpg", img)
            n += 1
            cv2.polylines(img, [np.int32(d["poly"]).reshape(-1, 1, 2)], True, (40, 180, 40), 1)
            cv2.circle(img, tuple(map(int, px(g))), 5, (40, 40, 230), -1)
            if p:
                cv2.drawMarker(img, tuple(map(int, px(p[:2]))), (220, 220, 0), cv2.MARKER_CROSS, 18, 2)
            x, y = map(int, px(g))
            crop = img[max(0, y - 150):y + 150, max(0, x - 200):x + 200]
            self.show(cv2.resize(crop, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC), wartet=True, runde=k, locker=locker,
                      hinweis=note, ziel=f"{ziel:.0f} mm", bewertungen=ratings,
                      verschoben=f"{delta[0]:+.0f} längs · {delta[1]:+.0f} quer",
                      hoehe=f"{delta[2]:+.0f} mm")
            return p

        p = snap("Arm wartet – Lage prüfen, verschieben, bewerten")
        while True:
            c = self.q.get()
            if c.get("_fertig"):
                self.done_event = c["_fertig"]
            a = c.get("a")
            if a == "jog":
                if "d" in c:  # Bildrichtung -> Armrichtung: 20 px in die Richtung, per Einmessung in mm umrechnen
                    dx, dy = map(float, c["d"].split(","))
                    t0 = target()
                    q = np.array(px(t0)) + 20 * np.array([dx, dy])
                    t1 = np.array(cv2.perspectiveTransform(np.float32([[q]]), H)[0, 0]) * 1000
                    step = (t1 - t0) / np.linalg.norm(t1 - t0) * float(c.get("s", 2))
                    delta[:2] += [step @ u, step @ left]
                delta[2] += float(c.get("z", 0))
                # kurz hoch und von oben neu absenken: kleine Schritte unten unter Last verschluckt das Servo-Spiel
                # (1-2 mm kamen nicht an), und so steht er wie beim echten Greifen (immer von oben angefahren)
                arm.move(*target(), z + delta[2] + JOG_LIFT)
                arm.move(*target(), z + delta[2], spd=roarm.SPEED_DOWN)
                p = snap("verschoben")
            elif a == "loose":  # Motoren aus: der Mensch führt den Greifer
                arm.torque(False)
                hand = True
                p = snap("Motoren aus – Greifer führen, dann „Fest + übernehmen“", locker=True)
            elif a == "fix":  # Motoren an, echte Position als neue Lage übernehmen
                arm.torque(True)
                time.sleep(0.3)
                p, _ = arm.settle()
                if p:
                    e = np.array(p[:2]) - cmd
                    delta[:] = [e @ u, e @ left, p[2] - z]
                p = snap("von Hand geführt und übernommen")
            elif a == "rate":
                t = c.get("t", "").strip()
                if t in ratings:
                    ratings.remove(t)  # nochmal tippen = abwählen
                elif t:
                    ratings.append(t)
                p = snap("bewertet")
            elif a in ("grip", "skip", "stop"):
                arm.torque(True)  # nie locker weiter
                self.show(fresh(grab), wartet=False, runde=k, bewertungen=ratings,
                          hinweis={"grip": "greift zu …", "skip": "übersprungen", "stop": "Serie endet"}[a])
                return a, delta.round(1).tolist(), ratings + (["von Hand geführt"] if hand else []), p


def run(rounds, radial=0.0, teach=None):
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
        g = np.array(v.tools([d])[TOOL]) * 1000  # feste Griffstelle (vision.FIXED_GRASP_MM) bzw. angelernt
        row.update(ziel=local(rf, g), ziel_arm_mm=g.round(1).tolist(), conf=round(float(d["conf"]), 3),
                   gelernt_sim=None if d.get("grasp_sim") is None else round(float(d["grasp_sim"]), 3), problem=vision.grasp_check(v.H, d["poly"], d["center"], d["angle"]),
                   laenge_mm=round(float(np.ptp([local(rf, p)[0] for p in cv2.perspectiveTransform(
                       np.float32(d["poly"]).reshape(-1, 1, 2), v.H).reshape(-1, 2) * 1000])), 1))
        u = g / np.linalg.norm(g)
        row["seite_mm"] = rr.GRIP_SIDE[0]
        cx, cy = rr.pick_mm(*((g + radial * u) / 1000))  # radial: versuchsweise näher (-) / weiter weg (+)
        # Greifen ohne Anheben: der Greifer lässt die Ratsche nach dem Anheben oft fallen (Last am Anschlag)
        arm.grip(False, wait=False)
        arm.move(cx, cy, roarm.Z_ABOVE, spd=roarm.SPEED_APPROACH)
        arm.move(cx, cy, roarm.Z_GRAB, spd=roarm.SPEED_DOWN)
        # Pause vor dem Zugreifen: wo steht der Arm wirklich, wie weit ist die feste Backe vom Werkzeug weg?
        action = "grip"
        if teach:  # Mensch bewertet und verschiebt; keine automatische Korrektur
            action, moved, ratings, p = teach.pause(arm, grab, v.H, d, g, (cx, cy), roarm.Z_GRAB, out, k,
                                                    ziel=row["ziel"][0])
            row.update(lehren_aktion=action, lehren_verschoben_mm=moved, lehren_bewertung=ratings,
                       arm_ende_mm=None if not p else [round(v, 1) for v in p])
            if action == "stop":
                arm.move(cx, cy, roarm.Z_ABOVE)
                rows.append(row)
                with open(f"{out}/runden.jsonl", "a") as f:
                    f.write(json.dumps(row) + "\n")
                break
        img_open = fresh(grab)
        cv2.imwrite(f"{out}/r{k:02d}-offen.jpg", img_open)
        if action == "skip":
            print(f"Runde {k}: übersprungen", flush=True)
            arm.move(cx, cy, roarm.Z_ABOVE)
            row["gehalten"] = False
            frame, d, rf = detect(f"r{k:02d}-nachher")
            rows.append(row)
            with open(f"{out}/runden.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")
            continue
        arm.grip(True)
        img_closed = fresh(grab)
        held = arm.holding()
        fb = arm.last_fb or {}
        row.update(gehalten=held, greifer_t=fb.get("t"), greifer_last=fb.get("torH"))
        cv2.imwrite(f"{out}/r{k:02d}-zu.jpg", img_closed)
        if held:  # flach über den Tisch an eine neue Stelle ziehen, dort loslassen
            place = (random.uniform(*PLACE_X), random.uniform(*PLACE_Y))
            px, py = rr.pick_mm(place[0] / 1000, place[1] / 1000)
            n = max(1, int(math.dist((cx, cy), (px, py)) // SLIDE_STEP))
            for i in range(1, n + 1):
                arm.move(cx + (px - cx) * i / n, cy + (py - cy) * i / n, roarm.Z_GRAB + SLIDE_Z, spd=roarm.SPEED_DOWN)
            arm.grip(False)
            row["abgelegt_mm"] = [round(px, 1), round(py, 1)]
        frame, d, rf = detect(f"r{k:02d}-nachher")
        if held and rf is not None:
            # die gegriffene Stelle liegt jetzt an der festen Backe = Armmitte (Befehl), nicht in der Mitte zwischen
            # den offenen Backen: die Klappbacke schiebt den Griff beim Zugreifen an die feste Backe
            row["treffer"] = local(rf, (px, py))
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
    rows = [{"gehalten": True, "treffer": (100 + e, 20 * e), "ziel": (100, 0)} for e in (-3, 0, 3)]
    s = summary(rows)
    assert s["gate"] and s["treffer_max_abw"] < GATE_MM, s  # quer darf streuen
    assert not summary(rows + [{"gehalten": True, "treffer": (120, 0)}])["gate"]
    assert not summary(rows + [{"gehalten": False, "treffer": (100, 0)}])["gate"]

    class Arm:  # Fake: bleibt 5 mm (in -y) hinter dem Befehl
        pos = None

        def move(self, x, y, z, spd=None):
            self.pos = (x, y - 5.0, z)

        def settle(self):
            return self.pos, 0.1

        def position(self):
            return self.pos

        def torque(self, on):
            self.on = on
    arm = Arm()
    stick = [(250, -5), (350, -5), (350, 5), (250, 5)]
    # Lehr-Pause übers Netz: verschieben (Arm fährt, neues Bild), bewerten, zugreifen
    import tempfile
    import threading
    import urllib.request
    ui = Teach(port=18081)
    frame = np.full((600, 800, 3), 255, np.uint8)
    arm.move(300.0, 8.0, 0)
    res = {}
    d = {"poly": np.float32(stick)}
    with tempfile.TemporaryDirectory() as out:
        t = threading.Thread(target=lambda: res.update(r=ui.pause(arm, lambda: frame, np.diag([1e-3, 1e-3, 1.0]), d,
                                                                   np.array([300.0, 0.0]), (300.0, 8.0), 0.0, out, 1)))
        t.start()
        for q in ("a=jog&d=1,0&s=5", "a=jog&d=0,1&s=1", "a=rate&t=gut", "a=grip"):
            urllib.request.urlopen(f"http://127.0.0.1:18081/cmd?{q}", timeout=20).read()
        t.join(5)
        assert len(os.listdir(out)) == 4, os.listdir(out)  # je Schritt ein Bild (Anfang, 2x verschoben, bewertet)
    action, moved, ratings, pos = res["r"]
    # Bild (1 px = 1 mm, x = Arm-x): rechts im Bild = +x = weiter weg, runter im Bild = +y = links vom Arm
    assert action == "grip" and moved == [5.0, 1.0, 0.0] and ratings == ["gut"], res
    assert np.allclose(pos[:2], (305.0, 4.0)), pos  # Fake bleibt 5 mm in -y hinter dem Befehl
    # von Hand führen: locker, Mensch schiebt den Greifer nach (310, -12), fest -> Verschiebung = dorthin
    with tempfile.TemporaryDirectory() as out:
        t = threading.Thread(target=lambda: res.update(r=ui.pause(arm, lambda: frame, np.diag([1e-3, 1e-3, 1.0]), d,
                                                                   np.array([300.0, 0.0]), (300.0, 8.0), 0.0, out, 2)))
        t.start()
        urllib.request.urlopen("http://127.0.0.1:18081/cmd?a=loose", timeout=20).read()
        assert arm.on is False and b"Fest + \xc3\xbcbernehmen" in urllib.request.urlopen("http://127.0.0.1:18081/").read()
        arm.pos = (310.0, -12.0, 4.0)
        for q in ("a=fix", "a=grip"):
            urllib.request.urlopen(f"http://127.0.0.1:18081/cmd?{q}", timeout=20).read()
        t.join(5)
    action, moved, ratings, pos = res["r"]
    assert arm.on and moved == [10.0, -20.0, 4.0] and ratings == ["von Hand geführt"], res
    assert b"Greifen lehren" in urllib.request.urlopen("http://127.0.0.1:18081/", timeout=5).read()
    print("ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["test"]:
        selftest()
    elif sys.argv[1:2] == ["tisch"]:
        probe(closed=sys.argv[2:] != ["offen"])
    elif sys.argv[1:2] == ["zurueck"]:  # zurueck X Y: dort (Greifpunkt mm) blind aufnehmen, in die Mitte legen
        import base
        import roarm
        import real_robot as rr
        from lidar import Lidar
        rr.load_table_height()
        arm = roarm.find_port(exclude=[Lidar().port] + ([base.find_port()] if base.find_port() else []))
        x, y = float(sys.argv[2]), float(sys.argv[3])
        if arm.pick(*rr.pick_mm(x / 1000, y / 1000)):
            arm.place(*rr.pick_mm(0.2, 0.0))
        arm.grip(False)
        arm.rest()
    elif sys.argv[1:2] == ["lehren"]:  # lehren [RUNDEN]: vor jedem Zugreifen auf den Menschen warten (Port 8081)
        run(int(sys.argv[2]) if sys.argv[2:] else 20, teach=Teach())
    elif sys.argv[1:] == ["einmessen"]:
        handeye()
    else:
        run(int(sys.argv[1]) if sys.argv[1:] else 10, float(sys.argv[2]) if sys.argv[2:] else 0.0)
