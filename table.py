"""Tischkamera: Werkzeuge per OpenCV vom hellen Tisch trennen, per DINOv2 wiedererkennen.

Ablauf: Hintergrund schätzen → alles deutlich Dunklere/Farbigere ist Werkzeug → Umriss je Werkzeug
→ Ausschnitt längs ausrichten → DINOv2-Merkmal → nächste angelernte Vorlage (Kosinus).
"""
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REFS = os.path.join(HERE, "models/tool-refs.npz")
GRASPS = os.path.join(HERE, "models/grasp-refs.npz")
LEER = os.path.join(HERE, "models/tisch-leer.png")  # Referenzbild des leeren Tischs (Seite Greifen: „Leeren Tisch merken“)
LEER_DIFF = 40      # Kalibrierknopf: so viel (Graustufen, stärkster Farbkanal) anders als der leere Tisch = Teil
STARK_DUNKEL = 90   # Kalibrierknopf: so viel dunkler als der Tisch ist der Griff (Schatten/Maserung sind schwächer)
KERN_PX = 80        # Kalibrierknopf: so viele stark dunkle oder farbige Pixel braucht ein Teil, sonst ist es ein Schatten  # angelernte Greifpunkte: DINOv2-Merkmal der Bildstelle

# Kalibrierknöpfe
BG_MEDIAN = 21      # Median-Fenster auf 1/4-Bild (~84 px im Original), größer als das breiteste Werkzeug
DARK_DIFF = 40      # so viel dunkler als der Tisch zählt als Werkzeug
SAT_MIN = 90        # so farbig zählt als Werkzeug (rote Griffe)
CLOSE_PX = 21       # Kalibrierknopf: Lücken bis zu dieser Größe (px) im Werkzeug schließen; Werkzeuge mit mehr Abstand bleiben getrennt
MIN_AREA = 0.002    # Anteil der Bildfläche
MAX_AREA = 0.15     # größer = Arm, Ärmel, Tischkante → ignorieren
MIN_SIM = 0.45      # darunter: "unknown"
ZONE_MIN = 0.2      # helle Ablagefläche muss mindestens so viel vom Bild ausmachen, sonst ganzes Bild
ZONE_MAX_SAT = 45   # Ablagefläche ist farblos (weiß/grau); Holz, Teppich usw. sind gesättigter
ZONE_GROW = 25      # px; so weit reicht die Suche über die helle Fläche hinaus: Werkzeuge an der Tischkante zählen mit
                    # (Konrad 06.12.: bis an die Grenzen erkennen; ob der Arm hinkommt, entscheidet greifen.REICHWEITE)
ZONE_KERN = 15      # px; Rand der hellen Fläche, in dem Kante und Schatten liegen
KERN_ANTEIL = 0.5   # Kalibrierknopf: so viel eines Teils muss innerhalb des Kerns liegen (Tischkante allein fliegt raus)
GRASP_MIN_SIM = 0.5  # angelernte Greifstelle muss mindestens so ähnlich sein, sonst Formregel (vision.grasp)
GRASP_NEG_W = 1.0    # Abzug für Ähnlichkeit zu Stellen, an denen ein Griff schon schiefging
GRASP_DIST_W = 0.5   # nur Fehlgriffe bekannt: nahe an der Formregel bleiben (Abzug je Werkzeuglänge Abstand)
NONE = "_kein"       # Vorlagen für "kein Werkzeug" (beim Anlernen ignoriert): ähnliche Teile gelten nicht als Werkzeug
MAX_REFS = 40        # Vorlagen je Werkzeug (automatisch gelernte kommen dazu, älteste fliegen raus)
PATCH = 14           # DINOv2-Bildstück in px (224/14 = 16 x 16 Stücke je Ausschnitt)


def find_zone(frame):
    """Helle Ablagefläche selbst finden: größte helle UND farblose Fläche (heller Holzboden ist hell, aber
    orange), Löcher der Werkzeuge per konvexer Hülle geschlossen, Rand etwas eingezogen.
    -> Maske (konvexe Hülle), oder None, wenn keine klare Fläche da ist."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    _, bright = cv2.threshold(cv2.GaussianBlur(gray, (9, 9), 0), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    bright &= ((cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[..., 1] < ZONE_MAX_SAT) * 255).astype(np.uint8)
    bright = cv2.morphologyEx(bright, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))  # Brücken über Holzmaserung kappen
    n, labels, stats, _ = cv2.connectedComponentsWithStats(bright)
    if n < 2:
        return None
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[biggest, cv2.CC_STAT_AREA] < ZONE_MIN * gray.size:
        return None
    pts = cv2.findNonZero((labels == biggest).astype(np.uint8))
    zone = np.zeros_like(gray)
    cv2.fillPoly(zone, [cv2.convexHull(pts)], 255)
    return zone


_leer = {"mtime": None, "bild": None}


def leerer_tisch():
    """Referenzbild des leeren Tischs oder None (neu geladen, wenn die Datei sich ändert)."""
    try:
        mtime = os.path.getmtime(LEER)
    except OSError:
        return None
    if mtime != _leer["mtime"]:
        _leer.update(mtime=mtime, bild=cv2.imread(LEER))
    return _leer["bild"]


def leeren_tisch_merken(frames):
    """Mehrere Bilder des leeren Tischs (Arm in Ruhepose) -> Median als Referenz speichern."""
    cv2.imwrite(LEER, np.median(np.stack(frames), axis=0).astype(np.uint8))


def segment(frame, roi=None, border=False):
    """-> Liste von Konturen (je Werkzeug eine). roi = Polygon in Pixeln (Tischzone); ohne roi wird die helle
    Ablagefläche selbst gesucht, damit Boden und Umgebung neben der Fläche nicht als Werkzeug zählen.
    Mit Referenzbild des leeren Tischs: was sich davon unterscheidet (Maserung und Schatten des ruhenden Arms sind
    darin enthalten); sonst: was deutlich dunkler als der Tisch drumherum oder farbig ist. In beiden Fällen braucht
    ein Teil einen stark dunklen oder farbigen Kern (Griff), sonst ist es ein Schatten."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # Tisch-Helligkeit je Stelle: Median über eine Umgebung größer als ein Werkzeug (auf 1/4 Größe, schnell).
    # Median statt Maximum: Glanzlichter und Helligkeitsverläufe auf matten Platten stören sonst.
    small = cv2.resize(gray, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
    bg = cv2.resize(cv2.medianBlur(small, BG_MEDIAN), (gray.shape[1], gray.shape[0]))
    dunkel = cv2.subtract(bg, gray)
    sat = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[..., 1] > SAT_MIN
    stark = ((dunkel > STARK_DUNKEL) | sat).astype(np.uint8)
    leer = leerer_tisch()
    if leer is not None and leer.shape == frame.shape:
        diff = cv2.absdiff(cv2.GaussianBlur(frame, (5, 5), 0), cv2.GaussianBlur(leer, (5, 5), 0)).max(axis=2)
        mask = ((diff > LEER_DIFF) * 255).astype(np.uint8)
    else:
        mask = (((dunkel > DARK_DIFF) | sat) * 255).astype(np.uint8)
    zone = None
    if roi is not None:
        zone = np.zeros_like(mask)
        # konvexe Hülle: die Kreuze sind in Klick-Reihenfolge gespeichert, als Vieleck sonst eine "Fliege"
        cv2.fillPoly(zone, [cv2.convexHull(np.int32(roi))], 255)
    else:
        zone = find_zone(frame)
    kern = None
    if zone is not None:
        mask &= cv2.dilate(zone, np.ones((ZONE_GROW, ZONE_GROW), np.uint8))
        kern = cv2.erode(zone, np.ones((ZONE_KERN, ZONE_KERN), np.uint8))
    # Glanzlichter auf dem Griff sind weder dunkel noch farbig: ohne großes Schließen fraßen sie Kerben in die Kontur
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (CLOSE_PX, CLOSE_PX)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    H, W = mask.shape
    area = H * W

    def inside(c):  # am Bildrand = Arm, Ärmel, Halbes; überwiegend außerhalb des Kerns = Tischkante/Schatten
        x, y, w, h = cv2.boundingRect(c)
        if not (x > 2 and y > 2 and x + w < W - 2 and y + h < H - 2):
            return False
        one = np.zeros_like(mask)
        cv2.drawContours(one, [c], -1, 255, -1)
        if cv2.countNonZero(stark & (one > 0)) < KERN_PX:
            return False  # kein dunkler/farbiger Kern: Schatten, Maserung
        return kern is None or cv2.countNonZero(one & kern) >= KERN_ANTEIL * cv2.countNonZero(one)

    return [c for c in contours if MIN_AREA * area < cv2.contourArea(c) < MAX_AREA * area and (border or inside(c))]


def crop(frame, contour, size=224, transform=False):
    """Werkzeug ausschneiden, Längsachse waagerecht drehen, Rest weiß, quadratisch auf size.
    transform=True: zusätzlich die 2x3-Abbildung Bild -> Ausschnitt (für Greifpunkte)."""
    (cx, cy), (w, h), a = cv2.minAreaRect(contour)
    if w < h:
        w, h, a = h, w, a + 90
    mask = np.zeros(frame.shape[:2], np.uint8)
    cv2.drawContours(mask, [contour], -1, 255, -1)
    only = frame.copy()
    only[mask == 0] = 255
    M = cv2.getRotationMatrix2D((cx, cy), a, 1.0)
    rot = cv2.warpAffine(only, M, (frame.shape[1], frame.shape[0]), borderValue=(255, 255, 255))
    side = int(max(w, h) * 1.1) + 2
    x0, y0 = int(cx - side / 2), int(cy - side / 2)
    pad = cv2.copyMakeBorder(rot, side, side, side, side, cv2.BORDER_CONSTANT, value=(255, 255, 255))
    out = cv2.resize(pad[y0 + side:y0 + 2 * side, x0 + side:x0 + 2 * side], (size, size))
    if not transform:
        return out
    A = M.copy()
    A[:, 2] -= (x0, y0)
    return out, A * (size / side)


class Embedder:
    def __init__(self):
        import torch
        os.environ.setdefault("TORCH_HOME", os.path.join(HERE, "models/torch"))
        self.torch = torch
        self.model = torch.hub.load("facebookresearch/dinov2", "dinov2_vits14", verbose=False).eval()
        self.mean = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)

    def __call__(self, crops):
        """BGR-Ausschnitte -> normierte Merkmale (N, 384)."""
        return self.features(crops)[0]

    def features(self, crops):
        """-> (Merkmal je Ausschnitt (N, 384), Merkmal je 14-px-Bildstück (N, 16, 16, 384)), normiert.
        Beides aus demselben Durchlauf; das Gesamtmerkmal ist dasselbe wie model(x)."""
        if not crops:
            return np.zeros((0, 384), np.float32), np.zeros((0, 16, 16, 384), np.float32)
        x = self.torch.from_numpy(np.stack([c[..., ::-1] for c in crops]).copy()).permute(0, 3, 1, 2).float() / 255
        with self.torch.no_grad():
            f = self.model.forward_features((x - self.mean) / self.std)
        norm = self.torch.nn.functional.normalize
        n = crops[0].shape[0] // PATCH
        return (norm(f["x_norm_clstoken"], dim=-1).numpy(),
                norm(f["x_norm_patchtokens"], dim=-1).reshape(len(crops), n, n, -1).numpy())


class ToolFinder:
    def __init__(self):
        self.embed = Embedder()
        self.reload()

    def reload(self):
        """Vorlagen und Greifstellen neu laden (nach Anlernen oder Lernen aus einem Griff)."""
        self.refs = np.load(REFS) if os.path.exists(REFS) else None
        self.grasps = np.load(GRASPS) if os.path.exists(GRASPS) else None

    def detect(self, frame, roi=None):
        """-> [{name, conf, box, center, angle, poly}] wie vision.Vision.detect."""
        from vision import grasp
        contours = segment(frame, roi)
        cut = [crop(frame, c, transform=True) for c in contours]
        crops = [c for c, _ in cut]
        # Drehung um 180° ist nach dem Ausrichten noch offen: beide Lagen vergleichen, bessere zählt
        feats, patches = self.embed.features(crops + [cv2.rotate(c, cv2.ROTATE_180) for c in crops])
        out = []
        for i, c in enumerate(contours):
            name, sim = "unknown", 0.0
            if self.refs is not None:
                sims = np.maximum(feats[i] @ self.refs["feats"].T, feats[i + len(crops)] @ self.refs["feats"].T)
                j = int(sims.argmax())
                if sims[j] >= MIN_SIM and self.refs["names"][j] != NONE:
                    name, sim = str(self.refs["names"][j]), float(sims[j])
            poly = c[:, 0, :].astype(np.float32)
            x, y, w, h = cv2.boundingRect(c)
            center, angle = grasp(poly)
            taught = self.taught_grasp(name, c, cut[i][1], patches[i], patches[i + len(crops)], center)
            if taught:
                center, angle = grasp(poly, at=taught[0])
            out.append({"name": name, "conf": sim, "box": [x, y, x + w, y + h], "center": center, "angle": angle,
                        "poly": poly, "grasp_sim": taught[1] if taught else None})
        return out

    def taught_grasp(self, name, contour, A, patches, patches_180, fallback):
        """Gelernte Greifstelle im Bild wiederfinden. Jedes Bildstück auf dem Werkzeug bekommt eine Note:
        Ähnlichkeit zu guten Stellen (angeklickt oder gelungener Griff) minus Ähnlichkeit zu Stellen, an denen
        ein Griff schiefging. Gibt es nur Fehlgriffe, bleibt er nahe der Formregel (fallback), meidet aber die
        Fehlstelle. Beide 180°-Lagen. Klappt auch bei aufgeklappter Zange oder L-Form: gesucht wird nach dem
        Aussehen der Stelle, nicht nach ihrer Lage. -> ((x, y), Ähnlichkeit zu guten Stellen) oder None."""
        g = self.grasps
        if g is None:
            return None
        mine = g["names"] == name
        pos, neg = g["feats"][mine & g["ok"]], g["feats"][mine & ~g["ok"]]
        if not len(pos) and not len(neg):
            return None
        n = patches.shape[0]
        size = n * PATCH
        Ainv = cv2.invertAffineTransform(A)
        length = max(cv2.minAreaRect(contour)[1]) or 1.0
        grid = (np.stack(np.meshgrid(np.arange(n), np.arange(n)), -1).reshape(-1, 2) + 0.5) * PATCH  # (x, y)
        best = None
        for maps, flip in ((patches, False), (patches_180, True)):
            P = maps.reshape(n * n, -1)
            pts = (size - grid if flip else grid) @ Ainv[:, :2].T + Ainv[:, 2]  # Bildstück-Mitten im Bild
            sim = (P @ pos.T).max(1) if len(pos) else np.zeros(n * n)
            score = sim - (GRASP_NEG_W * (P @ neg.T).max(1) if len(neg) else 0)
            if not len(pos):
                score = score - GRASP_DIST_W * np.hypot(*(pts - fallback).T) / length
            on = np.array([cv2.pointPolygonTest(contour, (float(x), float(y)), False) >= 0 for x, y in pts])
            if not on.any():
                continue
            k = int(np.argmax(np.where(on, score, -np.inf)))  # bestes Bildstück, das auf dem Werkzeug liegt
            if best is None or score[k] > best[2]:
                best = (tuple(map(float, pts[k])), float(sim[k]), float(score[k]))
        if best is None or (len(pos) and best[1] < GRASP_MIN_SIM):
            return None
        return best[0], best[1]


def teach(images, names):
    """Je Bild und Werkzeug ins Werkzeug klicken (c = fehlt). Speichert die Vorlagen nach REFS."""
    items = []
    for path in images:
        frame = cv2.imread(path)
        contours = segment(frame)
        for n in names:
            click = []
            win = f"Klick auf '{n}'  (c = nicht im Bild)"
            cv2.namedWindow(win)
            cv2.setMouseCallback(win, lambda e, x, y, *_: e == cv2.EVENT_LBUTTONDOWN and click.append((x, y)))
            hit = None
            while hit is None:
                img = frame.copy()
                cv2.drawContours(img, contours, -1, (0, 200, 0), 2)
                cv2.imshow(win, img)
                if cv2.waitKey(30) & 0xFF == ord("c"):
                    break
                while click:
                    p = click.pop()
                    inside = [c for c in contours if cv2.pointPolygonTest(c, (float(p[0]), float(p[1])), False) >= 0]
                    hit = inside[0] if inside else None
            cv2.destroyWindow(win)
            if hit is not None:
                items.append((frame, hit, n))
    save_refs(items)


def save_grasps(items, embed=None, replace=False):
    """[(frame, kontur, name, (x, y), gut)] -> Merkmal der Bildstelle an GRASPS anhängen. gut = angeklickt oder
    gelungener Griff; schlecht = Fehlgriff (wird künftig gemieden). replace: bisherige Stellen dieser Werkzeuge
    verwerfen (neu angeklickt). -> Anzahl guter Greifstellen je Name."""
    embed = embed or Embedder()
    feats, names, oks = [], [], []
    for frame, contour, name, (x, y), ok in items:
        img, A = crop(frame, contour, transform=True)
        _, patches = embed.features([img])
        n = patches.shape[1]
        px, py = A @ (x, y, 1.0)
        i, j = int(np.clip(py // PATCH, 0, n - 1)), int(np.clip(px // PATCH, 0, n - 1))
        feats.append(patches[0, i, j])
        names.append(name)
        oks.append(bool(ok))
    feats, names, oks = np.array(feats, np.float32), np.array(names), np.array(oks)
    if os.path.exists(GRASPS):
        old = np.load(GRASPS)
        keep = ~np.isin(old["names"], names) if replace else np.ones(len(old["names"]), bool)
        feats, names = np.concatenate([old["feats"][keep], feats]), np.concatenate([old["names"][keep], names])
        oks = np.concatenate([old["ok"][keep], oks])
    keep = _newest(names, MAX_REFS)
    np.savez(GRASPS, feats=feats[keep], names=names[keep], ok=oks[keep])
    names, oks = names[keep], oks[keep]
    return {str(n): int(((names == n) & oks).sum()) for n in dict.fromkeys(names)}


def delete_grasps(name):
    """Alle angelernten Greifstellen eines Werkzeugs vergessen. -> Anzahl gelöschter."""
    if not os.path.exists(GRASPS):
        return 0
    g = np.load(GRASPS)
    keep = g["names"] != name
    np.savez(GRASPS, feats=g["feats"][keep], names=g["names"][keep], ok=g["ok"][keep])
    return int((~keep).sum())


def _newest(names, limit):
    """Indizes, die bleiben: je Name die letzten limit Einträge (Reihenfolge bleibt)."""
    # ponytail: Werkzeug-Vorlagen sind doppelt (0° + 180° je Bild), daher dort 2 * limit übergeben
    keep, seen = [], {}
    for i in range(len(names) - 1, -1, -1):
        seen[names[i]] = seen.get(names[i], 0) + 1
        if seen[names[i]] <= limit:
            keep.append(i)
    return np.array(sorted(keep), int)


def ref_feats(items, embed):
    """[(frame, kontur, name)] -> (merkmale, namen); jede Vorlage auch um 180° gedreht."""
    crops = [crop(f, c) for f, c, _ in items]
    feats = embed(crops + [cv2.rotate(c, cv2.ROTATE_180) for c in crops])
    names = [n for _, _, n in items] * 2
    return feats, np.array(names)


def save_refs(items, keep=True, embed=None):
    """Vorlagen speichern (und an bestehende anhängen). -> Anzahl Vorlagen je Name."""
    feats, names = ref_feats(items, embed or Embedder())
    if keep and os.path.exists(REFS):  # bestehende Vorlagen behalten, neue dazu
        old = np.load(REFS)
        feats, names = np.concatenate([old["feats"], feats]), np.concatenate([old["names"], names])
    idx = _newest(names, 2 * MAX_REFS)
    feats, names = feats[idx], names[idx]
    np.savez(REFS, feats=feats, names=names)
    counts = {str(n): int((names == n).sum()) // 2 for n in dict.fromkeys(names)}
    print("Vorlagen:", counts, "->", REFS)
    return counts
