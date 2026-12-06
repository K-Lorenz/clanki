"""Robot-Schnittstelle (Team-Vertrag) + FakeRobot für die Simulation.

Alle Methoden kehren sofort zurück; längere Armbewegungen laufen im
Hintergrund, `busy()` sagt, ob noch etwas läuft. Einheiten: m, rad, s.
"""
import math
import time
from typing import Protocol


TOOLS = ["screwdriver", "wrench", "t_wrench", "ratchet", "pump_pliers", "pliers"]
DETECTION_FPS_DEFAULT = 3  # Kalibrierknopf: Auswertungen der Vorderkamera pro Sekunde
FIST_OFFER_RANGE_MM = 450.0  # Kalibrierknopf: maximaler Handabstand für ein Angebot am stehenden Roboter
FIST_CLEARANCE_MM = 150.0  # Kalibrierknopf: Abstand, vor dem die simulierte Annäherung endet

# Simulationsmaße (m): Ablagepunkt, Länge und Breite kompakter Werkzeugmodelle.
SIM_LAYOUT = {
    "screwdriver": (0.17, -0.105, 0.100, 0.014),
    "wrench":      (0.29, -0.105, 0.102, 0.020),
    "t_wrench":    (0.17,  0.025, 0.083, 0.023),
    "ratchet":     (0.29,  0.000, 0.095, 0.018),
    "pump_pliers": (0.17,  0.105, 0.101, 0.024),
    "pliers":      (0.29,  0.105, 0.092, 0.020),
}


def valid_scan(scan):
    """Ein abgelaufener LiDAR-Scan liefert Nullabstände."""
    return bool(scan) and all(math.isfinite(distance) and distance > 0 for _, distance in scan)


class Robot(Protocol):
    detection_fps: int
    arm: str
    holding: str | None
    manual_grip: bool
    v: float
    w: float

    @property
    def drive_available(self) -> bool: ...

    def drive(self, v: float, w: float) -> None: ...  # m/s vorwärts, rad/s links
    def scan(self) -> list[tuple[float, float]]: ...  # LiDAR: [(winkel, distanz)], 0 = vorn
    def measured_scan(self) -> list[tuple[float, float]]: ...  # 72 Sektoren rundum, 0 m bei fehlendem Nachweis
    def person(self) -> tuple[float, float] | None: ...  # Vorderkamera: (winkel, distanz) oder None
    def pose(self) -> tuple[float, float, float]: ...  # x, y, Fahrtrichtung in der Karte
    def set_follow_appearance(self, appearance: str | None, *, lock_target: bool = False) -> None: ...
    def has_locked_recipient(self) -> bool: ...  # erfasster Empfänger bleibt auch bei einer Sichtlücke gebunden
    def follow_person(self) -> tuple[float, float] | None: ...  # frische Sichtung mit gewähltem Kopfmerkmal
    def follow_image_offset(self) -> float | None: ...  # Ziel im aktuellen Bild: +1 links, 0 Mitte, -1 rechts
    def follow_search_ready(self) -> bool: ...  # frisches Kamerabild, Ziel fehlt eindeutig
    def follow_ambiguous(self) -> bool: ...  # aktueller Treffer lässt sich nicht eindeutig zuordnen
    def tools(self, max_age: float = 0) -> dict[str, tuple[float, float]]: ...  # Tischkamera: name -> (x, y) in Arm-Koordinaten; max_age: so alt (s) darf ein gemerktes Ergebnis sein
    def grasp_problem(self, name: str) -> str | None: ...  # "skew" (zu schräg), "wide" (zu breit) oder None
    def skew_deg(self, name: str) -> float | None: ...  # Winkel zur Armrichtung am Greifpunkt, 0..90°
    def arm_push(self, name: str) -> bool: ...  # zu schräges Werkzeug Richtung Armrichtung drehen; False: kein Plan
    def set_arm_light(self, enabled: bool) -> None: ...
    def arm_light_state(self) -> dict[str, bool | None]: ...  # verfügbar und zuletzt gesendeter Schaltzustand
    def arm_pick(self, name: str, x: float, y: float) -> bool | None: ...  # False: Arm belegt / nicht eingemessen
    def arm_handover(self) -> bool | None: ...  # False, wenn das Angebot nicht starten konnte
    def arm_place(self) -> bool: ...  # gehaltenes Werkzeug zurück an die Greifstelle; False: nichts zu tun
    def pause_handover(self) -> None: ...  # weitere Angebote und noch ausstehendes Öffnen widerrufen
    def handover_opened(self) -> bool: ...  # Öffnungsbefehl für genau diesen Empfänger übertragen
    def arm_release(self, *, require_recipient: bool = False) -> None: ...  # Greifer auf, Arm zurück in Ruhepose
    def operator_grip(self, closed: bool) -> str: ...  # nur die Backen an Ort und Stelle betätigen
    def offer_fistbump(self) -> None: ...  # gezieltes Angebot oder ValueError mit Grund
    def fistbump_ready(self) -> bool: ...  # stationär bereit; bei Handverlust ValueError
    def end_fistbump(self) -> None: ...  # an Ort und Stelle beenden
    def arm_reset(self) -> None: ...  # Motoren fest, Ruhepose, Zustand aus dem Greiferwinkel neu
    def busy(self) -> bool: ...


def _ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


class FakeRobot:
    drive_available = True
    RADIUS = 0.3
    ROOM = (8.0, 6.0)
    CAM_FOV = math.radians(70)

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.detection_fps = DETECTION_FPS_DEFAULT
        self.x, self.y, self.th = 1.0, 1.0, 0.0
        self.v = self.w = 0.0
        self.person_pos = [6.0, 4.0]
        self.person_appearance = "white_cap"
        self._follow_appearance = None
        self._follow_locked = False
        self._recipient_acquired = False
        self._released_to_recipient = False
        self.obstacles = [(4.0, 2.5, 0.4)]  # (x, y, radius)
        self.reset_tools()
        self.push_effect = 1.0  # Anteil der geplanten Drehung, der beim Schieben wirklich ankommt (Test: 0 = rutscht)
        self.arm = "home"  # home | holding | handover
        self.holding = None
        self._busy_until = 0.0
        self.manual_grip = False
        self._arm_light_enabled = None
        self.gripper_mm = (260.0, 0.0, 150.0)
        self._fist_stroke = None

    # --- Robot-Schnittstelle ---
    def drive(self, v, w):
        self.v, self.w = v, w

    def scan(self):
        out = []
        circles = self.obstacles + [(*self.person_pos, 0.25)]
        for i in range(72):
            a = math.radians(i * 5 - 180)
            dx, dy = math.cos(self.th + a), math.sin(self.th + a)
            best = 8.0
            for cx, cy, r in circles:
                t = _ray_circle(self.x, self.y, dx, dy, cx, cy, r)
                if t is not None:
                    best = min(best, t)
            for t in (-self.x / dx if dx < 0 else (self.ROOM[0] - self.x) / dx if dx > 0 else 99,
                      -self.y / dy if dy < 0 else (self.ROOM[1] - self.y) / dy if dy > 0 else 99):
                best = min(best, t)
            out.append((a, best))
        return out

    def measured_scan(self):
        return self.scan()  # In der Simulation trifft jeder Strahl die Raumgrenze oder ein Hindernis.

    def person(self):
        dx, dy = self.person_pos[0] - self.x, self.person_pos[1] - self.y
        d = math.hypot(dx, dy)
        b = _wrap(math.atan2(dy, dx) - self.th)
        return (b, d) if abs(b) < self.CAM_FOV / 2 and d < 6 else None

    def pose(self):
        return self.x, self.y, self.th

    def set_follow_appearance(self, appearance, *, lock_target=False):
        self._follow_appearance = appearance
        self._follow_locked = lock_target
        self._recipient_acquired = False
        self._released_to_recipient = False

    def has_locked_recipient(self):
        return self._recipient_acquired and not self.follow_ambiguous()

    def follow_person(self):
        if self._follow_appearance and self._follow_appearance in ("person", self.person_appearance):
            target = self.person()
            if target is not None and self._follow_locked:
                self._recipient_acquired = True
            return target
        return None

    def follow_search_ready(self):
        return self._follow_appearance is not None and self.follow_person() is None

    def follow_ambiguous(self):
        return False  # Die Simulation enthält eine einzige Person.

    def follow_image_offset(self):
        target = self.follow_person()
        return 2 * target[0] / self.CAM_FOV if target else None

    def tools(self, max_age=0):
        return dict(self.on_table)

    def skew_deg(self, name):
        import greifen
        if self.camera_table or name not in self.on_table or name not in self._tool_shapes:
            return None
        return greifen.schraeg_deg(*self.on_table[name], self._tool_shapes[name][0])

    def arm_push(self, name):
        """Simulation: dreht das Werkzeug wie geplant (STOSS_ZIEL Grad Restschräglage)."""
        import greifen
        if self.camera_table or self.busy() or self.arm != "home" or name not in self._tool_shapes:
            return False
        angle, length, width = self._tool_shapes[name]
        plan = greifen.stoss_plan((self.on_table[name][0] * 1000, self.on_table[name][1] * 1000), angle,
                                  (-length * 500, length * 500))
        if plan is None:
            return False
        self._tool_shapes[name] = ((angle + math.radians(plan[2]) * self.push_effect) % math.pi, length, width)
        self._hold(2.0)
        return True

    def grasp_problem(self, name):
        import greifen
        if self.camera_table or name not in self.on_table or name not in self._tool_shapes:
            return None
        return "skew" if greifen.schraeg_deg(*self.on_table[name], self._tool_shapes[name][0]) > greifen.MAX_SCHRAEG else None

    def set_arm_light(self, enabled: bool) -> None:
        if not isinstance(enabled, bool):
            raise ValueError("Für die Armlampe muss enabled true oder false sein.")
        self._arm_light_enabled = enabled

    def arm_light_state(self):
        return {"available": True, "enabled": self._arm_light_enabled}

    def arm_pick(self, name, x, y):
        if self.arm != "home" or self.holding is not None or self.manual_grip:
            return False
        self._picked_at = (name, self.on_table.pop(name, (x, y)))
        self.holding, self.arm = name, "holding"
        self._hold(2.5)

    def arm_place(self):
        if self.holding is None or self.arm not in ("holding", "handover"):
            return False
        name, pos = self._picked_at
        self.on_table[name] = pos
        self.holding, self.arm = None, "home"
        self._hold(2.0)
        return True

    def arm_handover(self):
        if self.holding is None or self.handover_opened():
            return
        self.arm = "handover"
        self._hold(1.5)

    def pause_handover(self):
        # Die Simulation setzt die Pose sofort; eine bereits gestartete Bewegung läuft zeitlich aus.
        pass

    def handover_opened(self):
        return self._released_to_recipient

    def arm_release(self, *, require_recipient=False):
        if require_recipient:
            from brain import ARRIVE_AT
            recipient = self.follow_person()
            if (not self._follow_locked or self.holding is None or self.handover_opened()
                    or self.follow_ambiguous() or not valid_scan(self.scan()) or recipient is None
                    or not 0 < recipient[1] <= ARRIVE_AT):
                return
            self._released_to_recipient = True
        self.holding, self.arm = None, "home"
        self.manual_grip = False
        self._hold(1.5)

    def operator_grip(self, closed):
        if self.holding is not None or self.busy() or self.arm == "fistbump" or (self.arm == "blocked" and closed):
            raise ValueError("Der Arm ist belegt.")
        self.manual_grip = closed
        if not closed and self.arm == "blocked":
            self.arm = "home"
        return "Greifer an Ort und Stelle geschlossen." if closed else "Greifer an Ort und Stelle geöffnet."

    def _seen_hand_mm(self):
        person = self.person()
        if person is None:
            return None
        angle, distance = person
        hand_distance = max(0.0, distance - 0.30) * 1000
        return (hand_distance * math.cos(angle), hand_distance * math.sin(angle), 150.0)

    def offer_fistbump(self):
        hand = self._seen_hand_mm()
        if hand is None:
            raise ValueError("Keine aktuelle Hand im Bild. Bitte die Hand zeigen.")
        if self.arm != "home" or self.holding is not None or self.busy() or self.v or self.w:
            raise ValueError("Für einen Fistbump müssen Fahrbasis und leerer Arm frei stehen.")
        distance = math.dist(hand, self.gripper_mm)
        if distance > FIST_OFFER_RANGE_MM:
            raise ValueError("Die Hand ist zu weit vom Greifer entfernt.")
        if distance < FIST_CLEARANCE_MM and not self.manual_grip:
            raise ValueError("Hand zum Schließen des leeren Greifers etwas zurücknehmen.")
        self.manual_grip = True
        # Ein fester, höchstens 20 mm langer Hub in einer Sekunde. Die Hand bestimmt
        # das Ziel nur zu Beginn und legt den restlichen Weg zum stehenden Greifer zurück.
        travel = min(20.0, max(0.0, distance - FIST_CLEARANCE_MM))
        self._fist_stroke = None
        if travel:
            target = tuple(a + (b - a) * travel / distance for a, b in zip(self.gripper_mm, hand))
            self._fist_stroke = (self.gripper_mm, target, self.clock())
        self.arm = "fistbump"

    def fistbump_ready(self):
        hand = self._seen_hand_mm()
        if hand is None or math.dist(hand, self.gripper_mm) > FIST_OFFER_RANGE_MM or self.v or self.w:
            raise ValueError("Hand verloren oder Basis bewegt.")
        if self._fist_stroke:
            start, target, stamp = self._fist_stroke
            progress = min(1.0, max(0.0, self.clock() - stamp))
            next_pos = tuple(a + (b - a) * progress for a, b in zip(start, target))
            if math.dist(hand, next_pos) < FIST_CLEARANCE_MM:
                raise ValueError("Die Hand ist der Annäherung zu nahe gekommen.")
            self.gripper_mm = next_pos
            if progress < 1:
                return False
            self._fist_stroke = None
        return True

    def arm_reset(self):
        self.end_fistbump()
        if self.arm in ("handover", "blocked"):
            self.arm = "holding" if self.holding else "home"
        self._hold(1.5)

    def end_fistbump(self):
        self._fist_stroke = None
        if self.arm == "fistbump":
            self.arm = "home"

    def busy(self):
        return self.clock() < self._busy_until

    # --- Simulation ---
    def reset_tools(self):
        self.camera_table = False
        self.on_table = {}
        self._tool_shapes = {}
        for name, (x, y, length, width) in SIM_LAYOUT.items():
            angle = math.atan2(y, x)  # radial zur Arm-Basis, wie man sie hinlegen soll
            self.on_table[name] = (x, y)
            self._tool_shapes[name] = (angle, length, width)

    def rotate_tool(self, name, delta):
        if self.camera_table or name not in self.on_table or self.busy():
            return
        angle, length, width = self._tool_shapes[name]
        self._tool_shapes[name] = ((angle + delta) % math.pi, length, width)

    def observe_table(self, centers):
        """Kamera-Snapshot für die Simulation."""
        self.camera_table = True
        self.on_table = dict(centers)

    def _hold(self, s):
        self._busy_until = self.clock() + s

    def step(self, dt):
        nx = self.x + self.v * math.cos(self.th) * dt
        ny = self.y + self.v * math.sin(self.th) * dt
        r = self.RADIUS
        hit = any(math.hypot(nx - cx, ny - cy) < r + cr for cx, cy, cr in self.obstacles + [(*self.person_pos, 0.25)])
        if not hit and r < nx < self.ROOM[0] - r and r < ny < self.ROOM[1] - r:
            self.x, self.y = nx, ny
        else:
            self.collisions = getattr(self, "collisions", 0) + 1
        self.th = _wrap(self.th + self.w * dt)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
