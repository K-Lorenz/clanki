"""Robot-Schnittstelle (Team-Vertrag) + FakeRobot für die Simulation.

Alle Methoden kehren sofort zurück; lange Aktionen (Tisch, Arm) laufen im
Hintergrund, `busy()` sagt, ob noch etwas läuft. Einheiten: m, rad, s.
"""
import math
import time
from typing import Protocol

TOOLS = ["screwdriver", "wrench", "t_wrench", "ratchet", "pump_pliers", "pliers"]
TABLE_LEVELS = ["low", "grab", "handover"]


class Robot(Protocol):
    def drive(self, v: float, w: float) -> None: ...  # m/s vorwärts, rad/s links
    def scan(self) -> list[tuple[float, float]]: ...  # LiDAR: [(winkel, distanz)], 0 = vorn
    def person(self) -> tuple[float, float] | None: ...  # verfolgte Person: (winkel, distanz) oder None
    def lock_person(self, bearing: float | None = None) -> bool: ...  # neues Ziel: nächste Person bzw. die in Richtung bearing
    def tools(self, max_age: float = 0) -> dict[str, tuple[float, float]]: ...  # Tischkamera: name -> (x, y) in Arm-Koordinaten; max_age: so alt (s) darf ein gemerktes Ergebnis sein
    def table(self, level: str) -> None: ...  # einer von TABLE_LEVELS
    def arm_pick(self, name: str, x: float, y: float) -> None: ...
    def arm_handover(self) -> None: ...
    def arm_release(self) -> None: ...  # Greifer auf, Arm zurück in Ruhepose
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
    RADIUS = 0.3
    ROOM = (8.0, 6.0)
    CAM_FOV = math.radians(70)

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.x, self.y, self.th = 1.0, 1.0, 0.0
        self.v = self.w = 0.0
        self.person_pos = [6.0, 4.0]
        self.obstacles = [(4.0, 2.5, 0.4)]  # (x, y, radius)
        self.on_table = {t: (0.15 + 0.04 * i, -0.15 + 0.06 * i) for i, t in enumerate(TOOLS)}
        self.level = "low"
        self.arm = "home"  # home | holding | handover
        self.holding = None
        self._busy_until = 0.0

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

    def person(self):
        dx, dy = self.person_pos[0] - self.x, self.person_pos[1] - self.y
        d = math.hypot(dx, dy)
        b = _wrap(math.atan2(dy, dx) - self.th)
        return (b, d) if abs(b) < self.CAM_FOV / 2 and d < 6 else None

    def lock_person(self, bearing=None):
        return True  # die Sim kennt nur eine Person

    def tools(self, max_age=0):
        return dict(self.on_table)

    def table(self, level):
        assert level in TABLE_LEVELS, level
        self.level = level
        self._hold(2.0)

    def arm_pick(self, name, x, y):
        self.on_table.pop(name, None)
        self.holding, self.arm = name, "holding"
        self._hold(2.5)

    def arm_handover(self):
        self.arm = "handover"
        self._hold(1.5)

    def arm_release(self):
        self.holding, self.arm = None, "home"
        self._hold(1.5)

    def busy(self):
        return self.clock() < self._busy_until

    # --- Simulation ---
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
