"""Sperrvolumen für den serienmäßigen RoArm-M2 im Greifermodus (mm, Firmware-Schulterursprung).

T104 interpoliert XYZ mit gemeinsamem Kosinusfaktor. Die Intervallrechnung umfasst
alle Zwischenwerte und unabhängige Servolaufzeiten zwischen den geprüften Gelenkgrenzen.
Sie beschreibt Sollbewegungen der serienmäßigen Mechanik; sie misst weder Schlupf noch
äußere Kräfte, bewegte Hindernisse oder ein getragenes Werkzeug. Manuelles Führen,
Firmware-Startbewegungen und andere Sender liegen außerhalb dieses Softwarefilters.
Die Maße stammen aus RoArm-M2_config.h und der Gelenkrechnung in RoArm-M2_module.h
(waveshareteam/roarm_m2, c6ccc5b). Die Serienkonturen stammen aus den ROS-Netzen
in roarm_description/meshes/roarm_m2 (waveshareteam/roarm_ws, 40dbd84).
"""

import math
from dataclasses import dataclass
from numbers import Real


class MotionDenied(ValueError):
    """Bewegung wurde nicht zur Ausführung freigegeben."""


class WorkspaceCollision(MotionDenied):
    """Das Arm-Modell überlappt einen gespeicherten Sperrbereich."""


L2 = math.hypot(236.82, 30.0)
L3 = math.hypot(280.15, 1.73)
SHOULDER_OFFSET = math.atan2(30.0, 236.82)
ELBOW_OFFSET = math.atan2(1.73, 280.15)
# Aufgerundete Hüllen der serienmäßigen M2-Netze inklusive Motorgehäusen.
UPPER_RADIUS = 65.0
FOREARM_RADIUS = 45.0
# Die bewegliche Serienbacke ist bis 75 mm von ihrem Drehpunkt (64,2 mm vor dem TCP) entfernt.
STOCK_JAW_RADIUS = 75.0
JAW_HINGE_FRACTION = 215.99 / 280.15
# Reserven für Modellabweichung sowie T1051-Koordinatenrundung und Servoauflösung.
POSE_MARGIN_RAD = math.radians(2.0)
STEP_MM = 12.0


def _value(value, label, lo, hi):
    if isinstance(value, bool) or not isinstance(value, Real) or not lo <= value <= hi or not math.isfinite(value):
        raise ValueError(f"{label}: Zahl zwischen {lo:g} und {hi:g} erforderlich.")
    return float(value)


def xyz(value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise MotionDenied("Drei endliche Armkoordinaten X/Y/Z in mm erforderlich.")
    try:
        return tuple(_value(v, "Armkoordinate (mm)", -2000, 2000) for v in value)
    except ValueError as exc:
        raise MotionDenied(str(exc)) from exc


def _elbow(d):
    return math.acos((d * d - L2 * L2 - L3 * L3) / (2 * L2 * L3)) + SHOULDER_OFFSET - ELBOW_OFFSET


def _inclination(d):
    return math.acos((d * d + L2 * L2 - L3 * L3) / (2 * d * L2))


def _joint_bounds(point, radius):
    """Schließt die gesamte XYZ-Kugel um point ein, einschließlich der Höhen-/Basiswinkel."""
    x, y, z = point
    r, d = math.hypot(x, y), math.hypot(x, y, z)
    lo, hi = d - radius, d + radius
    if r <= radius + 1e-6 or lo <= L3 - L2 + 1e-6 or hi >= L2 + L3 - 1e-6:
        raise MotionDenied("Punkt oder Weg liegt außerhalb der eindeutig erreichbaren Armstellungen.")
    b = math.atan2(y, x)
    db = math.asin(radius / r)
    elevation = math.atan2(z, r)
    dz = math.asin(radius / d)
    shoulder = (
        math.pi / 2 - elevation - dz - _inclination(lo) - SHOULDER_OFFSET,
        math.pi / 2 - elevation + dz - _inclination(hi) - SHOULDER_OFFSET,
    )
    elbow = (_elbow(hi), _elbow(lo))
    if shoulder[0] < -math.pi / 2 or shoulder[1] > math.pi / 2 or elbow[0] < 0 or elbow[1] > math.pi:
        raise MotionDenied("Punkt oder Weg überschreitet eine Gelenkgrenze des RoArm-M2.")
    return ((b - db, b + db), shoulder, elbow)


def elbow_position(tcp_mm):
    """Ellbogen im Serienmodell, bezogen auf den Schulterursprung. Bei uneindeutiger Pose ohne Modellpunkt."""
    try:
        base, shoulder, _ = _joint_bounds(xyz(tcp_mm), 0.0)
    except MotionDenied:
        return None
    angle = shoulder[0] + SHOULDER_OFFSET
    radius = L2 * math.sin(angle)
    return [radius * math.cos(base[0]), radius * math.sin(base[0]), L2 * math.cos(angle)]


def _trig(low, high, phase=0.0):
    """Wertebereich von sin(a + phase), einschließlich innerer Extrema."""
    low, high = low + phase, high + phase
    vals = [math.sin(low), math.sin(high)]
    for i in range(math.ceil((low - math.pi / 2) / math.pi), math.floor((high - math.pi / 2) / math.pi) + 1):
        vals.append((-1.0) ** i)
    return min(vals), max(vals)


def _product(a, b):
    products = [x * y for x in a for y in b]
    return min(products), max(products)


def _overlaps(a, b, pad):
    return all(
        low - pad <= other_high and high + pad >= other_low for (low, high), (other_low, other_high) in zip(a, b)
    )


@dataclass(frozen=True)
class Zone:
    name: str
    points_mm: tuple
    bounds: tuple


@dataclass(frozen=True)
class Workspace:
    zones: tuple = ()
    gripper_length_mm: float = 100.0
    gripper_width_mm: float = 80.0
    gripper_height_mm: float = 60.0
    clearance_mm: float = 15.0

    @classmethod
    def from_record(cls, record):
        if not isinstance(record, dict):
            raise ValueError("Einmessdatei muss ein Objekt sein.")
        data = record.get("arm_workspace", {})
        if not isinstance(data, dict):
            raise ValueError("Einstellungen für den Arm-Arbeitsbereich fehlen.")
        items = data.get("zones", [])
        if not isinstance(items, list) or len(items) > 32:
            raise ValueError("Bis zu 32 Sperrbereiche angeben.")
        zones = []
        for item in items:
            name = item.get("name") if isinstance(item, dict) else None
            if (
                not isinstance(name, str)
                or not 1 <= len(name.strip()) <= 80
                or any(z.name == name.strip() for z in zones)
            ):
                raise ValueError("Jeder Sperrbereich braucht einen eindeutigen Namen (1–80 Zeichen).")
            points = item.get("points_mm")
            if not isinstance(points, list) or not 2 <= len(points) <= 256:
                raise ValueError(f"{name}: 2 bis 256 räumliche Messpunkte erforderlich.")
            points = tuple(xyz(p) for p in points)
            bounds = tuple((min(axis), max(axis)) for axis in zip(*points))
            if any(lo == hi for lo, hi in bounds):
                raise ValueError(f"{name}: Der Quader muss sich in X, Y und Z ausdehnen.")
            zones.append(Zone(name.strip(), points, bounds))
        defaults = cls()
        dims = {}
        for key in ("gripper_length_mm", "gripper_width_mm", "gripper_height_mm", "clearance_mm"):
            dims[key] = _value(data.get(key, getattr(defaults, key)), key, 0, 1000)
            if key != "clearance_mm" and dims[key] == 0:
                raise ValueError("Greifermaße müssen größer als null sein.")
        return cls(tuple(zones), **dims)

    def as_dict(self):
        return {
            "zones": [{"name": z.name, "points_mm": [list(p) for p in z.points_mm]} for z in self.zones],
            "gripper_length_mm": self.gripper_length_mm,
            "gripper_width_mm": self.gripper_width_mm,
            "gripper_height_mm": self.gripper_height_mm,
            "clearance_mm": self.clearance_mm,
        }

    def check_target(self, target_xyz_mm):
        self.check_path(target_xyz_mm, target_xyz_mm)

    def check_path(self, start_xyz_mm, target_xyz_mm, *, joints=None):
        start, end = xyz(start_xyz_mm), xyz(target_xyz_mm)
        start_bounds = _joint_bounds(start, 0.0)
        yaw = (math.atan2(start[1], start[0]), math.atan2(end[1], end[0]))
        if abs(yaw[1] - yaw[0]) > math.pi:
            raise MotionDenied("Weg kreuzt den Sprung des Basiswinkels bei ±180°.")
        if joints is not None:
            if len(joints) != 3 or any(
                isinstance(j, bool)
                or not isinstance(j, Real)
                or not math.isfinite(j)
                or abs(j - b[0]) > POSE_MARGIN_RAD
                for j, b in zip(joints, start_bounds)
            ):
                raise MotionDenied("Gelenkrückmeldung passt nicht zum Modell des Seriengreifers.")
        delta = tuple(b - a for a, b in zip(start, end))
        length = math.hypot(*delta)
        steps = max(1, math.ceil(length / STEP_MM))
        limits = [list(pair) for pair in start_bounds]
        for i in range(steps):
            mid = tuple(a + d * (i + 0.5) / steps for a, d in zip(start, delta))
            section = _joint_bounds(mid, length / (2 * steps))
            for current, (lo, hi) in zip(limits, section):
                current[0], current[1] = min(current[0], lo), max(current[1], hi)
        if not self.zones:
            return
        # Auf einer Geraden ohne Achsenschnitt ist der Azimut monoton.
        limits[0] = [min(yaw), max(yaw)]
        self._check_volumes(limits)

    def _check_volumes(self, limits):
        # Unabhängige Gelenkintervalle umschließen auch unterschiedlich schnell nachlaufende Servos.
        (bl, bh), (sl, sh), (el, eh) = [(a - POSE_MARGIN_RAD, b + POSE_MARGIN_RAD) for a, b in limits]
        yaw_x, yaw_y = _trig(bl, bh, math.pi / 2), _trig(bl, bh)
        upper_r = _trig(sl + SHOULDER_OFFSET, sh + SHOULDER_OFFSET)
        upper_z = _trig(sl + SHOULDER_OFFSET, sh + SHOULDER_OFFSET, math.pi / 2)
        # Firmware-FK ohne t3rad, IK mit t3rad. Beide Konventionen einschließen.
        lower_r = _trig(sl + el - ELBOW_OFFSET, sh + eh + ELBOW_OFFSET)
        lower_z = _trig(sl + el - ELBOW_OFFSET, sh + eh + ELBOW_OFFSET, math.pi / 2)

        def box(upper, lower):
            rr = tuple(upper * L2 * a + lower * L3 * b for a, b in zip(upper_r, lower_r))
            zz = tuple(upper * L2 * a + lower * L3 * b for a, b in zip(upper_z, lower_z))
            return (_product(rr, yaw_x), _product(rr, yaw_y), zz)

        def check(bounds, radius, label):
            for zone in self.zones:
                if _overlaps(bounds, zone.bounds, radius + self.clearance_mm):
                    raise WorkspaceCollision(f"{label} oder sein Bewegungsweg berührt Sperrbereich „{zone.name}“.")

        check(((-75, 75), (-75, 75), (-140, 25)), 0, "Sockel")
        # Endpunkt-Bereiche jedes geraden Teilstücks umschließen dessen konvexe Hülle.
        for upper_link, radius, label in ((True, UPPER_RADIUS, "Oberarm"), (False, FOREARM_RADIUS, "Unterarm")):
            previous = box(0.0 if upper_link else 1.0, 0.0)
            for i in range(1, 9):
                f = i / 8
                current = box(f, 0.0) if upper_link else box(1.0, f)
                swept = [(min(a[0], b[0]), max(a[1], b[1])) for a, b in zip(previous, current)]
                check(swept, radius, label)
                previous = current
        check(box(1.0, JAW_HINGE_FRACTION), STOCK_JAW_RADIUS, "Bewegliche Backe")
        # TCP darf überall im konfigurierten Greiferquader liegen; die volle Diagonale gilt für jede Drehlage.
        check(
            box(1.0, 1.0),
            math.hypot(self.gripper_length_mm, self.gripper_width_mm, self.gripper_height_mm),
            "Greifer",
        )
