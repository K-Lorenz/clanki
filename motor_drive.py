"""Validate drive roles and translate chassis inputs into servo commands."""

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from math import isfinite

from motor_bus import COUNTS_PER_TURN, MAX_RPM, POSITION_MODE, ROTATION_MODE, ST3215, Motor


Address = tuple[str, int]


class DriveMode(StrEnum):
    DRIVE = "drive"
    TURN = "turn"
    STEER = "steer"


class DriveRole(StrEnum):
    LEFT = "left"
    RIGHT = "right"
    STEERING = "steering"


DRIVE_MODE_LABELS = {
    DriveMode.DRIVE: "Fahren + Lenken",
    DriveMode.TURN: "Auf der Stelle drehen",
    DriveMode.STEER: "Nur lenken",
}
DRIVE_ROLE_LABELS = {
    DriveRole.LEFT: "Linkes Rad",
    DriveRole.RIGHT: "Rechtes Rad",
    DriveRole.STEERING: "Lenkservo",
}
WHEEL_ROLES = {DriveRole.LEFT, DriveRole.RIGHT}


@dataclass(frozen=True)
class DriveAssignment:
    address: Address
    role: DriveRole
    reversed: bool


@dataclass(frozen=True)
class DriveSetup:
    mode: DriveMode
    assignments: tuple[DriveAssignment, ...]
    rpm: float
    steering_center: float
    steering_left: float
    steering_right: float


@dataclass(frozen=True)
class DriveCommand:
    kind: str
    value: float
    rpm: float
    hold: bool


def required_assignments(setup: DriveSetup) -> tuple[DriveAssignment, ...]:
    if setup.mode == DriveMode.DRIVE:
        return setup.assignments
    if setup.mode == DriveMode.TURN:
        return tuple(assignment for assignment in setup.assignments if assignment.role in WHEEL_ROLES)
    if setup.mode == DriveMode.STEER:
        return tuple(assignment for assignment in setup.assignments if assignment.role == DriveRole.STEERING)
    raise ValueError("Unbekannter Fahrmodus.")


def _steering_angle(setup: DriveSetup, assignment: DriveAssignment, turn: int) -> float:
    offsets = {-1: -setup.steering_left, 0: 0, 1: setup.steering_right}
    offset = offsets[(turn > 0) - (turn < 0)]
    return setup.steering_center + (-offset if assignment.reversed else offset)


def _validate_steering(setup: DriveSetup, assignment: DriveAssignment, motor: Motor, name: str) -> None:
    if motor.mode != POSITION_MODE:
        raise ValueError(f"{name} braucht den Winkelmodus.")
    low, high = motor.min_position, motor.max_position
    if not 0 <= low < high < COUNTS_PER_TURN or not low <= motor.position <= high:
        raise ValueError(f"{name} meldet ungültige Winkelgrenzen oder eine Position außerhalb des Bereichs.")
    center, left, right = setup.steering_center, setup.steering_left, setup.steering_right
    if not all(map(isfinite, (center, left, right))) or left <= 0 or right <= 0:
        raise ValueError("Lenkmitte und positive Ausschläge links und rechts eingeben.")
    angles = tuple(_steering_angle(setup, assignment, turn) for turn in (-1, 0, 1))
    if not all(0 <= angle <= 360 for angle in angles):
        raise ValueError(f"Lenkmitte und Ausschläge für {name} müssen zwischen 0 und 360° liegen.")
    # Match the servo command's rounding, including 360° at the last encoder count.
    targets = {min(COUNTS_PER_TURN - 1, round(angle * COUNTS_PER_TURN / 360)) for angle in angles}
    if not all(low <= target <= high for target in targets):
        raise ValueError(f"Lenkmitte oder Ausschlag liegt außerhalb der Winkelgrenzen von {name}.")
    if len(targets) != 3:
        raise ValueError("Lenkausschläge müssen mindestens einen Encoderschritt ergeben.")


def validate_setup(setup: DriveSetup, motors: Mapping[Address, Motor]) -> None:
    if not isfinite(setup.rpm) or not 0 < setup.rpm <= MAX_RPM:
        raise ValueError(f"Drehzahl über 0 bis {MAX_RPM} U/min eingeben.")

    used = set()
    roles = set()
    address_error = "Für jede Rolle einen COM-Port und eine gültige Bus-ID auswählen."
    for assignment in setup.assignments:
        if not isinstance(assignment.address, tuple) or len(assignment.address) != 2:
            raise ValueError(address_error)
        port, motor_id = assignment.address
        if not isinstance(port, str) or not port.strip() or type(motor_id) is not int or not 0 <= motor_id <= 253:
            raise ValueError(address_error)
        key = (port.strip().upper(), motor_id)
        if key in used:
            raise ValueError(f"{key[0]} / Motor {motor_id} ist mehrfach zugeordnet.")
        used.add(key)
        if assignment.role not in DRIVE_ROLE_LABELS:
            raise ValueError("Unbekannte Motorrolle.")
        if assignment.role == DriveRole.STEERING and DriveRole.STEERING in roles:
            raise ValueError("Nur einen Lenkservo zuordnen.")
        roles.add(assignment.role)

    required = required_assignments(setup)
    if setup.mode == DriveMode.DRIVE and not roles & WHEEL_ROLES:
        raise ValueError("Mindestens einen Antriebsmotor zuordnen.")
    if setup.mode == DriveMode.TURN and not WHEEL_ROLES <= roles:
        raise ValueError("Für die Drehung mindestens ein linkes und ein rechtes Rad zuordnen.")
    if setup.mode == DriveMode.STEER and DriveRole.STEERING not in roles:
        raise ValueError("Einen Lenkservo zuordnen.")

    for assignment in required:
        port, motor_id = assignment.address
        name = f"{port} / Motor {motor_id}"
        motor = motors.get(assignment.address)
        if motor is None:
            raise ValueError(f"Keine aktuelle Rückmeldung von {name}.")
        if motor.id != motor_id or motor.model != ST3215 or motor.resolution != 1:
            raise ValueError(f"{name} braucht ein ST3215 mit Standardauflösung und passender Bus-ID.")
        if motor.status:
            raise ValueError(f"{name} meldet Fehler 0x{motor.status:02X}.")
        limit = motor.temperature_limit
        if not isfinite(motor.temperature) or (limit is not None and motor.temperature >= limit):
            raise ValueError(f"{name} meldet eine ungültige Temperatur oder hat das Temperaturlimit erreicht.")
        if not 5 <= motor.voltage <= 8.4:
            raise ValueError(f"{name} meldet {motor.voltage:g} V. Erlaubt sind 5,0 bis 8,4 V.")
        speed_unit = 1 if motor.phase & 4 else 50
        if not round(setup.rpm * COUNTS_PER_TURN / (60 * speed_unit)):
            minimum = f"{speed_unit * 60 / COUNTS_PER_TURN:.3f}".replace(".", ",")
            raise ValueError(f"Für {name} mindestens {minimum} U/min einstellen.")
        if assignment.role == DriveRole.STEERING:
            _validate_steering(setup, assignment, motor, name)
        elif motor.mode != ROTATION_MODE or motor.min_position or motor.max_position:
            raise ValueError(f"{name} braucht den Umdrehungsmodus mit aufgehobenen Winkelgrenzen.")


def drive_commands(setup: DriveSetup, throttle: int, turn: int, *,
                   center_steering: bool) -> dict[Address, DriveCommand]:
    required = required_assignments(setup)
    roles = {assignment.role for assignment in required}
    differential = DriveRole.STEERING not in roles and WHEEL_ROLES <= roles
    inside = DriveRole.RIGHT if turn > 0 else DriveRole.LEFT
    turn_direction = (turn > 0) - (turn < 0)
    travel = (throttle > 0) - (throttle < 0)
    commands = {}
    for assignment in required:
        if assignment.role == DriveRole.STEERING:
            if turn or center_steering:
                target = _steering_angle(setup, assignment, turn)
                commands[assignment.address] = DriveCommand("angle", target, setup.rpm, True)
            continue
        if setup.mode == DriveMode.TURN:
            direction = turn_direction if assignment.role == DriveRole.LEFT else -turn_direction
        elif differential and turn and assignment.role == inside:
            continue
        else:
            direction = travel
        if direction:
            value = -direction if assignment.reversed else direction
            commands[assignment.address] = DriveCommand("turns", value, setup.rpm, False)
    return commands
