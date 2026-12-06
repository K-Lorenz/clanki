"""Printable Feetech ST-3215-C044 mount and metal-horn drive adapter (mm).

Feetech product specification, pp. 6–7:
https://files.seeedstudio.com/products/Feetech/101090141_Feetech_ST-3215-C044_Datasheet.pdf
"""

from __future__ import annotations

from math import cos, pi, sin, sqrt

import manifold3d as m


FLANGE_THICKNESS = 6.0
FLANGE_SIZE = (80.0, 54.0)
FLANGE_HOLES = (68.0, 42.0)
BRACKET_DEPTH = 88.8
SERVO_FACE_DEPTH = 49.8  # Front case surface at the tail, away from the output.
SERVO_FRONT_X = 10.8  # Shaft-to-end from drawing, plus assembly clearance.
SERVO_REAR_X = -35.8
SERVO_HALF_WIDTH = 12.85
RETAINER_X = -27.0
RETAINER_Y = 18.5
RETAINER_THICKNESS = 5.0
HORN_POCKET_DIA = 20.30
HORN_POCKET_DEPTH = 0.6
HORN_ADAPTER_HEIGHT = 10.5
SHAFT_HEAD_SEAT = 7.6  # Distance from the adapter horn-side lip to head seat.


def _box(x, y, z, width, depth, height):
    return m.Manifold.cube((width, depth, height)).translate((x, y, z))


def _cylinder(x, y, z, radius, height):
    return m.Manifold.cylinder(height, radius, circular_segments=80).translate((x, y, z))


def _union(parts):
    return m.Manifold.batch_boolean(parts, m.OpType.Add)


def _extrude_xz(points, y_min, y_max):
    return (m.CrossSection([points]).extrude(y_max - y_min)
            .rotate((90, 0, 0)).translate((0, y_max, 0)))


def _extrude_yz(points, x_min, x_max):
    return (m.CrossSection([points]).extrude(x_max - x_min)
            .rotate((90, 0, 90)).translate((x_min, 0, 0)))


def servo_bracket():
    """Print flange down, then mount with the flange against the lower plate."""
    flange = _box(-40, -27, 0, *FLANGE_SIZE, FLANGE_THICKNESS)
    flange -= _cylinder(0, 0, -0.1, 17.25, FLANGE_THICKNESS + 0.2)

    # Open-sided bay for the shaft coupling and its clamp screws.
    left = _extrude_yz([(17, 5.9), (24, 5.9), (24, BRACKET_DEPTH),
                       (SERVO_HALF_WIDTH, BRACKET_DEPTH), (SERVO_HALF_WIDTH, SERVO_FACE_DEPTH),
                       (17, 45.4)], -39.5, 15.5)
    front_stop = _extrude_yz([(13.1, SERVO_FACE_DEPTH), (13.1, 83), (8.5, 83), (8.5, 54.4)],
                              SERVO_FRONT_X, 15.4)
    left += front_stop

    # The upper-facing tail pads support the case. The printed wedge needs no support.
    tail_shelf = _extrude_xz([(-39.5, 5.88), (-36, 5.88), (-20, SERVO_FACE_DEPTH),
                              (-39.5, SERVO_FACE_DEPTH)], -18, 18)
    rear_stop = _box(-39.2, -17.8, SERVO_FACE_DEPTH - 0.1, 39.2 + SERVO_REAR_X, 35.6, 33.3)
    bracket = _union([flange, left, left.mirror((0, 1, 0)), tail_shelf, rear_stop])

    cuts = []
    for x in (-FLANGE_HOLES[0] / 2, FLANGE_HOLES[0] / 2):
        for y in (-FLANGE_HOLES[1] / 2, FLANGE_HOLES[1] / 2):
            cuts.append(_cylinder(x, y, -0.1, 2.25, 6.2))
            cuts.append(_cylinder(x, y, 6.0, 6.5, 7.1))
            cuts.append(m.Manifold.cylinder(6.6, 6.5, 0, circular_segments=80)
                        .translate((x, y, 13)))

    # M4 nuts load from the sides. The pitched ceilings print without a bridge.
    nut_slot = _extrude_xz([(RETAINER_X - 3.7, 79.0), (RETAINER_X + 3.7, 79.0),
                            (RETAINER_X + 3.7, 82.5), (RETAINER_X, 86.4),
                            (RETAINER_X - 3.7, 82.5)], 14.15, 24.15)
    for sign in (-1, 1):
        cuts.append(_cylinder(RETAINER_X, sign * RETAINER_Y, 78.9, 2.25, BRACKET_DEPTH - 78.8))
        cuts.append(nut_slot if sign > 0 else nut_slot.mirror((0, 1, 0)))

    return bracket - _union(cuts)


def servo_retainer():
    """Print flat. Fit under the servo's cable-free tail with a thin shim."""
    retainer = _box(RETAINER_X - 5.5, -24, 0, 11, 48, RETAINER_THICKNESS)
    return retainer - _union([
        _cylinder(RETAINER_X, y, -0.1, 2.25, RETAINER_THICKNESS + 0.2)
        for y in (-RETAINER_Y, RETAINER_Y)
    ])


def horn_adapter():
    """Print shaft side down, with the original metal horn's pocket open upward."""
    # The four screws fasten to the original driven horn. A standard M5 hex head
    # is captive between this adapter and the horn; the bolt's shank drives the coupler.
    perimeter = _cylinder(0, 0, 0, 14.5, HORN_ADAPTER_HEIGHT)
    cuts = [_cylinder(0, 0, -0.1, HORN_POCKET_DIA / 2, HORN_POCKET_DEPTH + 0.1),
            _cylinder(0, 0, -0.1, 2.65, HORN_ADAPTER_HEIGHT + 0.2)]

    hex_radius = 8.3 / sqrt(3)  # 8 mm across flats, plus print clearance.
    hexagon = [(hex_radius * cos(pi / 12 + i * pi / 3), hex_radius * sin(pi / 12 + i * pi / 3))
               for i in range(6)]
    cuts.append(m.CrossSection([hexagon]).extrude(SHAFT_HEAD_SEAT + 0.1).translate((0, 0, -0.1)))

    for x, y in ((7, 0), (0, 7), (-7, 0), (0, -7)):
        cuts.append(_cylinder(x, y, -0.1, 1.7, HORN_ADAPTER_HEIGHT + 0.2))
        # Flat seat for a standard M3 socket-head screw in each short counterbore.
        cuts.append(_cylinder(x, y, 6.5, 3.1, HORN_ADAPTER_HEIGHT - 6.4))

    disc = perimeter - _union(cuts)
    return disc.rotate((180, 0, 0)).translate((0, 0, HORN_ADAPTER_HEIGHT))
