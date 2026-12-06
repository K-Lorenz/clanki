"""Case cradle and clamp strap for the Clanki ST-3215-C044 wheel module.

Units are millimetres. The spindle/horn axis is local Z through (0, 0).
The servo tail faces -X. Both pieces print face down in this coordinate
system. Mount the cradle on four adjustable M5 rods through the chassis
side panel. Rod centers are X = -45 and +31, Y = +/-18.5. The cradle has
7 mm clearance holes for alignment with washers, 5.5 mm panel holes
are suitable when drilled from a common template.

The Feetech drawing shows a 45.23 x 24.73 mm case and a driven shaft
12.5 mm from the case midpoint. The drawing has no external mounting
ears. The cradle captures the case and the rear strap clamps it without
disturbing the servo case screws.

Seat the case with its output through the 36 mm central opening. Use
two M4 through bolts/nuts to clamp the separate strap around the tail.
Fit thin rubber pads and tighten just enough to retain the case. Verify
the actual case contours, cable access and horn clearance before drilling
the chassis. This cradle carries drive reaction torque only.
"""

from __future__ import annotations

import manifold3d as m


STANDOFF_X = (-45.0, 31.0)
STANDOFF_Y = (-18.5, 18.5)
STANDOFF_HOLE = 7.0
STRAP_X = -29.0
STRAP_Y = (-18.5, 18.5)
STRAP_HOLE = 4.5
PLATE_THICKNESS = 6.0
COUPLER_CLEARANCE = 36.0


def _box(x, y, z, width, depth, height):
    return m.Manifold.cube((width, depth, height)).translate((x, y, z))


def _round_cut(x, y, radius, height):
    return m.Manifold.cylinder(height + 2.0, radius, circular_segments=96).translate((x, y, -1.0))


def _extrude(contour, height):
    return m.CrossSection([contour]).extrude(height)


def _union(parts):
    return m.Manifold.batch_boolean(parts, m.OpType.Add)


def servo_bracket():
    """Print the flat plate on the bed with the case locating pads up."""
    chamfered_plate = [
        (-49.0, -24.0), (35.0, -24.0), (38.0, -21.0), (38.0, 21.0),
        (35.0, 24.0), (-49.0, 24.0), (-52.0, 21.0), (-52.0, -21.0),
    ]
    plate = _extrude(chamfered_plate, PLATE_THICKNESS)

    # Tail location. The rectangular case has about 0.7 mm total side clearance.
    # Short pads leave room for the original case hardware and the power cable.
    tail_rail = _box(-36.0, 12.75, 5.9, 17.0, 3.75, 9.0)
    tail_stop = _box(-39.25, -13.4, 5.9, 3.6, 26.8, 7.0)

    # A ramp brings each front pad inward from the rim of the horn opening
    # over six mm of Z. The nose is narrower than its case envelope here.
    front_profile = [(16.6, 5.9), (20.0, 5.9), (20.0, 17.0),
                     (12.75, 17.0), (12.75, 11.9)]
    front_rail = _extrude(front_profile, 6.0).rotate((0, 0, 90)).rotate((0, 90, 0))
    front_rail = front_rail.translate((7.0, 0.0, 0.0))
    # Reach across the case's narrower nose, well above the rotating parts.
    # The inward stroke is supported by a 45 degree print ramp.
    stop_profile = [(12.6, 13.0), (17.75, 13.0), (17.75, 23.0),
                    (6.6, 23.0), (6.6, 19.0)]
    front_stop = _extrude(stop_profile, 2.25).rotate((0, 0, 90)).rotate((0, 90, 0))
    front_stop = front_stop.translate((10.75, 0.0, 0.0))

    cradle = _union([plate, tail_rail, tail_rail.mirror((0, 1, 0)), tail_stop,
                     front_rail, front_rail.mirror((0, 1, 0)),
                     front_stop, front_stop.mirror((0, 1, 0))])
    holes = [_round_cut(0.0, 0.0, COUPLER_CLEARANCE / 2.0, PLATE_THICKNESS)]
    holes += [_round_cut(x, y, STANDOFF_HOLE / 2.0, PLATE_THICKNESS)
              for x in STANDOFF_X for y in STANDOFF_Y]
    holes += [_round_cut(STRAP_X, y, STRAP_HOLE / 2.0, 18.0)
              for y in STRAP_Y]
    return cradle - _union(holes)


def servo_strap():
    """Print flat, then clamp across the servo tail with thin rubber pads."""
    width = 12.0
    half_length = 24.0
    chamfer = 2.0
    thickness = 6.0
    contour = [(-width / 2.0 + chamfer, -half_length),
               (width / 2.0 - chamfer, -half_length),
               (width / 2.0, -half_length + chamfer),
               (width / 2.0, half_length - chamfer),
               (width / 2.0 - chamfer, half_length),
               (-width / 2.0 + chamfer, half_length),
               (-width / 2.0, half_length - chamfer),
               (-width / 2.0, -half_length + chamfer)]
    strap = _extrude(contour, thickness)
    return strap - _union([_round_cut(0, y, STRAP_HOLE / 2.0, thickness)
                           for y in STRAP_Y])
