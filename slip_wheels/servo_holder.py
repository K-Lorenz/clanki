"""Printed C044 case holder, rear strap and strap wedge for the slip wheels.

The cradle is exported in print coordinates (u, v, w):
    module X = -13.2 - w    (axle axis, outboard is positive)
    module Y = u            (the servo tail points toward negative Y)
    module Z = -v           (up is positive)

The case front seats at w=6, or X=-19.2. The nominal horn face is
X=-17.5, inside the through opening of the cradle. The hanger tenons on
the cradle have centers at X=-17.2, Y=+/-21, and extend to Z=50.5.
Their key slots are 6.4 mm in Y and 5 mm in Z, from Z=42 to Z=47.
They use the supplied roof keepers for their height and retention.

Insert the servo case from behind the cradle, fit the horn through
the front opening, and slide the separate tail strap down over the
two posts. A thin flexible pad under the strap accommodates the case
height. Press in two tapered locking wedges until the strap sits snugly.
The motor cables leave from the unobstructed center of the servo rear.
Reference: Feetech ST-3215-C044 manufacturer drawing, pages 6 and 7.
"""

from __future__ import annotations

import manifold3d as m


TENON_U = (-21.0, 21.0)
TENON_WIDTH = 12.0
TENON_DEPTH = 8.0
CASE_FACE_W = 6.0
HORN_CLEARANCE_DIA = 34.0
STRAP_U = -29.0
STRAP_POST_V = (-18.5, 18.5)
POST_U_SIZE = 8.0
POST_V_SIZE = 7.5
POST_TOP = 57.0
WEDGE_SLOT_LOW = 45.0
WEDGE_SLOT_HIGH = 52.3
WEDGE_SLOT_WIDTH = 4.3
STRAP_HEIGHT = 5.0


def _box(x, y, z, width, depth, height):
    return m.Manifold.cube((width, depth, height)).translate((x, y, z))


def _extrude(contour, height):
    return m.CrossSection([contour]).extrude(height)


def _union(parts):
    return m.Manifold.batch_boolean(parts, m.OpType.Add)


def _along_u(contour_vw, start, width):
    """Make a solid along U from its section in the V-W plane."""
    return _extrude(contour_vw, width).rotate((0, 0, 90)).rotate((0, 90, 0)).translate((start, 0, 0))


def servo_holder():
    """Print the plate face down, with the case guide posts up."""
    contour = [
        (-39.5, -20.5), (-29.0, -33.5), (29.0, -33.5), (29.0, -17.5),
        (16.5, -17.5), (16.5, 19.8), (-10.0, 19.8), (-16.0, 23.5),
        (-37.5, 23.5), (-40.0, 21.0), (-40.0, -20.0),
    ]
    plate = _extrude(contour, CASE_FACE_W)
    cut_horn = m.Manifold.cylinder(CASE_FACE_W + 0.4, HORN_CLEARANCE_DIA / 2.0,
                                   circular_segments=120).translate((0, 0, -0.2))
    plate -= cut_horn
    supports = [plate]
    for u in TENON_U:
        supports.append(_box(u - TENON_WIDTH / 2.0, -50.5, 0.0, TENON_WIDTH, 17.15, TENON_DEPTH))

    # The long tail side guides attach straight to the front plate. The
    # short nose guides gently ramp toward the case behind the horn opening.
    tail_rail = _box(-36.0, 12.8, 5.9, 17.0, 2.7, 29.0)
    nose_section = [(17.0, 5.9), (19.0, 5.9), (19.0, 31.0),
                    (12.8, 31.0), (12.8, 12.0)]
    nose_rail = _along_u(nose_section, 5.0, 7.0)
    tail_stop = _box(-39.25, -13.25, 5.9, 3.55, 26.5, 15.0)
    nose_stop_section = [(13.0, 16.0), (18.2, 16.0), (18.2, 27.0),
                         (6.6, 27.0), (6.6, 22.4)]
    nose_stop = _along_u(nose_stop_section, 10.75, 2.0)
    supports.extend([tail_rail, tail_rail.mirror((0, 1, 0)), tail_stop,
                     nose_rail, nose_rail.mirror((0, 1, 0)),
                     nose_stop, nose_stop.mirror((0, 1, 0))])

    for v in STRAP_POST_V:
        supports.append(_box(STRAP_U - POST_U_SIZE / 2.0, v - POST_V_SIZE / 2.0,
                             5.9, POST_U_SIZE, POST_V_SIZE, POST_TOP - 5.9))

    cuts = [
        _box(u - 3.2, -47.0, -0.2, 6.4, 5.0, TENON_DEPTH + 0.4)
        for u in TENON_U
    ]
    half_slot = WEDGE_SLOT_WIDTH / 2.0
    for v in STRAP_POST_V:
        # A pitched roof removes the bridge over each horizontal wedge slot.
        wedge_window = [(v - half_slot, WEDGE_SLOT_LOW),
                        (v + half_slot, WEDGE_SLOT_LOW),
                        (v + half_slot, WEDGE_SLOT_HIGH),
                        (v, WEDGE_SLOT_HIGH + half_slot),
                        (v - half_slot, WEDGE_SLOT_HIGH)]
        cuts.append(_along_u(wedge_window, STRAP_U - POST_U_SIZE / 2.0 - 0.2,
                             POST_U_SIZE + 0.4))
    return _union(supports) - _union(cuts)


def servo_strap():
    """Print flat. Slides axially over the rear stop posts."""
    contour = [
        (-6.5, -22.0), (-4.5, -24.0), (4.5, -24.0), (6.5, -22.0),
        (6.5, 22.0), (4.5, 24.0), (-4.5, 24.0), (-6.5, 22.0),
    ]
    strap = _extrude(contour, STRAP_HEIGHT)
    openings = [
        _box(-POST_U_SIZE / 2.0 - 0.2, v - POST_V_SIZE / 2.0 - 0.2, -0.2,
             POST_U_SIZE + 0.4, POST_V_SIZE + 0.4, STRAP_HEIGHT + 0.4)
        for v in STRAP_POST_V
    ]
    return strap - _union(openings)


def servo_strap_wedge():
    """Print twice, with the thin end toward the post during assembly."""
    wedge = _extrude([(0.0, 0.0), (22.0, 0.0), (22.0, 4.6), (0.0, 7.0)], 3.9)
    # That 7 mm leg is the large end. Its ears make removal by hand possible.
    grip = _box(-4.0, 0.0, -2.0, 4.2, 7.0, 7.9)
    # Print the broad tapered side down with the pull tab wider in plan.
    grip = grip.translate((0, 0, 2.0))
    return _union([wedge, grip])


def servo_parts():
    """Return all servo pieces in the print orientation."""
    return {
        "servo_holder": servo_holder(),
        "servo_tail_strap": servo_strap(),
        "servo_strap_wedge_print_2": servo_strap_wedge(),
    }
