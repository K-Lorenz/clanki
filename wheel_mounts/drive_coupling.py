"""Printable Oldham coupling between the C044 horn and a Pololu 2693 hub.

Each plate prints with its metal mating face on the bed and its open drive
slot at the top. The rotor prints on edge, on three small flats, so the two
orthogonal tongues build without a flat overhang.

Use M3 x 5 socket heads on the C044 side and M3 x 8 socket heads on the
Pololu side as a starting point. Check actual head height, metal thread
engagement and rear protrusion on both halves. Screw heads sit below the
slot floor. The 8 mm axle end should sit flush with the Pololu mating face.
Align the two axes within 0.3 mm before inserting the rotor and keep the
nominal face gap so its ends do not push on either slot floor. This is a
prototype with limited travel, primarily for small parallel misalignment.
"""

from __future__ import annotations

from math import cos, radians, sin, sqrt

import manifold3d as m


COUPLING_PLATE_OD = 29.0
COUPLING_PLATE_HEIGHT = 10.3
COUPLING_FACE_GAP = 3.1
COUPLING_AXIAL_LENGTH = 2 * COUPLING_PLATE_HEIGHT + COUPLING_FACE_GAP
ROTOR_AXIAL_LENGTH = 9.4
SLOT_DEPTH = 3.8
SLOT_WIDTH = 4.35
SLOT_LENGTH = 21.6
TONGUE_WIDTH = 4.0
TONGUE_LENGTH = 20.0


def _bore(diameter: float, z_min: float, z_max: float) -> m.Manifold:
    return m.Manifold.cylinder(z_max - z_min, diameter / 2, circular_segments=80).translate((0, 0, z_min))


def _plate(
    pcd: float,
    bolt_count: int,
    pattern_angle: float,
    center_diameter: float,
    head_seat_height: float,
) -> m.Manifold:
    radius = COUPLING_PLATE_OD / 2
    plate = m.Manifold.revolve(
        m.CrossSection([[(0, 0), (radius - 0.3, 0), (radius, 0.3),
                        (radius, COUPLING_PLATE_HEIGHT), (0, COUPLING_PLATE_HEIGHT)]]),
        circular_segments=160,
    )
    recess = m.Manifold.cube((SLOT_LENGTH, SLOT_WIDTH, SLOT_DEPTH + 0.1)).translate(
        (-SLOT_LENGTH / 2, -SLOT_WIDTH / 2, COUPLING_PLATE_HEIGHT - SLOT_DEPTH)
    )
    upper = COUPLING_PLATE_HEIGHT + 0.1
    cuts = [_bore(center_diameter, -0.1, upper), recess]
    for index in range(bolt_count):
        angle = radians(pattern_angle + index * 360 / bolt_count)
        point = (pcd / 2 * cos(angle), pcd / 2 * sin(angle), 0)
        cuts.append(_bore(3.4, -0.1, upper).translate(point))
        cuts.append(_bore(5.8, head_seat_height, upper).translate(point))
    return m.Manifold.batch_boolean([plate, *cuts], m.OpType.Subtract)


def _rotor() -> m.Manifold:
    half_length = TONGUE_LENGTH / 2
    half_width = TONGUE_WIDTH / 2
    body_width = half_length + half_width
    body_z = 3.35
    body_height = ROTOR_AXIAL_LENGTH - 2 * body_z
    tongue_height = body_z + body_height
    bottom_tongue = m.Manifold.cube((TONGUE_LENGTH, TONGUE_WIDTH, tongue_height)).translate(
        (-half_length, -half_width, 0)
    )
    top_tongue = m.Manifold.cube((TONGUE_WIDTH, TONGUE_LENGTH, tongue_height)).translate(
        (-half_width, -half_length, body_z)
    )
    center = m.Manifold.cube((body_width, body_width, body_height)).translate(
        (-body_width / 2, -body_width / 2, body_z)
    )
    return m.Manifold.batch_boolean([bottom_tongue, center, top_tongue], m.OpType.Add)


def _print_rotor() -> m.Manifold:
    rotor = _rotor()
    q = 1 / sqrt(2)
    # Rotate 45 degrees within the rotor plane, then stand it on edge. Trim
    # 0.55 mm at the three bottom corners to provide actual build-plate area.
    upright = rotor.transform(((q, -q, 0, 0), (0, 0, -1, ROTOR_AXIAL_LENGTH / 2),
                               (q, q, 0, q * (TONGUE_LENGTH + TONGUE_WIDTH) / 2 - 0.55)))
    above_bed = m.Manifold.cube((40, 40, 30)).translate((-20, -20, 0))
    return upright ^ above_bed


def coupling_parts() -> dict[str, m.Manifold]:
    """Return the three coupling STLs in their intended print orientation."""
    return {
        "oldham_C044_horn_plate": _plate(14.0, 4, 45, 7.0, 3.1),
        "oldham_2693_axle_plate": _plate(19.05, 6, 30, 8.6, 3.4),
        "oldham_floating_rotor": _print_rotor(),
    }
