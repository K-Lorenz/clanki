"""Printed slip-journal axle, snap clip and C044 horn receiver for bench tests.

Assembly X points outboard. The wheel is at X=0..24, the horn mating face
at X=-17.5, and the axle tip at X=40. Axle print Z is 40-X. The clip at
the outer end fixes the axle's inward travel. Use PETG or nylon for the clip.
Prototype geometry only. Creep, wear and torque capacity require testing.
"""

from __future__ import annotations

from math import cos, pi, radians, sin

import manifold3d as m
import numpy as np


TIP_X = 40.0
JOURNAL_DIAMETER = 16.0
KEY_AF = 17.0
DOG_LENGTH = 14.0
DOG_WIDTH = 3.4
DOG_HEIGHT = 3.0
HORN_FACE_X = -17.5
RECEIVER_HEIGHT = 7.0
SLOT_LENGTH = 15.0
SLOT_WIDTH = 4.2
SLOT_DEPTH = 3.25
SCREW_SEAT = 2.8
CLIP_THICKNESS = 2.4
SEGMENTS = 120


def _bore(diameter: float, z_min: float, z_max: float) -> m.Manifold:
    return m.Manifold.cylinder(z_max-z_min, diameter/2, circular_segments=80).translate((0, 0, z_min))


def _capsule(length: float, width: float, height: float, z: float) -> m.Manifold:
    edge = (length-width)/2
    ends = [_bore(width, z, z+height).translate((x, 0, 0)) for x in (-edge, edge)]
    return m.Manifold.batch_boolean(ends, m.OpType.Add).hull()


def _print_z(assembly_x: float) -> float:
    return TIP_X - assembly_x


def _shaft() -> m.Manifold:
    # Sample each section with the same angles to blend the nominal round
    # journals into the hex key. The duplicate X=36 section is the clip stop.
    journal_radius = JOURNAL_DIAMETER / 2
    sections = [
        (TIP_X, journal_radius-.3), (TIP_X-.3, journal_radius),
        (36.0, journal_radius), (36.0, 6.4), (33.55, 6.4),
        (31.75, journal_radius), (24.0, journal_radius), (21.6, None),
        (2.4, None), (0.0, journal_radius), (-10.0, journal_radius),
    ]
    points = []
    triangles = []
    for axial_x, radius in sections:
        z = _print_z(axial_x)
        for i in range(SEGMENTS):
            angle = i * 2*pi / SEGMENTS
            to_normal = (angle % (pi/3))-pi/6
            r = KEY_AF/(2*cos(to_normal)) if radius is None else radius
            points.append((r*cos(angle), r*sin(angle), z))

    for band in range(len(sections)-1):
        for i in range(SEGMENTS):
            j = (i+1) % SEGMENTS
            lower = band*SEGMENTS
            upper = lower+SEGMENTS
            triangles.extend([(lower+i, lower+j, upper+j), (lower+i, upper+j, upper+i)])

    lower_center = len(points)
    points.append((0, 0, _print_z(sections[0][0])))
    upper_center = len(points)
    points.append((0, 0, _print_z(sections[-1][0])))
    last_ring = (len(sections)-1)*SEGMENTS
    for i in range(SEGMENTS):
        j = (i+1) % SEGMENTS
        triangles.extend([(lower_center, j, i), (upper_center, last_ring+i, last_ring+j)])

    return m.Manifold(m.Mesh(np.asarray(points, dtype=np.float32), np.asarray(triangles, dtype=np.uint32)))


def axle() -> m.Manifold:
    end_z = _print_z(-10.0)
    dog = _capsule(DOG_LENGTH, DOG_WIDTH, DOG_HEIGHT+.1, end_z-.1)
    return _shaft() + dog


def retention_clip() -> m.Manifold:
    outer = _bore(19.2, 0, CLIP_THICKNESS)
    inner = _bore(13.0, -.1, CLIP_THICKNESS+.1)
    opening_half_angle = radians(60)
    triangle = [(0., 0.), (20*cos(opening_half_angle), -20*sin(opening_half_angle)),
                (20*cos(opening_half_angle), 20*sin(opening_half_angle))]
    # The cut needs to extend past the outer radius at the middle of the wedge.
    opening = m.CrossSection([triangle]).extrude(CLIP_THICKNESS+.2).translate((0, 0, -.1))
    return m.Manifold.batch_boolean([outer, inner, opening], m.OpType.Subtract)


def _horn_disk(diameter: float, seat_height: float, drive_slot: bool) -> m.Manifold:
    height = RECEIVER_HEIGHT
    cuts = [_bore(7.0, -.1, height+.1)]
    for angle in range(45, 360, 90):
        dx, dy = 7*cos(radians(angle)), 7*sin(radians(angle))
        cuts.append(_bore(3.4, -.1, height+.1).translate((dx, dy, 0)))
        cuts.append(_bore(5.8, seat_height, height+.1).translate((dx, dy, 0)))
    if drive_slot:
        cuts.append(_capsule(SLOT_LENGTH, SLOT_WIDTH, SLOT_DEPTH+.1, height-SLOT_DEPTH))
    return m.Manifold.batch_boolean([_bore(diameter, 0, height), *cuts], m.OpType.Subtract)


def axle_parts(seat_height: float = SCREW_SEAT) -> dict[str, m.Manifold]:
    """Return the print-oriented assembly parts and optional hardware gauges."""
    return {
        "printed_axle_D16_AF17_x1": axle(),
        "axle_snap_clip_x1": retention_clip(),
        "C044_horn_dog_receiver_x1": _horn_disk(26.0, seat_height, True),
        "horn_5mm_fastener_gauge_seat_2p8_optional": _horn_disk(22.0, 2.8, False),
        "horn_5mm_fastener_gauge_seat_3p2_optional": _horn_disk(22.0, 3.2, False),
    }
