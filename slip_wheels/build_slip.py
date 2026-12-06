"""Printable Clanki 60 mm wheel module with two plain journals.

Run from the project root (defaults: 4 mm deck, 16.60 mm journal bore):
uv run --with manifold3d --with trimesh --with networkx --with pillow python slip_wheels/build_slip.py
Use --deck-thickness, --journal-bore or --screw-seat after measuring the real parts.
Coordinate system in assembly: X outward along axle, Y along travel, Z up.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import manifold3d as m
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "printable_wheels"))
from generate_wheels import WEB, WIDTH, core_blank, cylinder, mesh_of, union

SOCKET_AF = 17.35
ROOF_Z = 33.5
ROOF_HEIGHT = 8.0
DECK_X = -59.0
DECK_Y = (-19.0, 19.0)
CHEEK_X = (-5.3, 29.3)
CHEEK_Y = (-11.5, 11.5)
CRADLE_X = -17.2
CRADLE_Y = (-21.0, 21.0)
CHEEK_THICKNESS = 8.0
THRUST_PAD = 0.8


def box(x, y, z, width, length, height):
    return m.Manifold.cube((width, length, height)).translate((x, y, z))


def extrude(points, height, z=0.0):
    return m.CrossSection([points]).extrude(height).translate((0, 0, z))


def rounded_rect(x0, x1, y0, y1, corner):
    return [(x0 + corner, y0), (x1 - corner, y0), (x1,y0 + corner),
            (x1,y1 - corner), (x1 - corner, y1), (x0 + corner,y1),
            (x0,y1 - corner), (x0,y0 + corner)]


def tenon_hole(x, y, depth, width):
    return box(x-depth/2, y-width/2, -1.0, depth, width, ROOF_HEIGHT+2)


def deck_slot_keyway(x, y, floor):
    # House-shaped ceiling prints on the vertical frame tab without a bridge.
    half = 3.2
    outline = [(-half, 0), (half, 0), (half, 4.65), (0, 7.85), (-half, 4.65)]
    along_x = ((0,0,1,x-5), (1,0,0,y), (0,1,0,floor))
    return extrude(outline, 10.0).transform(along_x)


def roof(deck_thickness):
    roof_body = extrude(rounded_rect(-68, 37, -31, 31, 3), ROOF_HEIGHT)
    rails = [box(-43.5, y, ROOF_HEIGHT-.1, 77, 3.4, 8.1) for y in (-31, 27.6)]
    key_floor = ROOF_HEIGHT + deck_thickness + .20
    tabs = [box(DECK_X-4, y-6, ROOF_HEIGHT-.1, 8, 12, deck_thickness+11.7) for y in DECK_Y]
    cuts = [tenon_hole(x,y,8.48,12.48) for x in CHEEK_X for y in CHEEK_Y]
    cuts += [tenon_hole(CRADLE_X,y,8.40,12.40) for y in CRADLE_Y]
    cuts += [deck_slot_keyway(DECK_X,y,key_floor) for y in DECK_Y]
    return union([roof_body, *rails, *tabs]) - union(cuts)


def bearing_cheek(bore):
    # In the STL the axle bore is vertical. The same part flips for each side.
    outline = [(-9,-13.5),(9,-13.5),(16,-9),(20.5,3),(22.5,14),(22.5,ROOF_Z),
               (-22.5,ROOF_Z),(-22.5,14),(-20.5,3),(-16,-9)]
    body = extrude(outline, CHEEK_THICKNESS)
    pads = [cylinder(11.5, THRUST_PAD+.1, CHEEK_THICKNESS-.1)]
    for y in CHEEK_Y:
        pads.append(box(y-6, ROOF_Z-.15, 0, 12, 17.15, CHEEK_THICKNESS))
    cuts = [cylinder(bore/2, 11, -1)]
    # Shoulder keys run along installed axle X. Leave a slight roof clearance.
    cuts += [box(y-3.2, 41.9, -1, 6.4, 5.0, 10) for y in CHEEK_Y]
    # Entry chamfer on the outer face eases slipping the cheek over the axle.
    cuts += [m.Manifold.cylinder(.35, bore/2+.35, bore/2,
                                 circular_segments=128)]
    return union([body, *pads]) - union(cuts)


def journal_fit_sample(bore):
    blank = cylinder(11.5, CHEEK_THICKNESS + THRUST_PAD)
    cuts = [cylinder(bore/2, 10, -1), m.Manifold.cylinder(.35, bore/2+.35, bore/2,
                                                          circular_segments=128)]
    return blank - union(cuts)


def wheel():
    # Open bowl remains accessible; hollow hex tower carries torque between faces.
    tower = cylinder(11.1, WIDTH-WEB+.2, WEB-.2)
    hex_radius = SOCKET_AF / math.sqrt(3)
    hexagon = [(hex_radius * math.cos(k*math.tau/6), hex_radius * math.sin(k*math.tau/6))
               for k in range(6)]
    return union([core_blank(60), tower]) - extrude(hexagon, WIDTH+2, -1)


def keeper():
    # Push the split end through an 8 mm thick tenon. Pinch it to release.
    outline = [(-4,-5.7),(0,-5.7),(0,-2.87),(8.45,-2.87),(8.45,-3.55),
               (10.4,-3.55),(12.3,-2.6),(12.3,2.6),(10.4,3.55),(8.45,3.55),
               (8.45,2.87),(0,2.87),(0,5.7),(-4,5.7)]
    return extrude(outline, 4.5) - union([box(1.7,-.85,-1,12,1.7,7), cylinder(.87,7,-1)
                                         .translate((1.7,0,0))])


def frame_template(deck_thickness):
    # X=-44 is the marked outboard edge. Hardware lives outside the edge.
    plate = extrude(rounded_rect(-68, -44, -31, 31, 2), deck_thickness)
    return plate - union([box(DECK_X-4.34,y-6.34,-1,8.68,12.68,deck_thickness+2) for y in DECK_Y])


def export(name, solid, report):
    mesh = mesh_of(solid)
    if not mesh.is_volume or len(mesh.split(only_watertight=False)) != 1:
        raise ValueError(f"{name} must be a single watertight solid")
    if not np.isclose(mesh.bounds[0,2], 0, atol=1e-5):
        raise ValueError(f"{name} print orientation is not at Z=0")
    path = ROOT / "STL" / f"{name}.stl"
    path.parent.mkdir(exist_ok=True)
    mesh.export(path)
    saved = trimesh.load_mesh(path)
    assert saved.is_volume and np.allclose(mesh.bounds, saved.bounds, atol=1e-4)
    report[name] = {"size_mm": np.round(saved.extents,3).tolist(), "watertight": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deck-thickness", type=float, default=4.0)
    parser.add_argument("--journal-bore", type=float, default=16.60)
    parser.add_argument("--screw-seat", type=float, default=2.8)
    args = parser.parse_args()
    if not 2.0 <= args.deck_thickness <= 10.0:
        parser.error("Frame deck thickness must be 2–10 mm")
    if not 16.2 <= args.journal_bore <= 17.0:
        parser.error("Journal bore must be 16.2–17.0 mm")
    if not 2.6 <= args.screw_seat <= 3.2:
        parser.error("Horn screw seat must be 2.6–3.2 mm")
    from axle_drive import axle_parts
    from servo_holder import servo_parts

    parts = {"wheel_60mm_hex_core_x1": wheel(),
             "chassis_roof_x1": roof(args.deck_thickness),
             "journal_cheek_x2": bearing_cheek(args.journal_bore),
             "spring_keeper_key_x8": keeper(),
             "frame_slot_template_x1_optional": frame_template(args.deck_thickness),
             **{f"journal_test_bore_{bore:.2f}mm": journal_fit_sample(bore)
                for bore in (16.40,16.60,16.80)},
             **axle_parts(args.screw_seat), **servo_parts()}
    report = {}
    for name, solid in parts.items():
        export(name, solid, report)
    (ROOT / "mesh_checks.json").write_text(json.dumps({
        "deck_thickness_mm": args.deck_thickness, "journal_bore_mm": args.journal_bore,
        "horn_screw_seat_mm": args.screw_seat,
        "parts": report,
    }, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
