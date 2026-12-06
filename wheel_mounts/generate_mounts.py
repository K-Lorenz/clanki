"""Make the Clanki independent wheel-bearing mount and axle-hub wheel cores.

Run from the project root with:
uv run --with manifold3d --with trimesh --with networkx --with pillow python wheel_mounts/generate_mounts.py
All dimensions are millimeters. The printed parts are prototypes.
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

PLATE_HEIGHT = 9.0
PLATE_SIZE = (50.0, 46.0)
PLATE_CORNER = 5.0
RETAINER_THICKNESS = 3.5
RETAINER_BORE = 19.6
BEARING_SEAT = 22.20
SEAT_DEPTH = 7.15
PLATE_BOLTS = [(u * 18.0, v * 16.5) for u in (-1, 1) for v in (-1, 1)]
HUB_PCD = 19.05


def plate_outline(height):
    half_length = PLATE_SIZE[0] / 2
    half_width = PLATE_SIZE[1] / 2
    return m.Manifold.hull_points(np.array([
        [u * (half_length - PLATE_CORNER) + PLATE_CORNER * math.cos(angle),
         v * (half_width - PLATE_CORNER) + PLATE_CORNER * math.sin(angle), z]
        for u in (-1, 1) for v in (-1, 1) for z in (0, height)
        for angle in (k * math.tau / 64 for k in range(64))
    ]))


def through_pattern(height):
    return [cylinder(2.75, height + 2, -1, 80).translate((x, y, 0))
            for x, y in PLATE_BOLTS]


def seat_cuts(diameter):
    # Pocket opens upward on the print bed. The lower lip supports the outer race.
    return [cylinder(RETAINER_BORE / 2, PLATE_HEIGHT + 2, -1),
            cylinder(diameter / 2, SEAT_DEPTH + 1, PLATE_HEIGHT - SEAT_DEPTH),
            m.Manifold.cylinder(.35, diameter / 2, diameter / 2 + .35,
                                circular_segments=256).translate((0, 0, PLATE_HEIGHT - .35))]


def bearing_plate(diameter):
    return plate_outline(PLATE_HEIGHT) - union([*seat_cuts(diameter), *through_pattern(PLATE_HEIGHT)])


def keeper():
    return plate_outline(RETAINER_THICKNESS) - union([
        cylinder(RETAINER_BORE / 2, RETAINER_THICKNESS + 2, -1),
        *through_pattern(RETAINER_THICKNESS)])


def fit_sample(diameter):
    return cylinder(15.0, PLATE_HEIGHT) - union(seat_cuts(diameter))


def axle_wheel(diameter):
    # Pololu #2693 flat face, six M3 fasteners and clearance for the end of the shaft.
    holes = [cylinder(4.3, WIDTH + 2, -1)]
    for angle in (k * math.tau / 6 for k in range(6)):
        center = (HUB_PCD / 2 * math.cos(angle), HUB_PCD / 2 * math.sin(angle), 0)
        holes.append(cylinder(1.7, WIDTH + 2, -1, 64).translate(center))
        # Clear the screw head and driver above the web if a rib crosses a bolt position.
        holes.append(cylinder(4.0, WIDTH, WEB, 64).translate(center))
    return core_blank(diameter) - union(holes)


def export(name, solid, report):
    mesh = mesh_of(solid)
    if not mesh.is_volume or len(mesh.split(only_watertight=False)) != 1:
        raise ValueError(f"{name} must be a single watertight solid")
    if not np.isclose(mesh.bounds[0, 2], 0, atol=1e-5):
        raise ValueError(f"{name} is not oriented on Z=0")
    stl = ROOT / "STL" / f"{name}.stl"
    stl.parent.mkdir(exist_ok=True)
    mesh.export(stl)
    saved = trimesh.load_mesh(stl)
    assert saved.is_volume and np.allclose(mesh.bounds, saved.bounds, atol=1e-4)
    report[name] = {"size_mm": np.round(saved.extents, 3).tolist(),
                    "volume_cm3": round(saved.volume / 1000, 3), "watertight": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bearing-seat", type=float, default=BEARING_SEAT,
                        help="Measured pocket diameter for the two bearing plates (mm).")
    args = parser.parse_args()
    if not 22.0 <= args.bearing_seat <= 22.6:
        parser.error("Bearing seat must be between 22.0 and 22.6 mm.")
    from drive_coupling import coupling_parts
    from servo_bracket import servo_bracket, servo_strap

    parts = {
        "bearing_plate_608_x2": bearing_plate(args.bearing_seat),
        "bearing_outer_keeper_x1": keeper(),
        **{f"test_fit_608_{size:.2f}mm": fit_sample(size) for size in (22.10, 22.20, 22.30)},
        **{f"axle_wheel_{diameter}mm_core_x1": axle_wheel(diameter) for diameter in (60, 80, 100, 120)},
        **coupling_parts(),
        "servo_mount_C044_x1": servo_bracket(),
        "servo_cradle_strap_x1": servo_strap(),
    }
    report = {}
    for name, solid in parts.items():
        export(name, solid, report)
    (ROOT / "mesh_checks.json").write_text(json.dumps({
        "bearing_seat_mm": args.bearing_seat, "parts": report,
    }, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
