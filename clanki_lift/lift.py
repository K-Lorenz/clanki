"""Clanki vertical lift, millimeters. Run this file to export bed-oriented STLs.

uv run --with manifold3d --with trimesh --with scipy python lift.py
"""

from __future__ import annotations

import json
from math import cos, radians, sin
from pathlib import Path

import manifold3d as m
import trimesh


ROOT = Path(__file__).resolve().parent
SEGMENTS = 80
RAIL_PITCH = 116.0
ROD_CLEARANCE = 12.35
LINEAR_BEARING_SEAT = 21.35
SCREW_BEARING_SEAT = 22.25
CARRIAGE_LENGTH = 80.0
ARM_TRAY_WIDTH = 154.0
ARM_TRAY_DEPTH = 140.0
ARM_PLATE_CENTER_Y = 78.0  # distance forward from the tray's rear edge
ARM_HOLE_PITCH = 34.0


def block(x, y, z, width, depth, height):
    return m.Manifold.cube((width, depth, height)).translate((x, y, z))


def round_hole(x, y, z, diameter, height):
    return m.Manifold.cylinder(height, diameter / 2, circular_segments=SEGMENTS).translate((x, y, z))


def rounded_block(x, y, z, width, depth, height, radius):
    center = m.CrossSection.square((width - 2 * radius, depth - 2 * radius), center=True)
    perimeter = center.offset(radius, m.JoinType.Round, circular_segments=SEGMENTS)
    return perimeter.extrude(height).translate((x + width / 2, y + depth / 2, z))


def union(solids):
    return m.Manifold.batch_boolean(solids, m.OpType.Add)


def slot(x, y, z, diameter, center_travel, height):
    left = round_hole(x - center_travel / 2, y, z, diameter, height)
    right = round_hole(x + center_travel / 2, y, z, diameter, height)
    return (left + right).hull()


def horizontal_hole(x, y, z, diameter, depth):
    # Replace the unsupported circular ceiling with two printable 45-degree faces.
    radius = diameter / 2
    angles = [45 - i * 270 / 60 for i in range(61)]
    arc = [(radius * cos(radians(a)), radius * sin(radians(a))) for a in angles]
    profile = m.CrossSection([list(reversed([*arc, (0, radius * 2**0.5)]))])
    return profile.extrude(depth).rotate((90, 0, 0)).translate((x, y, z))


def gusset(x, y, z, thickness, leg_y, leg_z):
    # For extrusion along X, the sketch's local X and Y become Y and Z.
    section = m.CrossSection([[(0, 0), (leg_y, 0), (0, leg_z)]])
    return section.extrude(thickness).rotate((90, 0, 90)).translate((x, y, z))


def rail_head():
    """Print twice. Same rail coordinates and bearing pocket on both ends."""
    base = rounded_block(-82, -46, 0, 164, 77, 20, 3)
    mast_flange = block(-79, -46, 19.8, 158, 10, 28.2)
    braces = [gusset(x, -36.2, 19.8, 5, 23, 24) for x in (-77, 72)]
    cuts = [round_hole(x, 0, -1, ROD_CLEARANCE, 22) for x in (-RAIL_PITCH / 2, RAIL_PITCH / 2)]
    cuts += [round_hole(0, 0, -1, 13.2, 22), round_hole(0, 0, 12.8, SCREW_BEARING_SEAT, 8.2)]
    cuts += [round_hole(x, y, -1, 4.5, 22) for x in (-15, 15) for y in (-15, 15)]
    cuts += [round_hole(x, y, -1, 4.5, 22) for x in (-34, 34) for y in (-21, 21)]
    cuts += [horizontal_hole(x, -35, z, 5.5, 12) for x in (-62, 62) for z in (25, 40)]
    return union([base, mast_flange, *braces]) - union(cuts)


def screw_bearing_keeper():
    plate = rounded_block(-20, -20, 0, 40, 40, 4, 3)
    cuts = [round_hole(0, 0, -1, 18.5, 6)]
    cuts += [round_hole(x, y, -1, 4.5, 6) for x in (-15, 15) for y in (-15, 15)]
    return plate - union(cuts)


def carriage():
    towers = [rounded_block(x - 24, -16, 0, 48, 32, CARRIAGE_LENGTH, 6)
              for x in (-RAIL_PITCH / 2, RAIL_PITCH / 2)]
    web = rounded_block(-77, 11, 0, 154, 14, CARRIAGE_LENGTH, 3)
    cuts = []
    for guide_x in (-RAIL_PITCH / 2, RAIL_PITCH / 2):
        cuts.append(round_hole(guide_x, 0, -1, LINEAR_BEARING_SEAT, CARRIAGE_LENGTH + 2))
        for offset in (-17, 17):
            cuts.append(round_hole(guide_x + offset, 0, -1, 4.5, CARRIAGE_LENGTH + 2))
    cuts += [horizontal_hole(x, 26, z, 5.6, 16) for x in (-30, 30) for z in (23, 61)]
    cuts += [round_hole(x, 18, -1, 5.4, 9.5) for x in (-16, 16)]
    return union([*towers, web]) - union(cuts)


def linear_bearing_keeper():
    plate = rounded_block(-24, -15.5, 0, 48, 31, 4, 5)
    cuts = [round_hole(0, 0, -1, 13.2, 6)]
    cuts += [round_hole(x, 0, -1, 4.5, 6) for x in (-17, 17)]
    return plate - union(cuts)


def linear_bearing_spacer():
    return round_hole(0, 0, 0, 20.8, 19.8) - round_hole(0, 0, -1, 14, 22)


def nut_plate():
    """For a round Ø22 flange with four plain holes on a Ø16 pitch circle."""
    plate = rounded_block(-23, -15, 0, 46, 40, 9, 3)
    cuts = [round_hole(0, 0, -1, 11.4, 11)]
    for angle in (45, 135, 225, 315):
        cuts.append(round_hole(8 * cos(radians(angle)), 8 * sin(radians(angle)), -1, 3.5, 11))
    cuts += [slot(x, 18, -1, 5.2, 1.4, 11) for x in (-16, 16)]
    return plate - union(cuts)


def tray_blank(width=ARM_TRAY_WIDTH, depth=ARM_TRAY_DEPTH, flange_height=66):
    """Print with the arm contact surface down. Flip over to install."""
    deck = rounded_block(-width / 2, 0, 0, width, depth, 10, 4)
    flange = rounded_block(-width / 2 + 5, 0, 9.8, width - 10, 11, flange_height - 9.8, 2)
    braces = [gusset(x, 10.8, 9.8, 8, 55, 53) for x in (-width / 2 + 14, width / 2 - 22)]
    cuts = [horizontal_hole(x, 12, z, 5.6, 13) for x in (-30, 30) for z in (19, 57)]
    return union([deck, flange, *braces]) - union(cuts)


def arm_tray():
    # Waveshare RoArm-M2-S STEP, stock multifunction base A. The four holes
    # are centered on the plate envelope, 10 mm from the arm rotation axis.
    holes = [round_hole(x, ARM_PLATE_CENTER_Y + y, -1, 3.5, 12)
             for x in (-ARM_HOLE_PITCH / 2, ARM_HOLE_PITCH / 2)
             for y in (-ARM_HOLE_PITCH / 2, ARM_HOLE_PITCH / 2)]
    return tray_blank() - union(holes)


def fit_gauge():
    # In the STL, the small guide bore is at X=-32 and the 608 seat is at X=+32.
    plate = rounded_block(-47, -16, 0, 94, 32, 7, 3)
    cuts = [round_hole(x, 0, -1, diameter, 9) for x, diameter in (
        (-32, ROD_CLEARANCE), (0, LINEAR_BEARING_SEAT), (32, SCREW_BEARING_SEAT)
    )]
    return plate - union(cuts)


def arm_pattern_gauge():
    plate = rounded_block(-24, -24, 0, 48, 48, 2, 3)
    holes = [round_hole(x, y, -1, 3.5, 4) for x in (-17, 17) for y in (-17, 17)]
    return plate - union(holes)


def export():
    from servo_parts import horn_adapter, servo_bracket, servo_retainer

    output = ROOT / "STL"
    output.mkdir(exist_ok=True)
    builders = {
        "rail_head_x2": rail_head,
        "screw_bearing_keeper_x2": screw_bearing_keeper,
        "carriage_x1": carriage,
        "linear_bearing_keeper_x4": linear_bearing_keeper,
        "linear_bearing_spacer_x2": linear_bearing_spacer,
        "TR8_nut_plate_x1": nut_plate,
        "RoArm_M2_S_tray_x1": arm_tray,
        "C044_servo_bracket_x1": servo_bracket,
        "C044_servo_retainer_x1": servo_retainer,
        "C044_horn_adapter_x1": horn_adapter,
        "fit_gauge_optional": fit_gauge,
        "RoArm_M2_S_pattern_gauge_optional": arm_pattern_gauge,
    }
    results = {}
    for name, builder in builders.items():
        solid = builder()
        triangle_mesh = solid.to_mesh()
        mesh = trimesh.Trimesh(triangle_mesh.vert_properties[:, :3], triangle_mesh.tri_verts)
        if solid.status() != m.Error.NoError or not mesh.is_volume or mesh.body_count != 1:
            raise ValueError(f"{name} must be one closed, outward-oriented solid")
        if abs(mesh.bounds[0, 2]) > 1e-4:
            raise ValueError(f"{name} must sit on the bed at Z=0")
        output_path = output / f"{name}.stl"
        mesh.export(output_path)
        reloaded = trimesh.load_mesh(output_path)
        if not reloaded.is_volume or reloaded.body_count != 1:
            raise ValueError(f"{name} STL failed the reload check")
        results[name] = {"dimensions_mm": mesh.extents.round(2).tolist(), "triangles": len(mesh.faces)}
    (ROOT / "mesh_checks.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    export()
