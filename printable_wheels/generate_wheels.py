"""Generate printable prototype wheels. Units: mm. No physical load rating.

Run with: uv run --with manifold3d --with trimesh --with networkx --with pillow python printable_wheels/generate_wheels.py
The companion OpenSCAD file exposes the same principal dimensions.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import manifold3d as m
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
SEGMENTS = 256
WIDTH = 24.0
WEB = 6.5
HORN_PCD = 14.0
HORN_POCKET = 20.25  # nominal metal horn envelope 19.95 + 0.30 diametral clearance
POCKET_DEPTH = 0.6
BOLT_CLEARANCE = 3.4
CENTER_ACCESS = 7.0
TIRE_INTERFERENCE = 0.4  # diametral; tune with actual TPU/printer
TREAD_EDGE = 1.0
TREAD_RAMP = 1.2


def cylinder(radius, height, z=0.0, segments=SEGMENTS):
    return m.Manifold.cylinder(height, radius, circular_segments=segments).translate((0, 0, z))


def union(parts):
    return m.Manifold.batch_boolean(parts, m.OpType.Add)


def revolve(points):
    return m.Manifold.revolve(m.CrossSection([points]), circular_segments=SEGMENTS)


def seat_profile(radius):
    # 45-ish degree tire-retaining grooves; small print-bed edge chamfer.
    return [(radius - .4, 0), (radius, .4),
            (radius, 4.5), (radius - .65, 5.5), (radius, 6.5),
            (radius, 17.5), (radius - .65, 18.5), (radius, 19.5),
            (radius, WIDTH - .4), (radius - .4, WIDTH)]


def mount_cuts(pocket_d=HORN_POCKET):
    cuts = [cylinder(CENTER_ACCESS / 2, WIDTH + 2, -1),
            cylinder(pocket_d / 2, POCKET_DEPTH + 1, -1)]
    # Lead-in on the bed-facing pocket mouth.
    cuts.append(m.Manifold.cylinder(.2, pocket_d/2 + .2, pocket_d/2,
                                   circular_segments=128))
    for angle in range(0, 360, 90):
        a = math.radians(angle)
        cuts.append(cylinder(BOLT_CLEARANCE / 2, WIDTH + 2, -1, 64)
                    .translate((HORN_PCD/2 * math.cos(a), HORN_PCD/2 * math.sin(a), 0)))
    return union(cuts)


def core_blank(diameter):
    seat_r = diameter / 2 - 3.0
    inner_r = seat_r - 5.0
    shell = revolve([(0, 0), *seat_profile(seat_r), (0, WIDTH)])
    # Open bowl, 6.5 mm web and 5 mm radial rim wall.
    shell = shell - cylinder(inner_r, WIDTH + 1, WEB)
    ribs = []
    for angle in range(0, 360, 45):
        # Ribs sit BETWEEN the four bolt access positions.
        ribs.append(m.Manifold.cube((inner_r - 12.5 + .4, 3.2, 8.0))
                    .translate((12.5, -1.6, WEB - .1)).rotate((0, 0, angle + 22.5)))
    return union([shell, *ribs])


def core(diameter):
    return core_blank(diameter) - mount_cuts()


def tire(diameter):
    seat_r = diameter / 2 - 3.0
    base_r = diameter / 2 - .8
    # The tire bore follows the grooved seat with a uniform radial interference.
    bore = [(r - TIRE_INTERFERENCE/2, z) for r, z in seat_profile(seat_r)]
    # Manifold's Positive fill rule requires the section's outer path CCW.
    ring = revolve(list(reversed([*bore, (base_r - .35, WIDTH), (base_r, WIDTH - .35),
                                 (base_r, .35), (base_r - .35, 0)])))
    tread_parts = []
    count = round(math.pi * diameter / 8.0)
    for i in range(count):
        for start_z, start_y, shear in [(1.0, -2.0, 4/11), (12.0, 2.0, -4/11)]:
            tread = m.Manifold.cube((1.3, 2.8, 11.0)).translate((base_r - .3, -1.4, 0))
            tread = tread.transform(np.array([[1, 0, 0, 0], [0, 1, shear, start_y],
                                             [0, 0, 1, start_z]], dtype=float))
            tread_parts.append(tread.rotate((0, 0, i * 360/count)))
    # Ramp the first and last 0.8 mm of tread height over 1.2 mm of print Z.
    # Clipping to the ring radius at the ends removes the horizontal TPU lips.
    tread_envelope = revolve([(0, TREAD_EDGE), (base_r, TREAD_EDGE),
                              (diameter/2, TREAD_EDGE + TREAD_RAMP),
                              (diameter/2, WIDTH - TREAD_EDGE - TREAD_RAMP),
                              (base_r, WIDTH - TREAD_EDGE), (0, WIDTH - TREAD_EDGE)])
    raised = union(tread_parts) ^ tread_envelope
    return ring + raised


def coupon(pocket_d):
    return cylinder(16, WEB) - mount_cuts(pocket_d)


def mesh_of(solid):
    if solid.status() != m.Error.NoError:
        raise ValueError(f"CAD kernel error: {solid.status()}")
    data = solid.to_mesh()
    return trimesh.Trimesh(np.asarray(data.vert_properties)[:, :3],
                           np.asarray(data.tri_verts), process=True)


def save_mesh(name, solid, report):
    mesh = mesh_of(solid)
    if not mesh.is_watertight or not mesh.is_winding_consistent or mesh.volume <= 0:
        raise ValueError(f"Invalid printable solid: {name}")
    if len(mesh.split(only_watertight=False)) != 1:
        raise ValueError(f"Disconnected printable solid: {name}")
    destination = ROOT / "STL" / f"{name}.stl"
    destination.parent.mkdir(exist_ok=True)
    mesh.export(destination)
    # Verify the actual delivered binary STL, not just the in-memory solid.
    readback = trimesh.load_mesh(destination, process=True)
    assert readback.is_watertight and readback.is_winding_consistent
    assert np.allclose(mesh.bounds, readback.bounds, atol=1e-4)
    report[name] = {"bounds_mm": readback.bounds.tolist(),
                    "volume_cm3": round(readback.volume / 1000, 3),
                    "triangles": len(readback.faces), "watertight": True,
                    "connected_components": 1}
    return mesh


def render_preview(wheels):
    """Orthographic CAD preview from the delivered meshes; no display driver needed."""
    scale = 2
    canvas = Image.new("RGB", (1600*scale, 1000*scale), "#eef2f5")
    draw = ImageDraw.Draw(canvas)
    font_file = Path("C:/Windows/Fonts/segoeui.ttf")
    bold_file = Path("C:/Windows/Fonts/segoeuib.ttf")
    def font(n, bold=False):
        return ImageFont.truetype(str(bold_file if bold else font_file), n*scale)
    def label(x, y, value, size=20, fill="#233548", bold=False):
        draw.text((x*scale, y*scale), value, fill=fill, font=font(size, bold))
    label(65, 35, "FEETECH C044 / PRINTABLE WHEEL PROTOTYPES", 30, bold=True)
    label(65, 83, "Metal-horn mount  •  PETG / nylon core + replaceable TPU tire  •  24 mm wide", 20)
    # Camera sees the open rim and ribs. Z is the wheel axle in every STL.
    az, el = math.radians(34), math.radians(56)
    eye = np.array([math.cos(el)*math.cos(az), math.cos(el)*math.sin(az), math.sin(el)])
    right = np.array([-math.sin(az), math.cos(az), 0])
    up = np.cross(eye, right)
    light = np.array([-.25, -.45, .86]); light /= np.linalg.norm(light)
    pixels_per_mm = 2.28 * scale
    for index, (diameter, core_mesh, tire_mesh) in enumerate(wheels):
        cx = (235 + 375*index)*scale
        cy = 373*scale
        faces_to_draw = []
        for mesh, rgb in [(core_mesh, np.array([45, 136, 179])),
                          (tire_mesh, np.array([53, 61, 69]))]:
            verts = mesh.vertices - np.array([0, 0, WIDTH/2])
            projected = np.column_stack((verts @ right, -(verts @ up))) * pixels_per_mm
            projected += [cx, cy]
            depth = verts @ eye
            for idx, normal in zip(mesh.faces, mesh.face_normals):
                if normal @ eye < -.01:
                    continue
                shade = .47 + .53*max(0.0, float(normal @ light))
                color = tuple(int(v) for v in np.clip(rgb*shade, 0, 255))
                faces_to_draw.append((float(depth[idx].mean()), projected[idx], color))
        for _, poly, color in sorted(faces_to_draw, key=lambda x:x[0]):
            draw.polygon([tuple(p) for p in poly], fill=color)
        label(115 + 375*index, 570, f"{diameter} mm", 32, bold=True)
        speed = math.pi * diameter/1000 * 86/60
        force = 4 * (5.2*.0980665) / (diameter/2000)
        label(115 + 375*index, 618, f"{speed:.2f} m/s unloaded", 20)
        label(115 + 375*index, 651, f"{force:.0f} N at rated torque, all 4", 18)
    draw.rounded_rectangle((60*scale, 728*scale, 1540*scale, 920*scale),
                           radius=18*scale, fill="white")
    label(85, 751, "PRINT THE HORN FIT COUPON FIRST", 24, bold=True)
    label(85, 796, "Drawing-based interface: 4 × M3 on 14 mm PCD; 20.25 mm pocket; 7 mm center access.", 20)
    label(85, 837, "20 kg needs external wheel-bearing support. These prototypes have no verified load rating.", 20)
    label(85, 878, "Start with 60 or 80 mm. Torque and unloaded speed figures are separate operating limits.", 18)
    canvas.resize((1600, 1000), Image.Resampling.LANCZOS).save(ROOT / "wheel_preview.png")


def main():
    ROOT.mkdir(exist_ok=True)
    report = {}
    wheels = []
    for diameter in (60, 80, 100, 120):
        core_mesh = save_mesh(f"wheel_{diameter}mm_core", core(diameter), report)
        tire_mesh = save_mesh(f"wheel_{diameter}mm_tire_TPU", tire(diameter), report)
        assert abs(core_mesh.extents[2] - WIDTH) < 1e-4
        assert np.allclose(tire_mesh.extents, [diameter, diameter, WIDTH], atol=.05)
        horizontal_lips = (tire_mesh.face_normals[:, 2] < -.99999) & (tire_mesh.triangles_center[:, 2] > .01)
        assert tire_mesh.area_faces[horizontal_lips].sum() < .01, "TPU tread has an upper-layer horizontal lip"
        wheels.append((diameter, core_mesh, tire_mesh))
        print(f"Validated {diameter} mm wheel + tire", flush=True)
    for pocket_d in (20.15, 20.25, 20.35, 20.45):
        save_mesh(f"horn_fit_pocket_{pocket_d:.2f}mm", coupon(pocket_d), report)
    report["scope"] = {"verification": "Mesh geometry only; no physical fit, strength, or 20 kg load test.",
                       "units": "mm", "default_horn_pocket_mm": HORN_POCKET,
                       "horn_pitch_circle_mm": HORN_PCD, "hole_diameter_mm": BOLT_CLEARANCE,
                       "pocket_depth_mm": POCKET_DEPTH,
                       "tire_diametral_interference_mm": TIRE_INTERFERENCE,
                       "tread_axial_ramp_mm": TREAD_RAMP}
    (ROOT / "mesh_validation.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    render_preview(wheels)
    print("Validated 12 single-solid, watertight STLs. Preview written.", flush=True)


if __name__ == "__main__":
    main()
