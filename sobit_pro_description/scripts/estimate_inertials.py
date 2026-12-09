#!/usr/bin/env python3
"""Estimate SOBIT PRO link inertials from a component budget and write them to config/inertials.yaml.

The URDF masses are placeholders. Each link here gets:
- its structure: the visual mesh volume times the material density, or, for open meshes, half the surface
  area times a wall thickness;
- the catalog parts it carries: servos at their joints, sensors, wheels, and the batteries and laptop.
What is left of the robot's 16 kg (README) is wiring and electronics, a box on the bottom plate.

Run on a render with the twin servos merged, from a Python environment with numpy, trimesh and PyYAML:

    xacro robots/sobit_pro_robot.urdf.xacro enable_gz:=True merge_dual_servos:=True > /tmp/sobit_pro.urdf
    python3 scripts/estimate_inertials.py /tmp/sobit_pro.urdf \\
        --package-path urg_node=<src>/urg_node --package-path realsense2_description=<src>/realsense2_description

Links that the estimate does not cover keep their entries in the YAML file.
"""

from __future__ import annotations

import argparse
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
import yaml

PACKAGE_DIR = Path(__file__).resolve().parents[1]
ROBOT_MASS = 16.0  # [kg] README specification
WHEELS = ("f_l", "f_r", "b_l", "b_r")

# ROBOTIS e-manual: mass [kg] and housing [m]
SERVO_MASS = {"xm540": 0.165, "xm430": 0.082}
SERVO_BOX = {"xm540": (0.0335, 0.0585, 0.044), "xm430": (0.0285, 0.0465, 0.034)}
# joint -> (servo, count); the servo housing is carried by the joint's parent link, centred on the joint
SERVOS = {
    "arm_shoulder_1_tilt_joint": ("xm540", 2),
    "arm_elbow_upper_1_tilt_joint": ("xm430", 2),
    "arm_elbow_lower_tilt_joint": ("xm430", 1),
    "arm_elbow_lower_pan_joint": ("xm430", 1),
    "arm_wrist_tilt_joint": ("xm430", 1),
    "hand_joint": ("xm430", 1),
    "head_pan_joint": ("xm430", 1),
    "head_tilt_joint": ("xm430", 1),
    **{f"wheel_{w}_steer_joint": ("xm430", 1) for w in WHEELS},
    **{f"wheel_{w}_drive_joint": ("xm430", 1) for w in WHEELS},
}
# link -> catalog mass [kg], in place of the structure estimate
CATALOG = {
    "lidar_laser": 0.130,  # Hokuyo UST-20LX
    "hand_camera_link": 0.060,  # RealSense D405
    "plate_top_camera_link": 0.072,  # RealSense D415
    "head_camera_link": 0.170,  # Xtion PRO Live
    **{f"wheel_{w}_drive_link": 0.20 for w in WHEELS},  # 144 mm wheel, hub and tyre
}
CATALOG_BOX = (0.06, 0.06, 0.06)
SKIP_STRUCTURE = {"lidar_laser_mount"}  # the Hokuyo housing mesh; its mass is on lidar_laser
PRINTED_DENSITY = 600.0  # [kg/m^3] printed parts at about 50 % infill
WOOD_DENSITY = 650.0  # [kg/m^3] plywood plates
WOOD = {"plate_bottom_link", "plate_middle_link", "plate_top_link"}
WOOD_WALL_REFERENCE = "plate_bottom.stl"  # open wood meshes take the thickness of this solid plate
SHELL_WALL = 0.003  # [m] wall of open printed meshes
# payload missing from the URDF: (link, what, mass [kg], centre [m], box [m]); placements are assumed
PAYLOAD = [
    ("plate_bottom_link", "2 x Makita BL1860B 18 V 6 Ah", 2 * 0.68, (0.0, 0.0, 0.05), (0.23, 0.115, 0.065)),
    ("plate_middle_link", "laptop", 2.5, (0.0, 0.0, 0.143), (0.30, 0.22, 0.025)),  # lower shelf
]
REST_LINK = "plate_bottom_link"
REST_CENTRE = (0.0, 0.0, 0.037)
REST_BOX = (0.25, 0.25, 0.04)


def rpy_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def origin(element) -> tuple[np.ndarray, np.ndarray]:
    """Translation and rotation of an element's <origin> (identity when absent)."""
    o = element.find("origin") if element is not None else None
    xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
    rpy = np.array([float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()])
    return xyz, rpy_matrix(rpy)


def box_inertia(m: float, size) -> np.ndarray:
    a, b, c = size
    return m / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


class Body:
    """Parts of one link: mass, centre of mass and inertia about it, in the link frame."""

    def __init__(self):
        self.parts: list[tuple[float, np.ndarray, np.ndarray]] = []
        self.notes: list[str] = []

    def add(self, m: float, com, inertia, note: str) -> None:
        if m > 0:
            self.parts.append((m, np.asarray(com, float), np.asarray(inertia, float)))
            self.notes.append(note)

    def total(self) -> tuple[float, np.ndarray, np.ndarray]:
        m = sum(p[0] for p in self.parts)
        if m == 0:
            return 0.0, np.zeros(3), np.zeros((3, 3))
        com = sum(p[0] * p[1] for p in self.parts) / m
        inertia = np.zeros((3, 3))
        for mi, ci, ii in self.parts:
            d = ci - com
            inertia += ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        return m, com, inertia


class Meshes:
    """Loads visual meshes, resolving package:// and file://.../share/<pkg>/ URIs to package directories."""

    def __init__(self, package_paths: dict[str, Path]):
        self.package_paths = package_paths

    def load(self, geometry) -> tuple[trimesh.Trimesh, Path]:
        match = re.search(r"(?:share/|package://)([^/]+)/(.*)", geometry.get("filename"))
        path = self.package_paths[match.group(1)] / match.group(2)
        mesh = trimesh.load(path, force="mesh")
        mesh.apply_scale([float(s) for s in (geometry.get("scale") or "1 1 1").split()])
        return mesh, path

    def wood_wall(self, mesh_dir: Path, geometry) -> float:
        """Plate thickness: volume of the solid reference plate over half its surface area."""
        ref = trimesh.load(mesh_dir / WOOD_WALL_REFERENCE, force="mesh")
        ref.apply_scale([float(s) for s in (geometry.get("scale") or "1 1 1").split()])
        return ref.volume / (0.5 * ref.area)


def add_structure(body: Body, link, meshes: Meshes) -> None:
    name = link.get("name")
    density = WOOD_DENSITY if name in WOOD else PRINTED_DENSITY
    for visual in link.findall("visual"):
        geometry = visual.find("geometry/mesh")
        if geometry is None:
            continue
        mesh, path = meshes.load(geometry)
        if mesh.extents.max() > 5.0:  # an unscaled mesh (the Xtion DAE); its link is a catalog entry
            continue
        if mesh.is_watertight and mesh.volume > 0:
            m = mesh.volume * density
            com, inertia = mesh.center_mass, mesh.moment_inertia / mesh.mass * m
            note = f"{path.name} solid"
        else:
            wall = meshes.wood_wall(path.parent, geometry) if name in WOOD else SHELL_WALL
            m = 0.5 * mesh.area * wall * density
            # thin shell: area-weighted triangle centres
            centres, weights = mesh.triangles_center, mesh.area_faces / mesh.area_faces.sum()
            com = weights @ centres
            d = centres - com
            inertia = m * np.einsum("i,ijk->jk", weights, np.einsum("ij,ij->i", d, d)[:, None, None] * np.eye(3)
                                     - np.einsum("ij,ik->ijk", d, d))
            note = f"{path.name} shell {wall * 1e3:.1f} mm"
        xyz, rot = origin(visual)
        body.add(m, rot @ com + xyz, rot @ inertia @ rot.T, note + (" wood" if name in WOOD else ""))


def estimate(urdf: Path, meshes: Meshes) -> tuple[dict[str, Body], dict[str, float]]:
    root = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in root.findall("link")}
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    bodies = {name: Body() for name in links}
    for name, link in links.items():
        if name in CATALOG:
            inertial = link.find("inertial")
            com = origin(inertial)[0] if inertial is not None else np.zeros(3)
            bodies[name].add(CATALOG[name], com, box_inertia(CATALOG[name], CATALOG_BOX), "catalog")
        elif name not in SKIP_STRUCTURE:
            add_structure(bodies[name], link, meshes)
    for joint, (servo, count) in SERVOS.items():
        if joint in joints:
            m = SERVO_MASS[servo] * count
            parent = joints[joint].find("parent").get("link")
            bodies[parent].add(m, origin(joints[joint])[0], box_inertia(m, SERVO_BOX[servo]), f"{count} x {servo}")
    for link, what, m, centre, box in PAYLOAD:
        bodies[link].add(m, centre, box_inertia(m, box), f"{what} {m:.2f} kg")
    rest = ROBOT_MASS - sum(b.total()[0] for b in bodies.values())
    if rest < 0:
        raise SystemExit(f"the budget exceeds {ROBOT_MASS} kg by {-rest:.2f} kg")
    bodies[REST_LINK].add(rest, REST_CENTRE, box_inertia(rest, REST_BOX), f"wiring/electronics {rest:.2f} kg")
    old = {}
    for name, link in links.items():
        inertial = link.find("inertial")
        old[name] = float(inertial.find("mass").get("value")) if inertial is not None else 0.0
    return bodies, old


def entry(body: Body) -> dict:
    m, com, i = body.total()
    return {
        "mass": round(float(m), 5),
        "origin": {"xyz": [round(float(v), 5) for v in com], "rpy": [0.0, 0.0, 0.0]},
        "inertia": {k: float(f"{v:.6e}") for k, v in zip(
            ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"), (i[0, 0], i[0, 1], i[0, 2], i[1, 1], i[1, 2], i[2, 2]))},
    }


def write_yaml(path: Path, entries: dict[str, dict]) -> None:
    lines = ["# Link inertials, loaded by urdf/inertial.xacro (override with arg inertials_file);",
             "# estimated by scripts/estimate_inertials.py"]
    for name, e in entries.items():
        inertia = ", ".join(f"{k}: {v}" for k, v in e["inertia"].items())
        lines += [f"{name}:", f"  mass: {e['mass']}", "  origin:", f"    xyz: {e['origin']['xyz']}",
                  f"    rpy: {e['origin']['rpy']}", f"  inertia: {{{inertia}}}", ""]
    path.write_text("\n".join(lines))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("urdf", type=Path, help="rendered URDF with merge_dual_servos:=True")
    parser.add_argument("--yaml", type=Path, default=PACKAGE_DIR / "config" / "inertials.yaml")
    parser.add_argument("--table", type=Path, default=None, help="also write the budget as a markdown table")
    parser.add_argument("--package-path", action="append", default=[], metavar="NAME=DIR",
                        help="package directory for mesh URIs (sobit_pro_description is this package)")
    args = parser.parse_args()
    package_paths = {"sobit_pro_description": PACKAGE_DIR}
    package_paths.update({k: Path(v) for k, v in (p.split("=", 1) for p in args.package_path)})

    bodies, old = estimate(args.urdf, Meshes(package_paths))
    entries = yaml.safe_load(args.yaml.read_text()) if args.yaml.exists() else {}
    entries.update({name: entry(b) for name, b in bodies.items() if b.parts})
    write_yaml(args.yaml, entries)

    rows = [(n, old[n], b.total()[0], " + ".join(b.notes)) for n, b in bodies.items() if b.parts]
    table = ["| link | URDF [kg] | estimate [kg] | parts |", "|---|---:|---:|---|"]
    table += [f"| {n} | {o:.3f} | {m:.3f} | {notes} |" for n, o, m, notes in rows]
    table.append(f"| **total** | {sum(r[1] for r in rows):.3f} | {sum(r[2] for r in rows):.3f} | |")
    if args.table:
        args.table.write_text("\n".join(table) + "\n")
    print("\n".join(table))


if __name__ == "__main__":
    main()
