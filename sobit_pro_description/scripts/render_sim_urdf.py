#!/usr/bin/env python3
"""Render the simulator URDF of SOBIT PRO (input of urdf2usd_ros and other converters).

- xacro with enable_gz:=True and merge_dual_servos:=True (one joint per dual-servo axis);
- the inertials of config/inertials.yaml also on the links of third-party xacros (lidar, RealSense);
- mesh URIs as package:// instead of the absolute file:// paths of the xacros.

    ros2 run sobit_pro_description render_sim_urdf.py -o <out.urdf> [xacro_arg:=value ...]
"""

from __future__ import annotations

import argparse
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

SIM_ARGS = ["enable_gz:=True", "merge_dual_servos:=True"]


def set_inertial(link, d: dict) -> None:
    inertial = link.find("inertial")
    if inertial is None:
        inertial = ET.SubElement(link, "inertial")
    for child in list(inertial):
        inertial.remove(child)
    xyz, rpy = d["origin"]["xyz"], d["origin"]["rpy"]
    ET.SubElement(inertial, "origin", xyz=" ".join(map(str, xyz)), rpy=" ".join(map(str, rpy)))
    ET.SubElement(inertial, "mass", value=str(d["mass"]))
    ET.SubElement(inertial, "inertia", {k: str(v) for k, v in d["inertia"].items()})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-o", "--output", type=Path, required=True)
    parser.add_argument("xacro_args", nargs="*", help="extra xacro arguments (name:=value)")
    args = parser.parse_args()
    share = Path(get_package_share_directory("sobit_pro_description"))
    xacro_file = share / "robots" / "sobit_pro_robot.urdf.xacro"
    urdf = subprocess.run(["xacro", str(xacro_file), *SIM_ARGS, *args.xacro_args],
                          check=True, capture_output=True, text=True).stdout

    root = ET.fromstring(urdf)
    inertials = yaml.safe_load((share / "config" / "inertials.yaml").read_text())
    for link in root.findall("link"):
        if link.get("name") in inertials:
            set_inertial(link, inertials[link.get("name")])
    text = ET.tostring(root, encoding="unicode")
    # file:///.../share/<pkg>/... (from $(find pkg)) -> package://<pkg>/...
    text = re.sub(r"file://[^\"']*?/share/([^/\"']+)/", r"package://\1/", text)
    args.output.write_text('<?xml version="1.0"?>\n' + text + "\n")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
