# Copyright (c) 2026, Wuji Technology Co., Ltd.
# Adapted from wuji-mjlab (https://github.com/wuji-technology/wuji-mjlab).
# Original code is licensed under Apache-2.0; see licenses/wuji-mjlab/.
#
# Copyright (c) 2025-2026, The Loco Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.

"""Derive the in-hand reorientation MJCF from the upstream Wuji Hand 2 MJCF.

``xml/right.xml`` is the unmodified wuji-description model. This script writes
``xml/right_reorient.xml`` beside it; rerun it after updating the upstream file:

    python source/dex_manip_locolab/scripts/tools/make_hand2_reorient_xml.py

The collision overlay follows the wuji-mjlab reorient task (https://github.com/wuji-technology/wuji-mjlab,
Apache-2.0). Contact parameters are not part of the model: ``hand2.py`` sets them on the converted asset.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

_XML_DIR = Path(__file__).resolve().parents[2] / "dex_manip_locolab/assets/robots/wuji/Hand2/xml"

# Collision capsules that replace link meshes: (start z, end z, radius) [m] along the link's z axis.
_INDEX_CAPSULES = {"proximal_abd": (-0.0035, -0.0371, 0.00751), "middle": (-0.02948, 0.00003, 0.00802)}
_CAPSULES = {
    "thumb": {"proximal_abd": (-0.03143, -0.00481, 0.00875), "middle": (-0.0344, -0.00053, 0.00877)},
    "index_finger": _INDEX_CAPSULES,
    "middle_finger": _INDEX_CAPSULES,
    "ring_finger": _INDEX_CAPSULES,
    "pinky": {"proximal_abd": (-0.03334, -0.00326, 0.0075), "middle": (-0.02741, -0.00004, 0.00805)},
}


def make_reorient_xml(source: Path, output: Path) -> None:
    tree = ET.parse(source)
    root = tree.getroot()
    root.set("model", "wuji_hand2_right_reorient")
    # Solver options, gains and effort limits come from the environment config. The wrist IMU is unused.
    for tag in ("option", "actuator", "sensor", "contact"):
        for element in root.findall(tag):
            root.remove(element)
    for joint in root.find("worldbody").iter("joint"):
        del joint.attrib["actuatorfrcrange"]

    for body in root.iter("body"):
        name = body.get("name")
        (geom,) = (g for g in body.findall("geom") if g.get("group") == "2")
        finger = next((f for f in _CAPSULES if name.startswith(f"r_{f}_")), None)
        link = name.removeprefix(f"r_{finger}_")
        if name == "r_mount" or link == "proximal":
            # The mount lies behind the palm, and the palm shell encloses each finger's first link.
            body.remove(geom)
            continue
        geom.attrib.update(name=f"{name}_collision", group="3")
        if finger is not None and link in _CAPSULES[finger]:
            start, end, radius = _CAPSULES[finger][link]
            del geom.attrib["mesh"]
            geom.attrib.update(type="capsule", fromto=f"0 0 {start} 0 0 {end}", size=str(radius))

    # The thumb's second link sweeps through the palm shell. Other non-adjacent links may collide.
    ET.SubElement(ET.SubElement(root, "contact"), "exclude", body1="r_thumb_proximal_abd", body2="r_wrist")
    ET.indent(tree, space="  ")
    tree.write(output, encoding="unicode")
    output.write_text(output.read_text(encoding="utf-8") + "\n", encoding="utf-8")


if __name__ == "__main__":
    make_reorient_xml(_XML_DIR / "right.xml", _XML_DIR / "right_reorient.xml")
    print(_XML_DIR / "right_reorient.xml")
