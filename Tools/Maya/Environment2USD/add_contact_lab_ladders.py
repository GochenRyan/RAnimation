"""Author standardized LADDER_ markers inside Contact_Lab.ma (idempotent).

Adds Maya locators under |IKMarkers for Station 10's service ladder:
  - LADDER_Station10_0 at (-4.900, 0.306, -6.600) m  (bottom rung centerline center)
  - LADDER_Station10_1 at (-4.900, 2.406, -6.600) m  (top rung centerline center at Maintenance_pier lip)

Each locator carries standard LevelStatics attributes exported by export_env_lod_usd.py:
  ranim_marker      = "ladder"
  ranim_route       = "Station10"
  ranim_index       = 0 | 1
  ranim_radius      = 0.019    (rung tube radius in metres)
  ranim_rungSpacing = 0.300    (exact vertical rung pitch in metres)
  ranim_width       = 0.520    (clear inner rung width in metres)
  ranim_topOffset   = 0.580    (safe top landing distance behind ladder along -frontNormal)

Locator local +Z points outward toward the climber (+Z on Station 10).
"""

from __future__ import annotations

import sys
from pathlib import Path

MA_PATH = Path(r"S:\Github\SourceArt_RA\environments\scenes\01_Contact_Lab\Contact_Lab.ma")

LADDERS_M = {
    "Station10": {
        "radius": 0.019,
        "rungSpacing": 0.300,
        "width": 0.520,
        "topOffset": 0.580,
        "rotateXYZ": (0.0, 0.0, 0.0),  # local +Z = outward front normal (+Z), local -Z = onto Maintenance_pier
        "points": [
            (-4.900, 0.306, -6.600),  # bottom rung center (Ladder_rung)
            (-4.900, 2.406, -6.600),  # top rung center (Ladder_rung.007, Maintenance_pier top = 2.400)
        ],
    }
}


def set_str_attr(node: str, attr: str, value: str) -> None:
    import maya.cmds as cmds

    if not cmds.attributeQuery(attr, node=node, exists=True):
        cmds.addAttr(node, longName=attr, dataType="string")
    cmds.setAttr(f"{node}.{attr}", value, type="string")


def set_float_attr(node: str, attr: str, value: float) -> None:
    import maya.cmds as cmds

    if not cmds.attributeQuery(attr, node=node, exists=True):
        cmds.addAttr(node, longName=attr, attributeType="double")
    cmds.setAttr(f"{node}.{attr}", float(value))


def set_int_attr(node: str, attr: str, value: int) -> None:
    import maya.cmds as cmds

    if not cmds.attributeQuery(attr, node=node, exists=True):
        cmds.addAttr(node, longName=attr, attributeType="long")
    cmds.setAttr(f"{node}.{attr}", int(value))


def main() -> int:
    import maya.standalone

    maya.standalone.initialize(name="python")
    try:
        import maya.cmds as cmds

        ma_file = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else MA_PATH
        print(f"[ladder] opening {ma_file}")
        cmds.file(str(ma_file), open=True, force=True)

        linear_unit = str(cmds.currentUnit(query=True, linear=True)).lower()
        m_to_unit = {"mm": 1000.0, "cm": 100.0, "m": 1.0, "in": 1.0 / 0.0254, "ft": 1.0 / 0.3048}.get(linear_unit, 100.0)
        print(f"[ladder] scene linear unit = '{linear_unit}' (m_to_unit = {m_to_unit})")

        if not cmds.objExists("|IKMarkers"):
            cmds.group(empty=True, name="IKMarkers")

        marker_layer = None
        for lyr in cmds.ls(type="displayLayer") or []:
            if lyr == "defaultLayer":
                continue
            members = cmds.editDisplayLayerMembers(lyr, query=True, fullNames=True) or []
            if any("IKMarkers" in m for m in members):
                marker_layer = lyr
                break

        created = []
        for route, spec in LADDERS_M.items():
            rx, ry, rz = spec["rotateXYZ"]
            for idx, (mx, my, mz) in enumerate(spec["points"]):
                name = f"LADDER_{route}_{idx}"
                full_path = f"|IKMarkers|{name}"
                if cmds.objExists(full_path):
                    cmds.delete(full_path)
                loc = cmds.spaceLocator(name=name)[0]
                cmds.parent(loc, "|IKMarkers")
                cmds.xform(full_path, worldSpace=True, translation=(mx * m_to_unit, my * m_to_unit, mz * m_to_unit))
                cmds.xform(full_path, worldSpace=True, rotation=(rx, ry, rz))
                for s in cmds.listRelatives(full_path, shapes=True, fullPath=True) or []:
                    for ax in ("X", "Y", "Z"):
                        cmds.setAttr(f"{s}.localScale{ax}", 0.14 * m_to_unit)
                set_str_attr(full_path, "ranim_marker", "ladder")
                set_str_attr(full_path, "ranim_route", route)
                set_int_attr(full_path, "ranim_index", idx)
                set_float_attr(full_path, "ranim_radius", spec["radius"])
                set_float_attr(full_path, "ranim_rungSpacing", spec["rungSpacing"])
                set_float_attr(full_path, "ranim_width", spec["width"])
                set_float_attr(full_path, "ranim_topOffset", spec["topOffset"])
                if marker_layer:
                    cmds.editDisplayLayerMembers(marker_layer, full_path, noRecurse=True)
                created.append(full_path)
                print(f"[ladder] authored {full_path} at ({mx:.3f}, {my:.3f}, {mz:.3f}) m")

        cmds.file(save=True, force=True)
        print(f"[ladder] saved {ma_file} with {len(created)} LADDER_ marker(s)")
    finally:
        maya.standalone.uninitialize()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
