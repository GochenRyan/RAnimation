"""Author standardized RAIL_ handrail polyline markers inside Contact_Lab.ma (idempotent).

Adds Maya locators under |IKMarkers for Station 09's two real stair handrails:
  - RAIL_Stair09_L_0 / _1 / _2  (left handrail centerline, X = -10.520 m, r = 0.032 m)
  - RAIL_Stair09_R_0 / _1 / _2  (right handrail centerline, X = -9.080 m, r = 0.032 m)

Each locator carries the standard LevelStatics attributes exported by export_env_lod_usd.py:
  ranim_marker = "handrail"
  ranim_route  = "Stair09_L" | "Stair09_R"
  ranim_index  = 0 | 1 | 2
  ranim_radius = 0.032

Run via mayapy.exe, then re-export Contact_Lab.static.usda with export_env_lod_usd.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

MA_PATH = Path(r"S:\Github\SourceArt_RA\environments\scenes\01_Contact_Lab\Contact_Lab.ma")

# Exact world-space tube centerlines in metres (derived from Handrail & HandrailFBXASC046001 meshes)
HANDRAILS_M = {
    "Stair09_L": {
        "radius": 0.032,
        "points": [
            (-10.520, 1.076, -5.355),  # bottom start of sloped rail
            (-10.520, 1.876, -6.805),  # top bend (slope -> landing)
            (-10.520, 1.876, -7.920),  # far end on top landing
        ],
    },
    "Stair09_R": {
        "radius": 0.032,
        "points": [
            (-9.080, 1.076, -5.355),
            (-9.080, 1.876, -6.805),
            (-9.080, 1.876, -7.920),
        ],
    },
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
        print(f"[rail] opening {ma_file}")
        cmds.file(str(ma_file), open=True, force=True)

        linear_unit = str(cmds.currentUnit(query=True, linear=True)).lower()
        m_to_unit = {"mm": 1000.0, "cm": 100.0, "m": 1.0, "in": 1.0 / 0.0254, "ft": 1.0 / 0.3048}.get(linear_unit, 100.0)
        print(f"[rail] scene linear unit = '{linear_unit}' (m_to_unit = {m_to_unit})")

        if not cmds.objExists("|IKMarkers"):
            cmds.group(empty=True, name="IKMarkers")

        # Find display layer used by existing IKMarkers (if any)
        marker_layer = None
        for lyr in cmds.ls(type="displayLayer") or []:
            if lyr == "defaultLayer":
                continue
            members = cmds.editDisplayLayerMembers(lyr, query=True, fullNames=True) or []
            if any("IKMarkers" in m for m in members):
                marker_layer = lyr
                break
        print(f"[rail] existing IKMarkers display layer = {marker_layer}")

        created = []
        for route, spec in HANDRAILS_M.items():
            radius = float(spec["radius"])
            for idx, (mx, my, mz) in enumerate(spec["points"]):
                name = f"RAIL_{route}_{idx}"
                full_path = f"|IKMarkers|{name}"
                if cmds.objExists(full_path):
                    cmds.delete(full_path)
                loc = cmds.spaceLocator(name=name)[0]
                loc = cmds.parent(loc, "|IKMarkers")[0]
                loc_fp = f"|IKMarkers|{name}"
                cmds.xform(loc_fp, worldSpace=True, translation=(mx * m_to_unit, my * m_to_unit, mz * m_to_unit))
                # Size locator nicely in Maya viewport (~12 cm cross)
                shapes = cmds.listRelatives(loc_fp, shapes=True, fullPath=True) or []
                for s in shapes:
                    for ax in ("X", "Y", "Z"):
                        cmds.setAttr(f"{s}.localScale{ax}", 0.12 * m_to_unit)
                set_str_attr(loc_fp, "ranim_marker", "handrail")
                set_str_attr(loc_fp, "ranim_route", route)
                set_int_attr(loc_fp, "ranim_index", idx)
                set_float_attr(loc_fp, "ranim_radius", radius)
                if marker_layer:
                    cmds.editDisplayLayerMembers(marker_layer, loc_fp, noRecurse=True)
                created.append(loc_fp)
                print(f"[rail] authored {loc_fp} at ({mx:.3f}, {my:.3f}, {mz:.3f}) m r={radius:.3f}")

        cmds.file(save=True, force=True)
        print(f"[rail] saved {ma_file} with {len(created)} RAIL_ marker(s)")
    finally:
        maya.standalone.uninitialize()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
