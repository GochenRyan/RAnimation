"""Split dynamic interactive props (Cup, DoorLeaf, DoorLever, CarryCase) out of Contact_Lab.ma,
export each as a pivot-zeroed standalone OpenUSD prop asset (.usda), save clean Maya prop sources,
remove those dynamic subtrees across LOD0/LOD1/LOD2 in Contact_Lab.ma, and re-export
Contact_Lab.static.usda + LOD0~2.usdc with IKMarkers preserved.

Zero Blender dependencies: Phase 1 runs in Maya 2026 (mayapy.exe), Phase 2 runs in system Python (pxr).
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple

DEFAULT_MAYAPY = r"D:/Autodesk/Maya2026/bin/mayapy.exe"
DEFAULT_MA = r"S:/Github/SourceArt_RA/environments/scenes/01_Contact_Lab/Contact_Lab.ma"
DEFAULT_PROP_MA_DIR = r"S:/Github/SourceArt_RA/environments/scenes/01_Contact_Lab/props"
DEFAULT_ENV_OUT = r"S:/Github/RAnimation/Assets/SkeletalAnimIK/environments/contact_lab"
DEFAULT_PROP_OUT = r"S:/Github/RAnimation/Assets/SkeletalAnimIK/props"

# Exact canonical IKMarkers for Contact_Lab.static.usda (Cup, Door, Case aligned to real prop pivots).
CONTACT_LAB_IK_MARKERS: List[Tuple[str, str, Tuple[float, float, float]]] = [
    ("Station01_Stairs", "FootIK_Stairs", (-9.0, 0.01, 6.8)),
    ("Station02_Incline", "FootIK_Incline", (-3.0, 0.01, 6.8)),
    ("Station03_Terrain", "FootIK_Terrain", (3.0, 0.01, 6.8)),
    ("Station04_Cup", "HandIK_Cup", (8.82, 0.91, 5.03)),
    ("Station05_Wall", "HandIK_Wall", (-9.0, 1.25, -0.5)),
    ("Station07_Door", "HandIK_DoorHandle", (3.30, 1.016, -1.115)),
    ("Station08_Case", "TwoHandIK_Case", (9.00, 0.785, -0.93)),
    ("Station09_Railway", "HandIK_Handrail", (-9.8, 0.95, -6.2)),
    ("Station10_Ladder", "ClimbIK_Ladder", (-4.9, 1.20, -6.2)),
    ("Station11_Vault", "HandIK_Vault", (0.0, 0.82, -6.2)),
    ("Station12_Seating", "FullBodyIK_Seat", (4.9, 0.45, -6.0)),
    ("Station13_RockFace", "ClimbIK_RockFace", (9.8, 1.50, -6.5)),
    ("Station14_Gaze", "LookAt_GazeCenter", (-3.0, 1.55, -0.45)),
]

# Dynamic props to extract from Contact_Lab.ma:
# (asset_name, maya_dag_path, exclude_child_substrings, pivot_world_m)
PROP_SPECS = [
    ("Cup", "|FBXASC0484_Cup|Cup_pickup", [], (8.82, 0.91, 5.03)),
    ("DoorLeaf", "|FBXASC0487_Door|Door_assembly|Door_hinge", ["|Lever_spindle|Lever"], (2.45, 0.006, -1.15)),
    ("DoorLever", "|FBXASC0487_Door|Door_assembly|Door_hinge|Lever_spindle|Lever", [], (3.30, 1.016, -1.115)),
    ("CarryCase", "|FBXASC0488_Case|Carry_case", [], (9.00, 0.785, -0.93)),
]

# Subtrees to remove from Contact_Lab.ma across LOD0 / LOD1 / LOD2 after prop export.
REMOVE_FROM_STATIC = [
    "|FBXASC0484_Cup|Cup_pickup",
    "|LOD1|FBXASC0484_Cup_LOD1|Cup_pickup_LOD1",
    "|LOD2|FBXASC0484_Cup_LOD2|Cup_pickup_LOD2",
    "|FBXASC0487_Door|Door_assembly|Door_hinge",
    "|LOD1|FBXASC0487_Door_LOD1|Door_assembly_LOD1|Door_hinge_LOD1",
    "|LOD2|FBXASC0487_Door_LOD2|Door_assembly_LOD2|Door_hinge_LOD2",
    "|FBXASC0488_Case|Carry_case",
    "|LOD1|FBXASC0488_Case_LOD1|Carry_case_LOD1",
    "|LOD2|FBXASC0488_Case_LOD2|Carry_case_LOD2",
]


def _run_maya_worker(ma_path: str, prop_out_dir: str, prop_ma_dir: str, save_cleaned_ma: bool) -> None:
    import maya.standalone

    maya.standalone.initialize(name="python")
    try:
        import maya.cmds as cmds

        if not cmds.pluginInfo("mayaUsdPlugin", query=True, loaded=True):
            cmds.loadPlugin("mayaUsdPlugin")

        ma_file = Path(ma_path).resolve()
        out_dir = Path(prop_out_dir).resolve()
        ma_out_dir = Path(prop_ma_dir).resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        ma_out_dir.mkdir(parents=True, exist_ok=True)

        print(f"[maya] opening {ma_file}")
        cmds.file(str(ma_file), open=True, force=True)

        # Verify all source nodes exist before mutating anything.
        for name, dag, _, _ in PROP_SPECS:
            if not cmds.objExists(dag):
                raise RuntimeError(f"Expected prop node '{dag}' not found in {ma_file}")

        def ensure_visible(root: str) -> None:
            if cmds.attributeQuery("visibility", node=root, exists=True):
                try:
                    cmds.setAttr(f"{root}.visibility", True)
                except Exception:
                    pass
            for d in cmds.listRelatives(root, allDescendents=True, type="transform", fullPath=True) or []:
                if cmds.attributeQuery("visibility", node=d, exists=True):
                    try:
                        cmds.setAttr(f"{d}.visibility", True)
                    except Exception:
                        pass

        # 1) Export each dynamic prop (both .ma source backup and raw .usda in world space)
        for name, dag, exclude_subs, _ in PROP_SPECS:
            dup = cmds.duplicate(dag, returnRootsOnly=True)[0]
            # Unparent to world keeping exact world transform
            world_dup = cmds.parent(dup, world=True)[0]
            renamed = cmds.rename(world_dup, f"{name}_PropRoot")
            long_root = cmds.ls(renamed, long=True)[0]

            # Remove excluded descendants (e.g. Lever from DoorLeaf)
            if exclude_subs:
                for desc in list(cmds.listRelatives(long_root, allDescendents=True, type="transform", fullPath=True) or []):
                    if any(sub in desc for sub in exclude_subs) and cmds.objExists(desc):
                        cmds.delete(desc)

            ensure_visible(long_root)

            # Save Maya source copy of this prop
            cmds.select(long_root, replace=True)
            prop_ma_path = ma_out_dir / f"{name}.ma"
            cmds.file(prop_ma_path.as_posix(), force=True, options="v=0;", typ="mayaAscii", exportSelected=True)
            print(f"[maya] saved prop source {prop_ma_path}")

            # Export OpenUSD .usda with UsdPreviewSurface materials (meters, Y-up)
            raw_usda = out_dir / f"{name}.raw.usda"
            cmds.select(long_root, replace=True)
            cmds.mayaUSDExport(
                file=raw_usda.as_posix(),
                selection=True,
                staticSingleSample=True,
                defaultMeshScheme="none",
                exportVisibility=True,
                unit="m",
                exportComponentTags=False,
                shadingMode="useRegistry",
                convertMaterialsTo=["UsdPreviewSurface"],
            )
            print(f"[maya] exported raw prop {raw_usda.name}")

            # Delete temporary duplicate before continuing
            cmds.delete(long_root)

        # 2) Remove dynamic prop subtrees from Contact_Lab.ma across LOD0 / LOD1 / LOD2 and save
        if save_cleaned_ma:
            removed = 0
            for dag in REMOVE_FROM_STATIC:
                if cmds.objExists(dag):
                    cmds.delete(dag)
                    removed += 1
                    print(f"[maya] removed static duplicate: {dag}")
                else:
                    print(f"[maya] note: node already absent: {dag}")
            cmds.file(save=True, force=True, type="mayaAscii")
            print(f"[maya] saved cleaned {ma_file} ({removed} subtrees removed)")
    finally:
        maya.standalone.uninitialize()


def _recenter_and_canonicalize_prop(raw_usda: Path, final_usda: Path, asset_name: str, pivot_world_m: Tuple[float, float, float]) -> Dict[str, object]:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

    stage = Usd.Stage.Open(str(raw_usda))
    if not stage:
        raise RuntimeError(f"Failed to open {raw_usda}")

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    # Compute exact world-to-pivot shift (pure translation so pivot sits at (0,0,0)).
    inv_pivot = Gf.Matrix4d(1.0)
    inv_pivot.SetTranslate(Gf.Vec3d(-pivot_world_m[0], -pivot_world_m[1], -pivot_world_m[2]))

    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    mesh_count = 0

    # Bake every mesh's vertices/normals directly into pivot-centered local space and strip xformOps.
    all_prims = list(stage.Traverse())
    for prim in all_prims:
        if prim.IsA(UsdGeom.Mesh):
            world_m = xc.GetLocalToWorldTransform(prim)
            local_m = world_m * inv_pivot
            mesh = UsdGeom.Mesh(prim)
            pts_attr = mesh.GetPointsAttr()
            pts = pts_attr.Get() if pts_attr else None
            if pts:
                new_pts = Vt.Vec3fArray([Gf.Vec3f(local_m.Transform(Gf.Vec3d(p[0], p[1], p[2]))) for p in pts])
                pts_attr.Set(new_pts)
                ext = UsdGeom.Boundable.ComputeExtentFromPlugins(mesh, 0)
                if ext:
                    mesh.GetExtentAttr().Set(ext)

            n_attr = mesh.GetNormalsAttr()
            normals = n_attr.Get() if n_attr else None
            if normals:
                lin = Gf.Matrix3d(
                    local_m[0][0], local_m[0][1], local_m[0][2],
                    local_m[1][0], local_m[1][1], local_m[1][2],
                    local_m[2][0], local_m[2][1], local_m[2][2],
                )
                inv_t = lin.GetInverse().GetTranspose()
                new_n = []
                for n in normals:
                    vn = Gf.Vec3d(n[0], n[1], n[2]) * inv_t
                    if vn.GetLength() > 1e-12:
                        vn = vn.GetNormalized()
                    new_n.append(Gf.Vec3f(vn))
                n_attr.Set(Vt.Vec3fArray(new_n))

            lin_det = Gf.Matrix3d(
                local_m[0][0], local_m[0][1], local_m[0][2],
                local_m[1][0], local_m[1][1], local_m[1][2],
                local_m[2][0], local_m[2][1], local_m[2][2],
            ).GetDeterminant()
            if lin_det < 0.0:
                counts = mesh.GetFaceVertexCountsAttr().Get()
                indices = mesh.GetFaceVertexIndicesAttr().Get()
                if counts and indices:
                    new_idx = list(indices)
                    off = 0
                    for c in counts:
                        new_idx[off:off + c] = reversed(new_idx[off:off + c])
                        off += c
                    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(new_idx))

                    # Also reverse faceVarying normals and primvars (e.g. UVs) so winding stays aligned.
                    if mesh.GetNormalsInterpolation() == UsdGeom.Tokens.faceVarying:
                        cur_n = n_attr.Get() if n_attr else None
                        if cur_n and len(cur_n) == len(indices):
                            rev_n = list(cur_n)
                            off = 0
                            for c in counts:
                                rev_n[off:off + c] = reversed(rev_n[off:off + c])
                                off += c
                            n_attr.Set(Vt.Vec3fArray(rev_n))

                    for pv in UsdGeom.PrimvarsAPI(mesh).GetPrimvars():
                        if pv.GetInterpolation() != UsdGeom.Tokens.faceVarying:
                            continue
                        if pv.IsIndexed():
                            pv_idx = pv.GetIndices()
                            if pv_idx and len(pv_idx) == len(indices):
                                rev_pv_idx = list(pv_idx)
                                off = 0
                                for c in counts:
                                    rev_pv_idx[off:off + c] = reversed(rev_pv_idx[off:off + c])
                                    off += c
                                pv.SetIndices(Vt.IntArray(rev_pv_idx))
                        else:
                            pv_vals = pv.Get()
                            if pv_vals is not None and len(pv_vals) == len(indices):
                                rev_vals = list(pv_vals)
                                off = 0
                                for c in counts:
                                    rev_vals[off:off + c] = reversed(rev_vals[off:off + c])
                                    off += c
                                pv.Set(type(pv_vals)(rev_vals))
            mesh_count += 1

    # Clear all xformOps across the prop stage now that geometry is baked in canonical pivot-local space.
    for prim in all_prims:
        if prim.IsA(UsdGeom.Xformable):
            xf = UsdGeom.Xformable(prim)
            for op in list(xf.GetOrderedXformOps()):
                op_name = op.GetOpName()
                if prim.HasProperty(op_name):
                    prim.RemoveProperty(op_name)
            xf.GetXformOpOrderAttr().Clear()

    stage.GetRootLayer().documentation = (
        f"Dynamic interactive prop '{asset_name}' extracted from Contact_Lab.ma "
        f"(pivot-zeroed canonical meters, Y-up)."
    )
    stage.GetRootLayer().Export(str(final_usda))
    raw_usda.unlink(missing_ok=True)

    # Verify final bounds
    verify = Usd.Stage.Open(str(final_usda))
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    rng = bc.ComputeWorldBound(verify.GetDefaultPrim()).ComputeAlignedRange()
    bmin = tuple(round(float(x), 4) for x in rng.GetMin())
    bmax = tuple(round(float(x), 4) for x in rng.GetMax())
    print(f"[usd] wrote {final_usda.name}: {mesh_count} mesh(es), local bbox={bmin} .. {bmax}")
    return {"name": asset_name, "meshes": mesh_count, "min": bmin, "max": bmax}


def _append_ik_markers_to_static_usda(static_usda: Path) -> None:
    from pxr import Gf, Sdf, Usd, UsdGeom

    stage = Usd.Stage.Open(str(static_usda))
    if not stage:
        raise RuntimeError(f"Failed to open {static_usda}")

    root = stage.GetDefaultPrim()
    scope_path = root.GetPath().AppendChild("IKMarkers")
    scope = UsdGeom.Scope.Define(stage, scope_path)
    for name, st_type, pos in CONTACT_LAB_IK_MARKERS:
        xp = UsdGeom.Xform.Define(stage, scope.GetPath().AppendChild(name))
        xp.AddTranslateOp().Set(Gf.Vec3d(pos[0], pos[1], pos[2]))
        xp.GetPrim().CreateAttribute("ranim:ikStation", Sdf.ValueTypeNames.String, custom=True).Set(st_type)

    stage.GetRootLayer().Save()
    print(f"[usd] injected {len(CONTACT_LAB_IK_MARKERS)} IKMarkers into {static_usda.name}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Split Contact_Lab dynamic props from Maya and re-export static LODs.")
    parser.add_argument("--maya-worker", action="store_true", help="Internal: run inside mayapy.exe")
    parser.add_argument("--ma", default=DEFAULT_MA)
    parser.add_argument("--prop-ma-dir", default=DEFAULT_PROP_MA_DIR)
    parser.add_argument("--env-out", default=DEFAULT_ENV_OUT)
    parser.add_argument("--prop-out", default=DEFAULT_PROP_OUT)
    parser.add_argument("--mayapy", default=DEFAULT_MAYAPY)
    parser.add_argument("--no-save-ma", action="store_true", help="Do not mutate Contact_Lab.ma")
    args = parser.parse_args()

    if args.maya_worker:
        _run_maya_worker(args.ma, args.prop_out, args.prop_ma_dir, not args.no_save_ma)
        return 0

    # Phase 1: Maya extraction & Contact_Lab.ma cleanup
    cmd = [
        args.mayapy,
        str(Path(__file__).resolve()),
        "--maya-worker",
        "--ma", args.ma,
        "--prop-ma-dir", args.prop_ma_dir,
        "--prop-out", args.prop_out,
    ]
    if args.no_save_ma:
        cmd.append("--no-save-ma")
    print("[pipeline] Phase 1: Maya prop split & Contact_Lab.ma cleanup...")
    subprocess.run(cmd, check=True)

    # Phase 2: Canonicalize & pivot-zero the 4 exported prop .usda files
    print("[pipeline] Phase 2: Canonicalize prop USDAs...")
    prop_out = Path(args.prop_out).resolve()
    summary = []
    for name, _, _, pivot_m in PROP_SPECS:
        raw_path = prop_out / f"{name}.raw.usda"
        final_path = prop_out / f"{name}.usda"
        summary.append(_recenter_and_canonicalize_prop(raw_path, final_path, name, pivot_m))

    # Phase 3: Re-export Contact_Lab.static.usda + LOD0~2.usdc from cleaned Contact_Lab.ma
    print("[pipeline] Phase 3: Re-exporting cleaned Contact_Lab environment LOD0~2...")
    env_script = Path(__file__).resolve().parent / "export_env_lod_usd.py"
    subprocess.run(
        [
            sys.executable,
            str(env_script),
            args.ma,
            args.env_out,
            "--name", "Contact_Lab",
            "--mayapy", args.mayapy,
        ],
        check=True,
    )

    # Phase 4: Re-inject IKMarkers into Contact_Lab.static.usda
    print("[pipeline] Phase 4: Restoring IKMarkers on Contact_Lab.static.usda...")
    _append_ik_markers_to_static_usda(Path(args.env_out).resolve() / "Contact_Lab.static.usda")

    print("[pipeline] ALL DONE:\n" + json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
