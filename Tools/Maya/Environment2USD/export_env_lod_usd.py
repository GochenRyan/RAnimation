"""Export a Maya environment scene with embedded LOD groups (LOD0 + LOD1/LOD2/...) to OpenUSD.

Output layout under <out_dir>:
    <Name>.static.usda           # entry layer: VariantSet("lod") + Payload per LOD (default = LOD0)
    lod/<Name>_LOD0.usdc         # LOD0 geometry + UsdPreviewSurface materials (relative textures)
    lod/<Name>_LOD1.usdc         # LOD1 geometry (collision / spatial partitioning)
    lod/<Name>_LOD2.usdc         # LOD2 geometry (collision / spatial partitioning)
    textures/<file>              # copied textures referenced by LOD0

Why VariantSet("lod") + Payload:
    - Mutually exclusive LODs: tools (usdview / Maya / default renderer) see LOD0 only without
      overlapping meshes from LOD1/LOD2.
    - Deferred loading via Payload: switching/loading only brings the requested LOD into memory.
    - Discoverable at runtime via prim.GetVariantSet("lod").GetVariantNames().

Usage (run with a Python that has OpenUSD `pxr`; it invokes `mayapy.exe` for the Maya pass):
    python Tools/Maya/Environment2USD/export_env_lod_usd.py ^
        S:/Github/SourceArt_RA/environments/scenes/01_Contact_Lab/Contact_Lab.ma ^
        S:/Github/RAnimation/Assets/SkeletalAnimIK/environments/contact_lab ^
        --name Contact_Lab
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple

DEFAULT_MAYAPY = r"D:/Autodesk/Maya2026/bin/mayapy.exe"
CAMERA_ASSEMBLIES = {"persp", "top", "front", "side"}
SKIP_ASSEMBLIES = {"Presentation"}
LOD_GROUP_RE = re.compile(r"^LOD(\d+)$")


# ---------------------------------------------------------------------------
# Phase 1: Maya worker (runs inside mayapy.exe)
# ---------------------------------------------------------------------------

def _run_maya_worker(ma_path: str, out_dir: str, asset_name: str) -> None:
    import maya.standalone

    maya.standalone.initialize(name="python")
    try:
        import maya.cmds as cmds

        if not cmds.pluginInfo("mayaUsdPlugin", query=True, loaded=True):
            cmds.loadPlugin("mayaUsdPlugin")

        ma_file = Path(ma_path).resolve()
        out_root = Path(out_dir).resolve()
        lod_dir = out_root / "lod"
        tex_dir = out_root / "textures"
        lod_dir.mkdir(parents=True, exist_ok=True)

        print(f"[maya] opening {ma_file}")
        cmds.file(str(ma_file), open=True, force=True)

        up_axis = str(cmds.upAxis(query=True, axis=True)).lower()
        if up_axis != "y":
            raise RuntimeError(f"Expected Y-up scene, got '{up_axis}'")

        # 1. Resolve and copy textures into <out_dir>/textures
        src_tex_dir = ma_file.parent / "textures"
        copied_textures: Dict[str, str] = {}
        for file_node in cmds.ls(type="file") or []:
            raw = cmds.getAttr(f"{file_node}.fileTextureName") or ""
            if not raw:
                continue
            basename = os.path.basename(raw.replace("\\", "/"))
            candidate = Path(raw)
            if not candidate.exists():
                candidate = src_tex_dir / basename
            if not candidate.exists():
                print(f"[maya] warning: missing texture '{raw}' for node '{file_node}'")
                continue
            tex_dir.mkdir(parents=True, exist_ok=True)
            dst = tex_dir / basename
            if basename not in copied_textures:
                shutil.copy2(candidate, dst)
                copied_textures[basename] = dst.as_posix()
                print(f"[maya] copied texture {candidate.name} -> {dst}")
            cmds.setAttr(f"{file_node}.fileTextureName", copied_textures[basename], type="string")

        # 2. Classify top-level assemblies into LOD0 vs LOD1/LOD2/...
        assemblies = cmds.ls(assemblies=True) or []
        lod0_roots: List[str] = []
        extra_lods: List[Tuple[int, str]] = []
        for asm in assemblies:
            if asm in CAMERA_ASSEMBLIES or asm in SKIP_ASSEMBLIES:
                continue
            m = LOD_GROUP_RE.match(asm)
            if m:
                extra_lods.append((int(m.group(1)), asm))
                continue
            meshes = cmds.listRelatives(asm, allDescendents=True, type="mesh", noIntermediate=True) or []
            if meshes:
                lod0_roots.append(asm)

        extra_lods.sort(key=lambda item: item[0])
        if not lod0_roots:
            raise RuntimeError("No LOD0 geometry assemblies found in scene")

        # Wrap LOD0 assemblies under a single root named <asset_name>
        lod0_wrapper = cmds.group(empty=True, name=asset_name)
        for asm in lod0_roots:
            cmds.parent(asm, lod0_wrapper)

        def export_group(group_node: str, dst_path: Path, with_materials: bool) -> None:
            # Ensure group and descendants are visible during export
            cmds.setAttr(f"{group_node}.visibility", True)
            for desc in cmds.listRelatives(group_node, allDescendents=True, type="transform", fullPath=True) or []:
                if cmds.attributeQuery("visibility", node=desc, exists=True):
                    try:
                        cmds.setAttr(f"{desc}.visibility", True)
                    except Exception:
                        pass
            cmds.select(group_node, replace=True)
            kwargs = dict(
                file=dst_path.as_posix(),
                selection=True,
                staticSingleSample=True,
                defaultMeshScheme="none",
                exportVisibility=True,
                unit="m",
                exportComponentTags=False,
            )
            if with_materials:
                kwargs["shadingMode"] = "useRegistry"
                kwargs["convertMaterialsTo"] = ["UsdPreviewSurface"]
            else:
                kwargs["shadingMode"] = "none"
            cmds.mayaUSDExport(**kwargs)
            print(f"[maya] exported {dst_path.name}")

        # Export LOD0
        export_group(lod0_wrapper, lod_dir / f"{asset_name}_LOD0.usdc", with_materials=True)

        # Rename LOD0 wrapper out of the way so each LODk can export with the exact same root prim name
        cmds.rename(lod0_wrapper, f"__tmp_{asset_name}_LOD0")

        for lod_idx, grp in extra_lods:
            renamed = cmds.rename(grp, asset_name)
            export_group(renamed, lod_dir / f"{asset_name}_LOD{lod_idx}.usdc", with_materials=False)
            cmds.rename(renamed, f"__tmp_{asset_name}_LOD{lod_idx}")

        print("[maya] done")
    finally:
        maya.standalone.uninitialize()


# ---------------------------------------------------------------------------
# Phase 2: OpenUSD post-processing & VariantSet("lod") + Payload assembly
# ---------------------------------------------------------------------------

def _postprocess_and_assemble(out_dir: str, asset_name: str) -> None:
    from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdShade

    out_root = Path(out_dir).resolve()
    lod_dir = out_root / "lod"
    tex_dir = out_root / "textures"

    lod_files: List[Tuple[int, Path]] = []
    pat = re.compile(rf"^{re.escape(asset_name)}_LOD(\d+)\.usdc$")
    for p in lod_dir.iterdir():
        m = pat.match(p.name)
        if m:
            lod_files.append((int(m.group(1)), p))
    lod_files.sort(key=lambda item: item[0])
    if not lod_files or lod_files[0][0] != 0:
        raise RuntimeError(f"Expected {asset_name}_LOD0.usdc in {lod_dir}")

    # Rewrite LOD0 texture asset paths to portable relative paths (@../textures/<file>@)
    # and ensure every LOD payload layer has defaultPrim = asset_name.
    for lod_idx, usd_file in lod_files:
        stage = Usd.Stage.Open(str(usd_file))
        if not stage:
            raise RuntimeError(f"Failed to open {usd_file}")

        root_prim = stage.GetPrimAtPath(f"/{asset_name}")
        if not root_prim or not root_prim.IsValid():
            children = [p for p in stage.GetPseudoRoot().GetChildren() if p.IsA(UsdGeom.Xformable)]
            if len(children) == 1:
                root_prim = children[0]
            else:
                raise RuntimeError(f"{usd_file}: could not find root prim /{asset_name}")
        stage.SetDefaultPrim(root_prim)

        if lod_idx == 0:
            rewritten = 0
            for prim in stage.Traverse():
                if not prim.IsA(UsdShade.Shader):
                    continue
                shader = UsdShade.Shader(prim)
                if shader.GetIdAttr().Get() != "UsdUVTexture":
                    continue
                file_input = shader.GetInput("file")
                if not file_input:
                    continue
                val = file_input.Get()
                if not val or not val.path:
                    continue
                basename = os.path.basename(val.path.replace("\\", "/"))
                if (tex_dir / basename).exists():
                    file_input.Set(Sdf.AssetPath(f"../textures/{basename}"))
                    rewritten += 1
            print(f"[usd] LOD0: rewrote {rewritten} texture path(s) to relative ../textures/")

        stage.GetRootLayer().Save()

    # Build the entry wrapper <asset_name>.static.usda using VariantSet("lod") + Payload
    entry_path = out_root / f"{asset_name}.static.usda"
    if entry_path.exists():
        entry_path.unlink()

    stage = Usd.Stage.CreateNew(str(entry_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        f"Static environment '{asset_name}' with VariantSet('lod') + Payload layers (default LOD0). "
        f"Generated by Tools/Maya/Environment2USD/export_env_lod_usd.py."
    )

    root_xform = UsdGeom.Xform.Define(stage, f"/{asset_name}")
    root_prim = root_xform.GetPrim()
    Usd.ModelAPI(root_prim).SetKind(Kind.Tokens.component)
    stage.SetDefaultPrim(root_prim)

    vset = root_prim.GetVariantSets().AddVariantSet("lod")
    for lod_idx, usd_file in lod_files:
        vname = f"LOD{lod_idx}"
        vset.AddVariant(vname)
        vset.SetVariantSelection(vname)
        with vset.GetVariantEditContext():
            root_prim.GetPayloads().AddPayload(Sdf.Payload(f"./lod/{usd_file.name}"))

    vset.SetVariantSelection("LOD0")
    stage.GetRootLayer().Save()
    print(f"[usd] wrote entry layer: {entry_path}")

    # Verification pass: open the composed entry stage and inspect every LOD variant
    verify_stage = Usd.Stage.Open(str(entry_path))
    verify_root = verify_stage.GetDefaultPrim()
    verify_vset = verify_root.GetVariantSet("lod")
    print(f"[verify] {entry_path.name} variants = {verify_vset.GetVariantNames()}")
    for vname in verify_vset.GetVariantNames():
        verify_vset.SetVariantSelection(vname)
        xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        mesh_count = 0
        tri_count = 0
        bmin = Gf.Vec3d(1e18, 1e18, 1e18)
        bmax = Gf.Vec3d(-1e18, -1e18, -1e18)
        mat_count = 0
        tex_resolved = set()
        for prim in verify_stage.Traverse():
            if prim.IsA(UsdGeom.Mesh):
                mesh = UsdGeom.Mesh(prim)
                if mesh.ComputeVisibility() == UsdGeom.Tokens.invisible:
                    continue
                pts = mesh.GetPointsAttr().Get() or []
                counts = mesh.GetFaceVertexCountsAttr().Get() or []
                if not pts or not counts:
                    continue
                mesh_count += 1
                tri_count += sum(max(0, c - 2) for c in counts)
                m = xform_cache.GetLocalToWorldTransform(prim)
                for p in pts:
                    wp = m.Transform(Gf.Vec3d(p[0], p[1], p[2]))
                    bmin = Gf.Vec3d(min(bmin[0], wp[0]), min(bmin[1], wp[1]), min(bmin[2], wp[2]))
                    bmax = Gf.Vec3d(max(bmax[0], wp[0]), max(bmax[1], wp[1]), max(bmax[2], wp[2]))
            elif prim.IsA(UsdShade.Material):
                mat_count += 1
            elif prim.IsA(UsdShade.Shader):
                sh = UsdShade.Shader(prim)
                if sh.GetIdAttr().Get() == "UsdUVTexture":
                    fi = sh.GetInput("file")
                    if fi and fi.Get():
                        rp = fi.Get().resolvedPath
                        if rp and os.path.exists(rp):
                            tex_resolved.add(os.path.basename(rp))
        print(
            f"  {vname}: meshes={mesh_count:4d} tris={tri_count:7d} mats={mat_count:2d} "
            f"textures={sorted(tex_resolved)} "
            f"bbox(m)=[{bmin[0]:.2f}, {bmin[1]:.2f}, {bmin[2]:.2f}]..[{bmax[0]:.2f}, {bmax[1]:.2f}, {bmax[2]:.2f}]"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Export Maya environment with LODs to OpenUSD.")
    parser.add_argument("ma_path", help="Source Maya .ma file")
    parser.add_argument("out_dir", help="Destination directory for USD + textures")
    parser.add_argument("--name", default=None, help="Asset root prim / file stem (defaults to .ma stem)")
    parser.add_argument("--mayapy", default=DEFAULT_MAYAPY, help="Path to mayapy.exe")
    parser.add_argument("--maya-worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()

    asset_name = args.name or Path(args.ma_path).stem

    if args.maya_worker:
        _run_maya_worker(args.ma_path, args.out_dir, asset_name)
        return 0

    if not os.path.exists(args.mayapy):
        raise SystemExit(f"mayapy not found at '{args.mayapy}' (pass --mayapy)")

    cmd = [
        args.mayapy,
        str(Path(__file__).resolve()),
        args.ma_path,
        args.out_dir,
        "--name",
        asset_name,
        "--maya-worker",
    ]
    print("[pipeline] running:", " ".join(cmd))
    res = subprocess.run(cmd)
    if res.returncode != 0:
        return res.returncode

    _postprocess_and_assemble(args.out_dir, asset_name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
