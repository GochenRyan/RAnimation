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

def _matrix_row_scales(matrix) -> Tuple[float, float, float]:
    from pxr import Gf

    m = Gf.Matrix4d(matrix)
    return (
        Gf.Vec3d(m[0][0], m[0][1], m[0][2]).GetLength(),
        Gf.Vec3d(m[1][0], m[1][1], m[1][2]).GetLength(),
        Gf.Vec3d(m[2][0], m[2][1], m[2][2]).GetLength(),
    )


def _matrix_linear_det(matrix) -> float:
    from pxr import Gf

    m = Gf.Matrix4d(matrix)
    return float(m.ExtractRotationMatrix().GetDeterminant()) if False else float(
        Gf.Matrix3d(
            m[0][0], m[0][1], m[0][2],
            m[1][0], m[1][1], m[1][2],
            m[2][0], m[2][1], m[2][2],
        ).GetDeterminant()
    )


def _is_uniform_positive(sx: float, sy: float, sz: float, tol: float = 1e-3) -> bool:
    if sx <= 0.0 or sy <= 0.0 or sz <= 0.0:
        return False
    return max(sx, sy, sz) / min(sx, sy, sz) <= 1.0 + tol


def _clear_xform_ops(prim) -> None:
    from pxr import UsdGeom

    if not prim.IsA(UsdGeom.Xformable):
        return
    xf = UsdGeom.Xformable(prim)
    for op in list(xf.GetOrderedXformOps()):
        name = op.GetOpName()
        if prim.HasProperty(name):
            prim.RemoveProperty(name)
    xf.GetXformOpOrderAttr().Clear()


def _bake_subtree_world_transform(prim, parent_to_baked_space, xform_cache) -> int:
    """Fallback for subtrees containing non-uniform or mirrored static scales: bake the full
    relative transform directly into descendant Mesh vertices/normals and clear local xformOps.
    """
    from pxr import Gf, UsdGeom, Vt

    baked_meshes = 0
    local_m = xform_cache.GetLocalTransformation(prim)[0] if prim.IsA(UsdGeom.Xformable) else Gf.Matrix4d(1.0)
    cur_m = local_m * parent_to_baked_space

    if prim.IsA(UsdGeom.Mesh):
        mesh = UsdGeom.Mesh(prim)
        pts_attr = mesh.GetPointsAttr()
        pts = pts_attr.Get() if pts_attr else None
        if pts:
            new_pts = Vt.Vec3fArray([
                Gf.Vec3f(cur_m.Transform(Gf.Vec3d(p[0], p[1], p[2]))) for p in pts
            ])
            pts_attr.Set(new_pts)
            ext = UsdGeom.Boundable.ComputeExtentFromPlugins(mesh, 0)
            if ext:
                mesh.GetExtentAttr().Set(ext)

        # Transform normals by inverse-transpose of 3x3 linear part
        n_attr = mesh.GetNormalsAttr()
        normals = n_attr.Get() if n_attr else None
        if normals:
            lin = Gf.Matrix3d(
                cur_m[0][0], cur_m[0][1], cur_m[0][2],
                cur_m[1][0], cur_m[1][1], cur_m[1][2],
                cur_m[2][0], cur_m[2][1], cur_m[2][2],
            )
            inv_t = lin.GetInverse().GetTranspose()
            new_normals = []
            for n in normals:
                vn = Gf.Vec3d(n[0], n[1], n[2]) * inv_t
                if vn.GetLength() > 1e-12:
                    vn = vn.GetNormalized()
                new_normals.append(Gf.Vec3f(vn))
            n_attr.Set(Vt.Vec3fArray(new_normals))

        # Flip face winding if mirrored (det < 0)
        if _matrix_linear_det(cur_m) < 0.0:
            counts = mesh.GetFaceVertexCountsAttr().Get()
            indices = mesh.GetFaceVertexIndicesAttr().Get()
            if counts and indices:
                new_idx = list(indices)
                off = 0
                for c in counts:
                    new_idx[off:off + c] = reversed(new_idx[off:off + c])
                    off += c
                mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(new_idx))
        baked_meshes += 1

    _clear_xform_ops(prim)
    for child in prim.GetChildren():
        baked_meshes += _bake_subtree_world_transform(child, cur_m, xform_cache)
    return baked_meshes


def _bake_static_scales_recursive(prim, incoming_scale: float, xform_cache) -> Tuple[int, int]:
    """Push uniform positive scales (from xformOp:scale and xformOp:transform) down into translations
    and leaf Mesh geometry; fall back to full subtree baking for any non-uniform/mirrored scale.

    Returns (uniform_ops_baked, fallback_meshes_baked).
    """
    from pxr import Gf, Usd, UsdGeom, Vt

    cur_scale = float(incoming_scale)
    uniform_baked = 0
    fallback_baked = 0

    if prim.IsValid() and not prim.IsPseudoRoot() and prim.IsA(UsdGeom.Xformable):
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()

        # Pre-check whether any op on this prim requires non-uniform/mirrored fallback
        needs_fallback = False
        for op in ops:
            op_type = op.GetOpType()
            attr = op.GetAttr()
            if op_type == UsdGeom.XformOp.TypeScale:
                val = attr.Get(Usd.TimeCode.Default())
                if val is not None and not _is_uniform_positive(float(val[0]), float(val[1]), float(val[2])):
                    needs_fallback = True
                    break
            elif op_type == UsdGeom.XformOp.TypeTransform:
                m = attr.Get(Usd.TimeCode.Default())
                if m is not None:
                    r0, r1, r2 = _matrix_row_scales(m)
                    det = _matrix_linear_det(m)
                    if det <= 0.0 or not _is_uniform_positive(r0, r1, r2):
                        needs_fallback = True
                        break

        if needs_fallback:
            s_mat = Gf.Matrix4d(1.0)
            s_mat.SetScale(Gf.Vec3d(cur_scale, cur_scale, cur_scale))
            fallback_baked += _bake_subtree_world_transform(prim, s_mat, xform_cache)
            return uniform_baked, fallback_baked

        new_order: List[str] = []
        removed_attrs: List[str] = []
        scaled_attr_names = set()

        for op in ops:
            op_type = op.GetOpType()
            op_name = op.GetOpName()
            attr = op.GetAttr()

            if op_type == UsdGeom.XformOp.TypeScale:
                val = attr.Get(Usd.TimeCode.Default())
                if val is not None:
                    s_local = (float(val[0]) + float(val[1]) + float(val[2])) / 3.0
                    cur_scale *= s_local
                    uniform_baked += 1
                removed_attrs.append(op_name)
                continue

            if op_type == UsdGeom.XformOp.TypeTranslate:
                if abs(cur_scale - 1.0) > 1e-6 and attr.GetName() not in scaled_attr_names:
                    val = attr.Get(Usd.TimeCode.Default())
                    if val is not None:
                        attr.Set(val * cur_scale, Usd.TimeCode.Default())
                    scaled_attr_names.add(attr.GetName())
                new_order.append(op_name)
                continue

            if op_type == UsdGeom.XformOp.TypeTransform:
                m = attr.Get(Usd.TimeCode.Default())
                if m is not None:
                    r0, r1, r2 = _matrix_row_scales(m)
                    s_local = (r0 + r1 + r2) / 3.0
                    if abs(cur_scale - 1.0) > 1e-6 or abs(s_local - 1.0) > 1e-6:
                        m2 = Gf.Matrix4d(m)
                        m2.SetTranslateOnly(m2.ExtractTranslation() * cur_scale)
                        if abs(s_local - 1.0) > 1e-6:
                            inv_s = 1.0 / s_local
                            for r in range(3):
                                row = m2.GetRow(r)
                                m2.SetRow(r, Gf.Vec4d(row[0] * inv_s, row[1] * inv_s, row[2] * inv_s, row[3]))
                            cur_scale *= s_local
                            uniform_baked += 1
                        attr.Set(m2, Usd.TimeCode.Default())
                new_order.append(op_name)
                continue

            new_order.append(op_name)

        if removed_attrs:
            order_attr = xf.GetXformOpOrderAttr()
            if new_order:
                order_attr.Set(new_order)
            else:
                order_attr.Clear()
            for attr_name in removed_attrs:
                if prim.HasProperty(attr_name):
                    prim.RemoveProperty(attr_name)

    if prim.IsValid() and not prim.IsPseudoRoot() and prim.IsA(UsdGeom.Mesh) and abs(cur_scale - 1.0) > 1e-6:
        mesh = UsdGeom.Mesh(prim)
        pts_attr = mesh.GetPointsAttr()
        pts = pts_attr.Get() if pts_attr else None
        if pts:
            pts_attr.Set(type(pts)([p * cur_scale for p in pts]))
        ext_attr = mesh.GetExtentAttr()
        ext = ext_attr.Get() if ext_attr else None
        if ext:
            ext_attr.Set(type(ext)([v * cur_scale for v in ext]))

    for child in prim.GetChildren():
        u, f = _bake_static_scales_recursive(child, cur_scale, xform_cache)
        uniform_baked += u
        fallback_baked += f

    return uniform_baked, fallback_baked


def bake_static_scales(stage) -> Tuple[int, int]:
    """Bake stage metersPerUnit and all static scales into metre-space translations and geometry."""
    from pxr import Usd, UsdGeom

    mpu = float(UsdGeom.GetStageMetersPerUnit(stage))
    if mpu <= 0.0:
        mpu = 0.01
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    result = _bake_static_scales_recursive(stage.GetPseudoRoot(), mpu, xform_cache)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    return result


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

        # Bake Maya's unit-conversion scale (0.01 at root) and FBX assembly scale (100 at children)
        # plus any real static prop scales into metre-space translations & mesh vertices so every
        # exported LOD layer has zero non-unit scales and metersPerUnit = 1.0.
        u_baked, f_baked = bake_static_scales(stage)
        print(f"[usd] LOD{lod_idx}: baked {u_baked} uniform scale op(s), {f_baked} fallback mesh(es)")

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
        non_unit_prims = []
        for prim in verify_stage.Traverse():
            if prim.IsA(UsdGeom.Xformable):
                xf = UsdGeom.Xformable(prim)
                for op in xf.GetOrderedXformOps():
                    if op.GetOpType() == UsdGeom.XformOp.TypeScale:
                        v = op.Get()
                        if v is not None and any(abs(float(c) - 1.0) > 1e-3 for c in v):
                            non_unit_prims.append((str(prim.GetPath()), op.GetOpName(), tuple(v)))
                wm = xform_cache.GetLocalToWorldTransform(prim)
                r0, r1, r2 = _matrix_row_scales(wm)
                if any(abs(r - 1.0) > 1e-3 for r in (r0, r1, r2)):
                    non_unit_prims.append((str(prim.GetPath()), "localToWorld", (round(r0, 4), round(r1, 4), round(r2, 4))))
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
        if non_unit_prims:
            raise RuntimeError(
                f"{entry_path.name} ({vname}): found {len(non_unit_prims)} non-unit scale(s) after bake, "
                f"first={non_unit_prims[:5]}"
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
