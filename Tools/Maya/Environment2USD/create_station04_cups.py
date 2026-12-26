"""Generate two additional canonical PBR cup prop assets for Contact_Lab Station 04
using pure OpenUSD (pxr, zero Blender dependencies):
  1. Tumbler.usda  (CylinderWrap: handleless insulated tumbler / glass, r ~ 0.039m, h = 0.135m)
  2. TeaBowl.usda  (TopPinch:     low ceramic tea bowl / small cup,    r ~ 0.052m, h = 0.058m)

Both assets are pivot-zeroed at bottom center (0, 0, 0), canonical meters, Y-up.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Tuple
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt


def _make_lathe(profile: List[Tuple[float, float]], segs: int = 36):
    """Build a closed smooth lathe mesh from a 2D (radius, y) profile.
    Profile points should run counter-clockwise in the (r, y) plane so outward normals point outward.
    Points with r <= 1e-6 collapse cleanly to pole vertices.
    """
    pts: List[Gf.Vec3f] = []
    normals: List[Gf.Vec3f] = []
    counts: List[int] = []
    indices: List[int] = []

    n_prof = len(profile)
    # Compute 2D outward profile normals (dr, dy) -> outward normal (dy, -dr) for CCW profile in (r, y)
    prof_n: List[Tuple[float, float]] = []
    for i in range(n_prof):
        r0, y0 = profile[max(0, i - 1)]
        r1, y1 = profile[min(n_prof - 1, i + 1)]
        dr, dy = r1 - r0, y1 - y0
        nr, ny = dy, -dr
        length = math.hypot(nr, ny)
        if length > 1e-8:
            nr /= length
            ny /= length
        else:
            nr, ny = 1.0, 0.0
        prof_n.append((nr, ny))

    ring_starts: List[int] = []
    is_pole: List[bool] = []
    for i, (r, y) in enumerate(profile):
        ring_starts.append(len(pts))
        if r <= 1e-6:
            is_pole.append(True)
            pts.append(Gf.Vec3f(0.0, y, 0.0))
            ny = 1.0 if prof_n[i][1] >= 0.0 else -1.0
            normals.append(Gf.Vec3f(0.0, ny, 0.0))
        else:
            is_pole.append(False)
            nr, ny = prof_n[i]
            for s in range(segs):
                # Sweep counter-clockwise around +Y (when viewed from +Y) so right-handed
                # outward faces match OpenGL/Vulkan CCW front-facing winding.
                a = -2.0 * math.pi * s / segs
                ca, sa = math.cos(a), math.sin(a)
                pts.append(Gf.Vec3f(r * ca, y, r * sa))
                normals.append(Gf.Vec3f(nr * ca, ny, nr * sa))

    for i in range(n_prof - 1):
        a0 = ring_starts[i]
        b0 = ring_starts[i + 1]
        if is_pole[i] and is_pole[i + 1]:
            continue
        elif is_pole[i]:
            for s in range(segs):
                sn = (s + 1) % segs
                counts.append(3)
                indices.extend([a0, b0 + sn, b0 + s])
        elif is_pole[i + 1]:
            for s in range(segs):
                sn = (s + 1) % segs
                counts.append(3)
                indices.extend([a0 + s, a0 + sn, b0])
        else:
            for s in range(segs):
                sn = (s + 1) % segs
                counts.append(4)
                indices.extend([a0 + s, a0 + sn, b0 + sn, b0 + s])

    return pts, normals, counts, indices


def _define_preview_material(stage: Usd.Stage, path: str, color: Tuple[float, float, float], roughness: float, metallic: float):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _define_mesh(stage: Usd.Stage, path: str, pts, normals, counts, indices, material):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.GetPointsAttr().Set(Vt.Vec3fArray(pts))
    mesh.GetNormalsAttr().Set(Vt.Vec3fArray(normals))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(counts))
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(indices))
    mesh.GetSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
    mesh.GetDoubleSidedAttr().Set(True)
    ext = UsdGeom.Boundable.ComputeExtentFromPlugins(mesh, 0)
    if ext:
        mesh.GetExtentAttr().Set(ext)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def build_tumbler(out_path: Path) -> None:
    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        "Dynamic interactive prop 'Tumbler' (CylinderWrap archetype, handleless insulated glass/cup, canonical meters, Y-up)."
    )

    root = UsdGeom.Xform.Define(stage, "/Tumbler_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(stage, "/Tumbler_PropRoot/mtl")

    mat_body = _define_preview_material(stage, "/Tumbler_PropRoot/mtl/TealBody", (0.14, 0.55, 0.68), 0.24, 0.18)
    mat_rim = _define_preview_material(stage, "/Tumbler_PropRoot/mtl/SteelRim", (0.76, 0.80, 0.84), 0.22, 0.72)

    # Outer hollow body: bottom center -> outer base -> tapered wall -> inner cavity -> inner floor center
    body_profile = [
        (0.0, 0.0),
        (0.031, 0.0),
        (0.033, 0.004),
        (0.0355, 0.045),
        (0.038, 0.095),
        (0.039, 0.123),
        (0.0355, 0.123),
        (0.0345, 0.095),
        (0.032, 0.045),
        (0.029, 0.010),
        (0.0, 0.010),
    ]
    pts, nrm, cnt, idx = _make_lathe(body_profile, segs=36)
    _define_mesh(stage, "/Tumbler_PropRoot/Tumbler_Body", pts, nrm, cnt, idx, mat_body)

    # Brushed steel upper rim band (Y = 0.123 .. 0.135)
    rim_profile = [
        (0.0355, 0.123),
        (0.0392, 0.123),
        (0.0395, 0.133),
        (0.0385, 0.135),
        (0.0365, 0.135),
        (0.0355, 0.133),
        (0.0355, 0.123),
    ]
    rpts, rnrm, rcnt, ridx = _make_lathe(rim_profile, segs=36)
    _define_mesh(stage, "/Tumbler_PropRoot/Tumbler_Rim", rpts, rnrm, rcnt, ridx, mat_rim)

    stage.GetRootLayer().Save()
    print(f"[usd] generated {out_path} (Tumbler: r=0.0395m, h=0.135m)")


def build_teabowl(out_path: Path) -> None:
    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        "Dynamic interactive prop 'TeaBowl' (TopPinch archetype, low ceramic tea bowl, canonical meters, Y-up)."
    )

    root = UsdGeom.Xform.Define(stage, "/TeaBowl_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(stage, "/TeaBowl_PropRoot/mtl")

    mat_glaze = _define_preview_material(stage, "/TeaBowl_PropRoot/mtl/CeladonGlaze", (0.78, 0.74, 0.56), 0.28, 0.06)
    mat_foot = _define_preview_material(stage, "/TeaBowl_PropRoot/mtl/ClayFoot", (0.42, 0.30, 0.22), 0.65, 0.02)

    # Low wide ceramic bowl: curved outer profile up to rim r=0.052m, h=0.058m, smooth concave interior
    bowl_profile = [
        (0.027, 0.006),
        (0.037, 0.014),
        (0.046, 0.028),
        (0.051, 0.044),
        (0.052, 0.056),
        (0.0505, 0.058),
        (0.048, 0.057),
        (0.046, 0.043),
        (0.040, 0.027),
        (0.028, 0.015),
        (0.014, 0.011),
        (0.0, 0.010),
    ]
    pts, nrm, cnt, idx = _make_lathe(bowl_profile, segs=36)
    _define_mesh(stage, "/TeaBowl_PropRoot/Bowl_Body", pts, nrm, cnt, idx, mat_glaze)

    # Un-glazed clay foot ring at base (Y = 0.000 .. 0.007)
    foot_profile = [
        (0.0, 0.003),
        (0.021, 0.003),
        (0.023, 0.0),
        (0.027, 0.0),
        (0.028, 0.007),
        (0.0, 0.007),
    ]
    fpts, fnrm, fcnt, fidx = _make_lathe(foot_profile, segs=36)
    _define_mesh(stage, "/TeaBowl_PropRoot/Bowl_Foot", fpts, fnrm, fcnt, fidx, mat_foot)

    stage.GetRootLayer().Save()
    print(f"[usd] generated {out_path} (TeaBowl: r=0.052m, h=0.058m)")


def main() -> int:
    props_dir = Path(r"S:/Github/RAnimation/Assets/SkeletalAnimIK/props")
    props_dir.mkdir(parents=True, exist_ok=True)
    build_tumbler(props_dir / "Tumbler.usda")
    build_teabowl(props_dir / "TeaBowl.usda")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
