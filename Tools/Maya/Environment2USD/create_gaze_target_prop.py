"""Generate a lightweight canonical PBR GazeTarget prop (Assets/SkeletalAnimIK/props/GazeTarget.usda)
using pure OpenUSD (pxr, zero Blender dependencies): a UV-sphere core + equatorial accent ring
for Contact_Lab Station 14_Gaze visual Look-At verification.
"""

from __future__ import annotations

import math
from pathlib import Path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt


def _make_sphere(radius: float, seg_u: int = 24, seg_v: int = 16):
    pts = []
    normals = []
    counts = []
    indices = []

    for iv in range(seg_v + 1):
        phi = math.pi * iv / seg_v
        sin_p = math.sin(phi)
        cos_p = math.cos(phi)
        for iu in range(seg_u):
            theta = 2.0 * math.pi * iu / seg_u
            nx = sin_p * math.cos(theta)
            ny = cos_p
            nz = sin_p * math.sin(theta)
            pts.append(Gf.Vec3f(radius * nx, radius * ny, radius * nz))
            normals.append(Gf.Vec3f(nx, ny, nz))

    for iv in range(seg_v):
        for iu in range(seg_u):
            iu_next = (iu + 1) % seg_u
            a = iv * seg_u + iu
            b = iv * seg_u + iu_next
            c = (iv + 1) * seg_u + iu_next
            d = (iv + 1) * seg_u + iu
            if iv > 0:
                counts.append(3)
                indices.extend([a, b, c])
            if iv < seg_v - 1:
                counts.append(3)
                indices.extend([a, c, d])
    return pts, normals, counts, indices


def _make_torus(major_r: float, minor_r: float, seg_u: int = 32, seg_v: int = 12):
    pts = []
    normals = []
    counts = []
    indices = []
    for iu in range(seg_u):
        u = 2.0 * math.pi * iu / seg_u
        cu, su = math.cos(u), math.sin(u)
        for iv in range(seg_v):
            v = 2.0 * math.pi * iv / seg_v
            cv, sv = math.cos(v), math.sin(v)
            r = major_r + minor_r * cv
            pts.append(Gf.Vec3f(r * cu, minor_r * sv, r * su))
            normals.append(Gf.Vec3f(cv * cu, sv, cv * su))
    for iu in range(seg_u):
        iu_n = (iu + 1) % seg_u
        for iv in range(seg_v):
            iv_n = (iv + 1) % seg_v
            a = iu * seg_v + iv
            b = iu_n * seg_v + iv
            c = iu_n * seg_v + iv_n
            d = iu * seg_v + iv_n
            counts.extend([3, 3])
            indices.extend([a, c, b, a, d, c])
    return pts, normals, counts, indices


def _define_preview_material(stage: Usd.Stage, path: str, color: tuple[float, float, float], roughness: float, metallic: float):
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
    ext = UsdGeom.Boundable.ComputeExtentFromPlugins(mesh, 0)
    if ext:
        mesh.GetExtentAttr().Set(ext)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def main() -> int:
    out_path = Path(r"S:/Github/RAnimation/Assets/SkeletalAnimIK/props/GazeTarget.usda")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists():
        out_path.unlink()

    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = "Dynamic PBR gaze target sphere for Contact_Lab Station 14_Gaze (canonical meters, Y-up)."

    root = UsdGeom.Xform.Define(stage, "/GazeTarget_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())

    UsdGeom.Scope.Define(stage, "/GazeTarget_PropRoot/mtl")
    mat_core = _define_preview_material(stage, "/GazeTarget_PropRoot/mtl/CoreOchre", (0.92, 0.48, 0.08), 0.25, 0.15)
    mat_ring = _define_preview_material(stage, "/GazeTarget_PropRoot/mtl/RingCyan", (0.12, 0.78, 0.88), 0.20, 0.45)

    pts, nrm, cnt, idx = _make_sphere(0.095)
    _define_mesh(stage, "/GazeTarget_PropRoot/TargetCore", pts, nrm, cnt, idx, mat_core)

    rpts, rnrm, rcnt, ridx = _make_torus(0.125, 0.014)
    _define_mesh(stage, "/GazeTarget_PropRoot/TargetRing", rpts, rnrm, rcnt, ridx, mat_ring)

    stage.GetRootLayer().Save()
    print(f"[usd] generated {out_path} (2 meshes: TargetCore + TargetRing)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
