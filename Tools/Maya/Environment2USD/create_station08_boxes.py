"""Generate three additional canonical PBR box/crate prop assets for Contact_Lab Station 08
using pure OpenUSD (pxr, zero Blender dependencies):
  1. AmmoCrate.usda   (SideHandlesUnderhand: olive-drab military ammo crate with sturdy horizontal side handles)
  2. WoodenCrate.usda (BottomEdgeCradle:     handleless slatted shipping wooden crate, auto-sized from bounds)
  3. ToolBox.usda     (TopHandleSingle:      red steel mechanic's toolbox with centered top carry handle)

All assets are bottom-pivoted at (0, 0, 0), canonical meters, Y-up, with clean multi-material PBR shading.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Tuple
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt


def _define_preview_material(
    stage: Usd.Stage,
    path: str,
    color: Tuple[float, float, float],
    roughness: float,
    metallic: float,
):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


class _MeshBuilder:
    def __init__(self) -> None:
        self.pts: List[Gf.Vec3f] = []
        self.normals: List[Gf.Vec3f] = []
        self.counts: List[int] = []
        self.indices: List[int] = []

    def add_quad(self, a: Gf.Vec3f, b: Gf.Vec3f, c: Gf.Vec3f, d: Gf.Vec3f, n: Gf.Vec3f) -> None:
        base = len(self.pts)
        self.pts.extend([a, b, c, d])
        self.normals.extend([n, n, n, n])
        self.counts.append(4)
        self.indices.extend([base, base + 1, base + 2, base + 3])

    def add_box(self, x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> None:
        # CCW outward-facing quads matching OpenGL/Vulkan right-handed winding
        p000 = Gf.Vec3f(x0, y0, z0)
        p100 = Gf.Vec3f(x1, y0, z0)
        p110 = Gf.Vec3f(x1, y1, z0)
        p010 = Gf.Vec3f(x0, y1, z0)
        p001 = Gf.Vec3f(x0, y0, z1)
        p101 = Gf.Vec3f(x1, y0, z1)
        p111 = Gf.Vec3f(x1, y1, z1)
        p011 = Gf.Vec3f(x0, y1, z1)
        self.add_quad(p001, p101, p111, p011, Gf.Vec3f(0, 0, 1))   # +Z
        self.add_quad(p100, p000, p010, p110, Gf.Vec3f(0, 0, -1))  # -Z
        self.add_quad(p101, p100, p110, p111, Gf.Vec3f(1, 0, 0))   # +X
        self.add_quad(p000, p001, p011, p010, Gf.Vec3f(-1, 0, 0))  # -X
        self.add_quad(p011, p111, p110, p010, Gf.Vec3f(0, 1, 0))   # +Y
        self.add_quad(p000, p100, p101, p001, Gf.Vec3f(0, -1, 0))  # -Y

    def add_cylinder(
        self,
        p0: Gf.Vec3f,
        p1: Gf.Vec3f,
        radius: float,
        segs: int = 16,
        cap: bool = True,
    ) -> None:
        axis = p1 - p0
        length = axis.GetLength()
        if length < 1e-6:
            return
        d = axis / length
        ref = Gf.Vec3f(0, 1, 0) if abs(d[1]) < 0.9 else Gf.Vec3f(1, 0, 0)
        u = Gf.Cross(ref, d).GetNormalized()
        v = Gf.Cross(d, u).GetNormalized()

        ring0: List[Gf.Vec3f] = []
        ring1: List[Gf.Vec3f] = []
        nrms: List[Gf.Vec3f] = []
        for s in range(segs):
            ang = 2.0 * math.pi * s / segs
            ca, sa = math.cos(ang), math.sin(ang)
            n = (u * ca + v * sa).GetNormalized()
            nrms.append(n)
            ring0.append(p0 + n * radius)
            ring1.append(p1 + n * radius)

        for s in range(segs):
            sn = (s + 1) % segs
            base = len(self.pts)
            self.pts.extend([ring0[s], ring0[sn], ring1[sn], ring1[s]])
            self.normals.extend([nrms[s], nrms[sn], nrms[sn], nrms[s]])
            self.counts.append(4)
            self.indices.extend([base, base + 1, base + 2, base + 3])

        if cap:
            # Cap at p0 (-d) and p1 (+d)
            c0_idx = len(self.pts)
            self.pts.append(p0)
            self.normals.append(-d)
            for s in range(segs):
                self.pts.append(ring0[s])
                self.normals.append(-d)
            for s in range(segs):
                sn = (s + 1) % segs
                self.counts.append(3)
                self.indices.extend([c0_idx, c0_idx + 1 + sn, c0_idx + 1 + s])

            c1_idx = len(self.pts)
            self.pts.append(p1)
            self.normals.append(d)
            for s in range(segs):
                self.pts.append(ring1[s])
                self.normals.append(d)
            for s in range(segs):
                sn = (s + 1) % segs
                self.counts.append(3)
                self.indices.extend([c1_idx, c1_idx + 1 + s, c1_idx + 1 + sn])

    def write(self, stage: Usd.Stage, path: str, material) -> UsdGeom.Mesh:
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.GetPointsAttr().Set(Vt.Vec3fArray(self.pts))
        mesh.GetNormalsAttr().Set(Vt.Vec3fArray(self.normals))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(self.counts))
        mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(self.indices))
        mesh.GetSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
        mesh.GetDoubleSidedAttr().Set(True)
        ext = UsdGeom.Boundable.ComputeExtentFromPlugins(mesh, 0)
        if ext:
            mesh.GetExtentAttr().Set(ext)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        return mesh


def build_ammo_crate(out_path: Path) -> None:
    """Olive-drab military ammo crate (SideHandlesUnderhand):
    Shell: X=[-0.23, +0.23], Y=[0.0, 0.30], Z=[-0.16, +0.16]
    Sturdy horizontal side handles at X = +-0.268, Y = 0.195, Z in [-0.068, +0.068], radius = 0.011 m.
    """
    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        "Dynamic interactive prop 'AmmoCrate' (SideHandlesUnderhand archetype, horizontal steel side handles, bottom-pivoted)."
    )

    root = UsdGeom.Xform.Define(stage, "/AmmoCrate_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(stage, "/AmmoCrate_PropRoot/mtl")

    mat_olive = _define_preview_material(stage, "/AmmoCrate_PropRoot/mtl/OliveSteel", (0.24, 0.30, 0.19), 0.52, 0.25)
    mat_trim = _define_preview_material(stage, "/AmmoCrate_PropRoot/mtl/DarkIron", (0.16, 0.17, 0.16), 0.45, 0.62)
    mat_handle = _define_preview_material(stage, "/AmmoCrate_PropRoot/mtl/BrassHandle", (0.82, 0.64, 0.24), 0.30, 0.80)

    # Main olive steel body + reinforced lid
    body = _MeshBuilder()
    body.add_box(-0.220, 0.012, -0.155, 0.220, 0.265, 0.155)
    body.add_box(-0.230, 0.265, -0.165, 0.230, 0.300, 0.165)
    body.write(stage, "/AmmoCrate_PropRoot/AmmoCrate_Body", mat_olive)

    # Dark iron base skid, corner brackets & front latches
    trim = _MeshBuilder()
    trim.add_box(-0.228, 0.000, -0.162, 0.228, 0.016, 0.162)
    # 4 vertical corner protectors
    for sx in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            cx = sx * 0.218
            cz = sz * 0.153
            trim.add_box(cx - 0.014, 0.016, cz - 0.014, cx + 0.014, 0.268, cz + 0.014)
    # Two front latches (+Z face)
    for lx in (-0.11, 0.11):
        trim.add_box(lx - 0.018, 0.215, 0.155, lx + 0.018, 0.285, 0.174)
    # Handle mounting plates on +-X faces
    for sx in (-1.0, 1.0):
        x_in = sx * 0.220
        x_out = sx * 0.230
        trim.add_box(min(x_in, x_out), 0.165, -0.088, max(x_in, x_out), 0.225, 0.088)
    trim.write(stage, "/AmmoCrate_PropRoot/AmmoCrate_Trim", mat_trim)

    # Sturdy U-shaped horizontal side handle bars at X = +-0.268, Y = 0.195, Z in [-0.068, +0.068]
    handles = _MeshBuilder()
    for sx in (-1.0, 1.0):
        x_wall = sx * 0.226
        x_bar = sx * 0.268
        y_bar = 0.195
        r_tube = 0.011
        # Horizontal grip bar along Z
        handles.add_cylinder(Gf.Vec3f(x_bar, y_bar, -0.068), Gf.Vec3f(x_bar, y_bar, 0.068), r_tube, 16)
        # Front & rear return arms to side wall
        handles.add_cylinder(Gf.Vec3f(x_wall, y_bar, -0.068), Gf.Vec3f(x_bar, y_bar, -0.068), r_tube * 0.92, 12)
        handles.add_cylinder(Gf.Vec3f(x_wall, y_bar, 0.068), Gf.Vec3f(x_bar, y_bar, 0.068), r_tube * 0.92, 12)
    handles.write(stage, "/AmmoCrate_PropRoot/AmmoCrate_Handles", mat_handle)

    stage.GetRootLayer().Save()


def build_wooden_crate(out_path: Path) -> None:
    """Handleless slatted wooden shipping crate (BottomEdgeCradle):
    Outer bounds: X=[-0.22, +0.22], Y=[0.0, 0.34], Z=[-0.18, +0.18] (0.44 x 0.34 x 0.36 m).
    Zero handles — hands auto-derive bottom side corners from ModelLocalBounds!
    """
    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        "Dynamic interactive prop 'WoodenCrate' (BottomEdgeCradle archetype, handleless slatted shipping crate, bottom-pivoted)."
    )

    root = UsdGeom.Xform.Define(stage, "/WoodenCrate_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(stage, "/WoodenCrate_PropRoot/mtl")

    mat_plank = _define_preview_material(stage, "/WoodenCrate_PropRoot/mtl/PinePlank", (0.64, 0.48, 0.30), 0.78, 0.02)
    mat_frame = _define_preview_material(stage, "/WoodenCrate_PropRoot/mtl/OakFrame", (0.48, 0.34, 0.20), 0.72, 0.04)

    # Recessed inner wooden planks box
    hx, hy, hz = 0.220, 0.340, 0.180
    planks = _MeshBuilder()
    planks.add_box(-(hx - 0.012), 0.010, -(hz - 0.012), (hx - 0.012), hy - 0.010, (hz - 0.012))
    planks.write(stage, "/WoodenCrate_PropRoot/WoodenCrate_Planks", mat_plank)

    # Outer perimeter battens / frame rails along all 12 edges + middle horizontal slat
    frame = _MeshBuilder()
    b = 0.036  # batten width
    t = 0.016  # batten thickness proud of planks
    # Bottom & top X-rails (front +Z and back -Z)
    for y0, y1 in ((0.0, b), (hy - b, hy)):
        frame.add_box(-hx, y0, hz - t, hx, y1, hz)
        frame.add_box(-hx, y0, -hz, hx, y1, -hz + t)
        # Left -X and right +X Z-rails
        frame.add_box(-hx, y0, -hz, -hx + t, y1, hz)
        frame.add_box(hx - t, y0, -hz, hx, y1, hz)
    # 4 vertical corner posts
    for sx in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            x0 = sx * hx - (b if sx > 0 else 0.0)
            x1 = sx * hx + (0.0 if sx > 0 else b)
            z0 = sz * hz - (b if sz > 0 else 0.0)
            z1 = sz * hz + (0.0 if sz > 0 else b)
            frame.add_box(x0, b, z0, x1, hy - b, z1)
    # Middle horizontal reinforcement bands on all 4 sides
    ym0, ym1 = 0.5 * hy - 0.016, 0.5 * hy + 0.016
    frame.add_box(-hx, ym0, hz - t, hx, ym1, hz)
    frame.add_box(-hx, ym0, -hz, hx, ym1, -hz + t)
    frame.add_box(-hx, ym0, -hz, -hx + t, ym1, hz)
    frame.add_box(hx - t, ym0, -hz, hx, ym1, hz)
    # Top lid flush slats
    frame.add_box(-hx, hy - 0.014, -hz, hx, hy, -hz + b)
    frame.add_box(-hx, hy - 0.014, hz - b, hx, hy, hz)
    frame.add_box(-hx, hy - 0.014, -0.022, hx, hy, 0.022)
    frame.write(stage, "/WoodenCrate_PropRoot/WoodenCrate_Frame", mat_frame)

    stage.GetRootLayer().Save()


def build_toolbox(out_path: Path) -> None:
    """Red enameled steel mechanic's toolbox (TopHandleSingle):
    Oriented so long axis runs along Z (front-to-back parallel to character's leg when carried at right side!):
      Body: X=[-0.10, +0.10], Y=[0.0, 0.195], Z=[-0.21, +0.21] (0.20 wide x 0.195 tall x 0.42 long).
      Centered top horizontal handle bar along Z at X = 0.0, Y = 0.245, Z in [-0.075, +0.075], radius = 0.011 m.
    """
    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().documentation = (
        "Dynamic interactive prop 'ToolBox' (TopHandleSingle archetype, red steel toolbox with centered top handle, bottom-pivoted)."
    )

    root = UsdGeom.Xform.Define(stage, "/ToolBox_PropRoot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(stage, "/ToolBox_PropRoot/mtl")

    mat_red = _define_preview_material(stage, "/ToolBox_PropRoot/mtl/EnamelRed", (0.72, 0.14, 0.12), 0.30, 0.35)
    mat_steel = _define_preview_material(stage, "/ToolBox_PropRoot/mtl/BrushedSteel", (0.76, 0.78, 0.80), 0.28, 0.82)
    mat_grip = _define_preview_material(stage, "/ToolBox_PropRoot/mtl/RubberGrip", (0.14, 0.14, 0.15), 0.72, 0.08)

    # Main red steel lower tub + stepped hip-roof lid
    body = _MeshBuilder()
    body.add_box(-0.100, 0.008, -0.210, 0.100, 0.145, 0.210)  # lower tub
    body.add_box(-0.104, 0.145, -0.214, 0.104, 0.175, 0.214)  # lid rim
    body.add_box(-0.078, 0.175, -0.196, 0.078, 0.198, 0.196)  # raised top crown
    body.write(stage, "/ToolBox_PropRoot/ToolBox_Body", mat_red)

    # Steel feet, front/back clasps & top handle brackets
    steel = _MeshBuilder()
    steel.add_box(-0.102, 0.000, -0.212, 0.102, 0.010, 0.212)
    # Side clasps on +X and -X faces
    for sx in (-1.0, 1.0):
        x0 = sx * 0.100
        x1 = sx * 0.112
        for lz in (-0.11, 0.11):
            steel.add_box(min(x0, x1), 0.115, lz - 0.016, max(x0, x1), 0.168, lz + 0.016)
    # Handle vertical risers at Z = +-0.075 from lid crown (Y=0.196) up to bar (Y=0.245)
    for sz in (-0.075, 0.075):
        steel.add_box(-0.014, 0.196, sz - 0.012, 0.014, 0.206, sz + 0.012)
        steel.add_cylinder(Gf.Vec3f(0.0, 0.200, sz), Gf.Vec3f(0.0, 0.245, sz), 0.008, 12)
    steel.write(stage, "/ToolBox_PropRoot/ToolBox_Hardware", mat_steel)

    # Top handle grip bar along Z at (0.0, 0.245, -0.075..+0.075), radius 0.011 m (4.7 cm clearance above lid!)
    grip = _MeshBuilder()
    grip.add_cylinder(Gf.Vec3f(0.0, 0.245, -0.078), Gf.Vec3f(0.0, 0.245, 0.078), 0.011, 16)
    grip.write(stage, "/ToolBox_PropRoot/ToolBox_Handle", mat_grip)

    stage.GetRootLayer().Save()


def main() -> None:
    props_dir = Path(r"S:\Github\RAnimation\Assets\SkeletalAnimIK\props")
    props_dir.mkdir(parents=True, exist_ok=True)
    build_ammo_crate(props_dir / "AmmoCrate.usda")
    build_wooden_crate(props_dir / "WoodenCrate.usda")
    build_toolbox(props_dir / "ToolBox.usda")
    print("Generated Station 08 props: AmmoCrate.usda, WoodenCrate.usda, ToolBox.usda")


if __name__ == "__main__":
    main()
