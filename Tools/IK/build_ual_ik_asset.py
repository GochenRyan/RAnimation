"""Build independent 73-bone IK UAL_Mannequin USD asset (65 original + 8 bypass leaf Twist bones).

Run with Maya's Python (which ships pxr USD):
    D:/Autodesk/Maya2026/bin/mayapy.exe S:/Github/RAnimation/Tools/IK/build_ual_ik_asset.py
"""
from __future__ import annotations

import math
import os
import shutil
from pxr import Gf, Sdf, Usd, UsdGeom, UsdSkel, Vt

SRC_DIR = r"S:\Github\RAnimation\Assets\SkeletalAnimControls\ual_mannequin"
DST_DIR = r"S:\Github\RAnimation\Assets\SkeletalAnimIK\characters\ual_mannequin"

# (twist_name, parent_leaf, child_leaf_for_segment, mode)
# mode == 'distal': 0% at parent (elbow/knee) -> 100% at child (wrist/ankle)
# mode == 'proximal': 100% at parent (shoulder/hip) -> 0% at child (elbow/knee)
TWIST_SPECS = [
    ("upperarm_twist_01_l", "upperarm_l", "lowerarm_l", "proximal"),
    ("lowerarm_twist_01_l", "lowerarm_l", "hand_l",     "distal"),
    ("upperarm_twist_01_r", "upperarm_r", "lowerarm_r", "proximal"),
    ("lowerarm_twist_01_r", "lowerarm_r", "hand_r",     "distal"),
    ("thigh_twist_01_l",    "thigh_l",    "calf_l",     "proximal"),
    ("calf_twist_01_l",     "calf_l",     "foot_l",     "distal"),
    ("thigh_twist_01_r",    "thigh_r",    "calf_r",     "proximal"),
    ("calf_twist_01_r",     "calf_r",     "foot_r",     "distal"),
]


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def main() -> None:
    src_model = os.path.join(SRC_DIR, "model")
    dst_model = os.path.join(DST_DIR, "model")
    os.makedirs(dst_model, exist_ok=True)
    os.makedirs(os.path.join(DST_DIR, "anim"), exist_ok=True)
    os.makedirs(os.path.join(DST_DIR, "metadata"), exist_ok=True)
    os.makedirs(os.path.join(DST_DIR, "baked"), exist_ok=True)

    # 1. Copy untouched layers (model.usda, material.usda, geometry.usda, asset root)
    for rel in ("UAL_Mannequin.asset.usda",):
        shutil.copy2(os.path.join(SRC_DIR, rel), os.path.join(DST_DIR, rel))
    for fn in ("model.usda", "material.usda", "geometry.usda", "skeleton.usda", "skinning.usda"):
        shutil.copy2(os.path.join(src_model, fn), os.path.join(dst_model, fn))

    # 2. Author 8 bypass leaf Twist joints in dst/model/skeleton.usda
    skel_path = os.path.join(dst_model, "skeleton.usda")
    skel_stage = Usd.Stage.Open(skel_path)
    skel_prim = skel_stage.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Armature/root")
    if not skel_prim:
        raise RuntimeError("Skeleton prim not found in skeleton.usda")
    skel = UsdSkel.Skeleton(skel_prim)

    joints = list(skel.GetJointsAttr().Get())
    bind_xforms = list(skel.GetBindTransformsAttr().Get())
    rest_xforms = list(skel.GetRestTransformsAttr().Get())

    assert len(joints) == 65, f"Expected 65 base joints, got {len(joints)}"
    leaf_to_idx = {str(j).split("/")[-1]: i for i, j in enumerate(joints)}

    # Keep track of bind positions and twist indices for skinning
    twist_index_by_parent: dict[int, tuple[int, int, str]] = {}

    for twist_name, parent_leaf, child_leaf, mode in TWIST_SPECS:
        p_idx = leaf_to_idx[parent_leaf]
        c_idx = leaf_to_idx[child_leaf]
        p_path = str(joints[p_idx])
        c_rest = Gf.Matrix4d(rest_xforms[c_idx])
        limb_len = c_rest.ExtractTranslation().GetLength()

        # Local rest transform: pure translation along +Y to midpoint of limb segment, identity rotation.
        # Because translation along Y commutes with Y-axis rotation, T(0, L/2, 0) * R_y(theta) * T(0, -L/2, 0) == R_y(theta),
        # guaranteeing zero translation drift and exact skinning identity at theta = 0.
        local_rest = Gf.Matrix4d(1.0)
        local_rest.SetTranslateOnly(Gf.Vec3d(0.0, 0.5 * limb_len, 0.0))

        # USD row-vector convention: world_bind = local_rest * parent_world_bind
        parent_bind = Gf.Matrix4d(bind_xforms[p_idx])
        twist_bind = local_rest * parent_bind

        new_idx = len(joints)
        joints.append(p_path + "/" + twist_name)
        rest_xforms.append(local_rest)
        bind_xforms.append(twist_bind)
        leaf_to_idx[twist_name] = new_idx
        twist_index_by_parent[p_idx] = (new_idx, c_idx, mode)
        print(f"Added joint[{new_idx:02d}] {twist_name:22s} parent={parent_leaf:10s} len={limb_len:.4f}m mode={mode}")

    skel.GetJointsAttr().Set(Vt.TokenArray(joints))
    skel.GetBindTransformsAttr().Set(Vt.Matrix4dArray(bind_xforms))
    skel.GetRestTransformsAttr().Set(Vt.Matrix4dArray(rest_xforms))
    skel_stage.GetRootLayer().Save()
    print(f"Saved 73-joint skeleton to {skel_path}")

    # 3. Read bind-pose vertices from geometry.usda
    geo_stage = Usd.Stage.Open(os.path.join(dst_model, "geometry.usda"))
    mesh_prim = geo_stage.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Mannequin")
    points = list(UsdGeom.Mesh(mesh_prim).GetPointsAttr().Get())

    # 4. Split limb vertex weights cleanly in dst/model/skinning.usda
    skin_path = os.path.join(dst_model, "skinning.usda")
    skin_stage = Usd.Stage.Open(skin_path)
    skin_prim = skin_stage.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Mannequin")
    binding = UsdSkel.BindingAPI(skin_prim)

    geom_bind = Gf.Matrix4d(binding.GetGeomBindTransformAttr().Get())
    ji_pv = binding.GetJointIndicesPrimvar()
    jw_pv = binding.GetJointWeightsPrimvar()
    elem_size = ji_pv.GetElementSize()
    old_indices = list(ji_pv.Get())
    old_weights = list(jw_pv.Get())

    num_verts = len(points)
    assert len(old_indices) == num_verts * elem_size
    assert len(old_weights) == num_verts * elem_size

    # Precompute canonical bind-pose joint world positions (row-vector translation)
    joint_world_pos = [Gf.Matrix4d(m).ExtractTranslation() for m in bind_xforms]

    new_indices = [0] * (num_verts * elem_size)
    new_weights = [0.0] * (num_verts * elem_size)

    modified_counts = {name: 0 for name, _, _, _ in TWIST_SPECS}
    max_weight_sum_err = 0.0
    max_zero_twist_pos_err = 0.0

    # Precompute inverse bind transforms for zero-twist identity verification
    inv_binds = [Gf.Matrix4d(m).GetInverse() for m in bind_xforms]

    for v in range(num_verts):
        p_local = Gf.Vec3d(points[v][0], points[v][1], points[v][2])
        p_world = geom_bind.Transform(p_local)

        # Collect existing non-zero influences
        inf: dict[int, float] = {}
        base = v * elem_size
        for k in range(elem_size):
            w = float(old_weights[base + k])
            if w > 1e-7:
                j = int(old_indices[base + k])
                inf[j] = inf.get(j, 0.0) + w

        # Split any limb bone weight onto its bypass Twist bone using smooth axial ramp
        additions: dict[int, float] = {}
        for p_idx, (t_idx, c_idx, mode) in twist_index_by_parent.items():
            if p_idx not in inf:
                continue
            w_main = inf[p_idx]
            a_pos = joint_world_pos[p_idx]
            b_pos = joint_world_pos[c_idx]
            seg = b_pos - a_pos
            seg_len_sq = Gf.Dot(seg, seg)
            if seg_len_sq < 1e-8:
                continue
            u = Gf.Dot(p_world - a_pos, seg) / seg_len_sq
            if mode == "distal":
                alpha = smoothstep(0.15, 0.90, u)
            else:
                alpha = 1.0 - smoothstep(0.10, 0.85, u)

            if alpha > 1e-4:
                w_twist = w_main * alpha
                w_remain = w_main - w_twist
                inf[p_idx] = w_remain
                additions[t_idx] = additions.get(t_idx, 0.0) + w_twist
                t_name = str(joints[t_idx]).split("/")[-1]
                modified_counts[t_name] += 1

        for t_idx, w in additions.items():
            inf[t_idx] = inf.get(t_idx, 0.0) + w

        # Enforce <= min(4, elem_size) non-zero influences per vertex (matches engine vertex format)
        items = [(j, w) for j, w in inf.items() if w > 1e-6]
        items.sort(key=lambda pair: pair[1], reverse=True)
        items = items[:min(4, elem_size)]
        w_sum = sum(w for _, w in items)
        if w_sum > 1e-8:
            items = [(j, w / w_sum) for j, w in items]
            max_weight_sum_err = max(max_weight_sum_err, abs(sum(w for _, w in items) - 1.0))

        for k, (j, w) in enumerate(items):
            new_indices[base + k] = j
            new_weights[base + k] = w

        # Zero-twist identity check: at bind pose every skin matrix is inv_bind * bind == I
        p_check = Gf.Vec3d(0.0, 0.0, 0.0)
        for j, w in items:
            m = inv_binds[j] * bind_xforms[j]
            p_check += m.Transform(p_world) * w
        max_zero_twist_pos_err = max(max_zero_twist_pos_err, (p_check - p_world).GetLength())

    if binding.GetJointsAttr().HasAuthoredValue():
        binding.GetJointsAttr().Set(Vt.TokenArray(joints))
    ji_pv.Set(Vt.IntArray(new_indices))
    jw_pv.Set(Vt.FloatArray(new_weights))
    skin_stage.GetRootLayer().Save()

    print("Skinning twist weight split complete:")
    for name, cnt in modified_counts.items():
        print(f"  {name:22s}: {cnt} vertices updated")
    print(f"Verification: max_weight_sum_err={max_weight_sum_err:.2e}, max_zero_twist_err={max_zero_twist_pos_err:.2e} m")


if __name__ == "__main__":
    main()
