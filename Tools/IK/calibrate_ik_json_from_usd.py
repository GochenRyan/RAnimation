"""Pure-OpenUSD (pxr) clip manifest builder + data-driven IK calibration (zero Blender dependency).

Runs after Maya FBX2USD publishes ContactLab & selected _RM clips:
  1) Moves Maya-published _RM clips from _staging_rm/anim/ -> anim/*_RM.anim.usda and removes _staging_rm
  2) Builds metadata/UAL_Mannequin_clips.json (253 reused base clips + 15 Maya ContactLab clips + 10 Maya _RM clips)
     and attaches clip time markers from S:/AnimAssets/UAL_1/UAL_ContactLab_markers.json
  3) Scans skeleton.usda + published .anim.usda clips via pxr.UsdSkel to calibrate UAL_Mannequin.ik.json

Run with system Python or mayapy (any Python with pxr):
    python S:/Github/RAnimation/Tools/IK/calibrate_ik_json_from_usd.py
"""
from __future__ import annotations

import json
import math
import os
import shutil
from pxr import Gf, Usd, UsdSkel

SRC_CLIPS_JSON = r"S:\Github\RAnimation\Assets\SkeletalAnimControls\ual_mannequin\metadata\UAL_Mannequin_clips.json"
MARKERS_JSON = r"S:\AnimAssets\UAL_1\UAL_ContactLab_markers.json"
DST_DIR = r"S:\Github\RAnimation\Assets\SkeletalAnimIK\characters\ual_mannequin"
DST_SKEL = os.path.join(DST_DIR, "model", "skeleton.usda")
DST_ANIM_DIR = os.path.join(DST_DIR, "anim")
STAGING_RM_DIR = os.path.join(DST_DIR, "_staging_rm")
DST_CLIPS_JSON = os.path.join(DST_DIR, "metadata", "UAL_Mannequin_clips.json")
DST_IK_JSON = os.path.join(DST_DIR, "UAL_Mannequin.ik.json")

NEW_CONTACTLAB_CLIPS = [
    ("Grip_CupHandle_R",           False, False, "RightHandFingers"),
    ("Grip_DoorLever_R",           False, False, "RightHandFingers"),
    ("PickUp_Table_R",             False, False, ""),
    ("Interact_R",                 False, False, ""),
    ("WallTouch_R",                False, False, "RightArm"),
    ("WallTouch_R_Enter",          False, False, "RightArm"),
    ("WallTouch_R_Hold_Loop",      True,  False, "RightArm"),
    ("WallTouch_R_Exit",           False, False, "RightArm"),
    ("Handrail_Slide_R",           False, False, "RightArm"),
    ("Handrail_Slide_R_Enter",     False, False, "RightArm"),
    ("Handrail_Slide_R_Hold_Loop", True,  False, "RightArm"),
    ("Handrail_Slide_R_Exit",      False, False, "RightArm"),
    ("Ladder_Idle_Loop",           True,  False, ""),
    ("Ladder_Up_Loop",             True,  True,  ""),
    ("Ladder_Down_Loop",           True,  True,  ""),
]

SELECTED_RM_CLIPS = [
    ("SafetyVault",      False),
    ("StepUp",           False),
    ("ClimbUp_1m",       False),
    ("ClimbUp_2m",       False),
    ("ClimbLedge",       False),
    ("Climb_Up_Loop",    True),
    ("Climb_Down_Loop",  True),
    ("Climb_Left_Loop",  True),
    ("Climb_Right_Loop", True),
    ("Roll",             False),
]


def _quat_mul(a: Gf.Quatd, b: Gf.Quatd) -> Gf.Quatd:
    return a * b


def _swing_twist_y(q: Gf.Quatd) -> tuple[Gf.Quatd, Gf.Quatd, float]:
    q = q.GetNormalized()
    im = q.GetImaginary()
    qt = Gf.Quatd(q.GetReal(), 0.0, im[1], 0.0)
    if qt.GetLength() < 1e-6:
        qt = Gf.Quatd(1.0, 0.0, 0.0, 0.0)
    else:
        qt = qt.GetNormalized()
    if qt.GetReal() < 0.0:
        qt = -qt
    qs = (q * qt.GetInverse()).GetNormalized()
    if qs.GetReal() < 0.0:
        qs = -qs
    twist_rad = 2.0 * math.atan2(qt.GetImaginary()[1], qt.GetReal())
    return qs, qt, twist_rad


def _percentile(vals: list[float], p: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(round((len(s) - 1) * p))))
    return s[idx]


def _read_anim_time_range(usda_path: str) -> tuple[float, float, float]:
    stage = Usd.Stage.Open(usda_path)
    fps = float(stage.GetTimeCodesPerSecond() or 30.0)
    f0 = float(stage.GetStartTimeCode())
    f1 = float(stage.GetEndTimeCode())
    return f0, f1, fps


def _find_maya_anim_file(anim_dir: str, short_name: str, suffix: str = "") -> str:
    candidates = [
        f"Armature_{short_name}{suffix}.anim.usda",
        f"{short_name}{suffix}.anim.usda",
    ]
    for fn in candidates:
        p = os.path.join(anim_dir, fn)
        if os.path.exists(p):
            return p
    # Case-insensitive exact stem match before rejecting (avoids prefix collisions like WallTouch_R vs WallTouch_R_Enter)
    wanted_exact = {fn.lower() for fn in candidates}
    for fn in os.listdir(anim_dir):
        if fn.lower() in wanted_exact:
            return os.path.join(anim_dir, fn)
    raise FileNotFoundError(f"Could not find published anim file for '{short_name}{suffix}' in {anim_dir}")


def harvest_staging_rm() -> None:
    staging_anim = os.path.join(STAGING_RM_DIR, "anim")
    if not os.path.isdir(staging_anim):
        return
    os.makedirs(DST_ANIM_DIR, exist_ok=True)
    moved = 0
    for short_name, _ in SELECTED_RM_CLIPS:
        src = _find_maya_anim_file(staging_anim, short_name)
        dst = os.path.join(DST_ANIM_DIR, f"Armature_{short_name}_RM.anim.usda")
        shutil.copy2(src, dst)
        moved += 1
    shutil.rmtree(STAGING_RM_DIR, ignore_errors=True)
    print(f"Harvested {moved} Maya-published _RM clips and cleaned {STAGING_RM_DIR}")


def build_clips_manifest() -> list[dict]:
    base_data = json.loads(open(SRC_CLIPS_JSON, "r", encoding="utf-8").read())
    base_clips = base_data["clips"] if isinstance(base_data, dict) else base_data

    markers_db = {}
    if os.path.exists(MARKERS_JSON):
        markers_db = json.loads(open(MARKERS_JSON, "r", encoding="utf-8").read())

    out_clips = []
    # 1. Reuse all 253 existing Maya-published base clips by relative path
    for c in base_clips:
        entry = dict(c)
        orig_file = entry.get("file", "")
        if not orig_file.startswith("../../../SkeletalAnimControls/"):
            entry["file"] = "../../../SkeletalAnimControls/ual_mannequin/" + orig_file.replace("\\", "/")
        out_clips.append(entry)

    # 2. Append 15 Maya-published ContactLab clips (with markers from UAL_ContactLab_markers.json)
    for short_name, loop, has_rm, overlay_mask in NEW_CONTACTLAB_CLIPS:
        fpath = _find_maya_anim_file(DST_ANIM_DIR, short_name)
        rel_file = "anim/" + os.path.basename(fpath)
        f0, f1, fps = _read_anim_time_range(fpath)
        m_info = markers_db.get(short_name, {})
        entry = {
            "name": f"Armature|{short_name}",
            "file": rel_file,
            "start": int(round(f0)),
            "end": int(round(f1)),
            "fps": fps,
            "loop": loop,
            "hasRootMotion": has_rm,
            "source": "UAL_ContactLab.fbx (Maya FBX2USD)",
        }
        if overlay_mask:
            entry["overlayMask"] = overlay_mask
        if m_info.get("markers"):
            entry["markers"] = m_info["markers"]
        out_clips.append(entry)

    # 3. Append 10 Maya-published _RM clips (from UAL1_RM.fbx / UAL2_RM.fbx)
    for short_name, loop in SELECTED_RM_CLIPS:
        fpath = _find_maya_anim_file(DST_ANIM_DIR, short_name, suffix="_RM")
        rel_file = "anim/" + os.path.basename(fpath)
        f0, f1, fps = _read_anim_time_range(fpath)
        out_clips.append({
            "name": f"Armature|{short_name}_RM",
            "file": rel_file,
            "start": int(round(f0)),
            "end": int(round(f1)),
            "fps": fps,
            "loop": loop,
            "hasRootMotion": True,
            "source": "UAL1_RM.fbx / UAL2_RM.fbx (Maya FBX2USD)",
        })

    os.makedirs(os.path.dirname(DST_CLIPS_JSON), exist_ok=True)
    manifest = {
        "asset": "UAL_Mannequin",
        "clipCount": len(out_clips),
        "clips": out_clips,
    }
    with open(DST_CLIPS_JSON, "w", encoding="utf-8") as fp:
        json.dump(manifest, fp, indent=2)
    print(f"Wrote {DST_CLIPS_JSON} ({len(out_clips)} total clips: {len(base_clips)} reused + {len(NEW_CONTACTLAB_CLIPS)} ContactLab + {len(SELECTED_RM_CLIPS)} _RM)")
    return out_clips


def calibrate_ik_json_from_usd(clips: list[dict]) -> dict:
    skel_stage = Usd.Stage.Open(DST_SKEL)
    skel_prim = [p for p in skel_stage.Traverse() if p.IsA(UsdSkel.Skeleton)][0]
    skel = UsdSkel.Skeleton(skel_prim)
    joints = [str(j) for j in skel.GetJointsAttr().Get()]
    leaf_names = [j.split("/")[-1] for j in joints]
    leaf_to_idx = {n: i for i, n in enumerate(leaf_names)}
    bind_xforms = [Gf.Matrix4d(m) for m in skel.GetBindTransformsAttr().Get()]
    rest_xforms = [Gf.Matrix4d(m) for m in skel.GetRestTransformsAttr().Get()]

    def mat_rot_quat(m: Gf.Matrix4d) -> Gf.Quatd:
        m_ortho = m.RemoveScaleShear()
        return m_ortho.ExtractRotationQuat().GetNormalized()

    rest_q = {leaf_names[i]: mat_rot_quat(rest_xforms[i]) for i in range(len(joints))}

    # Canonical engine basis: Y-up, right-handed, character forward = -Z (commit 33d8377 / CLAUDE.md).
    CANONICAL_FORWARD = Gf.Vec3d(0.0, 0.0, -1.0)
    CANONICAL_UP = Gf.Vec3d(0.0, 1.0, 0.0)

    # Metrics from canonical Y-up skeleton bind transforms
    foot_l_pos = bind_xforms[leaf_to_idx["foot_l"]].ExtractTranslation()
    ball_l_pos = bind_xforms[leaf_to_idx["ball_l"]].ExtractTranslation()
    pelvis_pos = bind_xforms[leaf_to_idx["pelvis"]].ExtractTranslation()
    assert ball_l_pos[2] < foot_l_pos[2], (
        f"Expected canonical -Z facing skeleton (ball_l.z < foot_l.z), got ball_l.z={ball_l_pos[2]:.4f}, foot_l.z={foot_l_pos[2]:.4f}"
    )
    # Skeleton is canonical Y-up metres (verified via publish_fbx_to_usd canonicalization)
    foot_height_offset = round(float(foot_l_pos[1]), 4)
    pelvis_rest_height = round(float(pelvis_pos[1]), 4)

    # Head aim (-Z canonical forward) and up (+Y) expressed in Head bind local frame
    head_bind_q = mat_rot_quat(bind_xforms[leaf_to_idx["Head"]])
    inv_head = head_bind_q.GetInverse()
    head_aim = inv_head.Transform(CANONICAL_FORWARD).GetNormalized()
    head_up = inv_head.Transform(CANONICAL_UP).GetNormalized()

    foot_bind_q = mat_rot_quat(bind_xforms[leaf_to_idx["foot_l"]])
    inv_foot = foot_bind_q.GetInverse()
    foot_up = inv_foot.Transform(CANONICAL_UP).GetNormalized()
    foot_fwd = inv_foot.Transform(CANONICAL_FORWARD).GetNormalized()

    hinge_bones = ["lowerarm_l", "lowerarm_r", "ball_l", "ball_r"]
    st_bones = [
        "thigh_l", "thigh_r", "calf_l", "calf_r", "foot_l", "foot_r",
        "clavicle_l", "clavicle_r", "upperarm_l", "upperarm_r",
        "hand_l", "hand_r", "spine_01", "spine_02", "spine_03",
        "neck_01", "Head",
    ]
    tracked = set(hinge_bones) | set(st_bones)

    hinge_axis_acc = {b: Gf.Vec3d(0.0, 0.0, 0.0) for b in hinge_bones}
    hinge_deltas: dict[str, list[Gf.Quatd]] = {b: [] for b in hinge_bones}
    st_stats: dict[str, dict[str, list[float]]] = {
        b: {"sx": [], "sz": [], "tw": []} for b in st_bones
    }

    # Scan published .anim.usda files (stride every 4th clip + all ContactLab/RM clips for speed & full coverage)
    sample_clips = []
    for i, c in enumerate(clips):
        if i >= 253 or (i % 4 == 0):
            sample_clips.append(c)

    for c in sample_clips:
        apath = os.path.normpath(os.path.join(DST_DIR, c["file"]))
        if not os.path.exists(apath):
            continue
        ast = Usd.Stage.Open(apath)
        aprims = [p for p in ast.Traverse() if p.IsA(UsdSkel.Animation)]
        if not aprims:
            continue
        anim = UsdSkel.Animation(aprims[0])
        ajoints = [str(j).split("/")[-1] for j in (anim.GetJointsAttr().Get() or [])]
        r_attr = anim.GetRotationsAttr()
        times = r_attr.GetTimeSamples() or [0.0]
        step = max(1, len(times) // 8)
        wanted = [(idx, jn) for idx, jn in enumerate(ajoints) if jn in tracked]
        for tc in times[::step]:
            rots = r_attr.Get(tc)
            if not rots:
                continue
            for ai, jn in wanted:
                q_cur = Gf.Quatd(rots[ai]).GetNormalized()
                q_delta = (rest_q[jn].GetInverse() * q_cur).GetNormalized()
                if q_delta.GetReal() < 0.0:
                    q_delta = -q_delta
                if jn in hinge_deltas:
                    hinge_deltas[jn].append(q_delta)
                    im = q_delta.GetImaginary()
                    sin_half = im.GetLength()
                    if sin_half > 0.08:
                        ax = im / sin_half
                        # Project onto plane orthogonal to bone +Y for pure flexion hinge axis
                        ax_ortho = Gf.Vec3d(ax[0], 0.0, ax[2])
                        if ax_ortho.GetLength() > 1e-4:
                            ax_ortho = ax_ortho.GetNormalized()
                            if Gf.Dot(ax_ortho, hinge_axis_acc[jn]) < 0.0 and hinge_axis_acc[jn].GetLength() > 0.5:
                                ax_ortho = -ax_ortho
                            hinge_axis_acc[jn] += ax_ortho * (2.0 * math.asin(min(1.0, sin_half)))
                else:
                    qs, _, tw = _swing_twist_y(q_delta)
                    im_s = qs.GetImaginary()
                    sin_s = im_s.GetLength()
                    ang_s = 2.0 * math.asin(min(1.0, sin_s))
                    if sin_s > 1e-5:
                        sx = ang_s * (im_s[0] / sin_s)
                        sz = ang_s * (im_s[2] / sin_s)
                    else:
                        sx = sz = 0.0
                    st_stats[jn]["sx"].append(math.degrees(sx))
                    st_stats[jn]["sz"].append(math.degrees(sz))
                    st_stats[jn]["tw"].append(math.degrees(tw))

    # Build calibrated limits
    anatomical_hinge_caps = {
        "lowerarm_l": (0.0, 145.0),
        "lowerarm_r": (0.0, 145.0),
        "ball_l": (-35.0, 65.0),
        "ball_r": (-35.0, 65.0),
    }
    # (swingPosXDeg, swingNegXDeg, swingPosZDeg, swingNegZDeg, twistMinDeg, twistMaxDeg)
    # Verified against UAL_Mannequin local bind axes (-Z forward):
    #   thigh_l/r: +X = hip extension (backward kick <= 45), -X = hip flexion (forward lift <= 125);
    #              +Z = move right (+X world: adduction on L <= 35, abduction on R <= 60).
    #   calf_l/r:  +X = knee flexion <= 145, -X = hyperextension guard <= 2, ±Z <= 12,
    #              Y-twist [-45, +45] preserves authored tibial turnout (e.g. Idle_Loop calf_r ~42 deg).
    #   upperarm_l/r: +X = forward flexion, -X = backward; arm drop from T-pose reaches ~85 deg -> cap 90.
    #   hand_l/r: UAL stores forearm pronation/supination (~85 deg) on hand local Y-axis (drives lowerarm_twist_01).
    anatomical_st_caps = {
        "thigh_l":    (45, 125, 35, 60, -45, 45),
        "thigh_r":    (45, 125, 60, 35, -45, 45),
        "calf_l":     (145, 2, 12, 12, -45, 45),
        "calf_r":     (145, 2, 12, 12, -45, 45),
        "foot_l":     (50, 45, 30, 30, -25, 25),
        "foot_r":     (50, 45, 30, 30, -25, 25),
        "clavicle_l": (25, 25, 25, 25, -20, 20),
        "clavicle_r": (25, 25, 25, 25, -20, 20),
        "upperarm_l": (135, 70, 135, 90, -85, 85),
        "upperarm_r": (135, 70, 90, 135, -85, 85),
        # hand_l/r carry full forearm pronation/supination (+-115 deg, split 50% onto lowerarm_twist_01),
        # which rotates the wrist flexion/extension axis (+Z in bind pose) across both X and Z in proximal lowerarm frame.
        "hand_l":     (75, 75, 80, 80, -115, 115),
        "hand_r":     (75, 75, 80, 80, -115, 115),
        "spine_01":   (35, 25, 25, 25, -30, 30),
        "spine_02":   (35, 25, 25, 25, -30, 30),
        "spine_03":   (35, 25, 25, 25, -35, 35),
        "neck_01":    (40, 35, 35, 35, -45, 45),
        "Head":       (45, 40, 35, 35, -60, 60),
    }
    # Physiological minimum twist allowance when authored clips bake zero axial twist on swing-only upper limbs.
    twist_floor_deg = {
        "upperarm_l": 85.0,
        "upperarm_r": 85.0,
        "thigh_l":    40.0,
        "thigh_r":    40.0,
        "calf_l":     45.0,
        "calf_r":     45.0,
        "hand_l":     115.0,
        "hand_r":     115.0,
    }

    joint_limits = []
    for b in hinge_bones:
        acc = hinge_axis_acc[b]
        # Canonical pure orthogonal hinge axis [1, 0, 0]
        axis = Gf.Vec3d(1.0, 0.0, 0.0) if acc.GetLength() < 1e-4 else Gf.Vec3d(acc[0], 0.0, acc[2]).GetNormalized()
        if abs(axis[0]) > 0.85:
            axis = Gf.Vec3d(1.0, 0.0, 0.0)
        angles = []
        for qd in hinge_deltas[b]:
            im = qd.GetImaginary()
            proj = Gf.Dot(im, axis)
            ang = math.degrees(2.0 * math.atan2(proj, qd.GetReal()))
            angles.append(ang)
        if angles and abs(_percentile(angles, 0.02)) > abs(_percentile(angles, 0.98)):
            axis = -axis
            angles = [-a for a in angles]
        lo_cap, hi_cap = anatomical_hinge_caps[b]
        p_lo = max(lo_cap, min(0.0, _percentile(angles, 0.01) - 5.0)) if angles else lo_cap
        p_hi = min(hi_cap, max(90.0 if "ball" not in b else 35.0, _percentile(angles, 0.99) + 10.0)) if angles else hi_cap
        joint_limits.append({
            "bone": b,
            "type": "Hinge",
            "hingeAxis": [round(axis[0], 4), round(axis[1], 4), round(axis[2], 4)],
            "minAngleDeg": round(p_lo, 1),
            "maxAngleDeg": round(p_hi, 1),
            "stiffness": 0.15 if "ball" not in b else 0.35,
            "softness": 0.12,
        })

    for b in st_bones:
        sxp_c, sxn_c, szp_c, szn_c, tmin_c, tmax_c = anatomical_st_caps[b]
        sxs = st_stats[b]["sx"]
        szs = st_stats[b]["sz"]
        tws = st_stats[b]["tw"]
        sxp = min(sxp_c, max(20.0, _percentile([x for x in sxs if x >= 0] or [20.0], 0.98) + 12.0))
        sxn = min(sxn_c, max(15.0, _percentile([-x for x in sxs if x <= 0] or [15.0], 0.98) + 12.0))
        szp = min(szp_c, max(15.0, _percentile([z for z in szs if z >= 0] or [15.0], 0.98) + 12.0))
        szn = min(szn_c, max(15.0, _percentile([-z for z in szs if z <= 0] or [15.0], 0.98) + 12.0))
        tw_floor = twist_floor_deg.get(b, 15.0)
        tmin = max(tmin_c, min(-tw_floor, _percentile(tws, 0.02) - 10.0)) if tws else tmin_c
        tmax = min(tmax_c, max(tw_floor, _percentile(tws, 0.98) + 10.0)) if tws else tmax_c
        joint_limits.append({
            "bone": b,
            "type": "SwingTwist",
            "twistAxis": [0.0, 1.0, 0.0],
            "swingPosXDeg": round(sxp, 1),
            "swingNegXDeg": round(sxn, 1),
            "swingPosZDeg": round(szp, 1),
            "swingNegZDeg": round(szn, 1),
            "twistMinDeg": round(tmin, 1),
            "twistMaxDeg": round(tmax, 1),
            "stiffness": 0.35 if b.startswith("spine") or b.startswith("clavicle") else 0.20,
            "softness": 0.15,
        })

    twist_drivers = [
        {"drivenBone": "upperarm_twist_01_l", "parentBone": "upperarm_l", "sourceBone": "upperarm_l", "mode": "proximalSelf", "twistAxis": [0, 1, 0], "ratio": -0.5},
        {"drivenBone": "lowerarm_twist_01_l", "parentBone": "lowerarm_l", "sourceBone": "hand_l",     "mode": "distalChild",  "twistAxis": [0, 1, 0], "ratio":  0.5},
        {"drivenBone": "upperarm_twist_01_r", "parentBone": "upperarm_r", "sourceBone": "upperarm_r", "mode": "proximalSelf", "twistAxis": [0, 1, 0], "ratio": -0.5},
        {"drivenBone": "lowerarm_twist_01_r", "parentBone": "lowerarm_r", "sourceBone": "hand_r",     "mode": "distalChild",  "twistAxis": [0, 1, 0], "ratio":  0.5},
        {"drivenBone": "thigh_twist_01_l",    "parentBone": "thigh_l",    "sourceBone": "thigh_l",    "mode": "proximalSelf", "twistAxis": [0, 1, 0], "ratio": -0.5},
        {"drivenBone": "calf_twist_01_l",     "parentBone": "calf_l",     "sourceBone": "foot_l",     "mode": "distalChild",  "twistAxis": [0, 1, 0], "ratio":  0.5},
        {"drivenBone": "thigh_twist_01_r",    "parentBone": "thigh_r",    "sourceBone": "thigh_r",    "mode": "proximalSelf", "twistAxis": [0, 1, 0], "ratio": -0.5},
        {"drivenBone": "calf_twist_01_r",     "parentBone": "calf_r",     "sourceBone": "foot_r",     "mode": "distalChild",  "twistAxis": [0, 1, 0], "ratio":  0.5},
    ]

    semantic_map = {
        "root": "root", "pelvis": "pelvis",
        "spine_01": "spine_01", "spine_02": "spine_02", "spine_03": "spine_03",
        "neck": "neck_01", "head": "Head",
        "clavicle_l": "clavicle_l", "upperarm_l": "upperarm_l", "lowerarm_l": "lowerarm_l", "hand_l": "hand_l",
        "clavicle_r": "clavicle_r", "upperarm_r": "upperarm_r", "lowerarm_r": "lowerarm_r", "hand_r": "hand_r",
        "thigh_l": "thigh_l", "calf_l": "calf_l", "foot_l": "foot_l", "ball_l": "ball_l",
        "thigh_r": "thigh_r", "calf_r": "calf_r", "foot_r": "foot_r", "ball_r": "ball_r",
    }

    # Canonical -Z forward: knees bend forward (-Z), elbows bend backward (+Z).
    chains = [
        {"name": "LeftLeg",  "solver": "TwoBone", "targetName": "FootL",  "bones": ["thigh_l", "calf_l", "foot_l"], "defaultPoleLocal": [0.0, 0.0, -1.0], "weight": 1.0, "softExtensionStart": 0.96, "allowStretch": False, "maxStretchRatio": 1.02, "maxIterations": 12, "tolerance": 0.002, "dampingLambda": 0.1, "enabled": True},
        {"name": "RightLeg", "solver": "TwoBone", "targetName": "FootR",  "bones": ["thigh_r", "calf_r", "foot_r"], "defaultPoleLocal": [0.0, 0.0, -1.0], "weight": 1.0, "softExtensionStart": 0.96, "allowStretch": False, "maxStretchRatio": 1.02, "maxIterations": 12, "tolerance": 0.002, "dampingLambda": 0.1, "enabled": True},
        {"name": "LeftArm",  "solver": "TwoBone", "targetName": "HandL",  "bones": ["upperarm_l", "lowerarm_l", "hand_l"], "defaultPoleLocal": [0.0, 0.0, 1.0],  "weight": 1.0, "softExtensionStart": 0.96, "allowStretch": False, "maxStretchRatio": 1.02, "maxIterations": 12, "tolerance": 0.002, "dampingLambda": 0.1, "enabled": True},
        {"name": "RightArm", "solver": "TwoBone", "targetName": "HandR",  "bones": ["upperarm_r", "lowerarm_r", "hand_r"], "defaultPoleLocal": [0.0, 0.0, 1.0],  "weight": 1.0, "softExtensionStart": 0.96, "allowStretch": False, "maxStretchRatio": 1.02, "maxIterations": 12, "tolerance": 0.002, "dampingLambda": 0.1, "enabled": True},
        {"name": "LookAt",   "solver": "Aim",     "targetName": "LookAt", "bones": ["spine_02", "spine_03", "neck_01", "Head"], "boneWeights": [0.15, 0.20, 0.30, 0.55], "aimAxis": [round(head_aim[0], 4), round(head_aim[1], 4), round(head_aim[2], 4)], "upAxis": [round(head_up[0], 4), round(head_up[1], 4), round(head_up[2], 4)], "clampAngleDeg": 65.0, "deadZoneDeg": 4.0, "fadeOutAngleDeg": 115.0, "weight": 1.0, "enabled": True},
        {"name": "Spine",    "solver": "FABRIK",  "targetName": "Spine",  "bones": ["spine_01", "spine_02", "spine_03", "neck_01"], "defaultPoleLocal": [0.0, 0.0, -1.0], "weight": 1.0, "maxIterations": 12, "tolerance": 0.003, "dampingLambda": 0.15, "enabled": True},
    ]

    # Post-calibration sanity assertions (guard against +Z/-Z axis regressions)
    assert Gf.Dot(head_bind_q.Transform(head_aim), CANONICAL_FORWARD) > 0.95, "head_aim must point along canonical -Z"
    assert Gf.Dot(head_bind_q.Transform(head_up), CANONICAL_UP) > 0.95, "head_up must point along +Y"
    assert Gf.Dot(foot_bind_q.Transform(foot_up), CANONICAL_UP) > 0.95, "foot_up must point along +Y"
    assert Gf.Dot(foot_bind_q.Transform(foot_fwd), CANONICAL_FORWARD) > 0.95, "foot_fwd must point along canonical -Z"
    lim_by_bone = {l["bone"]: l for l in joint_limits}
    assert lim_by_bone["thigh_l"]["swingNegXDeg"] >= 90.0, "thigh_l forward flexion (-X) must allow >= 90 deg"
    assert lim_by_bone["thigh_r"]["swingNegXDeg"] >= 90.0, "thigh_r forward flexion (-X) must allow >= 90 deg"

    ik_doc = {
        "version": 1,
        "skeleton": "UAL_Mannequin",
        "metrics": {
            "footHeightOffset": foot_height_offset,
            "handNormalOffset": 0.045,
            "pelvisRestHeight": pelvis_rest_height,
            "headAimAxis": [round(head_aim[0], 4), round(head_aim[1], 4), round(head_aim[2], 4)],
            "headUpAxis": [round(head_up[0], 4), round(head_up[1], 4), round(head_up[2], 4)],
            "footUpAxis": [round(foot_up[0], 4), round(foot_up[1], 4), round(foot_up[2], 4)],
            "footForwardAxis": [round(foot_fwd[0], 4), round(foot_fwd[1], 4), round(foot_fwd[2], 4)],
        },
        "semanticMap": semantic_map,
        "twistDrivers": twist_drivers,
        "jointLimits": joint_limits,
        "chains": chains,
    }

    with open(DST_IK_JSON, "w", encoding="utf-8") as fp:
        json.dump(ik_doc, fp, indent=2)
    print(f"Wrote pure-USD calibrated {DST_IK_JSON} ({len(joint_limits)} limits, {len(twist_drivers)} twist drivers, {len(chains)} chains, footHeightOffset={foot_height_offset})")
    return ik_doc


def main() -> None:
    harvest_staging_rm()
    clips = build_clips_manifest()
    calibrate_ik_json_from_usd(clips)


if __name__ == "__main__":
    main()
