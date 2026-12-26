"""Author canonical Station 08 generalized multi-box Carry animations and symmetric finger grips
for UAL_Mannequin (pure OpenUSD pxr, zero Blender dependencies):
  1. Armature_Grip_CaseHandle_L / R (0..24 @ 30Hz): open -> cylindrical bar hook around r=1.2cm handle
  2. Armature_Grip_BoxCradle_L  / R (0..24 @ 30Hz): open -> supportive cupped palm for BottomEdgeCradle
  3. Armature_Carry_Idle_Loop       (full-body weighted carry idle)
  4. Armature_Carry_Walk_Fwd_Loop   (full-body heavy carry walk forward)
  5. Armature_Carry_Walk_Bwd_Loop   (full-body heavy carry walk backward)
  6. Armature_Carry_Walk_L_Loop     (full-body heavy carry walk left)
  7. Armature_Carry_Walk_R_Loop     (full-body heavy carry walk right)

Registers all 9 clips idempotently in metadata/UAL_Mannequin_clips.json.
After running this script, bake the TRS texture with:
    _Bin/Release/TrsTextureBaker.exe Assets/SkeletalAnimIK/characters/ual_mannequin/UAL_Mannequin.asset.usda --force
"""

from __future__ import annotations

import json
import math
import shutil
from pathlib import Path
from pxr import Gf, Usd, UsdSkel, Vt

CTRL_ANIM = Path(r"S:\Github\RAnimation\Assets\SkeletalAnimControls\ual_mannequin\anim")
IK_DIR = Path(r"S:\Github\RAnimation\Assets\SkeletalAnimIK\characters\ual_mannequin")
IK_ANIM = IK_DIR / "anim"
CLIPS_JSON = IK_DIR / "metadata" / "UAL_Mannequin_clips.json"
TEMPLATE_GRIP = IK_ANIM / "Armature_Grip_DoorLever_R.anim.usda"

UPPER_CARRY_JOINTS = {
    "spine_01", "spine_02", "spine_03", "neck_01", "Head",
    "clavicle_l", "upperarm_l", "lowerarm_l", "hand_l",
    "clavicle_r", "upperarm_r", "lowerarm_r", "hand_r",
}


def quat_axis_angle(axis: tuple[float, float, float], deg: float) -> Gf.Quatd:
    ax = Gf.Vec3d(*axis).GetNormalized()
    rad = math.radians(deg) * 0.5
    return Gf.Quatd(math.cos(rad), ax * math.sin(rad))


def qf(q: Gf.Quatd) -> Gf.Quatf:
    qn = q.GetNormalized()
    im = qn.GetImaginary()
    return Gf.Quatf(float(qn.GetReal()), float(im[0]), float(im[1]), float(im[2]))


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def build_finger_grip_clip(
    out_path: Path,
    side: str,
    curl_01: float,
    curl_02: float,
    curl_03: float,
    thumb_01_deg: tuple[float, float, float],
    thumb_02_deg: tuple[float, float, float],
    thumb_03_deg: float,
    open_curl: float = 4.0,
) -> tuple[int, int]:
    """Generate a 0..24 frame (0.80s @ 30Hz) finger grip animation using TEMPLATE_GRIP's clean bind frame."""
    shutil.copy2(TEMPLATE_GRIP, out_path)
    st = Usd.Stage.Open(str(out_path))
    st.SetStartTimeCode(0)
    st.SetEndTimeCode(24)
    st.SetFramesPerSecond(30)
    st.SetTimeCodesPerSecond(30)
    anim = UsdSkel.Animation(st.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Armature/root/Animation"))
    joints = [str(j).split("/")[-1] for j in anim.GetJointsAttr().Get()]
    idx = {n: i for i, n in enumerate(joints)}

    rot_attr = anim.GetRotationsAttr()
    trn_attr = anim.GetTranslationsAttr()
    scl_attr = anim.GetScalesAttr()

    # Use frame 0 of TEMPLATE_GRIP as clean flat-open baseline for both hands
    base_rots = list(rot_attr.Get(0))
    base_trns = trn_attr.Get(0)
    base_scls = scl_attr.Get(0)

    # Clear existing time samples so only 0..24 are written
    rot_attr.Clear()
    trn_attr.Clear()
    scl_attr.Clear()
    trn_attr.Set(base_trns, 0)
    scl_attr.Set(base_scls, 0)

    # Right hand has mirror thumb twist sign compared to left hand
    s_sign = 1.0 if side == "r" else -1.0

    fingers = ["index", "middle", "ring", "pinky"]
    # Natural finger cascade (pinky curls slightly tighter around a bar than index)
    cascade = {"index": 0.94, "middle": 1.00, "ring": 1.04, "pinky": 1.08}

    for f in range(25):
        u = smoothstep(f / 24.0)
        rots = [Gf.Quatf(r) for r in base_rots]
        for fg in fingers:
            c_scale = cascade[fg]
            a1 = open_curl + (curl_01 * c_scale - open_curl) * u
            a2 = open_curl + (curl_02 * c_scale - open_curl) * u
            a3 = open_curl * 0.5 + (curl_03 * c_scale - open_curl * 0.5) * u
            for seg, ang in (("01", a1), ("02", a2), ("03", a3)):
                bn = f"{fg}_{seg}_{side}"
                if bn in idx:
                    q0 = Gf.Quatd(base_rots[idx[bn]])
                    # Local +X curls all 4 fingers inward toward palm on BOTH hand_l and hand_r!
                    dq = quat_axis_angle((1.0, 0.0, 0.0), ang)
                    rots[idx[bn]] = qf(q0 * dq)

        # Thumb opposition around handle bar / cradle
        t1_name = f"thumb_01_{side}"
        t2_name = f"thumb_02_{side}"
        t3_name = f"thumb_03_{side}"
        if t1_name in idx:
            q0 = Gf.Quatd(base_rots[idx[t1_name]])
            dq = (
                quat_axis_angle((1.0, 0.0, 0.0), thumb_01_deg[0] * u)
                * quat_axis_angle((0.0, 1.0, 0.0), thumb_01_deg[1] * s_sign * u)
                * quat_axis_angle((0.0, 0.0, 1.0), thumb_01_deg[2] * s_sign * u)
            )
            rots[idx[t1_name]] = qf(q0 * dq)
        if t2_name in idx:
            q0 = Gf.Quatd(base_rots[idx[t2_name]])
            dq = (
                quat_axis_angle((1.0, 0.0, 0.0), thumb_02_deg[0] * u)
                * quat_axis_angle((0.0, 1.0, 0.0), thumb_02_deg[1] * s_sign * u)
                * quat_axis_angle((0.0, 0.0, 1.0), thumb_02_deg[2] * s_sign * u)
            )
            rots[idx[t2_name]] = qf(q0 * dq)
        if t3_name in idx:
            q0 = Gf.Quatd(base_rots[idx[t3_name]])
            dq = quat_axis_angle((0.0, 0.0, 1.0), -thumb_03_deg * s_sign * u)
            rots[idx[t3_name]] = qf(q0 * dq)

        rot_attr.Set(Vt.QuatfArray(rots), float(f))

    st.GetRootLayer().Save()
    return 0, 24


def build_carry_loco_clip(
    src_lower_path: Path,
    src_upper_ref_path: Path,
    out_path: Path,
    pelvis_drop_m: float = 0.025,
    upper_blend: float = 0.85,
) -> tuple[int, int]:
    """Compose a full-body heavy-carry locomotion loop from a real lower-body mocap clip
    and the steady, counter-balanced heavy-carry upper body of Walk_Carry_Loop (zero empty-hand swing).
    """
    shutil.copy2(src_lower_path, out_path)
    st = Usd.Stage.Open(str(out_path))
    anim = UsdSkel.Animation(st.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Armature/root/Animation"))
    joints = [str(j).split("/")[-1] for j in anim.GetJointsAttr().Get()]
    idx = {n: i for i, n in enumerate(joints)}

    ref_st = Usd.Stage.Open(str(src_upper_ref_path))
    ref_anim = UsdSkel.Animation(ref_st.GetPrimAtPath("/UAL_Mannequin_AssetRoot/Armature/root/Animation"))
    ref_joints = [str(j).split("/")[-1] for j in ref_anim.GetJointsAttr().Get()]
    ref_idx = {n: i for i, n in enumerate(ref_joints)}
    ref_rot_attr = ref_anim.GetRotationsAttr()
    ref_times = ref_rot_attr.GetTimeSamples()

    rot_attr = anim.GetRotationsAttr()
    trn_attr = anim.GetTranslationsAttr()
    times = rot_attr.GetTimeSamples()
    trn_times = trn_attr.GetTimeSamples()

    t_start = int(round(times[0]))
    t_end = int(round(times[-1]))
    ref_t0, ref_t1 = ref_times[0], ref_times[-1]

    # Sample steady carry upper-body reference rotations (averaged across cycle for rock-solid torso)
    ref_r0 = ref_rot_attr.Get(ref_t0)

    for ti, t in enumerate(times):
        rots = list(rot_attr.Get(t))
        # Phase-matched sample from Walk_Carry_Loop so subtle heavy-load torso sway stays alive!
        phase = (t - times[0]) / max(1e-5, (times[-1] - times[0]))
        ref_t = ref_t0 + phase * (ref_t1 - ref_t0)
        # Nearest time sample in ref
        ref_t_snap = min(ref_times, key=lambda x: abs(x - ref_t))
        ref_r = ref_rot_attr.Get(ref_t_snap)

        for bn in UPPER_CARRY_JOINTS:
            if bn not in idx or bn not in ref_idx:
                continue
            q_src = Gf.Quatd(rots[idx[bn]])
            q_ref = Gf.Quatd(ref_r[ref_idx[bn]])
            # Keep natural slight hip/torso locomotion twist on spine_01, fuller carry posture on shoulders/arms
            w = upper_blend if bn.startswith(("clavicle", "upperarm", "lowerarm", "hand")) else (0.72 * upper_blend)
            if Gf.Dot(q_src, q_ref) < 0.0:
                q_ref = -q_ref
            q_out = Gf.Slerp(w, q_src, q_ref)
            # Subtle backward counter-lean on spine_01/02 for heavy frontal load balance
            if bn == "spine_01":
                q_out = q_out * quat_axis_angle((1.0, 0.0, 0.0), -3.0)
            elif bn == "spine_02":
                q_out = q_out * quat_axis_angle((1.0, 0.0, 0.0), -2.5)
            rots[idx[bn]] = qf(q_out)

        rot_attr.Set(Vt.QuatfArray(rots), t)

    # Subtle grounded pelvis settle (-2.5 cm) to convey load weight on legs
    if pelvis_drop_m > 1e-5 and "pelvis" in idx:
        p_idx = idx["pelvis"]
        for t in trn_times:
            trns = list(trn_attr.Get(t))
            p = trns[p_idx]
            # Note: under root (-90 X Armature), pelvis local Z is vertical height! Check which axis is ~0.91m
            if abs(p[2]) > 0.5:
                trns[p_idx] = Gf.Vec3f(p[0], p[1], p[2] - pelvis_drop_m)
            else:
                trns[p_idx] = Gf.Vec3f(p[0], p[1] - pelvis_drop_m, p[2])
            trn_attr.Set(Vt.Vec3fArray(trns), t)

    st.GetRootLayer().Save()
    return t_start, t_end


def register_clips(entries: list[dict]) -> None:
    data = json.loads(CLIPS_JSON.read_text(encoding="utf-8"))
    by_name = {c["name"]: i for i, c in enumerate(data["clips"])}
    for e in entries:
        if e["name"] in by_name:
            data["clips"][by_name[e["name"]]] = e
        else:
            data["clips"].append(e)
    CLIPS_JSON.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(f"Registered {len(entries)} clip(s) in {CLIPS_JSON} (total clips = {len(data['clips'])})")


def main() -> None:
    IK_ANIM.mkdir(parents=True, exist_ok=True)
    new_entries: list[dict] = []

    # 1) Symmetric cylindrical bar-hook finger grip clips (for SideHandlesOverhand, SideHandlesUnderhand, TopHandleSingle)
    for side, suf in (("l", "L"), ("r", "R")):
        fn = f"Armature_Grip_CaseHandle_{suf}.anim.usda"
        s0, s1 = build_finger_grip_clip(
            IK_ANIM / fn,
            side=side,
            curl_01=24.0,
            curl_02=64.0,
            curl_03=56.0,
            thumb_01_deg=(12.0, 6.0, 14.0),
            thumb_02_deg=(18.0, 0.0, -16.0),
            thumb_03_deg=22.0,
            open_curl=4.0,
        )
        new_entries.append({
            "name": f"Armature|Grip_CaseHandle_{suf}",
            "file": f"anim/{fn}",
            "start": s0,
            "end": s1,
            "fps": 30.0,
            "loop": False,
            "hasRootMotion": False,
            "source": "ProceduralOpenUSD:Station08_CaseHandleGrip",
        })

    # 2) Symmetric supportive cupped palm clips (for BottomEdgeCradle handleless wooden crate)
    for side, suf in (("l", "L"), ("r", "R")):
        fn = f"Armature_Grip_BoxCradle_{suf}.anim.usda"
        s0, s1 = build_finger_grip_clip(
            IK_ANIM / fn,
            side=side,
            curl_01=14.0,
            curl_02=22.0,
            curl_03=16.0,
            thumb_01_deg=(4.0, 4.0, 8.0),
            thumb_02_deg=(8.0, 0.0, -6.0),
            thumb_03_deg=8.0,
            open_curl=2.0,
        )
        new_entries.append({
            "name": f"Armature|Grip_BoxCradle_{suf}",
            "file": f"anim/{fn}",
            "start": s0,
            "end": s1,
            "fps": 30.0,
            "loop": False,
            "hasRootMotion": False,
            "source": "ProceduralOpenUSD:Station08_BoxCradleGrip",
        })

    # 3) Full-body 4-direction heavy carry locomotion loops (2A: Carry_Idle + Carry_Walk_Fwd/Bwd/L/R)
    carry_ref = CTRL_ANIM / "Armature_Walk_Carry_Loop.anim.usda"
    loco_specs = [
        ("Carry_Idle_Loop", "Armature_Idle_Loop.anim.usda", 0.022, 0.90),
        ("Carry_Walk_Fwd_Loop", "Armature_Walk_Carry_Loop.anim.usda", 0.015, 0.98),
        ("Carry_Walk_Bwd_Loop", "Armature_Walk_Bwd_Loop.anim.usda", 0.025, 0.92),
        ("Carry_Walk_L_Loop", "Armature_Walk_L_Loop.anim.usda", 0.025, 0.92),
        ("Carry_Walk_R_Loop", "Armature_Walk_R_Loop.anim.usda", 0.025, 0.92),
    ]
    for short_name, src_fn, p_drop, u_blend in loco_specs:
        fn = f"Armature_{short_name}.anim.usda"
        s0, s1 = build_carry_loco_clip(CTRL_ANIM / src_fn, carry_ref, IK_ANIM / fn, p_drop, u_blend)
        new_entries.append({
            "name": f"Armature|{short_name}",
            "file": f"anim/{fn}",
            "start": s0,
            "end": s1,
            "fps": 30.0,
            "loop": True,
            "hasRootMotion": False,
            "source": f"DerivedOpenUSD:{src_fn}+Walk_Carry_Loop",
        })

    register_clips(new_entries)
    for e in new_entries:
        print(f"  Authored {e['name']:32s} ({e['start']}..{e['end']}) -> {e['file']}")


if __name__ == "__main__":
    main()
