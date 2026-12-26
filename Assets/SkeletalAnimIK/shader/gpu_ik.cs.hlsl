#include "NRI.hlsl"
#include "hybrid_common.hlsli"

// Post-blend GPU IK Compute Pass for B-tier instances (Decisions 1A, 3A, 6A).
// Mirrors IKMath.cpp::EvaluateGpuIKWorkCpuMirror 1-to-1:
//   1) Optional pelvis Y offset (model space -> pelvis parent local space)
//   2) Up to 2 analytical Two-Bone IK chains (with softExtensionStart, Pole Vector, optional ground normal align)
//   3) Multi-bone Aim / Look-At (1..4 weighted nodes)
//   4) Up to 8 procedural Twist drivers
// Operates in-place on g_localTrs (NodeTransformData) between HybridEvalComputePass and BoneMatrixComputePass.

#define GPU_IK_MAX_TWOBONE 2
#define GPU_IK_MAX_AIM_NODES 4
#define GPU_IK_MAX_TWIST 8
#define GPU_IK_MAX_CHAIN_DEPTH 32

struct GpuIKTwoBoneCmd
{
    uint rootNode;
    uint midNode;
    uint endNode;
    uint flags; // bit0: active, bit1: alignGroundNormal, bit2: additiveTerrainDelta, bit3: poleIsPosition

    float4 targetModelAndWeight;
    float4 poleModelAndSoftExt;
    float4 groundNormalModelAndMaxPitch;
    float4 footUpLocalAndFootHeight;
    float4 footFwdLocalAndMaxRoll;
    float4 liftThresholdAndPad;
};

struct GpuIKAimCmd
{
    uint nodeCount;
    float fadeOutRad;
    uint _pad1;
    uint _pad2;

    uint4 nodes;
    float4 weights;
    float4 targetModelAndWeight;
    float4 aimAxisAndClampRad;
    float4 upAxisAndDeadZoneRad;
};

struct GpuIKTwistCmd
{
    uint drivenNode;
    uint sourceNode;
    uint active;
    float ratio;

    float4 twistAxisAndAlpha;
    float4 restSourceRot; // xyzw
    float4 restDrivenRot; // xyzw
};

struct GpuIKInstanceWork
{
    uint outputBase;
    uint nodeCount;
    uint nodeParentOffset;
    uint pelvisNode;

    float4 pelvisOffsetModelAndFlags; // xyz = model-space offset, w > 0.5 active
    GpuIKTwoBoneCmd twoBone[GPU_IK_MAX_TWOBONE];
    GpuIKAimCmd aim;
    GpuIKTwistCmd twist[GPU_IK_MAX_TWIST];
};

struct Constants
{
    uint workCount;
    uint _pad0;
    uint _pad1;
    uint _pad2;
};

NRI_ROOT_CONSTANTS(Constants, g_PushConstants, 0, 2);
NRI_RESOURCE(StructuredBuffer<GpuIKInstanceWork>, g_IkWorks, t, 0, 0);
NRI_RESOURCE(StructuredBuffer<int>, g_parentMatrixIndices, t, 1, 0);
NRI_RESOURCE(RWStructuredBuffer<NodeTransformData>, g_localTrs, u, 2, 0);

// ---- Quaternion & Transform Helpers -----------------------------------------------------------------

float4 QuatNormalize(float4 q)
{
    float len = length(q);
    return len > 1e-6f ? (q / len) : float4(0.0f, 0.0f, 0.0f, 1.0f);
}

float4 QuatConj(float4 q)
{
    return float4(-q.xyz, q.w);
}

float4 QuatMul(float4 a, float4 b)
{
    return float4(
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

float3 QuatRotate(float4 q, float3 v)
{
    float3 t = 2.0f * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

float4 QuatAxisAngle(float3 axis, float angle)
{
    float halfA = 0.5f * angle;
    return QuatNormalize(float4(normalize(axis) * sin(halfA), cos(halfA)));
}

float4 QuatSlerp(float4 a, float4 b, float t)
{
    float4 qa = QuatNormalize(a);
    float4 qb = QuatNormalize(b);
    float d = dot(qa, qb);
    if (d < 0.0f)
    {
        qb = -qb;
        d = -d;
    }
    if (d > 0.9995f)
    {
        return QuatNormalize(lerp(qa, qb, t));
    }
    float theta = acos(clamp(d, -1.0f, 1.0f));
    float sinT = sin(theta);
    return QuatNormalize((sin((1.0f - t) * theta) * qa + sin(t * theta) * qb) / sinT);
}

float4 RotationBetweenVectors(float3 fromDir, float3 toDir)
{
    float lenF = length(fromDir);
    float lenT = length(toDir);
    if (lenF < 1e-6f || lenT < 1e-6f)
    {
        return float4(0.0f, 0.0f, 0.0f, 1.0f);
    }
    float3 u = fromDir / lenF;
    float3 v = toDir / lenT;
    float c = clamp(dot(u, v), -1.0f, 1.0f);
    if (c > 0.99999f)
    {
        return float4(0.0f, 0.0f, 0.0f, 1.0f);
    }
    if (c < -0.99999f)
    {
        float3 ortho = abs(u.x) < 0.9f ? float3(1.0f, 0.0f, 0.0f) : float3(0.0f, 1.0f, 0.0f);
        return QuatAxisAngle(cross(u, ortho), 3.14159265f);
    }
    float3 cr = cross(u, v);
    return QuatNormalize(float4(cr, 1.0f + c));
}

float SoftCompressExtension(float dist, float maxLen, float softStart)
{
    if (maxLen <= 1e-4f || softStart >= 0.999f || softStart <= 0.5f)
    {
        return min(dist, maxLen);
    }
    float softLen = softStart * maxLen;
    if (dist <= softLen)
    {
        return dist;
    }
    float span = max(1e-4f, maxLen - softLen);
    return softLen + span * tanh((dist - softLen) / span);
}

float ExtractAxialTwistAngleRad(float4 restRot, float4 curRot, float3 axis)
{
    float4 delta = QuatMul(QuatConj(QuatNormalize(restRot)), QuatNormalize(curRot));
    if (delta.w < 0.0f)
    {
        delta = -delta;
    }
    float3 ax = normalize(axis);
    float3 proj = ax * dot(delta.xyz, ax);
    float4 twist = float4(proj, delta.w);
    float mag = length(twist);
    if (mag < 1e-6f)
    {
        return 0.0f;
    }
    twist /= mag;
    if (twist.w < 0.0f)
    {
        twist = -twist;
    }
    float angle = 2.0f * acos(clamp(twist.w, -1.0f, 1.0f));
    if (dot(twist.xyz, ax) < 0.0f)
    {
        angle = -angle;
    }
    return angle;
}

float3x3 InvertMat3(float3x3 m)
{
    float3 c0 = float3(m[0][0], m[1][0], m[2][0]);
    float3 c1 = float3(m[0][1], m[1][1], m[2][1]);
    float3 c2 = float3(m[0][2], m[1][2], m[2][2]);
    float3 r0 = cross(c1, c2);
    float3 r1 = cross(c2, c0);
    float3 r2 = cross(c0, c1);
    float det = dot(c0, r0);
    if (abs(det) < 1e-8f)
    {
        return float3x3(1.0f, 0.0f, 0.0f,
                        0.0f, 1.0f, 0.0f,
                        0.0f, 0.0f, 1.0f);
    }
    float invDet = 1.0f / det;
    return float3x3(r0 * invDet, r1 * invDet, r2 * invDet);
}

// Walks ancestor chain from root to `node` using g_localTrs (matches ComputeModelSpaceGlobals).
float4x4 ComputeNodeGlobalMat(uint outputBase, uint nodeParentOffset, uint node, out float3 outPos, out float4 outRot, out float3 outScale)
{
    uint chain[GPU_IK_MAX_CHAIN_DEPTH];
    uint count = 0u;
    int cur = (int)node;
    while (cur >= 0 && count < GPU_IK_MAX_CHAIN_DEPTH)
    {
        chain[count++] = (uint)cur;
        cur = g_parentMatrixIndices[nodeParentOffset + (uint)cur];
    }

    float4x4 mat = float4x4(
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f);
    float4 q = float4(0.0f, 0.0f, 0.0f, 1.0f);
    float3 s = float3(1.0f, 1.0f, 1.0f);

    for (int i = (int)count - 1; i >= 0; --i)
    {
        NodeTransformData trs = g_localTrs[outputBase + chain[i]];
        float4 lr = QuatNormalize(trs.rotation);
        mat = mul(mat, ComposeTRS(trs.translation.xyz, lr, trs.scale.xyz));
        q = QuatNormalize(QuatMul(q, lr));
        s *= trs.scale.xyz;
    }

    outPos = float3(mat[0][3], mat[1][3], mat[2][3]);
    outRot = q;
    outScale = s;
    return mat;
}

void ComputeNodeGlobal(uint outputBase, uint nodeParentOffset, uint node, out float3 outPos, out float4 outRot, out float3 outScale)
{
    ComputeNodeGlobalMat(outputBase, nodeParentOffset, node, outPos, outRot, outScale);
}

[numthreads(32, 1, 1)]
void main(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    uint workIdx = dispatchThreadID.x;
    if (workIdx >= g_PushConstants.workCount)
    {
        return;
    }

    GpuIKInstanceWork work = g_IkWorks[workIdx];
    const uint n = work.nodeCount;
    const uint base = work.outputBase;
    const uint pOff = work.nodeParentOffset;
    if (n == 0u)
    {
        return;
    }

    // 1. Optional pelvis offset in model space (projected into pelvis parent local space)
    float appliedPelvisDy = 0.0f;
    if (work.pelvisOffsetModelAndFlags.w > 0.5f && work.pelvisNode < n)
    {
        int pIdx = g_parentMatrixIndices[pOff + work.pelvisNode];
        float3 localDelta = work.pelvisOffsetModelAndFlags.xyz;
        if (pIdx >= 0 && (uint)pIdx < n)
        {
            float3 pPos, pScale;
            float4 pRot;
            float4x4 pMat = ComputeNodeGlobalMat(base, pOff, (uint)pIdx, pPos, pRot, pScale);
            float3x3 pLin = float3x3(
                pMat[0][0], pMat[0][1], pMat[0][2],
                pMat[1][0], pMat[1][1], pMat[1][2],
                pMat[2][0], pMat[2][1], pMat[2][2]);
            localDelta = mul(InvertMat3(pLin), localDelta);
        }
        NodeTransformData pelvisTrs = g_localTrs[base + work.pelvisNode];
        pelvisTrs.translation.xyz += localDelta;
        g_localTrs[base + work.pelvisNode] = pelvisTrs;
        appliedPelvisDy = work.pelvisOffsetModelAndFlags.y;
    }

    // 2. Two-Bone IK commands (e.g. LeftLeg, RightLeg)
    [unroll]
    for (uint k = 0u; k < GPU_IK_MAX_TWOBONE; ++k)
    {
        GpuIKTwoBoneCmd cmd = work.twoBone[k];
        float w = clamp(cmd.targetModelAndWeight.w, 0.0f, 1.0f);
        if ((cmd.flags & 1u) == 0u || w <= 1e-4f || cmd.rootNode >= n || cmd.midNode >= n || cmd.endNode >= n)
        {
            continue;
        }

        float3 pA, pB, pC, sTmp;
        float4 qA, qB, qC;
        ComputeNodeGlobal(base, pOff, cmd.rootNode, pA, qA, sTmp);
        ComputeNodeGlobal(base, pOff, cmd.midNode, pB, qB, sTmp);
        ComputeNodeGlobal(base, pOff, cmd.endNode, pC, qC, sTmp);

        float L1 = length(pB - pA);
        float L2 = length(pC - pB);
        if (L1 < 1e-4f || L2 < 1e-4f)
        {
            continue;
        }

        float3 target = cmd.targetModelAndWeight.xyz;
        if ((cmd.flags & 4u) != 0u)
        {
            target = pC + float3(0.0f, cmd.targetModelAndWeight.y - appliedPelvisDy, 0.0f);
        }
        float3 toTarget = target - pA;
        float rawDist = length(toTarget);
        if (rawDist < 1e-5f)
        {
            continue;
        }

        float effW = w;
        if ((cmd.flags & 4u) != 0u)
        {
            float posDelta = length(target - pC);
            float tPosRaw = clamp((posDelta - 0.001f) / 0.007f, 0.0f, 1.0f);
            float tPos = tPosRaw * tPosRaw * (3.0f - 2.0f * tPosRaw);
            float gNy = ((cmd.flags & 2u) != 0u) ? clamp(cmd.groundNormalModelAndMaxPitch.y, -1.0f, 1.0f) : 1.0f;
            float tNormRaw = clamp((0.9995f - gNy) / 0.0035f, 0.0f, 1.0f);
            float tNorm = tNormRaw * tNormRaw * (3.0f - 2.0f * tNormRaw);
            effW = w * max(tPos, tNorm);
            if (effW <= 1e-4f)
            {
                continue;
            }
        }

        float maxLen = (L1 + L2) * 0.999f;
        float minLen = min(abs(L1 - L2) + 1e-3f, maxLen * 0.999f);
        float curDist = length(pC - pA);
        float effSoftStart = max(cmd.poleModelAndSoftExt.w, min(0.999f, curDist / max(maxLen, 1e-4f)));
        float effDist = clamp(SoftCompressExtension(rawDist, maxLen, effSoftStart), minLen, maxLen);
        float3 dir = toTarget / rawDist;

        float cosAlpha = clamp((L1 * L1 + effDist * effDist - L2 * L2) / (2.0f * L1 * effDist), -1.0f, 1.0f);
        float sinAlpha = sqrt(max(0.0f, 1.0f - cosAlpha * cosAlpha));

        bool hasExplicitPole = ((cmd.flags & 8u) != 0u);
        float3 poleDir = hasExplicitPole ? (cmd.poleModelAndSoftExt.xyz - pA) : cmd.poleModelAndSoftExt.xyz;
        float3 bendDir = poleDir - dir * dot(poleDir, dir);
        float3 curBend = (pB - pA) - dir * dot(pB - pA, dir);
        float curBendLen = length(curBend);
        if (!hasExplicitPole && curBendLen > 0.05f * L1 && length(bendDir) > 1e-4f)
        {
            float3 curN = curBend / curBendLen;
            float3 defN = normalize(bendDir);
            float alignDot = dot(curN, defN);
            if (alignDot > 0.15f)
            {
                float tLen = clamp((curBendLen / L1 - 0.05f) / 0.10f, 0.0f, 1.0f);
                float tAlign = clamp((alignDot - 0.15f) / 0.35f, 0.0f, 1.0f);
                float blend = (tLen * tLen * (3.0f - 2.0f * tLen)) * (tAlign * tAlign * (3.0f - 2.0f * tAlign));
                float3 mixed = lerp(defN, curN, blend);
                if (length(mixed) > 1e-4f)
                {
                    bendDir = mixed;
                }
            }
        }
        if (length(bendDir) < 1e-4f)
        {
            if (curBendLen > 1e-4f)
            {
                bendDir = curBend;
            }
            else
            {
                float3 orthoRef = abs(dir.z) < 0.9f ? float3(0.0f, 0.0f, -1.0f) : float3(1.0f, 0.0f, 0.0f);
                bendDir = orthoRef - dir * dot(orthoRef, dir);
            }
        }
        bendDir = normalize(bendDir);

        float3 pBNew = pA + dir * (L1 * cosAlpha) + bendDir * (L1 * sinAlpha);
        float3 pCNew = pA + dir * effDist;

        int parentA = g_parentMatrixIndices[pOff + cmd.rootNode];
        float4 qParentA = float4(0.0f, 0.0f, 0.0f, 1.0f);
        if (parentA >= 0 && (uint)parentA < n)
        {
            float3 pTmp;
            ComputeNodeGlobal(base, pOff, (uint)parentA, pTmp, qParentA, sTmp);
        }

        float3 vABOld = (pB - pA) / L1;
        float3 vABNew = normalize(pBNew - pA);
        float4 dqA = RotationBetweenVectors(vABOld, vABNew);
        float4 qANew = QuatNormalize(QuatMul(dqA, qA));
        float4 localANew = QuatNormalize(QuatMul(QuatConj(qParentA), qANew));

        float3 vBCAfterA = QuatRotate(dqA, (pC - pB) / L2);
        float3 vBCNew = normalize(pCNew - pBNew);
        float4 dqB = RotationBetweenVectors(vBCAfterA, vBCNew);
        float4 qBNew = QuatNormalize(QuatMul(dqB, QuatMul(dqA, qB)));
        float4 localBNew = QuatNormalize(QuatMul(QuatConj(qANew), qBNew));

        NodeTransformData trsA = g_localTrs[base + cmd.rootNode];
        NodeTransformData trsB = g_localTrs[base + cmd.midNode];
        trsA.rotation = QuatSlerp(trsA.rotation, localANew, effW);
        trsB.rotation = QuatSlerp(trsB.rotation, localBNew, effW);
        g_localTrs[base + cmd.rootNode] = trsA;
        g_localTrs[base + cmd.midNode] = trsB;

        if ((cmd.flags & 2u) != 0u)
        {
            float liftThresh = max(0.01f, cmd.liftThresholdAndPad.x);
            float normalFade = 1.0f;
            if ((cmd.flags & 4u) != 0u)
            {
                float footLift = max(0.0f, (pC.y - appliedPelvisDy) - cmd.footUpLocalAndFootHeight.w);
                float liftLo = 0.25f * liftThresh;
                float tLift = clamp((footLift - liftLo) / max(1e-4f, liftThresh - liftLo), 0.0f, 1.0f);
                normalFade = 1.0f - tLift * tLift * (3.0f - 2.0f * tLift);
            }
            float normW = effW * normalFade;
            float3 footUpRaw = cmd.footUpLocalAndFootHeight.xyz;
            float3 footFwdRaw = cmd.footFwdLocalAndMaxRoll.xyz;
            float3 targetNormalRaw = cmd.groundNormalModelAndMaxPitch.xyz;
            if (normW > 1e-4f && length(footUpRaw) > 1e-5f && length(targetNormalRaw) > 1e-5f)
            {
                float4 qCAfterAB = QuatNormalize(QuatMul(dqB, QuatMul(dqA, qC)));
                float3 curFootUp = normalize(QuatRotate(qCAfterAB, normalize(footUpRaw)));
                float3 curFootFwd = length(footFwdRaw) > 1e-5f
                                        ? normalize(QuatRotate(qCAfterAB, normalize(footFwdRaw)))
                                        : float3(0.0f, 0.0f, -1.0f);
                float3 targetNormal = normalize(targetNormalRaw);
                float4 dqFoot = RotationBetweenVectors(curFootUp, targetNormal);
                if (dqFoot.w < 0.0f)
                {
                    dqFoot = -dqFoot;
                }
                float sinHalf = length(dqFoot.xyz);
                if (sinHalf > 1e-5f)
                {
                    float ang = 2.0f * atan2(sinHalf, dqFoot.w);
                    float3 aa = (dqFoot.xyz / sinHalf) * ang;
                    float3 f = curFootFwd - curFootUp * dot(curFootFwd, curFootUp);
                    if (length(f) < 1e-4f)
                    {
                        float3 refV = abs(curFootUp.z) < 0.9f ? float3(0.0f, 0.0f, -1.0f) : float3(1.0f, 0.0f, 0.0f);
                        f = refV - curFootUp * dot(refV, curFootUp);
                    }
                    f = normalize(f);
                    float3 r = normalize(cross(f, curFootUp));
                    float mp = max(1e-3f, cmd.groundNormalModelAndMaxPitch.w);
                    float mr = max(1e-3f, cmd.footFwdLocalAndMaxRoll.w > 0.0f ? cmd.footFwdLocalAndMaxRoll.w : mp);
                    float pitch = dot(aa, r);
                    float roll = dot(aa, f);
                    float ell = (pitch * pitch) / (mp * mp) + (roll * roll) / (mr * mr);
                    if (ell > 1.0f)
                    {
                        float invS = 1.0f / sqrt(ell);
                        pitch *= invS;
                        roll *= invS;
                    }
                    float3 clampedAa = r * pitch + f * roll;
                    float clampedAng = length(clampedAa);
                    dqFoot = clampedAng > 1e-5f ? QuatAxisAngle(clampedAa, clampedAng) : float4(0.0f, 0.0f, 0.0f, 1.0f);
                }
                float4 qCNew = QuatNormalize(QuatMul(dqFoot, qCAfterAB));
                float4 localCNew = QuatNormalize(QuatMul(QuatConj(qBNew), qCNew));
                NodeTransformData trsC = g_localTrs[base + cmd.endNode];
                trsC.rotation = QuatSlerp(trsC.rotation, localCNew, normW);
                g_localTrs[base + cmd.endNode] = trsC;
            }
        }
    }

    // 3. Aim / Look-At command (1..4 weighted nodes, unified Head aim + upAxis roll stabilization)
    if (work.aim.nodeCount > 0u && work.aim.targetModelAndWeight.w > 1e-4f)
    {
        uint cnt = min(work.aim.nodeCount, (uint)GPU_IK_MAX_AIM_NODES);
        float3 targetPos = work.aim.targetModelAndWeight.xyz;
        float overallW = clamp(work.aim.targetModelAndWeight.w, 0.0f, 1.0f);
        float3 aimRaw = work.aim.aimAxisAndClampRad.xyz;
        float3 aimLocal = length(aimRaw) > 1e-5f ? normalize(aimRaw) : float3(0.0f, 0.0325f, 0.9995f);
        float3 upRaw = work.aim.upAxisAndDeadZoneRad.xyz;
        float3 upLocal = length(upRaw) > 1e-5f ? normalize(upRaw) : float3(0.0f, 0.9995f, -0.0325f);
        float clampRad = work.aim.aimAxisAndClampRad.w;
        float deadZoneRad = work.aim.upAxisAndDeadZoneRad.w;
        float fadeOutRad = max(clampRad + 0.087266f, work.aim.fadeOutRad);

        uint aimNodes[4] = {work.aim.nodes.x, work.aim.nodes.y, work.aim.nodes.z, work.aim.nodes.w};
        float aimWeights[4] = {work.aim.weights.x, work.aim.weights.y, work.aim.weights.z, work.aim.weights.w};

        float fadeWeight = overallW;
        float rollWeight = 0.0f;
        float3 curHeadAim0 = float3(0.0f, 0.0f, -1.0f);
        float goalFrac = 0.0f;
        uint lastNode = aimNodes[cnt - 1u];
        if (lastNode < n)
        {
            float3 headPos, headScale;
            float4 qHead;
            ComputeNodeGlobal(base, pOff, lastNode, headPos, qHead, headScale);
            float3 toHead = targetPos - headPos;
            if (length(toHead) < 1e-4f)
            {
                fadeWeight = 0.0f;
            }
            else
            {
                curHeadAim0 = normalize(QuatRotate(qHead, aimLocal));
                float headAng = acos(clamp(dot(curHeadAim0, normalize(toHead)), -1.0f, 1.0f));
                if (headAng <= deadZoneRad || headAng >= fadeOutRad)
                {
                    fadeWeight = 0.0f;
                }
                else
                {
                    if (headAng > clampRad)
                    {
                        fadeWeight *= 1.0f - (headAng - clampRad) / max(1e-4f, fadeOutRad - clampRad);
                    }
                    float maxTurn = max(0.0f, clampRad - deadZoneRad);
                    goalFrac = clamp((min(headAng - deadZoneRad, maxTurn) / headAng) * fadeWeight, 0.0f, 1.0f);
                    float dzRamp = (deadZoneRad > 1e-4f) ? clamp((headAng - deadZoneRad) / deadZoneRad, 0.0f, 1.0f) : 1.0f;
                    rollWeight = fadeWeight * dzRamp;
                }
            }
        }

        if (goalFrac > 1e-5f && fadeWeight > 1e-4f && lastNode < n)
        {
            float remWeight[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            float acc = 0.0f;
            for (int ri = (int)cnt - 1; ri >= 0; --ri)
            {
                uint rNode = aimNodes[ri];
                float rw = (rNode < n) ? max(0.0f, aimWeights[ri]) : 0.0f;
                acc += rw;
                remWeight[ri] = acc;
            }

            for (uint i = 0u; i < cnt; ++i)
            {
                uint node = aimNodes[i];
                float rw = max(0.0f, aimWeights[i]);
                if (node >= n || rw <= 1e-4f || remWeight[i] <= 1e-4f)
                {
                    continue;
                }
                float share = clamp(rw / remWeight[i], 0.0f, 1.0f);

                float3 headPos, headScale;
                float4 qHead;
                ComputeNodeGlobal(base, pOff, lastNode, headPos, qHead, headScale);
                float3 toTarget = targetPos - headPos;
                if (length(toTarget) < 1e-4f)
                {
                    continue;
                }
                float3 desiredDir = normalize(toTarget);
                float3 goalDir = desiredDir;
                if (goalFrac < 0.9999f)
                {
                    float fullAng = acos(clamp(dot(curHeadAim0, desiredDir), -1.0f, 1.0f));
                    float3 gAxis = cross(curHeadAim0, desiredDir);
                    if (length(gAxis) > 1e-5f)
                    {
                        goalDir = normalize(QuatRotate(QuatAxisAngle(gAxis, fullAng * goalFrac), curHeadAim0));
                    }
                }

                float3 curHeadAim = normalize(QuatRotate(qHead, aimLocal));
                float remAng = acos(clamp(dot(curHeadAim, goalDir), -1.0f, 1.0f));
                float effAng = remAng * share;
                if (effAng <= 1e-5f)
                {
                    continue;
                }
                float3 rotAxis = cross(curHeadAim, goalDir);
                if (length(rotAxis) < 1e-5f)
                {
                    continue;
                }
                float3 pos, sTmp;
                float4 qGlob;
                ComputeNodeGlobal(base, pOff, node, pos, qGlob, sTmp);
                float4 dq = QuatAxisAngle(rotAxis, effAng);
                float4 qNew = QuatNormalize(QuatMul(dq, qGlob));

                int p = g_parentMatrixIndices[pOff + node];
                float4 qParent = float4(0.0f, 0.0f, 0.0f, 1.0f);
                if (p >= 0 && (uint)p < n)
                {
                    float3 pTmp;
                    ComputeNodeGlobal(base, pOff, (uint)p, pTmp, qParent, sTmp);
                }
                NodeTransformData trsN = g_localTrs[base + node];
                trsN.rotation = QuatNormalize(QuatMul(QuatConj(qParent), qNew));
                g_localTrs[base + node] = trsN;
            }

            // Stabilize Head roll around curHeadAim using upAxis
            float3 headPos, headScale;
            float4 qHead;
            ComputeNodeGlobal(base, pOff, lastNode, headPos, qHead, headScale);
            float3 headFwd = normalize(QuatRotate(qHead, aimLocal));
            float3 curUp = normalize(QuatRotate(qHead, upLocal));
            float3 desUpRaw = float3(0.0f, 1.0f, 0.0f) - headFwd * headFwd.y;
            float3 curUpProjRaw = curUp - headFwd * dot(curUp, headFwd);
            if (length(desUpRaw) > 0.15f && length(curUpProjRaw) > 1e-4f)
            {
                float3 desUp = normalize(desUpRaw);
                float3 curUpProj = normalize(curUpProjRaw);
                float rollRad = atan2(dot(cross(curUpProj, desUp), headFwd), dot(curUpProj, desUp));
                if (abs(rollRad) > 1e-4f && rollWeight > 1e-4f)
                {
                    float4 qNew = QuatNormalize(QuatMul(QuatAxisAngle(headFwd, rollRad * rollWeight), qHead));
                    int p = g_parentMatrixIndices[pOff + lastNode];
                    float4 qParent = float4(0.0f, 0.0f, 0.0f, 1.0f);
                    if (p >= 0 && (uint)p < n)
                    {
                        float3 pTmp, sTmp;
                        ComputeNodeGlobal(base, pOff, (uint)p, pTmp, qParent, sTmp);
                    }
                    NodeTransformData trsH = g_localTrs[base + lastNode];
                    trsH.rotation = QuatNormalize(QuatMul(QuatConj(qParent), qNew));
                    g_localTrs[base + lastNode] = trsH;
                }
            }
        }
    }

    // 4. Procedural Twist commands
    [unroll]
    for (uint t = 0u; t < GPU_IK_MAX_TWIST; ++t)
    {
        GpuIKTwistCmd tc = work.twist[t];
        if (tc.active == 0u || tc.drivenNode >= n || tc.sourceNode >= n)
        {
            continue;
        }
        float twAlpha = clamp(tc.twistAxisAndAlpha.w, 0.0f, 1.0f);
        if (twAlpha <= 1e-4f)
        {
            continue;
        }
        NodeTransformData srcTrs = g_localTrs[base + tc.sourceNode];
        float3 axRaw = tc.twistAxisAndAlpha.xyz;
        float3 axis = length(axRaw) > 1e-5f ? normalize(axRaw) : float3(0.0f, 1.0f, 0.0f);
        float twistRad = ExtractAxialTwistAngleRad(tc.restSourceRot, srcTrs.rotation, axis);
        NodeTransformData drvTrs = g_localTrs[base + tc.drivenNode];
        float4 targetRot = QuatNormalize(QuatMul(tc.restDrivenRot, QuatAxisAngle(axis, twistRad * tc.ratio)));
        drvTrs.rotation = (twAlpha >= 0.999f) ? targetRot : QuatSlerp(drvTrs.rotation, targetRot, twAlpha);
        g_localTrs[base + tc.drivenNode] = drvTrs;
    }
}
