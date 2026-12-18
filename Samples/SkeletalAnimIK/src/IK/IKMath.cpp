#include <IK/IKMath.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include <IK/IKRigAsset.h>
#include <Model/Model.h>
#include <TrsTexture/TwistBakeHelper.h>

namespace RAnimation
{
    namespace
    {
        glm::mat4 ComposeLocalTrs(const Transform& t)
        {
            return glm::translate(glm::mat4(1.0f), t.T) * glm::mat4_cast(glm::normalize(t.R)) * glm::scale(glm::mat4(1.0f), t.S);
        }

        glm::quat ExtractGlobalRot(const glm::mat4& m)
        {
            glm::vec3 x(m[0]);
            glm::vec3 y(m[1]);
            glm::vec3 z(m[2]);
            const float lx = glm::length(x);
            const float ly = glm::length(y);
            const float lz = glm::length(z);
            if (lx > 1e-6f) x /= lx;
            if (ly > 1e-6f) y /= ly;
            if (lz > 1e-6f) z /= lz;
            return glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
        }

        float SoftCompressExtension(float dist, float maxLen, float softStart)
        {
            if (maxLen <= 1e-4f || softStart >= 0.999f || softStart <= 0.5f)
            {
                return std::min(dist, maxLen);
            }
            const float softLen = softStart * maxLen;
            if (dist <= softLen)
            {
                return dist;
            }
            const float span = std::max(1e-4f, maxLen - softLen);
            return softLen + span * std::tanh((dist - softLen) / span);
        }
    } // namespace

    void ComputeModelSpaceGlobals(const std::vector<int32_t>& parentIndices,
                                  const std::vector<Transform>& bindPose,
                                  const Pose& pose,
                                  std::vector<glm::mat4>& outGlobals)
    {
        const size_t n = parentIndices.size();
        outGlobals.resize(n);
        for (size_t i = 0; i < n; ++i)
        {
            const Transform& t = (pose.bones != nullptr && i < pose.count) ? pose.bones[i] : bindPose[i];
            const glm::mat4 local = ComposeLocalTrs(t);
            const int32_t p = parentIndices[i];
            outGlobals[i] = (p >= 0 && static_cast<size_t>(p) < i) ? (outGlobals[static_cast<size_t>(p)] * local) : local;
        }
    }

    void RecomputeSubtreeGlobals(const std::vector<int32_t>& parentIndices,
                                 const std::vector<Transform>& bindPose,
                                 const Pose& pose,
                                 std::vector<glm::mat4>& inoutGlobals)
    {
        ComputeModelSpaceGlobals(parentIndices, bindPose, pose, inoutGlobals);
    }

    void DecomposeSwingTwist(const glm::quat& qIn,
                             const glm::vec3& unitAxis,
                             glm::quat& outSwing,
                             glm::quat& outTwist,
                             float& outTwistAngleRad)
    {
        glm::quat q = glm::normalize(qIn);
        if (q.w < 0.0f)
        {
            q = -q;
        }
        const glm::vec3 u = glm::normalize(unitAxis);
        const float proj = q.x * u.x + q.y * u.y + q.z * u.z;
        glm::quat qt(q.w, proj * u.x, proj * u.y, proj * u.z);
        const float len = glm::length(qt);
        if (len < 1e-6f)
        {
            qt = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            outTwistAngleRad = 0.0f;
        }
        else
        {
            qt /= len;
            if (qt.w < 0.0f)
            {
                qt = -qt;
            }
            const float sinHalf = qt.x * u.x + qt.y * u.y + qt.z * u.z;
            outTwistAngleRad = 2.0f * std::atan2(sinHalf, qt.w);
        }
        outTwist = qt;
        outSwing = glm::normalize(q * glm::inverse(qt));
        if (outSwing.w < 0.0f)
        {
            outSwing = -outSwing;
        }
    }

    glm::quat ClampJointRotation(const glm::quat& restRot,
                                 const glm::quat& localRot,
                                 const IKJointLimit& limit,
                                 bool* outHitLimit)
    {
        if (outHitLimit != nullptr) *outHitLimit = false;
        if (limit.type == IKLimitType::None)
        {
            return glm::normalize(localRot);
        }

        const glm::quat qRest = glm::normalize(restRot);
        glm::quat qDelta = glm::normalize(glm::inverse(qRest) * glm::normalize(localRot));
        if (qDelta.w < 0.0f)
        {
            qDelta = -qDelta;
        }

        if (limit.type == IKLimitType::Hinge)
        {
            const glm::vec3 ax = glm::length(limit.hingeAxis) > 1e-5f ? glm::normalize(limit.hingeAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
            glm::quat qSwing, qTwist;
            float angleRad = 0.0f;
            DecomposeSwingTwist(qDelta, ax, qSwing, qTwist, angleRad);

            float minRad = glm::radians(limit.minAngleDeg);
            float maxRad = glm::radians(limit.maxAngleDeg);
            if (minRad > maxRad)
            {
                std::swap(minRad, maxRad);
            }
            const float clamped = std::clamp(angleRad, minRad, maxRad);
            const float offAxisAngle = 2.0f * std::acos(std::clamp(qSwing.w, -1.0f, 1.0f));
            if (outHitLimit != nullptr && (std::fabs(clamped - angleRad) > 1e-4f || offAxisAngle > 1e-3f))
            {
                *outHitLimit = true;
            }
            return glm::normalize(qRest * glm::angleAxis(clamped, ax));
        }

        // Asymmetric 4-quadrant elliptical Swing-Twist limit around twistAxis
        const glm::vec3 tAxis = glm::length(limit.twistAxis) > 1e-5f ? glm::normalize(limit.twistAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::quat qSwing, qTwist;
        float twistRad = 0.0f;
        DecomposeSwingTwist(qDelta, tAxis, qSwing, qTwist, twistRad);

        float tMin = glm::radians(limit.twistMinDeg);
        float tMax = glm::radians(limit.twistMaxDeg);
        if (tMin > tMax)
        {
            std::swap(tMin, tMax);
        }
        const float clampedTwist = std::clamp(twistRad, tMin, tMax);
        bool hit = std::fabs(clampedTwist - twistRad) > 1e-4f;

        // Orthonormal right-handed swing basis (xAxis, tAxis=y, zAxis) perpendicular to tAxis.
        // For canonical UAL bones where tAxis == (0,1,0), xAxis=(1,0,0) and zAxis=cross(xAxis,tAxis)=(0,0,+1),
        // matching calibrate_ik_json_from_usd.py (+X / +Z swing calibration).
        const glm::vec3 refX = (std::fabs(tAxis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
        const glm::vec3 xAxis = glm::normalize(refX - tAxis * glm::dot(refX, tAxis));
        const glm::vec3 zAxis = glm::normalize(glm::cross(xAxis, tAxis));

        const glm::vec3 sv(qSwing.x, qSwing.y, qSwing.z);
        const float sinHalf = glm::length(sv);
        glm::quat clampedSwing = qSwing;
        if (sinHalf > 1e-6f)
        {
            const float swingAngle = 2.0f * std::atan2(sinHalf, qSwing.w);
            const glm::vec3 swingDir = sv / sinHalf;
            float sx = swingAngle * glm::dot(swingDir, xAxis);
            float sz = swingAngle * glm::dot(swingDir, zAxis);

            const float limX = std::max(glm::radians(1.0f), glm::radians(sx >= 0.0f ? limit.swingPosXDeg : limit.swingNegXDeg));
            const float limZ = std::max(glm::radians(1.0f), glm::radians(sz >= 0.0f ? limit.swingPosZDeg : limit.swingNegZDeg));
            const float ell = (sx * sx) / (limX * limX) + (sz * sz) / (limZ * limZ);
            if (ell > 1.0f)
            {
                const float invScale = 1.0f / std::sqrt(ell);
                sx *= invScale;
                sz *= invScale;
                const glm::vec3 newVec = xAxis * sx + zAxis * sz;
                const float newAng = glm::length(newVec);
                clampedSwing = newAng > 1e-6f ? glm::angleAxis(newAng, newVec / newAng) : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                hit = true;
            }
        }

        if (outHitLimit != nullptr) *outHitLimit = hit;
        const glm::quat qFinalTwist = glm::angleAxis(clampedTwist, tAxis);
        return glm::normalize(qRest * clampedSwing * qFinalTwist);
    }

    glm::quat RotationBetweenVectors(const glm::vec3& fromIn, const glm::vec3& toIn)
    {
        const float lf = glm::length(fromIn);
        const float lt = glm::length(toIn);
        if (lf < 1e-6f || lt < 1e-6f)
        {
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        const glm::vec3 from = fromIn / lf;
        const glm::vec3 to = toIn / lt;
        const float d = glm::dot(from, to);
        if (d >= 1.0f - 1e-6f)
        {
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        if (d <= -1.0f + 1e-6f)
        {
            glm::vec3 ortho = std::fabs(from.x) < 0.9f ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
            ortho = glm::normalize(glm::cross(from, ortho));
            return glm::angleAxis(glm::pi<float>(), ortho);
        }
        const glm::vec3 c = glm::cross(from, to);
        return glm::normalize(glm::quat(1.0f + d, c.x, c.y, c.z));
    }

    float DampFloat(float current, float target, float halfLifeSec, float dt, float maxSpeed)
    {
        if (dt <= 0.0f) return current;
        float next = target;
        if (halfLifeSec > 1e-5f)
        {
            const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
            next = current + (target - current) * alpha;
        }
        if (maxSpeed > 0.0f)
        {
            const float maxStep = maxSpeed * dt;
            next = current + std::clamp(next - current, -maxStep, maxStep);
        }
        return next;
    }

    glm::vec3 DampVec3(const glm::vec3& current, const glm::vec3& target, float halfLifeSec, float dt, float maxSpeed)
    {
        if (dt <= 0.0f) return current;
        glm::vec3 next = target;
        if (halfLifeSec > 1e-5f)
        {
            const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
            next = glm::mix(current, target, alpha);
        }
        if (maxSpeed > 0.0f)
        {
            const glm::vec3 delta = next - current;
            const float len = glm::length(delta);
            const float maxStep = maxSpeed * dt;
            if (len > maxStep && len > 1e-6f)
            {
                next = current + delta * (maxStep / len);
            }
        }
        return next;
    }

    glm::quat DampQuat(const glm::quat& current, const glm::quat& target, float halfLifeSec, float dt)
    {
        if (dt <= 0.0f) return glm::normalize(current);
        if (halfLifeSec <= 1e-5f) return glm::normalize(target);
        const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
        return glm::normalize(glm::slerp(glm::normalize(current), glm::normalize(target), alpha));
    }

    void ApplyProceduralTwist(const Model& model, const IKRigAsset& rig, Pose& pose, float weight)
    {
        if (weight <= 1e-4f || pose.bones == nullptr || pose.count == 0)
        {
            return;
        }
        const std::vector<Transform>& bind = model.GetBindPose();
        const float w = std::clamp(weight, 0.0f, 1.0f);
        for (const IKTwistDriver& d : rig.TwistDrivers())
        {
            if (d.drivenNode < 0 || d.sourceNode < 0 ||
                static_cast<uint32_t>(d.drivenNode) >= pose.count ||
                static_cast<uint32_t>(d.sourceNode) >= pose.count ||
                static_cast<size_t>(d.drivenNode) >= bind.size() ||
                static_cast<size_t>(d.sourceNode) >= bind.size())
            {
                continue;
            }
            const float twistRad = ExtractAxialTwistAngleRad(bind[static_cast<size_t>(d.sourceNode)].R,
                                                             pose.bones[d.sourceNode].R,
                                                             d.twistAxis);
            const glm::quat targetRot =
                    glm::normalize(bind[static_cast<size_t>(d.drivenNode)].R * glm::angleAxis(twistRad * d.ratio, d.twistAxis));
            pose.bones[d.drivenNode].R =
                    (w >= 0.999f) ? targetRot : glm::normalize(glm::slerp(pose.bones[d.drivenNode].R, targetRot, w));
        }
    }

    void EvaluateGpuIKWorkCpuMirror(const std::vector<int32_t>& parentIndices,
                                    const std::vector<Transform>& bindPose,
                                    const GpuIKInstanceWork& work,
                                    Transform* inoutLocalPose)
    {
        if (inoutLocalPose == nullptr || work.nodeCount == 0)
        {
            return;
        }
        const size_t n = std::min<size_t>(work.nodeCount, parentIndices.size());
        Pose pose{inoutLocalPose, static_cast<uint32_t>(n)};
        std::vector<glm::mat4> globals;

        // 1. Optional pelvis offset in model space (projected into pelvis parent local space)
        float appliedPelvisDy = 0.0f;
        if (work.pelvisOffsetModelAndFlags.w > 0.5f && work.pelvisNode < n)
        {
            ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
            const int32_t pIdx = parentIndices[work.pelvisNode];
            const glm::mat4 parentMat = (pIdx >= 0 && static_cast<size_t>(pIdx) < n) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
            const glm::vec3 localDelta = glm::vec3(glm::inverse(parentMat) * glm::vec4(glm::vec3(work.pelvisOffsetModelAndFlags), 0.0f));
            inoutLocalPose[work.pelvisNode].T += localDelta;
            appliedPelvisDy = work.pelvisOffsetModelAndFlags.y;
        }

        // 2. Two-Bone IK commands (e.g. LeftLeg, RightLeg)
        for (uint32_t k = 0; k < kGpuIkMaxTwoBone; ++k)
        {
            const GpuIKTwoBoneCmd& cmd = work.twoBone[k];
            const float w = std::clamp(cmd.targetModelAndWeight.w, 0.0f, 1.0f);
            if ((cmd.flags & 1u) == 0u || w <= 1e-4f || cmd.rootNode >= n || cmd.midNode >= n || cmd.endNode >= n)
            {
                continue;
            }
            ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);

            const glm::vec3 pA = glm::vec3(globals[cmd.rootNode][3]);
            const glm::vec3 pB = glm::vec3(globals[cmd.midNode][3]);
            const glm::vec3 pC = glm::vec3(globals[cmd.endNode][3]);
            const float L1 = glm::length(pB - pA);
            const float L2 = glm::length(pC - pB);
            if (L1 < 1e-4f || L2 < 1e-4f) continue;

            glm::vec3 target = glm::vec3(cmd.targetModelAndWeight);
            if ((cmd.flags & 4u) != 0u)
            {
                // Additive terrain delta mode: pC was already shifted by appliedPelvisDy, so recover un-shifted anim foot + terrainDelta.
                target = pC + glm::vec3(0.0f, cmd.targetModelAndWeight.y - appliedPelvisDy, 0.0f);
            }
            const glm::vec3 toTarget = target - pA;
            const float rawDist = glm::length(toTarget);
            if (rawDist < 1e-5f) continue;

            const float maxLen = (L1 + L2) * 0.999f;
            const float minLen = std::min(std::fabs(L1 - L2) + 1e-3f, maxLen * 0.999f);
            const float effDist = std::clamp(SoftCompressExtension(rawDist, maxLen, cmd.poleModelAndSoftExt.w), minLen, maxLen);
            const glm::vec3 dir = toTarget / rawDist;

            const float cosAlpha = std::clamp((L1 * L1 + effDist * effDist - L2 * L2) / (2.0f * L1 * effDist), -1.0f, 1.0f);
            const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));

            // Bend direction perpendicular to dir, guided by pole vector (fallback to current pose bend)
            const glm::vec3 poleDir = ((cmd.flags & 8u) != 0u)
                                              ? (glm::vec3(cmd.poleModelAndSoftExt) - pA)
                                              : glm::vec3(cmd.poleModelAndSoftExt);
            glm::vec3 bendDir = poleDir - dir * glm::dot(poleDir, dir);
            if (glm::length(bendDir) < 1e-4f)
            {
                const glm::vec3 curBend = (pB - pA) - dir * glm::dot(pB - pA, dir);
                if (glm::length(curBend) > 1e-4f)
                {
                    bendDir = curBend;
                }
                else
                {
                    const glm::vec3 orthoRef = (std::fabs(dir.z) < 0.9f) ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
                    bendDir = orthoRef - dir * glm::dot(orthoRef, dir);
                }
            }
            bendDir = glm::normalize(bendDir);

            const glm::vec3 pBNew = pA + dir * (L1 * cosAlpha) + bendDir * (L1 * sinAlpha);
            const glm::vec3 pCNew = pA + dir * effDist;

            const glm::quat qA = ExtractGlobalRot(globals[cmd.rootNode]);
            const glm::quat qB = ExtractGlobalRot(globals[cmd.midNode]);
            const glm::quat qC = ExtractGlobalRot(globals[cmd.endNode]);
            const int32_t parentA = parentIndices[cmd.rootNode];
            const glm::quat qParentA = (parentA >= 0 && static_cast<size_t>(parentA) < n)
                                               ? ExtractGlobalRot(globals[static_cast<size_t>(parentA)])
                                               : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

            const glm::vec3 vABOld = (pB - pA) / L1;
            const glm::vec3 vABNew = glm::normalize(pBNew - pA);
            const glm::quat dqA = RotationBetweenVectors(vABOld, vABNew);
            const glm::quat qANew = glm::normalize(dqA * qA);
            const glm::quat localANew = glm::normalize(glm::inverse(qParentA) * qANew);

            const glm::vec3 vBCAfterA = dqA * ((pC - pB) / L2);
            const glm::vec3 vBCNew = glm::normalize(pCNew - pBNew);
            const glm::quat dqB = RotationBetweenVectors(vBCAfterA, vBCNew);
            const glm::quat qBNew = glm::normalize(dqB * dqA * qB);
            const glm::quat localBNew = glm::normalize(glm::inverse(qANew) * qBNew);

            inoutLocalPose[cmd.rootNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.rootNode].R, localANew, w));
            inoutLocalPose[cmd.midNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.midNode].R, localBNew, w));

            if ((cmd.flags & 2u) != 0u)
            {
                const bool liftedInStride = ((cmd.flags & 4u) != 0u) &&
                                            ((pC.y - appliedPelvisDy) - cmd.footUpLocalAndFootHeight.w > 0.14f);
                const glm::vec3 footUpLocalRaw = glm::vec3(cmd.footUpLocalAndFootHeight);
                const glm::vec3 targetNormalRaw = glm::vec3(cmd.groundNormalModelAndMaxTilt);
                if (!liftedInStride && glm::length(footUpLocalRaw) > 1e-5f && glm::length(targetNormalRaw) > 1e-5f)
                {
                    const glm::quat qCAfterAB = glm::normalize(dqB * dqA * qC);
                    const glm::vec3 curFootUp = glm::normalize(qCAfterAB * glm::normalize(footUpLocalRaw));
                    const glm::vec3 targetNormal = glm::normalize(targetNormalRaw);
                    glm::quat dqFoot = RotationBetweenVectors(curFootUp, targetNormal);
                    if (dqFoot.w < 0.0f) dqFoot = -dqFoot;
                    const float tiltAng = 2.0f * std::acos(std::clamp(dqFoot.w, -1.0f, 1.0f));
                    const float maxTilt = cmd.groundNormalModelAndMaxTilt.w;
                    if (tiltAng > maxTilt && tiltAng > 1e-5f)
                    {
                        const glm::vec3 axis = glm::normalize(glm::vec3(dqFoot.x, dqFoot.y, dqFoot.z));
                        dqFoot = glm::angleAxis(maxTilt, axis);
                    }
                    const glm::quat qCNew = glm::normalize(dqFoot * qCAfterAB);
                    const glm::quat localCNew = glm::normalize(glm::inverse(qBNew) * qCNew);
                    inoutLocalPose[cmd.endNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.endNode].R, localCNew, w));
                }
            }
        }

        // 3. Aim / Look-At command (1..4 chain nodes)
        if (work.aim.nodeCount > 0u && work.aim.targetModelAndWeight.w > 1e-4f)
        {
            const uint32_t cnt = std::min(work.aim.nodeCount, kGpuIkMaxAimNodes);
            const glm::vec3 targetPos = glm::vec3(work.aim.targetModelAndWeight);
            const float overallW = std::clamp(work.aim.targetModelAndWeight.w, 0.0f, 1.0f);
            const glm::vec3 aimAxisRaw = glm::vec3(work.aim.aimAxisAndClampRad);
            const glm::vec3 aimLocal = glm::length(aimAxisRaw) > 1e-5f ? glm::normalize(aimAxisRaw) : glm::vec3(0.0f, 0.0f, 1.0f);
            const float clampRad = work.aim.aimAxisAndClampRad.w;
            const float deadZoneRad = work.aim.upAxisAndDeadZoneRad.w;
            const float fadeOutRad = std::max(clampRad + 0.087266f, work.aim.fadeOutRad);

            float fadeWeight = overallW;
            const uint32_t lastNode = work.aim.nodes[static_cast<int>(cnt - 1u)];
            if (lastNode < n)
            {
                ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
                const glm::vec3 headPos = glm::vec3(globals[lastNode][3]);
                const glm::vec3 toHead = targetPos - headPos;
                if (glm::length(toHead) < 1e-4f)
                {
                    fadeWeight = 0.0f;
                }
                else
                {
                    const glm::quat qHead = ExtractGlobalRot(globals[lastNode]);
                    const glm::vec3 curAim = glm::normalize(qHead * aimLocal);
                    const float headAng = std::acos(std::clamp(glm::dot(curAim, glm::normalize(toHead)), -1.0f, 1.0f));
                    if (headAng >= fadeOutRad)
                    {
                        fadeWeight = 0.0f;
                    }
                    else if (headAng > clampRad)
                    {
                        fadeWeight *= 1.0f - (headAng - clampRad) / std::max(1e-4f, fadeOutRad - clampRad);
                    }
                }
            }

            if (fadeWeight > 1e-4f)
            {
                for (uint32_t i = 0; i < cnt; ++i)
                {
                    const uint32_t node = work.aim.nodes[static_cast<int>(i)];
                    const float bw = work.aim.weights[static_cast<int>(i)] * fadeWeight;
                    if (node >= n || bw <= 1e-4f) continue;

                    ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
                    const glm::vec3 pos = glm::vec3(globals[node][3]);
                    const glm::vec3 toTarget = targetPos - pos;
                    if (glm::length(toTarget) < 1e-4f) continue;
                    const glm::vec3 desiredDir = glm::normalize(toTarget);

                    const glm::quat qGlob = ExtractGlobalRot(globals[node]);
                    const glm::vec3 curAim = glm::normalize(qGlob * aimLocal);
                    const float ang = std::acos(std::clamp(glm::dot(curAim, desiredDir), -1.0f, 1.0f));
                    if (ang <= deadZoneRad) continue;

                    const float effAng = std::min(ang - deadZoneRad, clampRad) * bw;
                    if (effAng <= 1e-5f) continue;
                    glm::vec3 rotAxis = glm::cross(curAim, desiredDir);
                    if (glm::length(rotAxis) < 1e-5f) continue;
                    rotAxis = glm::normalize(rotAxis);

                    const glm::quat dq = glm::angleAxis(effAng, rotAxis);
                    const glm::quat qNew = glm::normalize(dq * qGlob);
                    const int32_t p = parentIndices[node];
                    const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < n)
                                                      ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                      : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                    inoutLocalPose[node].R = glm::normalize(glm::inverse(qParent) * qNew);
                }
            }
        }

        // 4. Procedural Twist commands
        for (uint32_t t = 0; t < kGpuIkMaxTwist; ++t)
        {
            const GpuIKTwistCmd& tc = work.twist[t];
            if (tc.active == 0u || tc.drivenNode >= n || tc.sourceNode >= n) continue;
            const float twAlpha = std::clamp(tc.twistAxisAndAlpha.w, 0.0f, 1.0f);
            if (twAlpha <= 1e-4f) continue;
            const glm::quat restSrc(tc.restSourceRot.w, tc.restSourceRot.x, tc.restSourceRot.y, tc.restSourceRot.z);
            const glm::quat restDrv(tc.restDrivenRot.w, tc.restDrivenRot.x, tc.restDrivenRot.y, tc.restDrivenRot.z);
            const glm::vec3 axRaw = glm::vec3(tc.twistAxisAndAlpha);
            const glm::vec3 axis = glm::length(axRaw) > 1e-5f ? glm::normalize(axRaw) : glm::vec3(0.0f, 1.0f, 0.0f);
            const float twistRad = ExtractAxialTwistAngleRad(restSrc, inoutLocalPose[tc.sourceNode].R, axis);
            const glm::quat targetRot = glm::normalize(restDrv * glm::angleAxis(twistRad * tc.ratio, axis));
            inoutLocalPose[tc.drivenNode].R =
                    (twAlpha >= 0.999f) ? targetRot : glm::normalize(glm::slerp(inoutLocalPose[tc.drivenNode].R, targetRot, twAlpha));
        }
    }
} // namespace RAnimation
