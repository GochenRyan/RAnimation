#include <IK/IKSolvers.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include <IK/HandReach.h>
#include <IK/IKMath.h>
#include <IK/IKRigAsset.h>
#include <Model/Model.h>

namespace RAnimation
{
    namespace
    {
        glm::quat ExtractGlobalRot(const glm::mat4& m)
        {
            glm::vec3 x(m[0]), y(m[1]), z(m[2]);
            if (glm::length(x) > 1e-6f) x = glm::normalize(x);
            if (glm::length(y) > 1e-6f) y = glm::normalize(y);
            if (glm::length(z) > 1e-6f) z = glm::normalize(z);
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

        float MicrosSince(std::chrono::steady_clock::time_point t0)
        {
            return static_cast<float>(
                    std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
        }

        void ApplyEndEffectorOrientation(const Model& model,
                                         const IKRigAsset& rig,
                                         int32_t endNode,
                                         const IKTarget& target,
                                         const glm::mat4& instanceWorldInv,
                                         bool alignGroundNormal,
                                         float maxFootPitchRad,
                                         float maxFootRollRad,
                                         float weight,
                                         Pose& inoutPose,
                                         bool& hitLim)
        {
            if (weight <= 1e-4f || endNode < 0 || static_cast<uint32_t>(endNode) >= inoutPose.count)
            {
                return;
            }
            if (!target.hasRotation && !(alignGroundNormal && target.hasGroundNormal))
            {
                return;
            }
            const auto& parents = model.GetNodeParentIndices();
            const auto& bindPose = model.GetBindPose();
            std::vector<glm::mat4> globals;
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

            const int32_t pEnd = parents[static_cast<size_t>(endNode)];
            const glm::quat qParentEnd = (pEnd >= 0 && static_cast<size_t>(pEnd) < globals.size())
                                                 ? ExtractGlobalRot(globals[static_cast<size_t>(pEnd)])
                                                 : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

            if (target.hasRotation)
            {
                const glm::quat targetRotModel = glm::normalize(ExtractGlobalRot(instanceWorldInv) * target.rotation);
                glm::quat localCNew = glm::normalize(glm::inverse(qParentEnd) * targetRotModel);
                if (const IKJointLimit* limC = rig.FindLimitForNode(endNode))
                {
                    bool h = false;
                    localCNew = ClampJointRotation(bindPose[static_cast<size_t>(endNode)].R, localCNew, *limC, &h);
                    hitLim = hitLim || h;
                }
                inoutPose.bones[endNode].R = glm::normalize(glm::slerp(inoutPose.bones[endNode].R, localCNew, weight));
            }
            else if (alignGroundNormal && target.hasGroundNormal)
            {
                const float normW = weight * std::clamp(target.groundNormalWeight, 0.0f, 1.0f);
                if (normW <= 1e-4f)
                {
                    return;
                }
                const glm::quat qCAfter = glm::normalize(qParentEnd * inoutPose.bones[endNode].R);
                const glm::vec3 footUpRaw = rig.Metrics().footUpAxis;
                const glm::vec3 footFwdRaw = rig.Metrics().footForwardAxis;
                const glm::vec3 curFootUp = glm::normalize(
                        qCAfter * (glm::length(footUpRaw) > 1e-5f ? glm::normalize(footUpRaw) : glm::vec3(0.0f, 1.0f, 0.0f)));
                const glm::vec3 curFootFwd = glm::normalize(
                        qCAfter * (glm::length(footFwdRaw) > 1e-5f ? glm::normalize(footFwdRaw) : glm::vec3(0.0f, 0.0f, -1.0f)));
                // Covector (normal) world->model transform is inverse-transpose of worldInv = transpose(mat3(world)).
                const glm::mat3 worldMat3 = glm::inverse(glm::mat3(instanceWorldInv));
                const glm::vec3 groundNormalRaw = glm::transpose(worldMat3) * target.groundNormal;
                const glm::vec3 groundNormalModel =
                        glm::length(groundNormalRaw) > 1e-5f ? glm::normalize(groundNormalRaw) : glm::vec3(0.0f, 1.0f, 0.0f);

                // Split elliptical Pitch / Roll clamp in foot local frame (shared helper with GPU mirror).
                const glm::quat dqFoot = ComputeClampedFootTilt(
                        curFootUp, curFootFwd, groundNormalModel, maxFootPitchRad, maxFootRollRad, hitLim);
                glm::quat localCNew = glm::normalize(glm::inverse(qParentEnd) * glm::normalize(dqFoot * qCAfter));
                if (const IKJointLimit* limC = rig.FindLimitForNode(endNode))
                {
                    bool h = false;
                    localCNew = ClampJointRotation(bindPose[static_cast<size_t>(endNode)].R, localCNew, *limC, &h);
                    hitLim = hitLim || h;
                }
                inoutPose.bones[endNode].R = glm::normalize(glm::slerp(inoutPose.bones[endNode].R, localCNew, normW));
            }
        }

        // Breaks exact collinear 3-bone limb singularities by rotating root +7 deg and mid -14 deg around
        // bendAxis = normalize(cross(seg, pole)), moving the mid-joint (knee/elbow) strictly toward +pole.
        void BreakCollinearLimbSingularity(const std::vector<int32_t>& parents,
                                           const std::vector<Transform>& bindPose,
                                           const IKRigAsset& rig,
                                           const IKChainDesc& chain,
                                           const IKTarget& target,
                                           const glm::mat4& instanceWorldInv,
                                           Pose& inoutPose,
                                           std::vector<glm::mat4>& globals)
        {
            if (chain.nodeIndices.size() != 3) return;
            const int32_t rootIdx = chain.nodeIndices[0];
            const int32_t midIdx = chain.nodeIndices[1];
            const int32_t endIdx = chain.nodeIndices[2];
            if (rootIdx < 0 || midIdx < 0 || endIdx < 0 ||
                static_cast<uint32_t>(rootIdx) >= inoutPose.count ||
                static_cast<uint32_t>(midIdx) >= inoutPose.count ||
                static_cast<uint32_t>(endIdx) >= inoutPose.count)
            {
                return;
            }
            const glm::vec3 p0 = glm::vec3(globals[static_cast<size_t>(rootIdx)][3]);
            const glm::vec3 p1 = glm::vec3(globals[static_cast<size_t>(midIdx)][3]);
            const glm::vec3 p2 = glm::vec3(globals[static_cast<size_t>(endIdx)][3]);
            const float l1 = glm::length(p1 - p0);
            const float l2 = glm::length(p2 - p1);
            if (l1 <= 1e-4f || l2 <= 1e-4f || glm::dot((p1 - p0) / l1, (p2 - p1) / l2) <= 0.995f)
            {
                return;
            }
            const glm::vec3 seg = (p1 - p0) / l1;
            glm::vec3 pole = target.hasPole
                                     ? (glm::vec3(instanceWorldInv * glm::vec4(target.polePosition, 1.0f)) - p0)
                                     : chain.defaultPoleLocal;
            glm::vec3 bendAxis = glm::cross(seg, pole);
            if (glm::length(bendAxis) < 1e-4f)
            {
                bendAxis = glm::cross(seg, std::fabs(seg.y) < 0.9f ? glm::vec3(0, 1, 0) : glm::vec3(0, 0, 1));
            }
            if (glm::length(bendAxis) <= 1e-4f) return;
            bendAxis = glm::normalize(bendAxis);

            // 1) Root +7 deg around bendAxis swings the mid-joint toward +pole.
            {
                const glm::quat qRoot = ExtractGlobalRot(globals[static_cast<size_t>(rootIdx)]);
                const int32_t pRoot = parents[static_cast<size_t>(rootIdx)];
                const glm::quat qPar = (pRoot >= 0 && static_cast<size_t>(pRoot) < globals.size())
                                               ? ExtractGlobalRot(globals[static_cast<size_t>(pRoot)])
                                               : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::quat locRoot = glm::normalize(glm::inverse(qPar) * glm::angleAxis(glm::radians(7.0f), bendAxis) * qRoot);
                if (const IKJointLimit* limR = rig.FindLimitForNode(rootIdx))
                {
                    locRoot = ClampJointRotation(bindPose[static_cast<size_t>(rootIdx)].R, locRoot, *limR, nullptr);
                }
                inoutPose.bones[rootIdx].R = locRoot;
            }
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

            // 2) Mid -14 deg around bendAxis bends the distal segment back so the joint apex points cleanly toward +pole.
            {
                const glm::quat qMid = ExtractGlobalRot(globals[static_cast<size_t>(midIdx)]);
                const int32_t pMid = parents[static_cast<size_t>(midIdx)];
                const glm::quat qPar = (pMid >= 0 && static_cast<size_t>(pMid) < globals.size())
                                               ? ExtractGlobalRot(globals[static_cast<size_t>(pMid)])
                                               : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::quat locMid = glm::normalize(glm::inverse(qPar) * glm::angleAxis(glm::radians(-14.0f), bendAxis) * qMid);
                if (const IKJointLimit* limM = rig.FindLimitForNode(midIdx))
                {
                    locMid = ClampJointRotation(bindPose[static_cast<size_t>(midIdx)].R, locMid, *limM, nullptr);
                }
                inoutPose.bones[midIdx].R = locMid;
            }
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        }
    } // namespace

    IKSolverTelemetry SolveTwoBoneIK(const Model& model,
                                     const IKRigAsset& rig,
                                     const IKChainDesc& chain,
                                     const IKTarget& target,
                                     const glm::mat4& instanceWorldInv,
                                     Pose& inoutPose,
                                     bool alignGroundNormal,
                                     float maxFootPitchRad,
                                     float maxFootRollRad)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::TwoBone;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        if (!chain.enabled || !target.active || w <= 1e-4f || chain.nodeIndices.size() < 3 || inoutPose.bones == nullptr)
        {
            return tel;
        }
        const int32_t rootNode = chain.nodeIndices[0];
        const int32_t midNode = chain.nodeIndices[1];
        const int32_t endNode = chain.nodeIndices[2];
        const uint32_t n = inoutPose.count;
        if (rootNode < 0 || midNode < 0 || endNode < 0 ||
            static_cast<uint32_t>(rootNode) >= n || static_cast<uint32_t>(midNode) >= n || static_cast<uint32_t>(endNode) >= n)
        {
            return tel;
        }

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        const glm::vec3 pA = glm::vec3(globals[static_cast<size_t>(rootNode)][3]);
        const glm::vec3 pB = glm::vec3(globals[static_cast<size_t>(midNode)][3]);
        const glm::vec3 pC = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
        const float L1 = glm::length(pB - pA);
        const float L2 = glm::length(pC - pB);
        if (L1 < 1e-4f || L2 < 1e-4f)
        {
            return tel;
        }

        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        const glm::vec3 toTarget = targetModel - pA;
        const float rawDist = glm::length(toTarget);
        if (rawDist < 1e-5f)
        {
            return tel;
        }

        // Decision 1B: on flat ground with near-zero displacement and flat ground normal, smoothly pass through
        // the authored animation pose so straight-legged stances (e.g. Idle_Loop) never drift off the floor.
        float effW = w;
        if (target.additiveTerrainDelta)
        {
            const float posDelta = glm::length(targetModel - pC);
            const float tPosRaw = std::clamp((posDelta - 0.001f) / 0.007f, 0.0f, 1.0f);
            const float tPos = tPosRaw * tPosRaw * (3.0f - 2.0f * tPosRaw);
            const glm::vec3 gNormRaw = glm::mat3(instanceWorldInv) * target.groundNormal;
            const glm::vec3 gNormModel =
                    glm::length(gNormRaw) > 1e-5f ? glm::normalize(gNormRaw) : glm::vec3(0.0f, 1.0f, 0.0f);
            const float gNy = (alignGroundNormal && target.hasGroundNormal) ? std::clamp(gNormModel.y, -1.0f, 1.0f) : 1.0f;
            const float tNormRaw = std::clamp((0.9995f - gNy) / 0.0035f, 0.0f, 1.0f);
            const float tNorm = tNormRaw * tNormRaw * (3.0f - 2.0f * tNormRaw);
            effW = w * std::max(tPos, tNorm);
            if (effW <= 1e-4f)
            {
                tel.active = true;
                tel.iterations = 0;
                tel.positionErrorMm = posDelta * 1000.0f;
                tel.solveTimeUs = MicrosSince(t0);
                return tel;
            }
        }

        const float maxLen = (L1 + L2) * (chain.allowStretch ? std::max(1.0f, chain.maxStretchRatio) : 0.999f);
        const float minLen = std::min(std::fabs(L1 - L2) + 1e-3f, maxLen * 0.999f);
        // Never compress an already straight animation leg below its own authored extension.
        const float curDist = glm::length(pC - pA);
        const float effSoftStart = std::max(chain.softExtensionStart, std::min(0.999f, curDist / std::max(maxLen, 1e-4f)));
        const float effDist = std::clamp(SoftCompressExtension(rawDist, maxLen, effSoftStart), minLen, maxLen);
        const glm::vec3 dir = toTarget / rawDist;

        const float stretchRatio = (chain.allowStretch && effDist > L1 + L2) ? (effDist / (L1 + L2)) : 1.0f;
        const float effL1 = L1 * stretchRatio;
        const float effL2 = L2 * stretchRatio;
        const float cosAlpha = std::clamp((effL1 * effL1 + effDist * effDist - effL2 * effL2) / (2.0f * effL1 * effDist), -1.0f, 1.0f);
        const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));

        glm::vec3 poleDir = chain.defaultPoleLocal;
        if (target.hasPole)
        {
            const glm::vec3 poleModel = glm::vec3(instanceWorldInv * glm::vec4(target.polePosition, 1.0f));
            poleDir = poleModel - pA;
        }
        glm::vec3 bendDir = poleDir - dir * glm::dot(poleDir, dir);
        const glm::vec3 curBend = (pB - pA) - dir * glm::dot(pB - pA, dir);
        const float curBendLen = glm::length(curBend);
        // When no explicit pole position is supplied (e.g. Foot IK), preserve the animation's natural bend plane
        // whenever the limb is already bent on the valid side of defaultPoleLocal (prevents twisting animated knees on flat ground).
        if (!target.hasPole && curBendLen > 0.05f * L1 && glm::length(bendDir) > 1e-4f)
        {
            const glm::vec3 curN = curBend / curBendLen;
            const glm::vec3 defN = glm::normalize(bendDir);
            const float alignDot = glm::dot(curN, defN);
            if (alignDot > 0.15f)
            {
                const float tLen = std::clamp((curBendLen / L1 - 0.05f) / 0.10f, 0.0f, 1.0f);
                const float tAlign = std::clamp((alignDot - 0.15f) / 0.35f, 0.0f, 1.0f);
                const float blend = (tLen * tLen * (3.0f - 2.0f * tLen)) * (tAlign * tAlign * (3.0f - 2.0f * tAlign));
                const glm::vec3 mixed = glm::mix(defN, curN, blend);
                if (glm::length(mixed) > 1e-4f) bendDir = mixed;
            }
        }
        if (glm::length(bendDir) < 1e-4f)
        {
            if (curBendLen > 1e-4f)
            {
                bendDir = curBend;
            }
            else
            {
                const glm::vec3 orthoRef = (std::fabs(dir.z) < 0.9f) ? glm::vec3(0.0f, 0.0f, -1.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
                bendDir = orthoRef - dir * glm::dot(orthoRef, dir);
            }
        }
        bendDir = glm::normalize(bendDir);

        const glm::vec3 pBNew = pA + dir * (effL1 * cosAlpha) + bendDir * (effL1 * sinAlpha);
        const glm::vec3 pCNew = pA + dir * effDist;

        const glm::quat qA = ExtractGlobalRot(globals[static_cast<size_t>(rootNode)]);
        const glm::quat qB = ExtractGlobalRot(globals[static_cast<size_t>(midNode)]);
        const glm::quat qC = ExtractGlobalRot(globals[static_cast<size_t>(endNode)]);
        const int32_t parentA = parents[static_cast<size_t>(rootNode)];
        const glm::quat qParentA = (parentA >= 0 && static_cast<size_t>(parentA) < globals.size())
                                           ? ExtractGlobalRot(globals[static_cast<size_t>(parentA)])
                                           : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

        const glm::vec3 vABNew = glm::normalize(pBNew - pA);
        const glm::vec3 vBCNew = glm::normalize(pCNew - pBNew);
        glm::quat dqA = RotationBetweenVectors((pB - pA) / L1, vABNew);
        glm::quat qANew = glm::normalize(dqA * qA);

        // Align the upper limb's axial roll so the mid-joint's anatomical bend axis matches the Two-Bone bend plane.
        // - For strict 1-DOF Hinge elbows (lowerarm_l/r): desiredHinge = normalize(cross(bendDir, dir)) is unit-length
        //   and smooth at ALL extension angles (zero bendSin==0.08 pop) and allows full axial roll alignment (bounded
        //   naturally by upperarm's SwingTwist limit) so the hinge bends cleanly in the pole plane.
        // - For SwingTwist knees (calf_l/r): allow up to ±85 deg * tBend alignment (bounded by thigh_l/r SwingTwist limits)
        //   so high-step bends stay anatomically planar while standing Idle_Loop legs remain undisturbed.
        const IKJointLimit* limB = rig.FindLimitForNode(midNode);
        if (limB != nullptr && limB->type != IKLimitType::None)
        {
            const bool isStrictHinge = (limB->type == IKLimitType::Hinge);
            const glm::vec3 bendCross = glm::cross(vABNew, vBCNew);
            const float bendSin = glm::length(bendCross);
            if (isStrictHinge || bendSin > 0.08f)
            {
                float tBend = 1.0f;
                glm::vec3 desiredHinge(0.0f);
                if (isStrictHinge)
                {
                    const glm::vec3 planeHinge = glm::cross(bendDir, dir);
                    if (glm::length(planeHinge) > 1e-5f)
                    {
                        desiredHinge = glm::normalize(planeHinge);
                    }
                }
                else
                {
                    const float tRaw = std::clamp((bendSin - 0.08f) / 0.17f, 0.0f, 1.0f);
                    tBend = tRaw * tRaw * (3.0f - 2.0f * tRaw);
                    desiredHinge = bendCross / bendSin;
                }

                glm::vec3 midBendAxisLocal(1.0f, 0.0f, 0.0f);
                if (isStrictHinge && glm::length(limB->hingeAxis) > 1e-4f)
                {
                    midBendAxisLocal = glm::normalize(limB->hingeAxis);
                    if (limB->minAngleDeg < 0.0f && std::fabs(limB->minAngleDeg) > std::fabs(limB->maxAngleDeg))
                    {
                        midBendAxisLocal = -midBendAxisLocal;
                    }
                }
                else if (limB->type == IKLimitType::SwingTwist)
                {
                    const glm::vec3 tAx = glm::length(limB->twistAxis) > 1e-5f ? glm::normalize(limB->twistAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
                    const glm::vec3 refX = (std::fabs(tAx.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
                    const glm::vec3 xAx = glm::normalize(refX - tAx * glm::dot(refX, tAx));
                    const glm::vec3 zAx = glm::normalize(glm::cross(xAx, tAx));
                    const float maxX = std::max(limB->swingPosXDeg, limB->swingNegXDeg);
                    const float maxZ = std::max(limB->swingPosZDeg, limB->swingNegZDeg);
                    midBendAxisLocal = (maxX >= maxZ)
                                               ? ((limB->swingPosXDeg >= limB->swingNegXDeg) ? xAx : -xAx)
                                               : ((limB->swingPosZDeg >= limB->swingNegZDeg) ? zAx : -zAx);
                }

                if (glm::length(desiredHinge) > 1e-4f)
                {
                    const glm::vec3 curHinge = qANew * (glm::normalize(bindPose[static_cast<size_t>(midNode)].R) * midBendAxisLocal);
                    const glm::vec3 curP = curHinge - vABNew * glm::dot(curHinge, vABNew);
                    const glm::vec3 desP = desiredHinge - vABNew * glm::dot(desiredHinge, vABNew);
                    if (glm::length(curP) > 1e-4f && glm::length(desP) > 1e-4f)
                    {
                        const glm::vec3 curPN = glm::normalize(curP);
                        const glm::vec3 desPN = glm::normalize(desP);
                        float rollAng = std::atan2(glm::dot(glm::cross(curPN, desPN), vABNew),
                                                   std::clamp(glm::dot(curPN, desPN), -1.0f, 1.0f));
                        const float maxRollRad = isStrictHinge ? glm::radians(160.0f) : glm::radians(85.0f);
                        rollAng = std::clamp(rollAng, -maxRollRad, maxRollRad) * tBend;
                        if (std::fabs(rollAng) > 1e-5f)
                        {
                            const glm::quat qRoll = glm::angleAxis(rollAng, vABNew);
                            dqA = glm::normalize(qRoll * dqA);
                            qANew = glm::normalize(qRoll * qANew);
                        }
                    }
                }
            }
        }
        glm::quat localANew = glm::normalize(glm::inverse(qParentA) * qANew);

        bool hitLim = false;
        if (const IKJointLimit* limA = rig.FindLimitForNode(rootNode))
        {
            bool h = false;
            localANew = ClampJointRotation(bindPose[static_cast<size_t>(rootNode)].R, localANew, *limA, &h);
            hitLim = hitLim || h;
        }
        // Recompute elbow target from the post-clamp upper-limb rotation so the forearm compensates cleanly
        // if upperarm hits its SwingTwist limit instead of drifting off the wall/target.
        const glm::quat qAClamped = glm::normalize(qParentA * localANew);
        const glm::quat dqAClamped = glm::normalize(qAClamped * glm::inverse(qA));
        const glm::vec3 pBClamped = pA + dqAClamped * (pB - pA);
        const glm::vec3 vBCGoalRaw = pCNew - pBClamped;
        const glm::vec3 vBCGoal = (glm::length(vBCGoalRaw) > 1e-4f) ? glm::normalize(vBCGoalRaw) : vBCNew;
        const glm::vec3 vBCAfterA = dqAClamped * ((pC - pB) / L2);
        const glm::quat dqB = RotationBetweenVectors(vBCAfterA, vBCGoal);
        const glm::quat qBNew = glm::normalize(dqB * dqAClamped * qB);
        glm::quat localBNew = glm::normalize(glm::inverse(qAClamped) * qBNew);

        if (limB != nullptr)
        {
            bool h = false;
            localBNew = ClampJointRotation(bindPose[static_cast<size_t>(midNode)].R, localBNew, *limB, &h);
            hitLim = hitLim || h;
        }

        inoutPose.bones[rootNode].R = glm::normalize(glm::slerp(inoutPose.bones[rootNode].R, localANew, effW));
        inoutPose.bones[midNode].R = glm::normalize(glm::slerp(inoutPose.bones[midNode].R, localBNew, effW));
        if (stretchRatio > 1.0f + 1e-5f)
        {
            const float blendedStretch = glm::mix(1.0f, stretchRatio, effW);
            inoutPose.bones[midNode].T *= blendedStretch;
            inoutPose.bones[endNode].T *= blendedStretch;
        }

        ApplyEndEffectorOrientation(model, rig, endNode, target, instanceWorldInv, alignGroundNormal, maxFootPitchRad, maxFootRollRad, effW, inoutPose, hitLim);

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        const glm::vec3 pFinal = glm::vec3(globals[static_cast<size_t>(endNode)][3]);

        tel.active = true;
        tel.iterations = 1;
        tel.positionErrorMm = glm::length(pFinal - targetModel) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveAimIK(const Model& model,
                                 const IKRigAsset& rig,
                                 const IKChainDesc& chain,
                                 const IKTarget& target,
                                 const glm::mat4& instanceWorldInv,
                                 Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::Aim;

        const float overallW = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        if (!chain.enabled || !target.active || overallW <= 1e-4f || chain.nodeIndices.empty() || inoutPose.bones == nullptr)
        {
            return tel;
        }

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        const glm::vec3 aimLocal = glm::length(chain.aimAxis) > 1e-5f ? glm::normalize(chain.aimAxis) : glm::vec3(0.0f, 0.0325f, 0.9995f);
        const glm::vec3 upLocal = glm::length(chain.upAxis) > 1e-5f ? glm::normalize(chain.upAxis) : glm::vec3(0.0f, 0.9995f, -0.0325f);
        const float deadZoneRad = glm::radians(chain.deadZoneDeg);
        const float clampRad = glm::radians(chain.clampAngleDeg);
        const float fadeOutRad = glm::radians(std::max(chain.clampAngleDeg + 5.0f, chain.fadeOutAngleDeg));

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        // Compute fade-out attenuation based on the last (head) bone's angular offset from target
        int32_t lastNode = chain.nodeIndices.back();
        if (lastNode < 0 || static_cast<uint32_t>(lastNode) >= n)
        {
            return tel;
        }
        float fadeWeight = overallW;
        float rollWeight = 0.0f;
        glm::vec3 curHeadAim0(0.0f, 0.0f, -1.0f);
        float goalFrac = 0.0f;
        {
            const glm::vec3 headPos = glm::vec3(globals[static_cast<size_t>(lastNode)][3]);
            const glm::vec3 toT = targetModel - headPos;
            if (glm::length(toT) < 1e-4f) return tel;
            const glm::quat qHead = ExtractGlobalRot(globals[static_cast<size_t>(lastNode)]);
            curHeadAim0 = glm::normalize(qHead * aimLocal);
            const float headAng = std::acos(std::clamp(glm::dot(curHeadAim0, glm::normalize(toT)), -1.0f, 1.0f));
            if (headAng <= deadZoneRad || headAng >= fadeOutRad)
            {
                return tel;
            }
            if (headAng > clampRad)
            {
                fadeWeight *= 1.0f - (headAng - clampRad) / std::max(1e-4f, fadeOutRad - clampRad);
            }
            const float maxTurn = std::max(0.0f, clampRad - deadZoneRad);
            goalFrac = std::clamp((std::min(headAng - deadZoneRad, maxTurn) / headAng) * fadeWeight, 0.0f, 1.0f);
            const float dzRamp = (deadZoneRad > 1e-4f)
                                         ? std::clamp((headAng - deadZoneRad) / deadZoneRad, 0.0f, 1.0f)
                                         : 1.0f;
            rollWeight = fadeWeight * dzRamp;
            if (goalFrac <= 1e-5f)
            {
                return tel;
            }
        }

        // Distribute Head's true global aim error across spine/neck/head using normalized remaining shares
        // so the chain closes 100% of goalFrac (and Head automatically compensates if spine/neck hit limits).
        bool hitLim = false;
        const size_t count = chain.nodeIndices.size();
        std::vector<float> remWeight(count, 0.0f);
        {
            float acc = 0.0f;
            for (int i = static_cast<int>(count) - 1; i >= 0; --i)
            {
                const int32_t node = chain.nodeIndices[static_cast<size_t>(i)];
                const float rawW = (node >= 0 && static_cast<uint32_t>(node) < n)
                                           ? std::max(0.0f, static_cast<size_t>(i) < chain.boneWeights.size()
                                                                    ? chain.boneWeights[static_cast<size_t>(i)]
                                                                    : (1.0f / static_cast<float>(count)))
                                           : 0.0f;
                acc += rawW;
                remWeight[static_cast<size_t>(i)] = acc;
            }
        }

        for (size_t i = 0; i < count; ++i)
        {
            const int32_t node = chain.nodeIndices[i];
            if (node < 0 || static_cast<uint32_t>(node) >= n) continue;
            const float rawW = std::max(0.0f, i < chain.boneWeights.size() ? chain.boneWeights[i] : (1.0f / static_cast<float>(count)));
            if (rawW <= 1e-4f || remWeight[i] <= 1e-4f) continue;
            const float share = std::clamp(rawW / remWeight[i], 0.0f, 1.0f);

            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const glm::vec3 headPos = glm::vec3(globals[static_cast<size_t>(lastNode)][3]);
            const glm::vec3 toT = targetModel - headPos;
            if (glm::length(toT) < 1e-4f) continue;
            const glm::vec3 desiredDir = glm::normalize(toT);

            glm::vec3 goalDir = desiredDir;
            if (goalFrac < 0.9999f)
            {
                const float fullAng = std::acos(std::clamp(glm::dot(curHeadAim0, desiredDir), -1.0f, 1.0f));
                glm::vec3 gAxis = glm::cross(curHeadAim0, desiredDir);
                if (glm::length(gAxis) > 1e-5f)
                {
                    goalDir = glm::normalize(glm::angleAxis(fullAng * goalFrac, glm::normalize(gAxis)) * curHeadAim0);
                }
            }

            const glm::quat qHead = ExtractGlobalRot(globals[static_cast<size_t>(lastNode)]);
            const glm::vec3 curHeadAim = glm::normalize(qHead * aimLocal);
            const float remAng = std::acos(std::clamp(glm::dot(curHeadAim, goalDir), -1.0f, 1.0f));
            const float effAng = remAng * share;
            if (effAng <= 1e-5f) continue;

            glm::vec3 axis = glm::cross(curHeadAim, goalDir);
            if (glm::length(axis) < 1e-5f) continue;
            axis = glm::normalize(axis);

            const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(node)]);
            const glm::quat qNew = glm::normalize(glm::angleAxis(effAng, axis) * qGlob);
            const int32_t p = parents[static_cast<size_t>(node)];
            const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                              ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                              : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            glm::quat localNew = glm::normalize(glm::inverse(qParent) * qNew);
            if (const IKJointLimit* lim = rig.FindLimitForNode(node))
            {
                bool h = false;
                localNew = ClampJointRotation(bindPose[static_cast<size_t>(node)].R, localNew, *lim, &h);
                hitLim = hitLim || h;
            }
            inoutPose.bones[node].R = localNew;
        }

        // Stabilize Head roll around curHeadAim using upAxis so head up stays aligned with model +Y.
        {
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const glm::quat qHead = ExtractGlobalRot(globals[static_cast<size_t>(lastNode)]);
            const glm::vec3 headFwd = glm::normalize(qHead * aimLocal);
            const glm::vec3 curUp = glm::normalize(qHead * upLocal);
            const glm::vec3 desUpRaw = glm::vec3(0.0f, 1.0f, 0.0f) - headFwd * headFwd.y;
            const glm::vec3 curUpProjRaw = curUp - headFwd * glm::dot(curUp, headFwd);
            if (glm::length(desUpRaw) > 0.15f && glm::length(curUpProjRaw) > 1e-4f)
            {
                const glm::vec3 desUp = glm::normalize(desUpRaw);
                const glm::vec3 curUpProj = glm::normalize(curUpProjRaw);
                const float rollRad = std::atan2(glm::dot(glm::cross(curUpProj, desUp), headFwd), glm::dot(curUpProj, desUp));
                if (std::fabs(rollRad) > 1e-4f && rollWeight > 1e-4f)
                {
                    const glm::quat qNew = glm::normalize(glm::angleAxis(rollRad * rollWeight, headFwd) * qHead);
                    const int32_t p = parents[static_cast<size_t>(lastNode)];
                    const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                      ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                      : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                    glm::quat localNew = glm::normalize(glm::inverse(qParent) * qNew);
                    if (const IKJointLimit* lim = rig.FindLimitForNode(lastNode))
                    {
                        bool h = false;
                        localNew = ClampJointRotation(bindPose[static_cast<size_t>(lastNode)].R, localNew, *lim, &h);
                        hitLim = hitLim || h;
                    }
                    inoutPose.bones[lastNode].R = localNew;
                }
            }
        }

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        const glm::vec3 endPos = glm::vec3(globals[static_cast<size_t>(lastNode)][3]);
        const glm::vec3 toTRaw = targetModel - endPos;
        const glm::vec3 finalAim = glm::normalize(ExtractGlobalRot(globals[static_cast<size_t>(lastNode)]) * aimLocal);
        tel.active = true;
        tel.iterations = 1;
        tel.angleErrorDeg = (glm::length(toTRaw) > 1e-5f)
                                    ? glm::degrees(std::acos(std::clamp(glm::dot(finalAim, glm::normalize(toTRaw)), -1.0f, 1.0f)))
                                    : 0.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveCCDIK(const Model& model,
                                 const IKRigAsset& rig,
                                 const IKChainDesc& chain,
                                 const IKTarget& target,
                                 const glm::mat4& instanceWorldInv,
                                 Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::CCD;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        if (!chain.enabled || !target.active || w <= 1e-4f || chain.nodeIndices.size() < 2 || inoutPose.bones == nullptr)
        {
            return tel;
        }

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        const int32_t endNode = chain.nodeIndices.back();
        if (endNode < 0 || static_cast<uint32_t>(endNode) >= n) return tel;

        // Keep copy of original rotations for final alpha blend
        std::vector<glm::quat> origRots(chain.nodeIndices.size());
        for (size_t i = 0; i < chain.nodeIndices.size(); ++i)
        {
            const int32_t ni = chain.nodeIndices[i];
            if (ni < 0 || static_cast<uint32_t>(ni) >= n) return tel;
            origRots[i] = inoutPose.bones[ni].R;
        }

        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        std::vector<glm::mat4> globals;
        bool hitLim = false;
        int itersUsed = 0;
        const int maxIters = std::clamp(chain.maxIterations, 1, 64);
        const float tol = std::max(1e-4f, chain.tolerance);

        for (int iter = 0; iter < maxIters; ++iter)
        {
            itersUsed = iter + 1;
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const glm::vec3 curEnd = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
            if (glm::length(targetModel - curEnd) <= tol)
            {
                break;
            }

            // Walk from parent of effector back to chain root
            for (int k = static_cast<int>(chain.nodeIndices.size()) - 2; k >= 0; --k)
            {
                const int32_t node = chain.nodeIndices[static_cast<size_t>(k)];
                ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
                const glm::vec3 jPos = glm::vec3(globals[static_cast<size_t>(node)][3]);
                const glm::vec3 ePos = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
                const glm::vec3 toEnd = ePos - jPos;
                const glm::vec3 toTgt = targetModel - jPos;
                if (glm::length(toEnd) < 1e-5f || glm::length(toTgt) < 1e-5f) continue;

                glm::quat dq = RotationBetweenVectors(toEnd, toTgt);
                if (dq.w < 0.0f) dq = -dq;
                // Damping by stiffness to prevent distal curling
                float stiff = 0.0f;
                if (const IKJointLimit* lim = rig.FindLimitForNode(node)) stiff = std::clamp(lim->stiffness, 0.0f, 0.9f);
                const float stepScale = 1.0f - 0.5f * stiff;
                dq = glm::slerp(glm::quat(1.0f, 0.0f, 0.0f, 0.0f), dq, stepScale);

                const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(node)]);
                const int32_t p = parents[static_cast<size_t>(node)];
                const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                  ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                  : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dq * qGlob));
                if (const IKJointLimit* lim = rig.FindLimitForNode(node))
                {
                    bool h = false;
                    localNew = ClampJointRotation(bindPose[static_cast<size_t>(node)].R, localNew, *lim, &h);
                    hitLim = hitLim || h;
                }
                inoutPose.bones[node].R = localNew;
            }
        }

        if (w < 0.999f)
        {
            for (size_t i = 0; i < chain.nodeIndices.size(); ++i)
            {
                const int32_t ni = chain.nodeIndices[i];
                inoutPose.bones[ni].R = glm::normalize(glm::slerp(origRots[i], inoutPose.bones[ni].R, w));
            }
        }

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        tel.active = true;
        tel.iterations = itersUsed;
        tel.positionErrorMm = glm::length(glm::vec3(globals[static_cast<size_t>(endNode)][3]) - targetModel) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveFABRIK(const Model& model,
                                  const IKRigAsset& rig,
                                  const IKChainDesc& chain,
                                  const IKTarget& target,
                                  const glm::mat4& instanceWorldInv,
                                  Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::FABRIK;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        const size_t m = chain.nodeIndices.size();
        if (!chain.enabled || !target.active || w <= 1e-4f || m < 2 || inoutPose.bones == nullptr)
        {
            return tel;
        }

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        for (int32_t ni : chain.nodeIndices)
        {
            if (ni < 0 || static_cast<uint32_t>(ni) >= n) return tel;
        }

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        std::vector<glm::vec3> pts(m);
        std::vector<float> segLen(m - 1);
        float totalLen = 0.0f;
        for (size_t i = 0; i < m; ++i)
        {
            pts[i] = glm::vec3(globals[static_cast<size_t>(chain.nodeIndices[i])][3]);
            if (i > 0)
            {
                segLen[i - 1] = glm::length(pts[i] - pts[i - 1]);
                totalLen += segLen[i - 1];
            }
        }
        if (totalLen < 1e-4f) return tel;

        const glm::vec3 origin = pts[0];
        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        const int maxIters = std::clamp(chain.maxIterations, 1, 64);
        const float tol = std::max(1e-4f, chain.tolerance);
        int itersUsed = 0;

        if (glm::length(targetModel - origin) >= totalLen * 0.999f)
        {
            const glm::vec3 dir = glm::normalize(targetModel - origin);
            for (size_t i = 1; i < m; ++i)
            {
                pts[i] = pts[i - 1] + dir * segLen[i - 1];
            }
            itersUsed = 1;
        }
        else
        {
            // Small pole bias on the first pass so straight chains bend toward pole
            if (m == 3)
            {
                const glm::vec3 poleDir = target.hasPole
                                                  ? (glm::vec3(instanceWorldInv * glm::vec4(target.polePosition, 1.0f)) - origin)
                                                  : chain.defaultPoleLocal;
                if (glm::length(poleDir) > 1e-4f)
                {
                    pts[1] += glm::normalize(poleDir) * 0.02f;
                }
            }
            for (int iter = 0; iter < maxIters; ++iter)
            {
                itersUsed = iter + 1;
                if (glm::length(pts[m - 1] - targetModel) <= tol) break;

                // Backward reaching
                pts[m - 1] = targetModel;
                for (int i = static_cast<int>(m) - 2; i >= 0; --i)
                {
                    const glm::vec3 d = pts[static_cast<size_t>(i)] - pts[static_cast<size_t>(i + 1)];
                    const float len = glm::length(d);
                    pts[static_cast<size_t>(i)] =
                            pts[static_cast<size_t>(i + 1)] + (len > 1e-6f ? (d / len) : glm::vec3(0, 1, 0)) * segLen[static_cast<size_t>(i)];
                }

                // Forward reaching (pin root)
                pts[0] = origin;
                for (size_t i = 1; i < m; ++i)
                {
                    const glm::vec3 d = pts[i] - pts[i - 1];
                    const float len = glm::length(d);
                    pts[i] = pts[i - 1] + (len > 1e-6f ? (d / len) : glm::vec3(0, 1, 0)) * segLen[i - 1];
                }
            }
        }

        // Convert solved joint positions back into local rotations with joint limit projection
        bool hitLim = false;
        for (size_t i = 0; i + 1 < m; ++i)
        {
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const int32_t curNode = chain.nodeIndices[i];
            const int32_t nextNode = chain.nodeIndices[i + 1];
            const glm::vec3 pCur = glm::vec3(globals[static_cast<size_t>(curNode)][3]);
            const glm::vec3 pNext = glm::vec3(globals[static_cast<size_t>(nextNode)][3]);
            const glm::vec3 vOld = pNext - pCur;
            const glm::vec3 vNew = pts[i + 1] - pts[i];
            if (glm::length(vOld) < 1e-5f || glm::length(vNew) < 1e-5f) continue;

            const glm::quat dq = RotationBetweenVectors(vOld, vNew);
            const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(curNode)]);
            const int32_t p = parents[static_cast<size_t>(curNode)];
            const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                              ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                              : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dq * qGlob));
            if (const IKJointLimit* lim = rig.FindLimitForNode(curNode))
            {
                bool h = false;
                localNew = ClampJointRotation(bindPose[static_cast<size_t>(curNode)].R, localNew, *lim, &h);
                hitLim = hitLim || h;
            }
            inoutPose.bones[curNode].R = glm::normalize(glm::slerp(inoutPose.bones[curNode].R, localNew, w));
        }

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        tel.active = true;
        tel.iterations = itersUsed;
        tel.positionErrorMm = glm::length(glm::vec3(globals[static_cast<size_t>(chain.nodeIndices.back())][3]) - targetModel) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    namespace
    {
        // Solves symmetric positive-definite linear system A * x = b (dim n x n, row-major flat array) via Cholesky.
        bool SolveCholeskySPD(const std::vector<float>& A, const std::vector<float>& b, std::vector<float>& x, int n)
        {
            if (n <= 0) return false;
            std::vector<float> L(static_cast<size_t>(n * n), 0.0f);
            for (int i = 0; i < n; ++i)
            {
                for (int j = 0; j <= i; ++j)
                {
                    double sum = static_cast<double>(A[static_cast<size_t>(i * n + j)]);
                    for (int k = 0; k < j; ++k)
                    {
                        sum -= static_cast<double>(L[static_cast<size_t>(i * n + k)]) *
                               static_cast<double>(L[static_cast<size_t>(j * n + k)]);
                    }
                    if (i == j)
                    {
                        if (sum <= 1e-12) return false;
                        L[static_cast<size_t>(i * n + j)] = static_cast<float>(std::sqrt(sum));
                    }
                    else
                    {
                        L[static_cast<size_t>(i * n + j)] = static_cast<float>(sum / static_cast<double>(L[static_cast<size_t>(j * n + j)]));
                    }
                }
            }
            std::vector<float> z(static_cast<size_t>(n), 0.0f);
            for (int i = 0; i < n; ++i)
            {
                double sum = static_cast<double>(b[static_cast<size_t>(i)]);
                for (int k = 0; k < i; ++k)
                {
                    sum -= static_cast<double>(L[static_cast<size_t>(i * n + k)]) * static_cast<double>(z[static_cast<size_t>(k)]);
                }
                z[static_cast<size_t>(i)] = static_cast<float>(sum / static_cast<double>(L[static_cast<size_t>(i * n + i)]));
            }
            x.assign(static_cast<size_t>(n), 0.0f);
            for (int i = n - 1; i >= 0; --i)
            {
                double sum = static_cast<double>(z[static_cast<size_t>(i)]);
                for (int k = i + 1; k < n; ++k)
                {
                    sum -= static_cast<double>(L[static_cast<size_t>(k * n + i)]) * static_cast<double>(x[static_cast<size_t>(k)]);
                }
                x[static_cast<size_t>(i)] = static_cast<float>(sum / static_cast<double>(L[static_cast<size_t>(i * n + i)]));
            }
            return true;
        }

        glm::vec3 QuatToAxisAngleVec(const glm::quat& qIn)
        {
            glm::quat q = glm::normalize(qIn);
            if (q.w < 0.0f) q = -q;
            const float sinHalf = std::sqrt(std::max(0.0f, 1.0f - q.w * q.w));
            if (sinHalf < 1e-5f) return glm::vec3(0.0f);
            const float ang = 2.0f * std::atan2(sinHalf, q.w);
            return (glm::vec3(q.x, q.y, q.z) / sinHalf) * ang;
        }

        glm::vec3 EvalHermite(const glm::vec3& p0, const glm::vec3& t0, const glm::vec3& p1, const glm::vec3& t1, float u)
        {
            const float u2 = u * u;
            const float u3 = u2 * u;
            return (2.0f * u3 - 3.0f * u2 + 1.0f) * p0 +
                   (u3 - 2.0f * u2 + u) * t0 +
                   (-2.0f * u3 + 3.0f * u2) * p1 +
                   (u3 - u2) * t1;
        }

        void ApplyPositionsToChainRotations(const std::vector<int32_t>& parents,
                                            const std::vector<Transform>& bindPose,
                                            const IKRigAsset& rig,
                                            const std::vector<int32_t>& chainNodes,
                                            const std::vector<glm::vec3>& solvedPts,
                                            float weight,
                                            Pose& inoutPose,
                                            bool& hitLim)
        {
            const size_t m = chainNodes.size();
            if (m < 2 || solvedPts.size() < m) return;
            std::vector<glm::mat4> globals;
            for (size_t i = 0; i + 1 < m; ++i)
            {
                ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
                const int32_t curNode = chainNodes[i];
                const int32_t nextNode = chainNodes[i + 1];
                const glm::vec3 pCur = glm::vec3(globals[static_cast<size_t>(curNode)][3]);
                const glm::vec3 pNext = glm::vec3(globals[static_cast<size_t>(nextNode)][3]);
                const glm::vec3 vOld = pNext - pCur;
                const glm::vec3 vNew = solvedPts[i + 1] - solvedPts[i];
                if (glm::length(vOld) < 1e-5f || glm::length(vNew) < 1e-5f) continue;

                const glm::quat dq = RotationBetweenVectors(vOld, vNew);
                const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(curNode)]);
                const int32_t p = parents[static_cast<size_t>(curNode)];
                const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                  ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                  : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dq * qGlob));
                if (const IKJointLimit* lim = rig.FindLimitForNode(curNode))
                {
                    bool h = false;
                    localNew = ClampJointRotation(bindPose[static_cast<size_t>(curNode)].R, localNew, *lim, &h);
                    hitLim = hitLim || h;
                }
                inoutPose.bones[curNode].R = glm::normalize(glm::slerp(inoutPose.bones[curNode].R, localNew, weight));
            }
        }
    } // namespace

    IKSolverTelemetry SolveSplineIK(const Model& model,
                                    const IKRigAsset& rig,
                                    const IKChainDesc& chain,
                                    const IKTarget& target,
                                    const glm::mat4& instanceWorldInv,
                                    Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::Spline;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        const size_t m = chain.nodeIndices.size();
        if (!chain.enabled || !target.active || w <= 1e-4f || m < 2 || inoutPose.bones == nullptr)
        {
            return tel;
        }
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        for (int32_t ni : chain.nodeIndices)
        {
            if (ni < 0 || static_cast<uint32_t>(ni) >= n) return tel;
        }

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        std::vector<glm::vec3> origPts(m);
        std::vector<float> cumLen(m, 0.0f);
        for (size_t i = 0; i < m; ++i)
        {
            origPts[i] = glm::vec3(globals[static_cast<size_t>(chain.nodeIndices[i])][3]);
            if (i > 0)
            {
                cumLen[i] = cumLen[i - 1] + glm::length(origPts[i] - origPts[i - 1]);
            }
        }
        const float totalLen = cumLen.back();
        if (totalLen < 1e-4f) return tel;

        const glm::vec3 p0 = origPts[0];
        const glm::vec3 targetModelRaw = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        glm::vec3 chord = targetModelRaw - p0;
        const float rawDist = glm::length(chord);
        if (rawDist < 1e-5f) return tel;

        std::vector<glm::quat> origRots(m);
        for (size_t i = 0; i < m; ++i)
        {
            origRots[i] = inoutPose.bones[chain.nodeIndices[i]].R;
        }

        const float maxReach = totalLen * (chain.allowStretch ? std::max(1.0f, chain.maxStretchRatio) : 1.0f);
        const float effDist = std::min(rawDist, maxReach);
        const glm::vec3 chordDir = chord / rawDist;
        const glm::vec3 p1 = p0 + chordDir * effDist;

        const float tangentScale = std::clamp(chain.splineTangentScale, 0.05f, 1.5f);
        const glm::vec3 startDirRaw = origPts[1] - origPts[0];
        const glm::vec3 startDir = glm::length(startDirRaw) > 1e-5f ? glm::normalize(startDirRaw) : chordDir;
        const glm::vec3 tStartBase = startDir * (effDist * tangentScale);

        glm::vec3 endDir = chordDir;
        if (target.hasRotation)
        {
            const glm::quat qEndOrig = ExtractGlobalRot(globals[static_cast<size_t>(chain.nodeIndices.back())]);
            const glm::vec3 lastSegRaw = origPts[m - 1] - origPts[m - 2];
            if (glm::length(lastSegRaw) > 1e-5f)
            {
                const glm::vec3 localEndSeg = glm::inverse(qEndOrig) * glm::normalize(lastSegRaw);
                const glm::quat targetRotModel = glm::normalize(ExtractGlobalRot(instanceWorldInv) * target.rotation);
                endDir = glm::normalize(targetRotModel * localEndSeg);
            }
        }
        const glm::vec3 tEndBase = endDir * (effDist * tangentScale);

        // Build 64-sample arc-length table along the cubic Hermite spine curve.
        constexpr int kSamples = 64;
        std::array<glm::vec3, kSamples + 1> curvePts{};
        std::array<float, kSamples + 1> arcLen{};
        auto sampleCurve = [&](const glm::vec3& tS, const glm::vec3& tE) -> float
        {
            curvePts[0] = p0;
            arcLen[0] = 0.0f;
            for (int s = 1; s <= kSamples; ++s)
            {
                const float u = static_cast<float>(s) / static_cast<float>(kSamples);
                curvePts[static_cast<size_t>(s)] = EvalHermite(p0, tS, p1, tE, u);
                arcLen[static_cast<size_t>(s)] =
                        arcLen[static_cast<size_t>(s - 1)] +
                        glm::length(curvePts[static_cast<size_t>(s)] - curvePts[static_cast<size_t>(s - 1)]);
            }
            return std::max(1e-5f, arcLen[kSamples]);
        };

        float curveLen = sampleCurve(tStartBase, tEndBase);

        // When target is closer than rest spine length and length preservation is active,
        // bow the Hermite tangents along a perpendicular arch direction so curveLen == totalLen
        // (avoids stacking joints at p1 and prevents 180-degree fold-back).
        const bool preserveShortTarget = (chain.splinePreserveLength && !chain.allowStretch && curveLen < totalLen - 1e-4f);
        if (preserveShortTarget)
        {
            glm::vec3 archCand = target.hasPole
                                         ? (glm::vec3(instanceWorldInv * glm::vec4(target.polePosition, 1.0f)) - p0)
                                         : chain.defaultPoleLocal;
            glm::vec3 archDir = archCand - chordDir * glm::dot(archCand, chordDir);
            if (glm::length(archDir) < 1e-4f)
            {
                archDir = startDir - chordDir * glm::dot(startDir, chordDir);
            }
            if (glm::length(archDir) < 1e-4f && m >= 3)
            {
                const glm::vec3 midOff = origPts[m / 2] - p0;
                archDir = midOff - chordDir * glm::dot(midOff, chordDir);
            }
            if (glm::length(archDir) < 1e-4f)
            {
                const glm::vec3 orthoRef = (std::fabs(chordDir.z) < 0.9f) ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
                archDir = orthoRef - chordDir * glm::dot(orthoRef, chordDir);
            }
            archDir = glm::normalize(archDir);

            float loA = 0.0f;
            float hiA = 1.0f;
            while (hiA < 8.0f &&
                   sampleCurve(tStartBase + archDir * (hiA * totalLen), tEndBase - archDir * (hiA * totalLen)) < totalLen)
            {
                loA = hiA;
                hiA *= 2.0f;
            }
            for (int it = 0; it < 10; ++it)
            {
                const float midA = 0.5f * (loA + hiA);
                const float lenMid =
                        sampleCurve(tStartBase + archDir * (midA * totalLen), tEndBase - archDir * (midA * totalLen));
                if (lenMid < totalLen) loA = midA;
                else hiA = midA;
            }
            curveLen = sampleCurve(tStartBase + archDir * (hiA * totalLen), tEndBase - archDir * (hiA * totalLen));
        }

        // Place each joint along the curve by rest arc-length (or proportional if stretching).
        std::vector<glm::vec3> pts(m);
        pts[0] = p0;
        for (size_t i = 1; i < m; ++i)
        {
            const float targetS = (chain.splinePreserveLength && !chain.allowStretch)
                                          ? std::min(cumLen[i], curveLen)
                                          : (cumLen[i] / totalLen) * curveLen;
            int lo = 0;
            int hi = kSamples;
            while (lo + 1 < hi)
            {
                const int mid = (lo + hi) / 2;
                if (arcLen[static_cast<size_t>(mid)] <= targetS) lo = mid;
                else hi = mid;
            }
            const float segD = std::max(1e-6f, arcLen[static_cast<size_t>(hi)] - arcLen[static_cast<size_t>(lo)]);
            const float frac = std::clamp((targetS - arcLen[static_cast<size_t>(lo)]) / segD, 0.0f, 1.0f);
            pts[i] = glm::mix(curvePts[static_cast<size_t>(lo)], curvePts[static_cast<size_t>(hi)], frac);
        }

        // Lock exact rest segment lengths via 4 short FABRIK relaxation passes seeded from the arched spline.
        // Preserves smooth arch curvature without folding back or overshooting p1.
        if (chain.splinePreserveLength && !chain.allowStretch)
        {
            for (int pass = 0; pass < 4; ++pass)
            {
                pts[m - 1] = p1;
                for (int i = static_cast<int>(m) - 2; i >= 0; --i)
                {
                    const float segL = cumLen[static_cast<size_t>(i + 1)] - cumLen[static_cast<size_t>(i)];
                    const glm::vec3 d = pts[static_cast<size_t>(i)] - pts[static_cast<size_t>(i + 1)];
                    const float dl = glm::length(d);
                    pts[static_cast<size_t>(i)] =
                            pts[static_cast<size_t>(i + 1)] + (dl > 1e-6f ? (d / dl) : -chordDir) * segL;
                }
                pts[0] = p0;
                for (size_t i = 1; i < m; ++i)
                {
                    const float segL = cumLen[i] - cumLen[i - 1];
                    const glm::vec3 d = pts[i] - pts[i - 1];
                    const float dl = glm::length(d);
                    pts[i] = pts[i - 1] + (dl > 1e-6f ? (d / dl) : chordDir) * segL;
                }
            }
        }

        bool hitLim = false;
        ApplyPositionsToChainRotations(parents, bindPose, rig, chain.nodeIndices, pts, 1.0f, inoutPose, hitLim);

        // Optional axial twist distribution from target orientation across spine joints:
        // Re-solve swing + incremental twist in a single root-to-tip pass so each child joint automatically
        // compensates for parent twist and keeps pts[1..m-1] locked onto the curved spline.
        if (target.hasRotation && std::fabs(chain.splineTwistDistribution) > 1e-4f)
        {
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const int32_t endNode = chain.nodeIndices.back();
            const glm::quat qEndCur = ExtractGlobalRot(globals[static_cast<size_t>(endNode)]);
            const glm::quat targetRotModel = glm::normalize(ExtractGlobalRot(instanceWorldInv) * target.rotation);
            const glm::vec3 spineChord = pts.back() - pts.front();
            const glm::vec3 spineAxis = glm::length(spineChord) > 1e-5f ? glm::normalize(spineChord) : chordDir;
            glm::quat qUnusedSwing, qUnusedTwist;
            float rawTwistRad = 0.0f;
            DecomposeSwingTwist(glm::normalize(targetRotModel * glm::inverse(qEndCur)),
                                spineAxis,
                                qUnusedSwing,
                                qUnusedTwist,
                                rawTwistRad);
            const float totalTwistRad = rawTwistRad * std::clamp(chain.splineTwistDistribution, 0.0f, 1.0f);
            if (std::fabs(totalTwistRad) > 1e-4f)
            {
                for (size_t i = 0; i < m; ++i)
                {
                    inoutPose.bones[chain.nodeIndices[i]].R = origRots[i];
                }
                const float stepTwist = totalTwistRad / static_cast<float>(m - 1);
                for (size_t i = 0; i + 1 < m; ++i)
                {
                    ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
                    const int32_t curNode = chain.nodeIndices[i];
                    const int32_t nextNode = chain.nodeIndices[i + 1];
                    const glm::vec3 pCur = glm::vec3(globals[static_cast<size_t>(curNode)][3]);
                    const glm::vec3 pNext = glm::vec3(globals[static_cast<size_t>(nextNode)][3]);
                    const glm::vec3 vOld = pNext - pCur;
                    const glm::vec3 vNew = pts[i + 1] - pts[i];
                    if (glm::length(vOld) < 1e-5f || glm::length(vNew) < 1e-5f) continue;

                    const glm::quat dqSwing = RotationBetweenVectors(vOld, vNew);
                    const glm::quat dqTwist = glm::angleAxis(stepTwist, glm::normalize(vNew));
                    const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(curNode)]);
                    const int32_t p = parents[static_cast<size_t>(curNode)];
                    const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                      ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                      : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                    glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dqTwist * dqSwing * qGlob));
                    if (const IKJointLimit* lim = rig.FindLimitForNode(curNode))
                    {
                        bool h = false;
                        localNew = ClampJointRotation(bindPose[static_cast<size_t>(curNode)].R, localNew, *lim, &h);
                        hitLim = hitLim || h;
                    }
                    inoutPose.bones[curNode].R = localNew;
                }
            }
        }

        if (w < 0.999f)
        {
            for (size_t i = 0; i < m; ++i)
            {
                const int32_t ni = chain.nodeIndices[i];
                inoutPose.bones[ni].R = glm::normalize(glm::slerp(origRots[i], inoutPose.bones[ni].R, w));
            }
        }

        if (chain.allowStretch && rawDist > totalLen + 1e-5f)
        {
            const float stretchRatio = effDist / totalLen;
            const float blendedStretch = glm::mix(1.0f, stretchRatio, w);
            for (size_t i = 1; i < m; ++i)
            {
                inoutPose.bones[chain.nodeIndices[i]].T *= blendedStretch;
            }
        }

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        tel.active = true;
        tel.iterations = 1;
        tel.positionErrorMm = glm::length(glm::vec3(globals[static_cast<size_t>(chain.nodeIndices.back())][3]) - targetModelRaw) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolvePBIK(const Model& model,
                                const IKRigAsset& rig,
                                const IKChainDesc& chain,
                                const IKTarget& target,
                                const glm::mat4& instanceWorldInv,
                                Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::PBIK;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        const size_t m = chain.nodeIndices.size();
        if (!chain.enabled || !target.active || w <= 1e-4f || m < 2 || inoutPose.bones == nullptr)
        {
            return tel;
        }
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        for (int32_t ni : chain.nodeIndices)
        {
            if (ni < 0 || static_cast<uint32_t>(ni) >= n) return tel;
        }

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        std::vector<glm::vec3> pts(m);
        std::vector<glm::vec3> origPts(m);
        std::vector<float> segLen(m - 1);
        std::vector<float> invMass(m, 1.0f);
        invMass[0] = 0.0f; // root pinned in single-chain PBIK
        for (size_t i = 0; i < m; ++i)
        {
            pts[i] = glm::vec3(globals[static_cast<size_t>(chain.nodeIndices[i])][3]);
            origPts[i] = pts[i];
            if (i > 0)
            {
                segLen[i - 1] = glm::length(pts[i] - pts[i - 1]);
                float stiff = 0.25f;
                if (const IKJointLimit* lim = rig.FindLimitForNode(chain.nodeIndices[i]))
                {
                    stiff = std::clamp(lim->stiffness, 0.0f, 0.92f);
                }
                invMass[i] = std::max(0.08f, 1.0f - 0.85f * stiff);
            }
        }

        const glm::vec3 origin = pts[0];
        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        const int maxIters = std::clamp(chain.maxIterations, 1, 64);
        const float tol = std::max(1e-4f, chain.tolerance);
        int itersUsed = 0;

        glm::vec3 poleDirModel = chain.defaultPoleLocal;
        if (target.hasPole)
        {
            poleDirModel = glm::vec3(instanceWorldInv * glm::vec4(target.polePosition, 1.0f)) - origin;
        }
        const bool hasPoleHint = (m == 3 && glm::length(poleDirModel) > 1e-4f);
        if (hasPoleHint) poleDirModel = glm::normalize(poleDirModel);

        // Break exact straight-limb collinearity once before iterating (preserves clean convergence)
        if (hasPoleHint)
        {
            const float l1 = glm::length(pts[1] - pts[0]);
            const float l2 = glm::length(pts[2] - pts[1]);
            if (l1 > 1e-5f && l2 > 1e-5f)
            {
                const glm::vec3 u1 = (pts[1] - pts[0]) / l1;
                const glm::vec3 u2 = (pts[2] - pts[1]) / l2;
                if (glm::dot(u1, u2) > 0.995f)
                {
                    const glm::vec3 bend = poleDirModel - u1 * glm::dot(poleDirModel, u1);
                    if (glm::length(bend) > 1e-4f)
                    {
                        pts[1] += glm::normalize(bend) * 0.03f;
                    }
                }
            }
        }

        // Gauss-Seidel Position-Based IK iterations with inverse-stiffness mass weighting.
        for (int iter = 0; iter < maxIters; ++iter)
        {
            itersUsed = iter + 1;
            if (glm::length(pts[m - 1] - targetModel) <= tol) break;

            // Gentle pose-prior regularization BEFORE distance projection (skip on last 2 passes for exact convergence)
            if (iter + 2 < maxIters)
            {
                for (size_t i = 1; i + 1 < m; ++i)
                {
                    pts[i] = glm::mix(pts[i], origPts[i], 0.02f);
                }
            }

            // 1) Effector target constraint
            pts[m - 1] = targetModel;

            // 2) Distance constraints (backward then forward pass weighted by invMass)
            for (int i = static_cast<int>(m) - 2; i >= 0; --i)
            {
                const size_t a = static_cast<size_t>(i);
                const size_t b = a + 1;
                const glm::vec3 d = pts[b] - pts[a];
                const float dist = glm::length(d);
                if (dist < 1e-6f) continue;
                const float err = dist - segLen[a];
                const float wSum = invMass[a] + invMass[b];
                if (wSum <= 1e-6f) continue;
                const glm::vec3 corr = (d / dist) * (err / wSum);
                pts[a] += corr * invMass[a];
                pts[b] -= corr * invMass[b];
            }
            pts[0] = origin;
            for (size_t a = 0; a + 1 < m; ++a)
            {
                const size_t b = a + 1;
                const glm::vec3 d = pts[b] - pts[a];
                const float dist = glm::length(d);
                if (dist < 1e-6f) continue;
                const float err = dist - segLen[a];
                const float wSum = invMass[a] + invMass[b];
                if (wSum <= 1e-6f) continue;
                const glm::vec3 corr = (d / dist) * (err / wSum);
                pts[a] += corr * invMass[a];
                pts[b] -= corr * invMass[b];
            }
            pts[0] = origin;
        }

        bool hitLim = false;
        ApplyPositionsToChainRotations(parents, bindPose, rig, chain.nodeIndices, pts, w, inoutPose, hitLim);

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        tel.active = true;
        tel.iterations = itersUsed;
        tel.positionErrorMm = glm::length(glm::vec3(globals[static_cast<size_t>(chain.nodeIndices.back())][3]) - targetModel) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveJacobianDLS(const Model& model,
                                       const IKRigAsset& rig,
                                       const IKChainDesc& chain,
                                       const IKTarget& target,
                                       const glm::mat4& instanceWorldInv,
                                       Pose& inoutPose)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = chain.name;
        tel.solver = IKSolverType::JacobianDLS;

        const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
        const size_t m = chain.nodeIndices.size();
        if (!chain.enabled || !target.active || w <= 1e-4f || m < 2 || inoutPose.bones == nullptr)
        {
            return tel;
        }
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;
        const int32_t endNode = chain.nodeIndices.back();
        if (endNode < 0 || static_cast<uint32_t>(endNode) >= n) return tel;

        std::vector<glm::quat> origLocal(m);
        for (size_t i = 0; i < m; ++i)
        {
            const int32_t ni = chain.nodeIndices[i];
            if (ni < 0 || static_cast<uint32_t>(ni) >= n) return tel;
            origLocal[i] = inoutPose.bones[ni].R;
        }

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        const size_t K = m - 1;
        std::vector<glm::quat> origGlobal(K);
        std::vector<float> invStiff(K, 1.0f);
        for (size_t j = 0; j < K; ++j)
        {
            const int32_t ni = chain.nodeIndices[j];
            origGlobal[j] = ExtractGlobalRot(globals[static_cast<size_t>(ni)]);
            if (const IKJointLimit* lim = rig.FindLimitForNode(ni))
            {
                invStiff[j] = std::max(0.15f, 1.0f - 0.7f * std::clamp(lim->stiffness, 0.0f, 0.95f));
            }
        }

        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));
        const int maxIters = std::clamp(chain.maxIterations, 1, 64);
        const float tol = std::max(1e-4f, chain.tolerance);
        const float lambda = std::max(0.01f, chain.dampingLambda);
        const float lambda2 = lambda * lambda;
        const float stepScale = std::clamp(chain.jacobianStepScale, 0.1f, 1.0f);
        const float nullW = std::clamp(chain.jacobianNullSpaceWeight, 0.0f, 0.5f);

        constexpr glm::vec3 kAxes[3] = {glm::vec3(1, 0, 0), glm::vec3(0, 1, 0), glm::vec3(0, 0, 1)};
        std::vector<glm::vec3> J0(K * 3); // True kinematic Jacobian (unscaled)
        std::vector<glm::vec3> J(K * 3);  // Stiffness-weighted Jacobian J = J0 * W
        std::vector<float> priorTheta(K * 3, 0.0f);

        // Break exact straight-limb collinearity singularity toward +pole so the Jacobian starts full-rank
        // and respects hinge limits (e.g. knee [0, 145] deg).
        BreakCollinearLimbSingularity(parents, bindPose, rig, chain, target, instanceWorldInv, inoutPose, globals);

        bool hitLim = false;
        int itersUsed = 0;
        for (int iter = 0; iter < maxIters; ++iter)
        {
            itersUsed = iter + 1;
            ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            const glm::vec3 pEnd = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
            glm::vec3 err = targetModel - pEnd;
            const float errLen = glm::length(err);
            if (errLen <= tol) break;
            if (errLen > 0.25f) err *= (0.25f / errLen);

            // Build 3 x (3K) weighted Jacobian J = J0 * W and A = J * J^T + lambda^2 * I = J0 * W^2 * J0^T + lambda^2 * I
            glm::mat3 A(lambda2);
            for (size_t j = 0; j < K; ++j)
            {
                const int32_t ni = chain.nodeIndices[j];
                const glm::vec3 r = pEnd - glm::vec3(globals[static_cast<size_t>(ni)][3]);
                const float s = invStiff[j];
                for (int c = 0; c < 3; ++c)
                {
                    const glm::vec3 col0 = glm::cross(kAxes[c], r);
                    const glm::vec3 col = col0 * s;
                    J0[j * 3 + static_cast<size_t>(c)] = col0;
                    J[j * 3 + static_cast<size_t>(c)] = col;
                    A += glm::outerProduct(col, col);
                }
            }

            const glm::mat3 Ainv = glm::inverse(A);
            const glm::vec3 yTask = Ainv * err;

            // Exact weighted null-space posture prior: dTheta_null = (I - W * J^T * A_null^-1 * J0) * theta_prior
            // Uses tight regularization nullEps <= 0.015 so task damping lambda does not leak posture pull into task space.
            glm::vec3 yPrior(0.0f);
            if (nullW > 1e-4f)
            {
                glm::vec3 jPrior(0.0f);
                for (size_t j = 0; j < K; ++j)
                {
                    const glm::quat qCur = ExtractGlobalRot(globals[static_cast<size_t>(chain.nodeIndices[j])]);
                    const glm::vec3 aa = QuatToAxisAngleVec(origGlobal[j] * glm::inverse(qCur));
                    priorTheta[j * 3 + 0] = aa.x;
                    priorTheta[j * 3 + 1] = aa.y;
                    priorTheta[j * 3 + 2] = aa.z;
                    jPrior += J0[j * 3 + 0] * aa.x + J0[j * 3 + 1] * aa.y + J0[j * 3 + 2] * aa.z;
                }
                const float nullEps = std::min(lambda, 0.015f);
                const glm::mat3 ANull = A - glm::mat3(lambda2 - nullEps * nullEps);
                yPrior = glm::inverse(ANull) * jPrior;
            }

            for (size_t j = 0; j < K; ++j)
            {
                const int32_t ni = chain.nodeIndices[j];
                const float s = invStiff[j];
                glm::vec3 dTheta(0.0f);
                for (int c = 0; c < 3; ++c)
                {
                    const size_t idx = j * 3 + static_cast<size_t>(c);
                    // Outer weight W: dTheta_task = W * J^T * A^-1 * err = W^2 * J0^T * A^-1 * err
                    const float taskPart = s * glm::dot(J[idx], yTask);
                    const float nullPart = nullW > 1e-4f ? (priorTheta[idx] - s * glm::dot(J[idx], yPrior)) : 0.0f;
                    dTheta[c] = stepScale * (taskPart + nullW * nullPart);
                }
                const float ang = glm::length(dTheta);
                if (ang < 1e-6f || !std::isfinite(ang)) continue;
                const float clampedAng = std::min(ang, 0.35f);
                const glm::quat dq = glm::angleAxis(clampedAng, dTheta / ang);
                const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(ni)]);
                const int32_t p = parents[static_cast<size_t>(ni)];
                const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                  ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                  : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dq * qGlob));
                if (const IKJointLimit* lim = rig.FindLimitForNode(ni))
                {
                    bool h = false;
                    localNew = ClampJointRotation(bindPose[static_cast<size_t>(ni)].R, localNew, *lim, &h);
                    hitLim = hitLim || h;
                }
                inoutPose.bones[ni].R = localNew;
            }
        }

        if (w < 0.999f)
        {
            for (size_t i = 0; i < m; ++i)
            {
                const int32_t ni = chain.nodeIndices[i];
                inoutPose.bones[ni].R = glm::normalize(glm::slerp(origLocal[i], inoutPose.bones[ni].R, w));
            }
        }

        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        tel.active = true;
        tel.iterations = itersUsed;
        tel.positionErrorMm = glm::length(glm::vec3(globals[static_cast<size_t>(endNode)][3]) - targetModel) * 1000.0f;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveFullBodyIK(const Model& model,
                                      const IKRigAsset& rig,
                                      const IKTargetContext& ctx,
                                      Pose& inoutPose,
                                      IKSolverType solverOverride,
                                      float alpha)
    {
        const auto t0 = std::chrono::steady_clock::now();
        IKSolverTelemetry tel;
        tel.chainName = "FullBody";
        const IKSolverType solver = (solverOverride == IKSolverType::PBIK || solverOverride == IKSolverType::JacobianDLS)
                                            ? solverOverride
                                            : (ctx.fullBodySolver == IKSolverType::JacobianDLS ? IKSolverType::JacobianDLS : IKSolverType::PBIK);
        tel.solver = solver;

        const float effAlpha = std::clamp(alpha, 0.0f, 1.0f);
        if (effAlpha <= 1e-4f || inoutPose.bones == nullptr) return tel;

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const uint32_t n = inoutPose.count;

        const int32_t pelvisNode = rig.FindSemanticNode("pelvis");
        if (pelvisNode < 0 || static_cast<uint32_t>(pelvisNode) >= n) return tel;

        // Collect spine nodes (pelvis -> spine_01 -> spine_02 -> spine_03)
        std::vector<int32_t> spineNodes = {pelvisNode};
        for (const char* sem : {"spine_01", "spine_02", "spine_03"})
        {
            const int32_t ni = rig.FindSemanticNode(sem);
            if (ni >= 0 && static_cast<uint32_t>(ni) < n) spineNodes.push_back(ni);
        }
        const int32_t chestNode = spineNodes.back();

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        struct LimbEffector
        {
            const IKChainDesc* chain = nullptr;
            IKTarget target{};
            glm::vec3 targetModel = glm::vec3(0.0f);
            bool isLeg = false;
            int32_t hubNode = -1;
            float weight = 0.0f;
            std::vector<glm::vec3> pts;
            std::vector<float> segLen;
            glm::vec3 hubLocalOffset = glm::vec3(0.0f);
        };

        std::vector<LimbEffector> limbs;
        static const char* kLimbNames[4] = {"LeftLeg", "RightLeg", "LeftArm", "RightArm"};
        for (int li = 0; li < 4; ++li)
        {
            const IKChainDesc* ch = rig.FindChain(kLimbNames[li]);
            if (ch == nullptr || !ch->enabled || ch->nodeIndices.size() < 3) continue;
            const bool isLeg = (li < 2);
            const IKTarget* t = ctx.FindTarget(ch->targetName);
            if (t == nullptr || !t->active) continue;
            // Gate leg targets on global FootIK settings ONLY for additive ground probes (allows climbing holds
            // in 13_RockFace and manual UI overrides to work even if ground Foot IK is toggled off).
            if (isLeg && t->additiveTerrainDelta && ctx.settings != nullptr && !ctx.settings->enableFootIK) continue;
            float lw = std::clamp(ch->weight * t->weight * effAlpha, 0.0f, 1.0f);
            if (isLeg && t->additiveTerrainDelta && ctx.settings != nullptr)
            {
                lw *= std::clamp(ctx.settings->footWeight, 0.0f, 1.0f);
            }
            if (lw <= 1e-4f) continue;

            LimbEffector e;
            e.chain = ch;
            e.target = (t->space != IKTargetSpace::World) ? ResolveIKTargetToWorld(model, rig, inoutPose, ctx, *t) : *t;
            e.isLeg = isLeg;
            e.hubNode = isLeg ? pelvisNode : chestNode;
            e.weight = lw;

            if (e.target.additiveTerrainDelta)
            {
                const int32_t endNode = ch->nodeIndices.back();
                const glm::vec3 pEndAnim = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
                const float invScale = ctx.instanceScale > 1e-4f ? (1.0f / ctx.instanceScale) : 1.0f;
                const glm::vec3 deltaModelXZ = glm::vec3(ctx.instanceWorldInv * glm::vec4(e.target.terrainOffsetXZ, 0.0f));
                e.targetModel = pEndAnim + glm::vec3(deltaModelXZ.x, e.target.terrainDeltaY * invScale, deltaModelXZ.z);
                // Smoothly fade ground-normal alignment as the foot lifts in mid-stride (Decision 2A).
                const float liftThresh = std::max(0.01f, ctx.settings != nullptr ? ctx.settings->footLiftThreshold : 0.14f);
                const float footLift = std::max(0.0f, pEndAnim.y - rig.Metrics().footHeightOffset);
                const float liftLo = 0.25f * liftThresh;
                const float tLift = std::clamp((footLift - liftLo) / std::max(1e-4f, liftThresh - liftLo), 0.0f, 1.0f);
                const float normalFade = 1.0f - tLift * tLift * (3.0f - 2.0f * tLift);
                e.target.groundNormalWeight *= normalFade;
                if (e.target.groundNormalWeight <= 1e-4f)
                {
                    e.target.hasGroundNormal = false;
                }
            }
            else
            {
                e.targetModel = glm::vec3(ctx.instanceWorldInv * glm::vec4(e.target.position, 1.0f));
            }
            limbs.push_back(std::move(e));
        }

        float maxLegWeight = 0.0f;
        for (const LimbEffector& L : limbs)
        {
            if (L.isLeg)
            {
                maxLegWeight = std::max(maxLegWeight, L.weight);
            }
        }
        const float pelvisDy = ctx.pelvisOffsetApplied
                                       ? 0.0f
                                       : (ctx.forcePelvisDrop ? ctx.pelvisOffsetY
                                                              : (ctx.pelvisOffsetY * ctx.pelvisOffsetWeight * maxLegWeight));

        if (limbs.empty())
        {
            if (ctx.forcePelvisDrop && !ctx.pelvisOffsetApplied && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
            {
                const int32_t pIdx = parents[static_cast<size_t>(pelvisNode)];
                const glm::mat4 parentMat =
                        (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                const glm::vec3 localDelta =
                        glm::vec3(glm::inverse(parentMat) * glm::vec4(0.0f, ctx.pelvisOffsetY * effAlpha, 0.0f, 0.0f));
                inoutPose.bones[pelvisNode].T += localDelta;
                tel.active = true;
                tel.solveTimeUs = MicrosSince(t0);
            }
            return tel;
        }

        // Apply clavicle follow for active arm reach targets (parity with single-chain IKChainNode)
        if (ctx.clavicleFollowWeight > 1e-4f)
        {
            bool clavicleChanged = false;
            for (const LimbEffector& L : limbs)
            {
                if (!L.isLeg)
                {
                    IKTarget armTarget = L.target;
                    armTarget.weight = L.weight;
                    ApplyClavicleFollow(model,
                                        rig,
                                        L.chain->name == "RightArm",
                                        armTarget,
                                        ctx.instanceWorldInv,
                                        ctx.clavicleFollowWeight,
                                        22.0f,
                                        inoutPose);
                    clavicleChanged = true;
                }
            }
            if (clavicleChanged)
            {
                ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
            }
        }

        float maxLimbWeight = 0.0f;
        for (LimbEffector& e : limbs)
        {
            maxLimbWeight = std::max(maxLimbWeight, e.weight);
            e.pts.resize(e.chain->nodeIndices.size());
            e.segLen.resize(e.chain->nodeIndices.size() - 1);
            for (size_t i = 0; i < e.chain->nodeIndices.size(); ++i)
            {
                e.pts[i] = glm::vec3(globals[static_cast<size_t>(e.chain->nodeIndices[i])][3]);
                if (i > 0) e.segLen[i - 1] = glm::length(e.pts[i] - e.pts[i - 1]);
            }
            e.hubLocalOffset = e.pts[0] - glm::vec3(globals[static_cast<size_t>(e.hubNode)][3]);
        }

        // Snapshot pose (post-clavicle, pre-full-body) for blending & null-space prior
        std::vector<Transform> origBones(n);
        for (uint32_t i = 0; i < n; ++i) origBones[i] = inoutPose.bones[i];

        const int maxIters = std::clamp(ctx.fullBodyMaxIterations, 2, 32);
        const float pelvisStiff = std::clamp(ctx.fullBodyPelvisStiffness, 0.05f, 0.98f);
        const float comPull = std::clamp(ctx.fullBodyComPullWeight, 0.0f, 1.0f);
        const glm::vec3 origPelvisPos = glm::vec3(globals[static_cast<size_t>(pelvisNode)][3]);
        const glm::vec3 desiredPelvisPos = origPelvisPos + glm::vec3(0.0f, pelvisDy, 0.0f) + ctx.comDesiredOffsetModel;
        const float maxFootPitchRad = ctx.settings != nullptr ? glm::radians(ctx.settings->maxFootPitchDeg) : 0.61f;
        const float maxFootRollRad = ctx.settings != nullptr ? glm::radians(ctx.settings->maxFootRollDeg) : 0.349f;

        bool hitLim = false;
        int itersUsed = 0;

        if (solver == IKSolverType::PBIK)
        {
            // ---- Multi-Effector Position-Based Full-Body IK (pelvis + spine + 4 limbs consensus) ----
            const size_t sm = spineNodes.size();
            std::vector<glm::vec3> spinePts(sm);
            std::vector<float> spineSegLen(sm > 1 ? sm - 1 : 0);
            for (size_t i = 0; i < sm; ++i)
            {
                spinePts[i] = glm::vec3(globals[static_cast<size_t>(spineNodes[i])][3]);
                if (i > 0) spineSegLen[i - 1] = glm::length(spinePts[i] - spinePts[i - 1]);
            }
            const glm::vec3 origChestRel = spinePts.back() - spinePts.front();
            const glm::vec3 lockedPelvisPos = origPelvisPos + glm::vec3(0.0f, ctx.forcePelvisDrop ? pelvisDy : 0.0f, 0.0f);

            for (int iter = 0; iter < maxIters; ++iter)
            {
                itersUsed = iter + 1;
                float maxErr = 0.0f;
                for (const LimbEffector& L : limbs)
                {
                    maxErr = std::max(maxErr, glm::length(L.pts.back() - L.targetModel));
                }
                if (iter > 0 && maxErr <= 0.002f) break;

                // 1) Backward reach each active limb from its world target to get desired hub pull
                glm::vec3 pelvisSum = desiredPelvisPos * (ctx.fullBodyLockRoot ? 1e6f : (pelvisStiff * 2.5f + comPull * 2.0f));
                float pelvisWSum = ctx.fullBodyLockRoot ? 1e6f : (pelvisStiff * 2.5f + comPull * 2.0f);
                glm::vec3 chestSum = (spinePts.front() + origChestRel) * (pelvisStiff * 1.5f);
                float chestWSum = pelvisStiff * 1.5f;

                for (LimbEffector& L : limbs)
                {
                    const size_t lm = L.pts.size();
                    L.pts[lm - 1] = glm::mix(L.pts[lm - 1], L.targetModel, L.weight);
                    for (int i = static_cast<int>(lm) - 2; i >= 0; --i)
                    {
                        const glm::vec3 d = L.pts[static_cast<size_t>(i)] - L.pts[static_cast<size_t>(i + 1)];
                        const float len = glm::length(d);
                        L.pts[static_cast<size_t>(i)] =
                                L.pts[static_cast<size_t>(i + 1)] +
                                (len > 1e-6f ? (d / len) : glm::vec3(0, 1, 0)) * L.segLen[static_cast<size_t>(i)];
                    }
                    const glm::vec3 desiredHub = L.pts[0] - L.hubLocalOffset;
                    if (L.isLeg)
                    {
                        pelvisSum += desiredHub * L.weight;
                        pelvisWSum += L.weight;
                    }
                    else
                    {
                        chestSum += desiredHub * L.weight;
                        chestWSum += L.weight;
                    }
                }

                // 2) Consensus hub updates for pelvis & chest + spine segment constraints
                spinePts[0] = ctx.fullBodyLockRoot ? lockedPelvisPos : (pelvisSum / std::max(1e-5f, pelvisWSum));
                if (sm > 1)
                {
                    spinePts[sm - 1] = chestSum / std::max(1e-5f, chestWSum);
                    // Backward spine pass
                    for (int i = static_cast<int>(sm) - 2; i >= 0; --i)
                    {
                        const glm::vec3 d = spinePts[static_cast<size_t>(i)] - spinePts[static_cast<size_t>(i + 1)];
                        const float len = glm::length(d);
                        const glm::vec3 pull = spinePts[static_cast<size_t>(i + 1)] +
                                               (len > 1e-6f ? (d / len) : glm::vec3(0, -1, 0)) * spineSegLen[static_cast<size_t>(i)];
                        if (i == 0 && !ctx.fullBodyLockRoot)
                        {
                            spinePts[0] = glm::mix(spinePts[0], pull, 0.35f);
                        }
                        else if (i > 0)
                        {
                            spinePts[static_cast<size_t>(i)] = pull;
                        }
                    }
                    // Forward spine pass from pelvis
                    for (size_t i = 1; i < sm; ++i)
                    {
                        const glm::vec3 d = spinePts[i] - spinePts[i - 1];
                        const float len = glm::length(d);
                        spinePts[i] = spinePts[i - 1] + (len > 1e-6f ? (d / len) : glm::vec3(0, 1, 0)) * spineSegLen[i - 1];
                    }
                }

                // 3) Forward reach each active limb from its updated hub (with pole bias on 3-bone limbs)
                for (LimbEffector& L : limbs)
                {
                    const glm::vec3 hubPos = L.isLeg ? spinePts.front() : spinePts.back();
                    L.pts[0] = hubPos + L.hubLocalOffset;
                    const size_t lm = L.pts.size();
                    if (lm == 3)
                    {
                        const glm::vec3 poleDir = L.target.hasPole
                                                          ? (glm::vec3(ctx.instanceWorldInv * glm::vec4(L.target.polePosition, 1.0f)) - L.pts[0])
                                                          : L.chain->defaultPoleLocal;
                        if (glm::length(poleDir) > 1e-4f)
                        {
                            L.pts[1] += glm::normalize(poleDir) * 0.015f;
                        }
                    }
                    for (size_t i = 1; i < lm; ++i)
                    {
                        const glm::vec3 d = L.pts[i] - L.pts[i - 1];
                        const float len = glm::length(d);
                        L.pts[i] = L.pts[i - 1] + (len > 1e-6f ? (d / len) : glm::vec3(0, -1, 0)) * L.segLen[i - 1];
                    }
                }
            }

            // Apply pelvis translation delta in pelvis parent local space
            if (!ctx.fullBodyLockRoot || ctx.forcePelvisDrop)
            {
                const float pelvisBlend = ctx.forcePelvisDrop ? effAlpha : maxLimbWeight;
                const glm::vec3 pelvisDeltaModel = (spinePts[0] - origPelvisPos) * pelvisBlend;
                const int32_t pIdx = parents[static_cast<size_t>(pelvisNode)];
                const glm::mat4 parentMat =
                        (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                const glm::vec3 localDelta = glm::vec3(glm::inverse(parentMat) * glm::vec4(pelvisDeltaModel, 0.0f));
                inoutPose.bones[pelvisNode].T += localDelta;
            }

            // Apply spine rotations then solve each active limb from the updated pelvis/chest
            if (sm > 1)
            {
                ApplyPositionsToChainRotations(parents, bindPose, rig, spineNodes, spinePts, maxLimbWeight, inoutPose, hitLim);
            }
            for (const LimbEffector& L : limbs)
            {
                const bool alignGround = L.isLeg && L.target.hasGroundNormal;
                IKTarget tWorld = L.target;
                tWorld.additiveTerrainDelta = false;
                tWorld.position = glm::vec3(ctx.instanceWorld * glm::vec4(L.targetModel, 1.0f));
                tWorld.weight = L.weight;
                IKChainDesc chCopy = *L.chain;
                chCopy.weight = 1.0f;
                const IKSolverTelemetry ltel = SolveTwoBoneIK(
                        model, rig, chCopy, tWorld, ctx.instanceWorldInv, inoutPose, alignGround, maxFootPitchRad, maxFootRollRad);
                hitLim = hitLim || ltel.hitLimit;
            }
        }
        else
        {
            // ---- Multi-Effector Coupled Cholesky Jacobian DLS (3K x 3K SPD, K <= 4 -> max 12x12) ----
            const int K = static_cast<int>(limbs.size());
            const int M = 3 * K;

            // Break collinear limb singularities toward +pole before building coupled Jacobian
            for (const LimbEffector& L : limbs)
            {
                BreakCollinearLimbSingularity(parents, bindPose, rig, *L.chain, L.target, ctx.instanceWorldInv, inoutPose, globals);
            }

            // Build unique ordered DOF joints: spine joints + all non-end limb joints
            std::vector<int32_t> dofNodes;
            std::vector<uint8_t> inDof(n, 0);
            auto addNode = [&](int32_t ni)
            {
                if (ni >= 0 && static_cast<uint32_t>(ni) < n && !inDof[static_cast<size_t>(ni)])
                {
                    inDof[static_cast<size_t>(ni)] = 1;
                    dofNodes.push_back(ni);
                }
            };
            for (int32_t sn : spineNodes) addNode(sn);
            for (const LimbEffector& L : limbs)
            {
                for (size_t i = 0; i + 1 < L.chain->nodeIndices.size(); ++i) addNode(L.chain->nodeIndices[i]);
            }

            // Precompute ancestor mask: affects[dofIdx * K + effIdx]
            const int numRotJoints = static_cast<int>(dofNodes.size());
            std::vector<uint8_t> affects(static_cast<size_t>(numRotJoints * K), 0);
            for (int j = 0; j < numRotJoints; ++j)
            {
                const int32_t dn = dofNodes[static_cast<size_t>(j)];
                for (int e = 0; e < K; ++e)
                {
                    int32_t walk = limbs[static_cast<size_t>(e)].chain->nodeIndices.back();
                    while (walk >= 0 && static_cast<uint32_t>(walk) < n)
                    {
                        if (walk == dn)
                        {
                            affects[static_cast<size_t>(j * K + e)] = 1;
                            break;
                        }
                        walk = parents[static_cast<size_t>(walk)];
                    }
                }
            }

            std::vector<glm::quat> origGlobal(static_cast<size_t>(numRotJoints));
            std::vector<float> invStiff(static_cast<size_t>(numRotJoints), 1.0f);
            for (int j = 0; j < numRotJoints; ++j)
            {
                const int32_t ni = dofNodes[static_cast<size_t>(j)];
                origGlobal[static_cast<size_t>(j)] = ExtractGlobalRot(globals[static_cast<size_t>(ni)]);
                if (const IKJointLimit* lim = rig.FindLimitForNode(ni))
                {
                    invStiff[static_cast<size_t>(j)] = std::max(0.15f, 1.0f - 0.7f * std::clamp(lim->stiffness, 0.0f, 0.95f));
                }
            }

            const bool freePelvisT = !ctx.fullBodyLockRoot;
            const int D = (freePelvisT ? 3 : 0) + numRotJoints * 3;
            const float lambda = std::max(0.02f, ctx.fullBodyDampingLambda);
            const float lambda2 = lambda * lambda;
            const float nullW = std::clamp(ctx.fullBodyNullSpaceWeight, 0.0f, 0.5f);
            const float pelvisTScale = std::max(0.1f, 1.0f - pelvisStiff);
            constexpr glm::vec3 kAxes[3] = {glm::vec3(1, 0, 0), glm::vec3(0, 1, 0), glm::vec3(0, 0, 1)};

            std::vector<float> colScale(static_cast<size_t>(D), 1.0f);
            const int colOff = freePelvisT ? 3 : 0;
            if (freePelvisT)
            {
                colScale[0] = pelvisTScale;
                colScale[1] = pelvisTScale;
                colScale[2] = pelvisTScale;
            }
            for (int j = 0; j < numRotJoints; ++j)
            {
                const float s = invStiff[static_cast<size_t>(j)];
                colScale[static_cast<size_t>(colOff + j * 3 + 0)] = s;
                colScale[static_cast<size_t>(colOff + j * 3 + 1)] = s;
                colScale[static_cast<size_t>(colOff + j * 3 + 2)] = s;
            }

            // If root is locked but forcePelvisDrop is active (e.g. FullBodyIK_Seat), seed forced pelvis drop first.
            if (!freePelvisT && ctx.forcePelvisDrop && std::fabs(pelvisDy) > 1e-5f)
            {
                const int32_t pIdx = parents[static_cast<size_t>(pelvisNode)];
                const glm::mat4 parentMat =
                        (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                inoutPose.bones[pelvisNode].T += glm::vec3(glm::inverse(parentMat) * glm::vec4(0.0f, pelvisDy, 0.0f, 0.0f));
            }

            std::vector<float> J(static_cast<size_t>(M * D), 0.0f);
            std::vector<float> errVec(static_cast<size_t>(M), 0.0f);
            std::vector<float> A(static_cast<size_t>(M * M), 0.0f);
            std::vector<float> yTask(static_cast<size_t>(M), 0.0f);
            std::vector<float> yPrior(static_cast<size_t>(M), 0.0f);
            std::vector<float> priorTheta(static_cast<size_t>(D), 0.0f);
            std::vector<float> scaledPrior(static_cast<size_t>(D), 0.0f);
            std::vector<float> jPrior(static_cast<size_t>(M), 0.0f);

            for (int iter = 0; iter < maxIters; ++iter)
            {
                itersUsed = iter + 1;
                ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

                // Solve toward full target positions; per-limb L.weight blending is applied cleanly post-solve.
                float maxErr = 0.0f;
                for (int e = 0; e < K; ++e)
                {
                    const int32_t endNode = limbs[static_cast<size_t>(e)].chain->nodeIndices.back();
                    glm::vec3 er = limbs[static_cast<size_t>(e)].targetModel - glm::vec3(globals[static_cast<size_t>(endNode)][3]);
                    const float el = glm::length(er);
                    maxErr = std::max(maxErr, el);
                    if (el > 0.25f) er *= (0.25f / el);
                    errVec[static_cast<size_t>(e * 3 + 0)] = er.x;
                    errVec[static_cast<size_t>(e * 3 + 1)] = er.y;
                    errVec[static_cast<size_t>(e * 3 + 2)] = er.z;
                }
                if (maxErr <= 0.002f) break;

                std::fill(J.begin(), J.end(), 0.0f);
                // Pelvis translation DOFs (columns 0..2) affect every effector
                if (freePelvisT)
                {
                    for (int e = 0; e < K; ++e)
                    {
                        J[static_cast<size_t>((e * 3 + 0) * D + 0)] = pelvisTScale;
                        J[static_cast<size_t>((e * 3 + 1) * D + 1)] = pelvisTScale;
                        J[static_cast<size_t>((e * 3 + 2) * D + 2)] = pelvisTScale;
                    }
                }
                // Rotational DOFs: J = J0 * W
                for (int j = 0; j < numRotJoints; ++j)
                {
                    const int32_t ni = dofNodes[static_cast<size_t>(j)];
                    const glm::vec3 pJoint = glm::vec3(globals[static_cast<size_t>(ni)][3]);
                    const float s = invStiff[static_cast<size_t>(j)];
                    for (int e = 0; e < K; ++e)
                    {
                        if (!affects[static_cast<size_t>(j * K + e)]) continue;
                        const int32_t endNode = limbs[static_cast<size_t>(e)].chain->nodeIndices.back();
                        const glm::vec3 r = glm::vec3(globals[static_cast<size_t>(endNode)][3]) - pJoint;
                        for (int c = 0; c < 3; ++c)
                        {
                            const glm::vec3 col = glm::cross(kAxes[c], r) * s;
                            const int colIdx = colOff + j * 3 + c;
                            J[static_cast<size_t>((e * 3 + 0) * D + colIdx)] = col.x;
                            J[static_cast<size_t>((e * 3 + 1) * D + colIdx)] = col.y;
                            J[static_cast<size_t>((e * 3 + 2) * D + colIdx)] = col.z;
                        }
                    }
                }

                // A = J * J^T + lambda^2 * I = J0 * W^2 * J0^T + lambda^2 * I
                std::fill(A.begin(), A.end(), 0.0f);
                for (int r = 0; r < M; ++r)
                {
                    for (int c = 0; c <= r; ++c)
                    {
                        float sum = (r == c) ? lambda2 : 0.0f;
                        const size_t rOff = static_cast<size_t>(r * D);
                        const size_t cOff = static_cast<size_t>(c * D);
                        for (int d = 0; d < D; ++d)
                        {
                            sum += J[rOff + static_cast<size_t>(d)] * J[cOff + static_cast<size_t>(d)];
                        }
                        A[static_cast<size_t>(r * M + c)] = sum;
                        A[static_cast<size_t>(c * M + r)] = sum;
                    }
                }

                if (!SolveCholeskySPD(A, errVec, yTask, M)) break;

                // Exact weighted null-space posture + CoM prior: jPrior = J0 * priorTheta = J * (W^-1 * priorTheta)
                if (nullW > 1e-4f)
                {
                    std::fill(priorTheta.begin(), priorTheta.end(), 0.0f);
                    if (freePelvisT)
                    {
                        const glm::vec3 curPelvis = glm::vec3(globals[static_cast<size_t>(pelvisNode)][3]);
                        const glm::vec3 dp = (desiredPelvisPos - curPelvis) * (1.0f + comPull);
                        priorTheta[0] = dp.x;
                        priorTheta[1] = dp.y;
                        priorTheta[2] = dp.z;
                    }
                    for (int j = 0; j < numRotJoints; ++j)
                    {
                        const glm::quat qCur = ExtractGlobalRot(globals[static_cast<size_t>(dofNodes[static_cast<size_t>(j)])]);
                        const glm::vec3 aa = QuatToAxisAngleVec(origGlobal[static_cast<size_t>(j)] * glm::inverse(qCur));
                        priorTheta[static_cast<size_t>(colOff + j * 3 + 0)] = aa.x;
                        priorTheta[static_cast<size_t>(colOff + j * 3 + 1)] = aa.y;
                        priorTheta[static_cast<size_t>(colOff + j * 3 + 2)] = aa.z;
                    }
                    for (int d = 0; d < D; ++d)
                    {
                        scaledPrior[static_cast<size_t>(d)] = priorTheta[static_cast<size_t>(d)] / colScale[static_cast<size_t>(d)];
                    }
                    for (int r = 0; r < M; ++r)
                    {
                        float sum = 0.0f;
                        const size_t rOff = static_cast<size_t>(r * D);
                        for (int d = 0; d < D; ++d)
                        {
                            sum += J[rOff + static_cast<size_t>(d)] * scaledPrior[static_cast<size_t>(d)];
                        }
                        jPrior[static_cast<size_t>(r)] = sum;
                    }
                    const float nullEps = std::min(lambda, 0.02f);
                    const float diagDiff = lambda2 - nullEps * nullEps;
                    std::vector<float> ANull = A;
                    for (int r = 0; r < M; ++r)
                    {
                        ANull[static_cast<size_t>(r * M + r)] -= diagDiff;
                    }
                    if (!SolveCholeskySPD(ANull, jPrior, yPrior, M))
                    {
                        SolveCholeskySPD(A, jPrior, yPrior, M);
                    }
                }

                // Apply pelvis translation step with outer weight W: dq = W * J^T * yTask + nullW * (qPrior - W * J^T * yPrior)
                if (freePelvisT)
                {
                    glm::vec3 dP(0.0f);
                    for (int c = 0; c < 3; ++c)
                    {
                        float taskDot = 0.0f;
                        float priorDot = 0.0f;
                        for (int r = 0; r < M; ++r)
                        {
                            const float jVal = J[static_cast<size_t>(r * D + c)];
                            taskDot += jVal * yTask[static_cast<size_t>(r)];
                            if (nullW > 1e-4f) priorDot += jVal * yPrior[static_cast<size_t>(r)];
                        }
                        const float s = colScale[static_cast<size_t>(c)];
                        const float taskPart = s * taskDot;
                        const float nullPart = nullW > 1e-4f ? (priorTheta[static_cast<size_t>(c)] - s * priorDot) : 0.0f;
                        dP[c] = 0.65f * (taskPart + nullW * nullPart);
                    }
                    const float dpLen = glm::length(dP);
                    if (dpLen > 0.08f) dP *= (0.08f / dpLen);
                    if (dpLen > 1e-6f && std::isfinite(dpLen))
                    {
                        const int32_t pIdx = parents[static_cast<size_t>(pelvisNode)];
                        const glm::mat4 parentMat =
                                (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                        inoutPose.bones[pelvisNode].T += glm::vec3(glm::inverse(parentMat) * glm::vec4(dP, 0.0f));
                    }
                }

                // Apply rotational DOF steps with outer weight W
                for (int j = 0; j < numRotJoints; ++j)
                {
                    const int32_t ni = dofNodes[static_cast<size_t>(j)];
                    const float s = invStiff[static_cast<size_t>(j)];
                    glm::vec3 dTheta(0.0f);
                    for (int c = 0; c < 3; ++c)
                    {
                        const int colIdx = colOff + j * 3 + c;
                        float taskDot = 0.0f;
                        float priorDot = 0.0f;
                        for (int r = 0; r < M; ++r)
                        {
                            const float jVal = J[static_cast<size_t>(r * D + colIdx)];
                            taskDot += jVal * yTask[static_cast<size_t>(r)];
                            if (nullW > 1e-4f) priorDot += jVal * yPrior[static_cast<size_t>(r)];
                        }
                        const float taskPart = s * taskDot;
                        const float nullPart = nullW > 1e-4f ? (priorTheta[static_cast<size_t>(colIdx)] - s * priorDot) : 0.0f;
                        dTheta[c] = 0.65f * (taskPart + nullW * nullPart);
                    }
                    const float ang = glm::length(dTheta);
                    if (ang < 1e-6f || !std::isfinite(ang)) continue;
                    const float clampedAng = std::min(ang, 0.30f);
                    const glm::quat dq = glm::angleAxis(clampedAng, dTheta / ang);
                    const glm::quat qGlob = ExtractGlobalRot(globals[static_cast<size_t>(ni)]);
                    const int32_t p = parents[static_cast<size_t>(ni)];
                    const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                      ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                      : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                    glm::quat localNew = glm::normalize(glm::inverse(qParent) * glm::normalize(dq * qGlob));
                    if (const IKJointLimit* lim = rig.FindLimitForNode(ni))
                    {
                        bool h = false;
                        localNew = ClampJointRotation(bindPose[static_cast<size_t>(ni)].R, localNew, *lim, &h);
                        hitLim = hitLim || h;
                    }
                    inoutPose.bones[ni].R = localNew;
                }
            }

            // Blend per-limb DOFs by each limb's weight L.weight and shared pelvis/spine DOFs by maxLimbWeight.
            std::vector<float> jointBlendW(n, maxLimbWeight);
            for (const LimbEffector& L : limbs)
            {
                for (size_t i = 0; i + 1 < L.chain->nodeIndices.size(); ++i)
                {
                    const int32_t ni = L.chain->nodeIndices[i];
                    if (ni >= 0 && static_cast<uint32_t>(ni) < n)
                    {
                        jointBlendW[static_cast<size_t>(ni)] = L.weight;
                    }
                }
            }
            const float pelvisBlend = ctx.forcePelvisDrop ? effAlpha : maxLimbWeight;
            if (pelvisBlend < 0.999f)
            {
                inoutPose.bones[pelvisNode].T =
                        glm::mix(origBones[static_cast<size_t>(pelvisNode)].T, inoutPose.bones[pelvisNode].T, pelvisBlend);
            }
            for (int32_t ni : dofNodes)
            {
                const float bw = jointBlendW[static_cast<size_t>(ni)];
                if (bw < 0.999f)
                {
                    inoutPose.bones[ni].R = glm::normalize(glm::slerp(origBones[static_cast<size_t>(ni)].R, inoutPose.bones[ni].R, bw));
                }
            }

            // Apply end-effector orientation & ground-normal alignment for parity with PBIK / TwoBone.
            for (const LimbEffector& L : limbs)
            {
                const bool alignGround = L.isLeg && L.target.hasGroundNormal;
                ApplyEndEffectorOrientation(model,
                                            rig,
                                            L.chain->nodeIndices.back(),
                                            L.target,
                                            ctx.instanceWorldInv,
                                            alignGround,
                                            maxFootPitchRad,
                                            maxFootRollRad,
                                            L.weight,
                                            inoutPose,
                                            hitLim);
            }
        }

        // Report worst-case effector position error across all active limbs
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);
        float maxErrMm = 0.0f;
        for (const LimbEffector& L : limbs)
        {
            const int32_t endNode = L.chain->nodeIndices.back();
            const float errMm = glm::length(glm::vec3(globals[static_cast<size_t>(endNode)][3]) - L.targetModel) * 1000.0f;
            maxErrMm = std::max(maxErrMm, errMm);
        }

        tel.active = true;
        tel.iterations = itersUsed;
        tel.positionErrorMm = maxErrMm;
        tel.hitLimit = hitLim;
        tel.solveTimeUs = MicrosSince(t0);
        return tel;
    }

    IKSolverTelemetry SolveChainIK(const Model& model,
                                   const IKRigAsset& rig,
                                   const IKChainDesc& chain,
                                   const IKTarget& target,
                                   const glm::mat4& instanceWorldInv,
                                   Pose& inoutPose,
                                   bool alignGroundNormal,
                                   float maxFootPitchRad,
                                   float maxFootRollRad)
    {
        IKSolverTelemetry tel;
        switch (chain.solver)
        {
            case IKSolverType::TwoBone:
                return SolveTwoBoneIK(
                        model, rig, chain, target, instanceWorldInv, inoutPose, alignGroundNormal, maxFootPitchRad, maxFootRollRad);
            case IKSolverType::Aim:
                return SolveAimIK(model, rig, chain, target, instanceWorldInv, inoutPose);
            case IKSolverType::Spline:
                return SolveSplineIK(model, rig, chain, target, instanceWorldInv, inoutPose);
            case IKSolverType::CCD:
                tel = SolveCCDIK(model, rig, chain, target, instanceWorldInv, inoutPose);
                break;
            case IKSolverType::FABRIK:
                tel = SolveFABRIK(model, rig, chain, target, instanceWorldInv, inoutPose);
                break;
            case IKSolverType::PBIK:
                tel = SolvePBIK(model, rig, chain, target, instanceWorldInv, inoutPose);
                break;
            case IKSolverType::JacobianDLS:
                tel = SolveJacobianDLS(model, rig, chain, target, instanceWorldInv, inoutPose);
                break;
            default:
                return SolveTwoBoneIK(
                        model, rig, chain, target, instanceWorldInv, inoutPose, alignGroundNormal, maxFootPitchRad, maxFootRollRad);
        }
        // Apply end-effector orientation & ground-normal alignment for iterative positional solvers
        // (parity with TwoBone when hot-swapping Foot/Hand chains to CCD/FABRIK/PBIK/JacobianDLS).
        if (tel.active && !chain.nodeIndices.empty() && (target.hasRotation || (alignGroundNormal && target.hasGroundNormal)))
        {
            const float w = std::clamp(chain.weight * target.weight, 0.0f, 1.0f);
            bool orientHit = false;
            ApplyEndEffectorOrientation(model,
                                        rig,
                                        chain.nodeIndices.back(),
                                        target,
                                        instanceWorldInv,
                                        alignGroundNormal,
                                        maxFootPitchRad,
                                        maxFootRollRad,
                                        w,
                                        inoutPose,
                                        orientHit);
            tel.hitLimit = tel.hitLimit || orientHit;
        }
        return tel;
    }
} // namespace RAnimation
