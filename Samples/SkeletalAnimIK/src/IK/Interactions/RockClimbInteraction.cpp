#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>
#include <Collision/CollisionSystem.h>
#include <AnimGraph/AnimGraphInstance.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        // Station 13 (Decisions 1A/2A/3A): Pure sphere-cast rock surface probe on rough 100k-tri photogrammetry
        // outcrops. Never degrades to a noisy 0-radius pinhole ray.
        bool ProbeClimbRockSurface(CollisionSystem& col,
                                   const glm::vec3& origin,
                                   const glm::vec3& castDirUnit,
                                   float backDist,
                                   float fwdDist,
                                   float sphereRadius,
                                   glm::vec3& outPt,
                                   glm::vec3& outNormal,
                                   bool requireSteepNormal = false)
        {
            const glm::vec3 from = origin - castDirUnit * backDist;
            const glm::vec3 to = origin + castDirUnit * fwdDist;
            TerrainRayHit hit;
            bool ok = col.SphereCastTerrain(from, to, sphereRadius, hit, false) && hit.hit;
            if (!ok || hit.fraction <= 1e-4f)
            {
                const glm::vec3 farFrom = origin - castDirUnit * (backDist + 0.55f);
                ok = col.SphereCastTerrain(farFrom, to, sphereRadius, hit, false) &&
                     hit.hit && hit.fraction > 1e-4f;
            }
            if (!ok)
            {
                return false;
            }
            const float nLen = glm::length(hit.normal);
            if (nLen < 1e-4f)
            {
                return false;
            }
            const glm::vec3 n = hit.normal / nLen;
            if (hit.point.y < 0.14f && n.y > 0.80f)
            {
                return false;
            }
            if (glm::dot(n, -castDirUnit) < -0.15f)
            {
                return false;
            }
            if (requireSteepNormal && (std::fabs(n.y) >= 0.78f || glm::dot(n, -castDirUnit) < 0.25f))
            {
                return false;
            }
            outPt = hit.point;
            outNormal = n;
            return true;
        }

        bool SampleClimbMacroRockPatch(CollisionSystem& col,
                                       const glm::vec3& charPos,
                                       const glm::vec3& wallIntoUnit,
                                       const glm::vec3& wallRightUnit,
                                       float scale,
                                       glm::vec3& outCenterPt,
                                       glm::vec3& outMacroNormal,
                                       int& outHitCount)
        {
            const glm::vec3 chest = charPos + glm::vec3(0.0f, 1.12f * scale, 0.0f);
            const glm::vec3 offsets[5] = {
                    glm::vec3(0.0f),
                    -wallRightUnit * (0.24f * scale),
                    +wallRightUnit * (0.24f * scale),
                    glm::vec3(0.0f, +0.28f * scale, 0.0f),
                    glm::vec3(0.0f, -0.28f * scale, 0.0f),
            };
            glm::vec3 ptSum(0.0f);
            glm::vec3 nSum(0.0f);
            float ptWSum = 0.0f;
            float nWSum = 0.0f;
            int hits = 0;
            for (int k = 0; k < 5; ++k)
            {
                glm::vec3 pt, n;
                if (ProbeClimbRockSurface(
                            col, chest + offsets[k], wallIntoUnit, 0.65f * scale, 1.25f * scale, 0.16f * scale, pt, n, false))
                {
                    const float w = (k == 0) ? 2.0f : 1.0f;
                    ptSum += pt * w;
                    ptWSum += w;
                    if (std::fabs(n.y) < 0.72f && glm::dot(n, -wallIntoUnit) > 0.20f)
                    {
                        nSum += n * w;
                        nWSum += w;
                    }
                    else
                    {
                        nSum += (-wallIntoUnit) * (w * 0.25f);
                        nWSum += (w * 0.25f);
                    }
                    ++hits;
                }
            }
            outHitCount = hits;
            if (hits == 0 || ptWSum <= 1e-4f)
            {
                return false;
            }
            outCenterPt = ptSum / ptWSum;
            const float nLen = glm::length(nSum);
            outMacroNormal = (nWSum > 1e-4f && nLen > 1e-4f) ? (nSum / nLen) : -wallIntoUnit;
            return true;
        }

        bool SampleClimbSupportCluster(CollisionSystem& col,
                                       const glm::vec3& center,
                                       const glm::vec3& wallIntoUnit,
                                       const glm::vec3& frontFaceNormal,
                                       float scale)
        {
            const float dyOffs[3] = {0.0f, +0.20f * scale, -0.20f * scale};
            int rockHits = 0;
            glm::vec3 horizNSum(0.0f);
            int steepCount = 0;
            for (int k = 0; k < 3; ++k)
            {
                glm::vec3 pt, n;
                if (ProbeClimbRockSurface(col,
                                          center + glm::vec3(0.0f, dyOffs[k], 0.0f),
                                          wallIntoUnit,
                                          0.65f * scale,
                                          1.30f * scale,
                                          0.18f * scale,
                                          pt,
                                          n,
                                          false))
                {
                    ++rockHits;
                    if (std::fabs(n.y) < 0.78f)
                    {
                        glm::vec3 nh(n.x, 0.0f, n.z);
                        const float l = glm::length(nh);
                        if (l > 1e-4f)
                        {
                            horizNSum += (nh / l);
                            ++steepCount;
                        }
                    }
                }
            }
            if (rockHits == 0)
            {
                return false;
            }
            if (steepCount == 0)
            {
                return true;
            }
            const float avgLen = glm::length(horizNSum);
            if (avgLen < 1e-4f)
            {
                return true;
            }
            return glm::dot(horizNSum / avgLen, frontFaceNormal) >= 0.30f;
        }

        bool HasClimbRockSupport(CollisionSystem& col,
                                 const glm::vec3& candPos,
                                 const glm::vec3& wallIntoUnit,
                                 const glm::vec3& wallRightUnit,
                                 const glm::vec3& frontFaceNormal,
                                 float scale,
                                 float moveXSign)
        {
            if (candPos.y < 0.04f)
            {
                return false;
            }
            if (!SampleClimbSupportCluster(col, candPos + glm::vec3(0.0f, 1.10f * scale, 0.0f), wallIntoUnit, frontFaceNormal, scale))
            {
                return false;
            }
            glm::vec3 hPt, hN;
            const bool handL = ProbeClimbRockSurface(
                    col, candPos + glm::vec3(0.0f, 1.50f * scale, 0.0f) - wallRightUnit * (0.22f * scale),
                    wallIntoUnit, 0.65f * scale, 1.30f * scale, 0.14f * scale, hPt, hN, false);
            const bool handR = ProbeClimbRockSurface(
                    col, candPos + glm::vec3(0.0f, 1.50f * scale, 0.0f) + wallRightUnit * (0.22f * scale),
                    wallIntoUnit, 0.65f * scale, 1.30f * scale, 0.14f * scale, hPt, hN, false);
            if (!handL && !handR)
            {
                return false;
            }
            if (std::fabs(moveXSign) > 0.1f)
            {
                const float s = (moveXSign > 0.0f) ? 1.0f : -1.0f;
                const glm::vec3 sideCol = candPos + glm::vec3(0.0f, 1.12f * scale, 0.0f) + wallRightUnit * (s * 0.40f * scale);
                if (!SampleClimbSupportCluster(col, sideCol, wallIntoUnit, frontFaceNormal, scale))
                {
                    return false;
                }
            }
            return true;
        }

        class RockClimbInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::RockFace; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& /*st*/,
                                            const InteractionContext& /*ctx*/) const override
            {
                return glm::vec3(0.0f, 0.0f, 1.35f);
            }

            bool ValidateAndPrepareStart(ModelInstance& inst,
                                         const StaticIKStation& st,
                                         bool /*autoTriggered*/,
                                         int /*propIndex*/,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& outWarp,
                                         bool& /*outWantWarp*/) const override
            {
                const glm::vec3 curPos = inst.GetWorldPosition();
                const float charScale = std::max(1e-4f, inst.GetScale());
                const Model* model = inst.GetModel().get();
                if (model == nullptr || !model->HasIKRig())
                {
                    return false;
                }

                auto& rs = outState.payload.emplace<RockClimbState>();
                rs.baseAnchor = st.position;

                glm::vec3 toRockXZ(st.position.x - curPos.x, 0.0f, st.position.z - curPos.z);
                if (glm::length(toRockXZ) > 1e-4f)
                {
                    toRockXZ = glm::normalize(toRockXZ);
                }
                else
                {
                    toRockXZ = glm::vec3(0.0f, 0.0f, -1.0f);
                }

                glm::vec3 mountNormal = -toRockXZ;
                glm::vec3 mountPoint = glm::vec3(st.position.x, std::max(curPos.y, 0.18f), st.position.z) + mountNormal * 0.46f;
                if (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->GetSettings().enabled)
                {
                    glm::vec3 hitPt, hitN;
                    if (ProbeClimbRockSurface(*ctx.collision,
                                              glm::vec3(st.position.x, curPos.y + 1.15f * charScale, st.position.z) - toRockXZ * 0.65f,
                                              toRockXZ,
                                              0.20f,
                                              1.60f,
                                              0.14f * charScale,
                                              hitPt,
                                              hitN))
                    {
                        glm::vec3 nHoriz(hitN.x, 0.0f, hitN.z);
                        nHoriz = (glm::length(nHoriz) > 1e-4f) ? glm::normalize(nHoriz) : -toRockXZ;
                        mountNormal = nHoriz;
                        mountPoint = glm::vec3(hitPt.x, std::max(curPos.y, 0.14f), hitPt.z) + nHoriz * (0.38f * charScale);
                        outState.surfaceNormalWorld = hitN;
                        rs.smoothNormal = hitN;
                        rs.normalInit = true;
                    }
                }
                if (!rs.normalInit)
                {
                    outState.surfaceNormalWorld = mountNormal;
                    rs.smoothNormal = mountNormal;
                    rs.normalInit = true;
                }
                rs.baseNormal = mountNormal;
                outState.targetYawRad = std::atan2(mountNormal.x, mountNormal.z);
                mountPoint.y = std::max(curPos.y, 0.14f);
                outWarp.worldPosition = mountPoint;
                outWarp.worldYawRad = outState.targetYawRad;
                outWarp.warpVertical = true;
                outWarp.warpStartSec = 0.0f;
                outWarp.warpEndSec = 0.35f;

                outState.primarySlotName = "FullBody";
                rs.dirMode = 0;
                for (int li = 0; li < 4; ++li)
                {
                    rs.holdValid[li] = false;
                    rs.holdWeight[li] = 0.0f;
                }

                // #8: Cache unscaled bind-pose arm/leg lengths once on mount (zero per-frame 73-bone FK copies!)
                rs.limbBaseLen[0] = 0.56f;
                rs.limbBaseLen[1] = 0.56f;
                rs.limbBaseLen[2] = 0.78f;
                rs.limbBaseLen[3] = 0.78f;
                {
                    static const char* kChainNames[4] = {"LeftArm", "RightArm", "LeftLeg", "RightLeg"};
                    std::vector<glm::mat4> bindGlobals;
                    std::vector<Transform> bindCopy = model->GetBindPose();
                    Pose bindP{bindCopy.data(), static_cast<uint32_t>(bindCopy.size())};
                    ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), bindP, bindGlobals);
                    for (int li = 0; li < 4; ++li)
                    {
                        if (const IKChainDesc* ch = model->GetIKRig().FindChain(kChainNames[li]);
                            ch != nullptr && ch->nodeIndices.size() >= 3)
                        {
                            const int32_t i0 = ch->nodeIndices[0];
                            const int32_t i1 = ch->nodeIndices[1];
                            const int32_t i2 = ch->nodeIndices[2];
                            if (i0 >= 0 && i1 >= 0 && i2 >= 0 &&
                                static_cast<size_t>(i0) < bindGlobals.size() &&
                                static_cast<size_t>(i1) < bindGlobals.size() &&
                                static_cast<size_t>(i2) < bindGlobals.size())
                            {
                                const glm::vec3 b0 = glm::vec3(bindGlobals[static_cast<size_t>(i0)][3]);
                                const glm::vec3 b1 = glm::vec3(bindGlobals[static_cast<size_t>(i1)][3]);
                                const glm::vec3 b2 = glm::vec3(bindGlobals[static_cast<size_t>(i2)][3]);
                                const float len = glm::length(b1 - b0) + glm::length(b2 - b1);
                                if (len > 0.20f) rs.limbBaseLen[li] = len;
                            }
                        }
                    }
                }
                outState.usingRootMotion = false;
                outState.rootControlled = true;
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& /*ctx*/) const override
            {
                state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Climb_Idle_Loop", true, 0.20f, 0.20f, false, false);
                if (state.activeClipIndex < 0)
                {
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Climb_Up_Loop", true, 0.20f, 0.20f, false, false);
                }
            }

            bool OnRequestExit(ModelInstance& inst,
                               ActiveInteractionState& act,
                               const InteractionContext& ctx) const override
            {
                // #5: Smooth Exit push-back off the rock face + 4-limb PBIK weight fade (zero Jolt ejection on U!)
                RockClimbState* rs = act.RockClimb();
                if (rs == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }
                if (act.phase == InteractionPhase::Exit)
                {
                    return true;
                }
                const float sc = std::max(0.1f, inst.GetScale());
                const glm::vec3 charPos = inst.GetWorldPosition();
                glm::vec3 wallN(rs->smoothNormal.x, 0.0f, rs->smoothNormal.z);
                if (glm::length(wallN) <= 1e-4f) wallN = glm::vec3(rs->baseNormal.x, 0.0f, rs->baseNormal.z);
                wallN = (glm::length(wallN) > 1e-4f) ? glm::normalize(wallN) : glm::vec3(0.0f, 0.0f, 1.0f);

                glm::vec3 exitPos = charPos + wallN * (0.34f * sc);
                const bool hasTerrain =
                        (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes());
                if (hasTerrain)
                {
                    TerrainRayHit floorHit;
                    if (charPos.y <= 0.65f * sc &&
                        ctx.collision->RayCastTerrain(
                                glm::vec3(exitPos.x, exitPos.y + 0.65f * sc, exitPos.z),
                                glm::vec3(exitPos.x, exitPos.y - 0.85f * sc, exitPos.z),
                                floorHit,
                                false,
                                true) &&
                        floorHit.hit && floorHit.normal.y >= 0.7f)
                    {
                        exitPos.y = floorHit.point.y;
                    }
                    CapsuleSweepResult sw;
                    ctx.collision->CapsuleSweepMove(
                            glm::vec3(charPos.x, exitPos.y, charPos.z),
                            glm::vec3(exitPos.x - charPos.x, 0.0f, exitPos.z - charPos.z),
                            0.28f * sc,
                            1.75f * sc,
                            ctx.collision->GetSettings().maxStepHeight,
                            ctx.collision->GetSettings().maxSlopeAngleDeg,
                            true,
                            sw);
                    exitPos = sw.endFootPos;
                }
                act.phase = InteractionPhase::Exit;
                act.clipTimeSec = 0.0f;
                rs->exitElapsedSec = 0.0f;
                rs->exitStartPos = charPos;
                rs->exitEndPos = exitPos;
                rs->exitDuration = 0.32f;
                StopSlotsForInstance(inst, 0.28f);
                return true;
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                RockClimbState* rs = act.RockClimb();
                if (rs == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                const float dt = in.dt;

                if (act.phase == InteractionPhase::Exit)
                {
                    rs->exitElapsedSec += dt;
                    const float dur = std::max(0.05f, rs->exitDuration);
                    const float u = std::clamp(rs->exitElapsedSec / dur, 0.0f, 1.0f);
                    const float s = SmoothStep01(u);
                    inst.SetTranslation(glm::mix(rs->exitStartPos, rs->exitEndPos, s));
                    act.handWeight = 1.0f - s;
                    if (u >= 1.0f)
                    {
                        ctx.system.StopInteraction(inst);
                        return true;
                    }
                    return false;
                }

                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.12f, std::numeric_limits<float>::infinity(), 0.18f, 0.18f);
                act.phase = InteractionPhase::Hold;

                const bool isPossessed = IsPossessedPlayer(inst, ctx.characters);
                const glm::vec2 moveIn = isPossessed ? in.moveInput : glm::vec2(0.0f);

                glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(0.1f, inst.GetScale());
                float curYawDeg = inst.GetRotation().y;
                float yawRad = glm::radians(curYawDeg);
                glm::vec3 charFwd = ForwardFromYaw(yawRad);
                glm::vec3 charRight = RightFromYaw(yawRad);

                // 1) Sample 5-point macro rock patch for smooth normal & curvature yaw (3A)
                glm::vec3 macroPt(0.0f);
                glm::vec3 macroNrm = rs->normalInit ? rs->smoothNormal : -charFwd;
                int macroHits = 0;
                const bool hasMacro = in.hasTerrain &&
                                      SampleClimbMacroRockPatch(*ctx.collision, charPos, charFwd, charRight, sc, macroPt, macroNrm, macroHits);
                if (hasMacro)
                {
                    if (!rs->normalInit)
                    {
                        rs->smoothNormal = macroNrm;
                        rs->normalInit = true;
                    }
                    else
                    {
                        rs->smoothNormal = glm::normalize(DampVec3(rs->smoothNormal, macroNrm, 0.12f, dt));
                    }
                    act.anchorWorld = macroPt;
                    act.surfaceNormalWorld = rs->smoothNormal;
                }

                glm::vec3 wallN(rs->smoothNormal.x, 0.0f, rs->smoothNormal.z);
                wallN = (glm::length(wallN) > 1e-4f) ? glm::normalize(wallN) : rs->baseNormal;
                if (glm::dot(wallN, rs->baseNormal) < 0.707f)
                {
                    const glm::vec3 baseRight(-rs->baseNormal.z, 0.0f, rs->baseNormal.x);
                    const float sideSign = (glm::dot(wallN, baseRight) >= 0.0f) ? 1.0f : -1.0f;
                    wallN = glm::normalize(rs->baseNormal * 0.7071f + baseRight * (sideSign * 0.7071f));
                }
                const glm::vec3 wallInto = -wallN;
                const glm::vec3 wallRight = glm::normalize(glm::cross(wallInto, glm::vec3(0.0f, 1.0f, 0.0f)));

                // 2) Edge-gated tangent movement + smooth curvature yaw + depth adherence (2A + 3A)
                bool movedX = false;
                bool movedY = false;
                if (!act.warp.IsActive())
                {
                    if (hasMacro)
                    {
                        const float desiredYawDeg = glm::degrees(std::atan2(wallN.x, wallN.z));
                        float diffDeg = desiredYawDeg - curYawDeg;
                        while (diffDeg > 180.0f) diffDeg -= 360.0f;
                        while (diffDeg < -180.0f) diffDeg += 360.0f;
                        if (rs->dirMode != 0 || std::fabs(diffDeg) > 1.0f)
                        {
                            const float maxStepDeg = 90.0f * dt;
                            const float alphaYaw = 1.0f - std::exp(-dt / 0.12f);
                            curYawDeg += std::clamp(diffDeg * alphaYaw, -maxStepDeg, maxStepDeg);
                            inst.SetRotation(glm::vec3(0.0f, curYawDeg, 0.0f));
                            yawRad = glm::radians(curYawDeg);
                            charFwd = ForwardFromYaw(yawRad);
                            charRight = RightFromYaw(yawRad);
                        }
                    }

                    if (std::fabs(moveIn.x) > 0.15f)
                    {
                        const glm::vec3 candX = charPos + wallRight * (moveIn.x * 0.68f * dt);
                        if (!in.hasTerrain || HasClimbRockSupport(*ctx.collision, candX, wallInto, wallRight, rs->baseNormal, sc, moveIn.x))
                        {
                            charPos = candX;
                            movedX = true;
                        }
                    }

                    if (std::fabs(moveIn.y) > 0.15f)
                    {
                        const float dy = moveIn.y * 0.78f * dt;
                        glm::vec3 candY = charPos + glm::vec3(0.0f, dy, 0.0f);
                        candY.y = std::max(0.01f, candY.y);
                        if (dy < 0.0f)
                        {
                            charPos = candY;
                            movedY = true;
                        }
                        else if (!in.hasTerrain || HasClimbRockSupport(*ctx.collision, candY, wallInto, wallRight, rs->baseNormal, sc, 0.0f))
                        {
                            charPos = candY;
                            movedY = true;
                        }
                    }

                    if (in.hasTerrain)
                    {
                        glm::vec3 dPt, dN;
                        int dHits = 0;
                        if (SampleClimbMacroRockPatch(*ctx.collision, charPos, wallInto, wallRight, sc, dPt, dN, dHits))
                        {
                            const glm::vec3 desiredPos = dPt + wallN * (0.38f * sc);
                            const float depthErr = glm::dot(desiredPos - charPos, wallN);
                            if (rs->dirMode != 0 || std::fabs(depthErr) > 0.012f * sc)
                            {
                                const float alphaD = 1.0f - std::exp(-dt / 0.10f);
                                const float stepD = std::clamp(depthErr * alphaD, -0.020f * sc, 0.020f * sc);
                                charPos += wallN * stepD;
                            }
                        }
                    }
                    inst.SetTranslation(charPos);
                }

                // 3) Select matching Climb_* clip
                int desiredMode = 0;
                const char* desiredClip = "Climb_Idle_Loop";
                const bool wantY = (std::fabs(moveIn.y) >= std::fabs(moveIn.x) && std::fabs(moveIn.y) > 0.2f);
                const bool wantX = (!wantY && std::fabs(moveIn.x) > 0.2f);
                if (wantY && (movedY || act.warp.IsActive()))
                {
                    desiredMode = moveIn.y > 0.0f ? 1 : 2;
                    desiredClip = moveIn.y > 0.0f ? "Climb_Up_Loop" : "Climb_Down_Loop";
                }
                else if (wantX && (movedX || act.warp.IsActive()))
                {
                    desiredMode = moveIn.x < 0.0f ? 3 : 4;
                    desiredClip = moveIn.x < 0.0f ? "Climb_Left_Loop" : "Climb_Right_Loop";
                }
                if (desiredMode != rs->dirMode)
                {
                    const int played = PlayClipOnSlot(inst, "FullBody", desiredClip, true, 0.18f, 0.18f, false, false);
                    if (played >= 0)
                    {
                        act.activeClipIndex = played;
                        rs->dirMode = desiredMode;
                    }
                }

                // 4) Animation-driven 4-limb smooth sphere-cast adherence
                const glm::mat4 instWorld = inst.GetLocalTransformMatrix();
                const AnimGraphInstance* graph = inst.GetGraph();
                const bool hasPreIK = (graph != nullptr && graph->IKTargets().hasPreIKFootSample);

                const glm::vec3 defaultLimbModel[4] = {
                        glm::vec3(-0.24f, 1.48f, -0.34f),
                        glm::vec3(+0.24f, 1.48f, -0.34f),
                        glm::vec3(-0.18f, 0.36f, -0.26f),
                        glm::vec3(+0.18f, 0.36f, -0.26f),
                };
                const glm::vec3 defaultBallModel[2] = {
                        glm::vec3(-0.18f, 0.28f, -0.40f),
                        glm::vec3(+0.18f, 0.28f, -0.40f),
                };
                const glm::vec3 defaultRootModel[4] = {
                        glm::vec3(-0.18f, 1.42f, 0.0f),
                        glm::vec3(+0.18f, 1.42f, 0.0f),
                        glm::vec3(-0.10f, 0.88f, 0.0f),
                        glm::vec3(+0.10f, 0.88f, 0.0f),
                };
                glm::vec3 animLimbModel[4];
                glm::vec3 animBallModel[2];
                glm::vec3 animRootModel[4];
                if (hasPreIK)
                {
                    const IKTargetContext& prevCtx = graph->IKTargets();
                    animLimbModel[0] = prevCtx.preIKHandLModel;
                    animLimbModel[1] = prevCtx.preIKHandRModel;
                    animLimbModel[2] = prevCtx.preIKFootLModel;
                    animLimbModel[3] = prevCtx.preIKFootRModel;
                    animBallModel[0] = prevCtx.preIKBallLModel;
                    animBallModel[1] = prevCtx.preIKBallRModel;
                    animRootModel[0] = prevCtx.preIKUpperArmLModel;
                    animRootModel[1] = prevCtx.preIKUpperArmRModel;
                    animRootModel[2] = prevCtx.preIKThighLModel;
                    animRootModel[3] = prevCtx.preIKThighRModel;
                }
                else
                {
                    for (int li = 0; li < 4; ++li)
                    {
                        animLimbModel[li] = defaultLimbModel[li];
                        animRootModel[li] = defaultRootModel[li];
                    }
                    animBallModel[0] = defaultBallModel[0];
                    animBallModel[1] = defaultBallModel[1];
                }

                const float limbMaxReach[4] = {
                        rs->limbBaseLen[0] * sc,
                        rs->limbBaseLen[1] * sc,
                        rs->limbBaseLen[2] * sc,
                        rs->limbBaseLen[3] * sc,
                };

                const bool isClimbIdle = (rs->dirMode == 0 && !act.warp.IsActive());
                for (int li = 0; li < 4; ++li)
                {
                    const bool isHand = (li < 2);
                    const glm::vec3 animLimbW = glm::vec3(instWorld * glm::vec4(animLimbModel[li], 1.0f));
                    const glm::vec3 limbRootW = glm::vec3(instWorld * glm::vec4(animRootModel[li], 1.0f));

                    glm::vec3 animBallW = animLimbW;
                    glm::vec3 footToBallW(0.0f);
                    glm::vec3 probeOriginW = animLimbW;
                    if (!isHand)
                    {
                        animBallW = glm::vec3(instWorld * glm::vec4(animBallModel[li - 2], 1.0f));
                        footToBallW = animBallW - animLimbW;
                        if (glm::length(footToBallW) < 0.04f * sc || glm::length(footToBallW) > 0.30f * sc)
                        {
                            footToBallW = wallInto * (0.14f * sc) + glm::vec3(0.0f, -0.06f * sc, 0.0f);
                            animBallW = animLimbW + footToBallW;
                        }
                        probeOriginW = animBallW;
                    }

                    if (!isClimbIdle)
                    {
                        rs->holdLocked[li] = false;
                    }
                    if (rs->holdValid[li] && isClimbIdle && rs->holdLocked[li])
                    {
                        const float idleDrift = glm::length(probeOriginW - rs->holdAnchorWorld[li]);
                        if (idleDrift < 0.16f * sc)
                        {
                            rs->holdWeight[li] = DampFloat(rs->holdWeight[li], 1.0f, 0.07f, dt);
                            continue;
                        }
                        rs->holdLocked[li] = false;
                    }

                    glm::vec3 hitPt(0.0f), hitN(0.0f);
                    const bool hitOk = in.hasTerrain &&
                                       ProbeClimbRockSurface(*ctx.collision,
                                                             probeOriginW,
                                                             wallInto,
                                                             0.45f * sc,
                                                             0.75f * sc,
                                                             0.09f * sc,
                                                             hitPt,
                                                             hitN,
                                                             false);
                    if (hitOk)
                    {
                        const float localBlend = (std::fabs(hitN.y) < 0.72f) ? 0.30f : 0.12f;
                        glm::vec3 blendedN = glm::normalize(glm::mix(rs->smoothNormal, hitN, localBlend));

                        glm::vec3 rawHoldPos(0.0f);
                        if (isHand)
                        {
                            const float palmOff = std::max(ctx.settings.handNormalOffset, 0.038f) * sc;
                            rawHoldPos = hitPt + blendedN * palmOff;
                            glm::vec3 tipPt(0.0f), tipN(0.0f);
                            if (ProbeClimbRockSurface(*ctx.collision,
                                                      probeOriginW + glm::vec3(0.0f, 0.10f * sc, 0.0f),
                                                      wallInto,
                                                      0.45f * sc,
                                                      0.75f * sc,
                                                      0.075f * sc,
                                                      tipPt,
                                                      tipN,
                                                      false))
                            {
                                const float tipProtrusion = glm::dot(tipPt - hitPt, wallN);
                                if (tipProtrusion > 0.015f * sc)
                                {
                                    rawHoldPos += wallN * std::min((tipProtrusion - 0.01f * sc) * 0.85f, 0.065f * sc);
                                }
                            }
                        }
                        else
                        {
                            const float ballWallOff = 0.072f * sc;
                            const glm::vec3 ballSurfaceW = hitPt + blendedN * ballWallOff;
                            rawHoldPos = ballSurfaceW - footToBallW;
                            const float ballForwardIntoWall = std::max(0.0f, glm::dot(footToBallW, wallInto));
                            const float minAnkleClear = ballForwardIntoWall + ballWallOff;
                            const float curAnkleClear = glm::dot(rawHoldPos - hitPt, wallN);
                            if (curAnkleClear < minAnkleClear)
                            {
                                rawHoldPos += wallN * (minAnkleClear - curAnkleClear);
                            }
                        }

                        float desiredW = 1.0f;
                        if (!isClimbIdle)
                        {
                            const float animPullBack = isHand ? (animLimbModel[li].z + 0.24f) : (animLimbModel[li].z + 0.18f);
                            if (animPullBack > 0.0f)
                            {
                                const float sPull = SmoothStep01(animPullBack / 0.16f);
                                desiredW = glm::mix(1.0f, 0.55f, sPull);
                            }
                        }

                        const glm::vec3 fromRoot = rawHoldPos - limbRootW;
                        const float rootDist = glm::length(fromRoot);
                        const float safeMaxR = 0.96f * limbMaxReach[li];
                        if (rootDist > safeMaxR && rootDist > 1e-4f)
                        {
                            rawHoldPos = limbRootW + fromRoot * (safeMaxR / rootDist);
                            const float overRatio = (rootDist - safeMaxR) / std::max(0.14f * sc, 0.24f * limbMaxReach[li]);
                            desiredW *= (1.0f - std::clamp(overRatio, 0.0f, 0.45f));
                        }

                        if (!rs->holdValid[li])
                        {
                            rs->holdPos[li] = rawHoldPos;
                            rs->holdNormal[li] = blendedN;
                            rs->holdAnchorWorld[li] = probeOriginW;
                            rs->holdWeight[li] = DampFloat(0.0f, desiredW, 0.065f, dt);
                            rs->holdValid[li] = true;
                            rs->holdLocked[li] = isClimbIdle;
                        }
                        else if (isClimbIdle)
                        {
                            rs->holdPos[li] = DampVec3(rs->holdPos[li], rawHoldPos, 0.045f, dt);
                            rs->holdNormal[li] = glm::normalize(DampVec3(rs->holdNormal[li], blendedN, 0.06f, dt));
                            rs->holdWeight[li] = DampFloat(rs->holdWeight[li], desiredW, 0.06f, dt);
                            if (glm::length(rawHoldPos - rs->holdPos[li]) < 0.015f * sc)
                            {
                                rs->holdAnchorWorld[li] = probeOriginW;
                                rs->holdLocked[li] = true;
                            }
                        }
                        else
                        {
                            const float probeDelta = glm::length(probeOriginW - rs->holdAnchorWorld[li]);
                            const float holdDelta = glm::length(rawHoldPos - rs->holdPos[li]);
                            const bool pushingOut = (glm::dot(rawHoldPos - rs->holdPos[li], wallN) > 0.015f * sc);
                            if (probeDelta >= 0.045f * sc || holdDelta >= 0.025f * sc || pushingOut)
                            {
                                const float posHl = pushingOut ? 0.050f : 0.080f;
                                rs->holdPos[li] = DampVec3(rs->holdPos[li], rawHoldPos, posHl, dt);
                                rs->holdNormal[li] = glm::normalize(DampVec3(rs->holdNormal[li], blendedN, 0.09f, dt));
                                if (probeDelta >= 0.045f * sc)
                                {
                                    rs->holdAnchorWorld[li] = probeOriginW;
                                }
                            }
                            rs->holdWeight[li] = DampFloat(rs->holdWeight[li], desiredW, 0.075f, dt);
                        }
                    }
                    else
                    {
                        rs->holdWeight[li] = DampFloat(rs->holdWeight[li], 0.0f, 0.065f, dt);
                        if (rs->holdWeight[li] < 1e-3f)
                        {
                            rs->holdValid[li] = false;
                        }
                    }
                }

                // Knee anti-penetration check
                for (int leg = 0; leg < 2; ++leg)
                {
                    float targetBias = 0.0f;
                    if (in.hasTerrain && rs->holdValid[2 + leg])
                    {
                        const float sideS = (leg == 0) ? -1.0f : +1.0f;
                        const glm::vec3 hipW = glm::vec3(instWorld * glm::vec4(animRootModel[2 + leg], 1.0f));
                        const glm::vec3 footW = rs->holdPos[2 + leg];
                        const glm::vec3 estKneeW = 0.5f * (hipW + footW) + charRight * (sideS * 0.16f * sc) + wallInto * (0.14f * sc);
                        glm::vec3 kPt(0.0f), kN(0.0f);
                        if (ProbeClimbRockSurface(*ctx.collision, estKneeW, wallInto, 0.45f * sc, 0.35f * sc, 0.09f * sc, kPt, kN, false))
                        {
                            const float kneeClear = glm::dot(estKneeW - kPt, wallN);
                            if (kneeClear < 0.11f * sc)
                            {
                                targetBias = std::clamp((0.11f * sc - kneeClear) / (0.11f * sc), 0.0f, 1.0f);
                            }
                        }
                    }
                    rs->kneeOutBias[leg] = DampFloat(rs->kneeOutBias[leg], targetBias, 0.08f, dt);
                }

                // Temporally smooth PBIK CoM balance offset
                {
                    glm::vec3 holdSum(0.0f);
                    float holdWSum = 0.0f;
                    for (int li = 0; li < 4; ++li)
                    {
                        const float w = rs->holdValid[li] ? (act.handWeight * rs->holdWeight[li]) : 0.0f;
                        if (w > 1e-3f)
                        {
                            holdSum += rs->holdPos[li] * w;
                            holdWSum += w;
                        }
                    }
                    glm::vec3 rawComW(0.0f);
                    if (holdWSum > 0.5f)
                    {
                        const glm::vec3 holdCentroid = holdSum / holdWSum;
                        const glm::vec3 desiredWorldPelvis = holdCentroid + wallN * (0.34f * sc);
                        const glm::vec3 nominalWorldPelvis = charPos + glm::vec3(0.0f, 0.85f * sc, 0.0f);
                        rawComW = desiredWorldPelvis - nominalWorldPelvis;
                        const float maxCom = 0.065f * sc;
                        const float dl = glm::length(rawComW);
                        if (dl > maxCom) rawComW *= (maxCom / dl);
                    }
                    rs->smoothComOffset = DampVec3(rs->smoothComOffset, rawComW, 0.10f, dt);
                }

                // Smooth auto-dismount onto the ground when climbing down to floor level.
                if (!act.warp.IsActive() && charPos.y <= 0.16f && moveIn.y < -0.25f)
                {
                    glm::vec3 exitPos = charPos + wallN * (0.34f * sc);
                    if (in.hasTerrain)
                    {
                        TerrainRayHit floorHit;
                        if (ctx.collision->RayCastTerrain(
                                    glm::vec3(exitPos.x, exitPos.y + 0.65f, exitPos.z),
                                    glm::vec3(exitPos.x, exitPos.y - 0.65f, exitPos.z),
                                    floorHit,
                                    false,
                                    true) &&
                            floorHit.hit && floorHit.normal.y >= 0.7f)
                        {
                            exitPos.y = floorHit.point.y;
                        }
                        else
                        {
                            exitPos.y = 0.01f;
                        }
                        CapsuleSweepResult sw;
                        ctx.collision->CapsuleSweepMove(
                                glm::vec3(charPos.x, exitPos.y, charPos.z),
                                glm::vec3(exitPos.x - charPos.x, 0.0f, exitPos.z - charPos.z),
                                0.28f * sc,
                                1.75f * sc,
                                ctx.collision->GetSettings().maxStepHeight,
                                ctx.collision->GetSettings().maxSlopeAngleDeg,
                                true,
                                sw);
                        exitPos = sw.endFootPos;
                    }
                    else
                    {
                        exitPos.y = 0.01f;
                    }
                    act.phase = InteractionPhase::Exit;
                    act.clipTimeSec = 0.0f;
                    rs->exitElapsedSec = 0.0f;
                    rs->exitStartPos = charPos;
                    rs->exitEndPos = exitPos;
                    rs->exitDuration = 0.36f;
                    StopSlotsForInstance(inst, 0.32f);
                }
                return false;
            }

            void ApplyTargetsPreEval(ModelInstance& inst,
                                     const ActiveInteractionState& act,
                                     IKTargetContext& targetCtx,
                                     const InteractionContext& /*ctx*/) const override
            {
                const RockClimbState* rs = act.RockClimb();
                if (rs == nullptr) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(0.1f, inst.GetScale());
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);

                targetCtx.targets.erase("FootL");
                targetCtx.targets.erase("FootR");
                targetCtx.pelvisOffsetY = 0.0f;
                targetCtx.enableFullBodySolver = true;
                targetCtx.fullBodyPelvisStiffness = 0.36f;
                targetCtx.fullBodyComPullWeight = 0.16f;
                targetCtx.fullBodyMaxIterations = 14;

                glm::vec3 wallN(rs->smoothNormal.x, 0.0f, rs->smoothNormal.z);
                wallN = (glm::length(wallN) > 1e-4f) ? glm::normalize(wallN) : -charFwd;

                const glm::vec3 climbElbowL = charPos + glm::vec3(0.0f, 1.05f * sc, 0.0f) - charRight * (0.45f * sc) + wallN * (0.35f * sc);
                const glm::vec3 climbElbowR = charPos + glm::vec3(0.0f, 1.05f * sc, 0.0f) + charRight * (0.45f * sc) + wallN * (0.35f * sc);
                const float kbL = rs->kneeOutBias[0];
                const float kbR = rs->kneeOutBias[1];
                const glm::vec3 kneePoleL = charPos + glm::vec3(0.0f, 0.72f * sc, 0.0f) -
                                            charRight * ((0.42f + 0.18f * kbL) * sc) - wallN * ((0.26f - 0.22f * kbL) * sc);
                const glm::vec3 kneePoleR = charPos + glm::vec3(0.0f, 0.72f * sc, 0.0f) +
                                            charRight * ((0.42f + 0.18f * kbR) * sc) - wallN * ((0.26f - 0.22f * kbR) * sc);

                const float wHL = rs->holdValid[0] ? (act.handWeight * rs->holdWeight[0]) : 0.0f;
                const float wHR = rs->holdValid[1] ? (act.handWeight * rs->holdWeight[1]) : 0.0f;
                const float wFL = rs->holdValid[2] ? (act.handWeight * rs->holdWeight[2]) : 0.0f;
                const float wFR = rs->holdValid[3] ? (act.handWeight * rs->holdWeight[3]) : 0.0f;

                if (wHL > 1e-3f)
                {
                    glm::vec3 fUp = glm::vec3(0.0f, 1.0f, 0.0f) - charRight * 0.14f;
                    fUp -= rs->holdNormal[0] * glm::dot(fUp, rs->holdNormal[0]);
                    fUp = (glm::length(fUp) > 1e-4f) ? glm::normalize(fUp) : glm::vec3(0.0f, 1.0f, 0.0f);
                    targetCtx.targets["HandL"] = BuildSurfaceHandTarget(
                            rs->holdPos[0], rs->holdNormal[0], fUp, 0.0f, wHL, climbElbowL, true, true, false, 0.068f * sc);
                }
                if (wHR > 1e-3f)
                {
                    glm::vec3 fUp = glm::vec3(0.0f, 1.0f, 0.0f) + charRight * 0.14f;
                    fUp -= rs->holdNormal[1] * glm::dot(fUp, rs->holdNormal[1]);
                    fUp = (glm::length(fUp) > 1e-4f) ? glm::normalize(fUp) : glm::vec3(0.0f, 1.0f, 0.0f);
                    targetCtx.targets["HandR"] = BuildSurfaceHandTarget(
                            rs->holdPos[1], rs->holdNormal[1], fUp, 0.0f, wHR, climbElbowR, true, true, true, 0.068f * sc);
                }
                targetCtx.openPalmAlphaL = 0.42f * wHL;
                targetCtx.openPalmAlphaR = 0.42f * wHR;

                if (wFL > 1e-3f)
                {
                    IKTarget fL = BuildPropGraspTarget(rs->holdPos[2], glm::quat(1, 0, 0, 0), false, wFL, kneePoleL, true);
                    fL.additiveTerrainDelta = false;
                    fL.hasGroundNormal = false;
                    targetCtx.targets["FootL"] = fL;
                }
                if (wFR > 1e-3f)
                {
                    IKTarget fR = BuildPropGraspTarget(rs->holdPos[3], glm::quat(1, 0, 0, 0), false, wFR, kneePoleR, true);
                    fR.additiveTerrainDelta = false;
                    fR.hasGroundNormal = false;
                    targetCtx.targets["FootR"] = fR;
                }

                targetCtx.comDesiredOffsetModel =
                        glm::vec3(targetCtx.instanceWorldInv * glm::vec4(rs->smoothComOffset, 0.0f)) * act.handWeight;

                IKTarget gaze;
                gaze.active = true;
                gaze.position = charPos + glm::vec3(0.0f, 1.80f * sc, 0.0f) - wallN * (0.65f * sc);
                gaze.weight = 0.45f * act.handWeight;
                targetCtx.targets["LookAt"] = gaze;
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateRockClimbInteractionHandler()
    {
        return std::make_unique<RockClimbInteractionHandler>();
    }
} // namespace RAnimation
