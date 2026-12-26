#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>
#include <Collision/CollisionSystem.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        // Station 11 (1A + 2A + 3A): Geometry-driven obstacle vault probe.
        struct VaultProbeResult
        {
            glm::vec3 handPlantWorld{0.0f};
            glm::vec3 topNormal{0.0f, 1.0f, 0.0f};
            glm::vec3 vaultDir{0.0f, 0.0f, -1.0f};
            glm::vec3 landPos{0.0f};
            float frontDist = 0.0f;
            float topY = 0.0f;
            float thickness = 0.0f;
        };

        bool ProbeVaultObstacle(ModelInstance& inst, CollisionSystem* col, VaultProbeResult& out)
        {
            if (col == nullptr || !col->IsInitialized() || !col->HasTerrainMeshes())
            {
                return false;
            }
            const glm::vec3 pos = inst.GetWorldPosition();
            const float sc = std::max(0.1f, inst.GetScale());
            const float yawRad = glm::radians(inst.GetRotation().y);
            const glm::vec3 charFwd = ForwardFromYaw(yawRad);

            // 1) Forward vertical front-face probe at waist/thigh height (tries both 0.62 m and 0.48 m)
            TerrainRayHit frontHit;
            bool gotFront = false;
            const float probeHeights[2] = {0.62f * sc, 0.48f * sc};
            for (float ph : probeHeights)
            {
                const glm::vec3 from = pos + glm::vec3(0.0f, ph, 0.0f) - charFwd * (0.06f * sc);
                const glm::vec3 to = pos + glm::vec3(0.0f, ph, 0.0f) + charFwd * (1.48f * sc);
                TerrainRayHit h;
                if (col->SphereCastTerrain(from, to, 0.08f * sc, h, false) && h.hit && std::fabs(h.normal.y) <= 0.35f)
                {
                    glm::vec3 fnH(h.normal.x, 0.0f, h.normal.z);
                    if (glm::length(fnH) > 1e-4f)
                    {
                        fnH = glm::normalize(fnH);
                        const float facingDot = glm::dot(charFwd, -fnH);
                        const float dist = glm::dot(glm::vec3(h.point.x - pos.x, 0.0f, h.point.z - pos.z), charFwd);
                        if (facingDot >= 0.64f && dist >= 0.16f * sc && dist <= 1.45f * sc)
                        {
                            frontHit = h;
                            gotFront = true;
                            break;
                        }
                    }
                }
            }
            if (!gotFront)
            {
                return false;
            }

            const glm::vec3 frontNormal = glm::normalize(glm::vec3(frontHit.normal.x, 0.0f, frontHit.normal.z));
            const glm::vec3 vaultDir = -frontNormal;
            const glm::vec3 vaultRight = glm::normalize(glm::cross(vaultDir, glm::vec3(0.0f, 1.0f, 0.0f)));
            const glm::vec3 frontXZ(frontHit.point.x, 0.0f, frontHit.point.z);
            const float frontDist = glm::dot(glm::vec3(frontHit.point.x - pos.x, 0.0f, frontHit.point.z - pos.z), vaultDir);
            if (frontDist < 0.16f * sc || frontDist > 1.45f * sc)
            {
                return false;
            }

            // 2) Top surface scan along vaultDir
            const float minH = 0.55f * sc;
            const float maxH = 1.25f * sc;
            const float maxThick = 0.92f * sc;
            const float stepD = 0.06f * sc;
            const float rayTopY = pos.y + 1.85f * sc;
            const float rayBotY = pos.y + 0.15f * sc;

            bool foundTop = false;
            float topY = 0.0f;
            glm::vec3 topN(0.0f, 1.0f, 0.0f);
            float firstTopS = 0.0f;
            float lastTopS = 0.0f;
            bool droppedOffBack = false;

            for (float s = 0.05f * sc; s <= maxThick + 0.18f * sc; s += stepD)
            {
                const glm::vec3 probeXZ = frontXZ + vaultDir * s;
                TerrainRayHit th;
                const bool hit = col->RayCastTerrain(
                        glm::vec3(probeXZ.x, rayTopY, probeXZ.z),
                        glm::vec3(probeXZ.x, rayBotY, probeXZ.z),
                        th,
                        false);
                if (!foundTop)
                {
                    if (hit && th.hit && th.normal.y >= 0.78f)
                    {
                        const float h = th.point.y - pos.y;
                        if (h >= minH && h <= maxH)
                        {
                            foundTop = true;
                            topY = th.point.y;
                            topN = glm::normalize(th.normal);
                            firstTopS = s;
                            lastTopS = s;
                        }
                        else
                        {
                            return false;
                        }
                    }
                    else if (s > 0.22f * sc)
                    {
                        return false;
                    }
                }
                else
                {
                    if (hit && th.hit && th.point.y >= topY - 0.18f * sc && th.point.y <= topY + 0.18f * sc)
                    {
                        lastTopS = s;
                        topY = std::max(topY, th.point.y);
                    }
                    else
                    {
                        droppedOffBack = true;
                        break;
                    }
                }
            }

            if (!foundTop || !droppedOffBack)
            {
                return false;
            }

            const float thickness = std::max(0.06f * sc, (lastTopS - firstTopS) + stepD);
            if (thickness > maxThick)
            {
                return false;
            }

            const float midS = 0.5f * (firstTopS + lastTopS);
            const glm::vec3 topCenterXZ = frontXZ + vaultDir * midS;

            // 2b) Confirm lateral palm support on top surface
            const float handLatOff = 0.08f * sc;
            auto probeTopAtLat = [&](float lat, glm::vec3& outPt, glm::vec3& outN) -> bool
            {
                const glm::vec3 pXZ = topCenterXZ + vaultRight * lat;
                TerrainRayHit lh;
                if (col->RayCastTerrain(
                            glm::vec3(pXZ.x, topY + 0.35f * sc, pXZ.z),
                            glm::vec3(pXZ.x, topY - 0.20f * sc, pXZ.z),
                            lh,
                            false) &&
                    lh.hit && lh.normal.y >= 0.78f && std::fabs(lh.point.y - topY) <= 0.12f * sc)
                {
                    outPt = lh.point;
                    outN = glm::normalize(lh.normal);
                    return true;
                }
                return false;
            };
            glm::vec3 palmPt(topCenterXZ.x, topY, topCenterXZ.z);
            glm::vec3 palmN = topN;
            if (!probeTopAtLat(handLatOff, palmPt, palmN))
            {
                if (!probeTopAtLat(0.0f, palmPt, palmN))
                {
                    return false;
                }
            }
            glm::vec3 tmpP, tmpN;
            if (!probeTopAtLat(handLatOff - 0.12f * sc, tmpP, tmpN) &&
                !probeTopAtLat(handLatOff + 0.12f * sc, tmpP, tmpN))
            {
                return false;
            }

            // 3) Overhead headroom clearance
            for (float clearH : {0.48f * sc, 0.92f * sc})
            {
                const glm::vec3 ovFrom = frontXZ - vaultDir * (0.18f * sc) + glm::vec3(0.0f, topY + clearH, 0.0f);
                const glm::vec3 ovTo = frontXZ + vaultDir * (lastTopS + 0.55f * sc) + glm::vec3(0.0f, topY + clearH, 0.0f);
                TerrainRayHit ovHit;
                if (col->SphereCastTerrain(ovFrom, ovTo, 0.18f * sc, ovHit, false) && ovHit.hit)
                {
                    return false;
                }
            }

            // 4) Far-side landing floor & unobstructed standing capsule clearance
            const float landDistFromFront = lastTopS + 0.85f * sc;
            const glm::vec3 landXZ = frontXZ + vaultDir * landDistFromFront;
            TerrainRayHit landHit;
            if (!col->RayCastTerrain(
                        glm::vec3(landXZ.x, topY + 0.45f * sc, landXZ.z),
                        glm::vec3(landXZ.x, pos.y - 1.25f * sc, landXZ.z),
                        landHit,
                        false) ||
                !landHit.hit || landHit.normal.y < 0.70f)
            {
                return false;
            }
            if (landHit.point.y > topY - 0.30f * sc)
            {
                return false;
            }
            for (float capH : {0.58f * sc, 1.22f * sc})
            {
                const glm::vec3 cFrom = frontXZ + vaultDir * (lastTopS + 0.28f * sc) + glm::vec3(0.0f, landHit.point.y + capH, 0.0f);
                const glm::vec3 cTo = landXZ + vaultDir * (0.12f * sc) + glm::vec3(0.0f, landHit.point.y + capH, 0.0f);
                TerrainRayHit cHit;
                if (col->SphereCastTerrain(cFrom, cTo, 0.22f * sc, cHit, false) && cHit.hit)
                {
                    return false;
                }
            }

            out.handPlantWorld = palmPt;
            out.topNormal = palmN;
            out.vaultDir = vaultDir;
            out.landPos = glm::vec3(landXZ.x, landHit.point.y, landXZ.z);
            out.frontDist = frontDist;
            out.topY = palmPt.y;
            out.thickness = thickness;
            return true;
        }

        // Station 11 (2A): Calibrated flat-palm hand_r rotation pressing DOWN onto a horizontal vault cap.
        glm::quat BuildVaultPalmHandRotWorld(const glm::vec3& topNormal, const glm::vec3& vaultDir)
        {
            const glm::vec3 n = (glm::length(topNormal) > 1e-4f) ? glm::normalize(topNormal) : glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 vd = vaultDir - n * glm::dot(vaultDir, n);
            vd = (glm::length(vd) > 1e-4f) ? glm::normalize(vd) : glm::vec3(0.0f, 0.0f, -1.0f);
            const glm::vec3 vr = glm::normalize(glm::cross(vd, n));
            const glm::vec3 bx = n;
            const glm::vec3 by = glm::normalize(vd * 0.82f + vr * 0.57f);
            const glm::vec3 bz = glm::normalize(glm::cross(bx, by));
            return glm::normalize(glm::quat_cast(glm::mat3(bx, by, bz)));
        }

        void PopulateVaultState(ModelInstance& inst,
                                const VaultProbeResult& vp,
                                const IKInteractionSettings& settings,
                                ActiveInteractionState& outState,
                                MotionWarpTarget& outWarp,
                                bool& outWantWarp)
        {
            const glm::vec3 curPos = inst.GetWorldPosition();
            const float charScale = std::max(0.1f, inst.GetScale());

            outState.targetYawRad = std::atan2(-vp.vaultDir.x, -vp.vaultDir.z);
            outState.anchorWorld = vp.handPlantWorld;
            outState.surfaceNormalWorld = vp.topNormal;
            outState.primarySlotName = "FullBody";
            outState.usingRootMotion = settings.enableRootMotion;
            outState.rootControlled = true;

            auto& vs = outState.payload.emplace<VaultState>();
            vs.dir = vp.vaultDir;
            vs.handWorld = vp.handPlantWorld;
            vs.topNormal = vp.topNormal;
            vs.landPos = vp.landPos;
            vs.startY = curPos.y;
            vs.topY = vp.topY;
            vs.thickness = vp.thickness;
            vs.heightOffsetPeak = std::clamp((vp.topY - curPos.y) - 0.98f * charScale, -0.18f * charScale, +0.26f * charScale);

            outWarp.worldPosition = glm::vec3(vp.landPos.x, curPos.y, vp.landPos.z);
            outWarp.worldYawRad = outState.targetYawRad;
            outWarp.warpStartSec = 0.0f;
            outWarp.warpEndSec = 0.62f;
            outWarp.warpVertical = false;
            outWarp.maxTranslationWarp = 2.40f;
            outWarp.maxRotationWarpDeg = 70.0f;
            outWantWarp = settings.enableMotionWarping;
        }

        class VaultInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Vault; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& /*st*/,
                                            const InteractionContext& /*ctx*/) const override
            {
                return glm::vec3(0.0f, 0.0f, 1.05f);
            }

            bool EvaluateProximityTrigger(ModelInstance& inst,
                                          const StaticIKStation& st,
                                          float maxRange,
                                          const InteractionContext& ctx,
                                          int& outPropIndex,
                                          float& outDist) const override
            {
                // Decision 1A: Never trigger air vaulting by marker circle distance!
                // Strictly validate a real vaultable obstacle directly ahead of the character.
                if (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes())
                {
                    VaultProbeResult vp;
                    if (ProbeVaultObstacle(inst, ctx.collision, vp))
                    {
                        outPropIndex = -1;
                        outDist = vp.frontDist;
                        return true;
                    }
                    return false;
                }
                const glm::vec3 pos = inst.GetWorldPosition();
                const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
                if (d < maxRange)
                {
                    outPropIndex = -1;
                    outDist = d;
                    return true;
                }
                return false;
            }

            bool ValidateAndPrepareStart(ModelInstance& inst,
                                         const StaticIKStation& st,
                                         bool /*autoTriggered*/,
                                         int /*propIndex*/,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& outWarp,
                                         bool& outWantWarp) const override
            {
                const Model* model = inst.GetModel().get();
                if (model == nullptr || FindClipBySubstring(*model, "SafetyVault_RM") < 0)
                {
                    return false;
                }
                const bool hasTerrain =
                        (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes());
                VaultProbeResult vp{};
                if (hasTerrain)
                {
                    if (!ProbeVaultObstacle(inst, ctx.collision, vp))
                    {
                        return false;
                    }
                }
                else
                {
                    // Terrain-free synthetic unit test fallback using station marker
                    const glm::vec3 curPos = inst.GetWorldPosition();
                    const float appYaw = ComputeApproachYawRad(curPos, st.position);
                    vp.vaultDir = ForwardFromYaw(appYaw);
                    vp.topNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    vp.handPlantWorld = st.position;
                    vp.topY = st.position.y;
                    vp.thickness = 0.37f;
                    vp.landPos = glm::vec3(st.position.x, curPos.y, st.position.z) + vp.vaultDir * 1.15f;
                }

                PopulateVaultState(inst, vp, ctx.settings, outState, outWarp, outWantWarp);
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& ctx) const override
            {
                state.activeClipIndex = PlayClipOnSlot(
                        inst, "FullBody", "SafetyVault_RM", false, 0.08f, 0.16f, ctx.settings.enableRootMotion, false);
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                const VaultState* vs = act.Vault();
                if (vs == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                // Decision 2A: Height-adaptive vault vertical arc + smooth far-side landing elevation!
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.12f, 0.40f, 0.10f, 0.12f);
                const float landBlend = SmoothStep01((act.elapsedSec - 0.35f) / 0.28f);
                const float baseGroundY = glm::mix(vs->startY, vs->landPos.y, landBlend);
                const float bellU = std::clamp((act.elapsedSec - 0.05f) / 0.50f, 0.0f, 1.0f);
                const float bell = std::sin(glm::pi<float>() * bellU);
                glm::vec3 curP = inst.GetWorldPosition();
                curP.y = baseGroundY + vs->heightOffsetPeak * bell;
                inst.SetTranslation(curP);

                if (in.primarySlotIdle || act.elapsedSec >= std::max(0.73f, in.clipDur))
                {
                    curP.y = vs->landPos.y;
                    inst.SetTranslation(curP);
                    ctx.system.StopInteraction(inst);
                    return true;
                }
                return false;
            }

            void ApplyTargetsPreEval(ModelInstance& inst,
                                     const ActiveInteractionState& act,
                                     IKTargetContext& targetCtx,
                                     const InteractionContext& ctx) const override
            {
                const VaultState* vs = act.Vault();
                if (vs == nullptr) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(0.1f, inst.GetScale());
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);

                targetCtx.targets.erase("FootL");
                targetCtx.targets.erase("FootR");
                targetCtx.pelvisOffsetY = 0.0f;

                if (act.handWeight > 1e-3f)
                {
                    const glm::vec3 topN = (glm::length(vs->topNormal) > 1e-4f)
                                                   ? glm::normalize(vs->topNormal)
                                                   : glm::vec3(0.0f, 1.0f, 0.0f);
                    const glm::vec3 vDir = (glm::length(vs->dir) > 1e-4f)
                                                   ? glm::normalize(glm::vec3(vs->dir.x, 0.0f, vs->dir.z))
                                                   : charFwd;
                    const glm::vec3 vRight = glm::normalize(glm::cross(vDir, glm::vec3(0.0f, 1.0f, 0.0f)));
                    const glm::quat qHandR = BuildVaultPalmHandRotWorld(topN, vDir);
                    const glm::vec3 wristR = vs->handWorld + topN * (0.025f * sc) -
                                             qHandR * (glm::vec3(0.0f, 0.072f, 0.0f) * sc);
                    const glm::vec3 vaultElbowR = charPos + glm::vec3(0.0f, 1.38f * sc, 0.0f) +
                                                  vRight * (0.42f * sc) - vDir * (0.24f * sc);

                    targetCtx.targets["HandR"] = BuildPropGraspTarget(wristR, qHandR, true, act.handWeight, vaultElbowR, true);
                    targetCtx.openPalmAlphaR = act.handWeight;
                    targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.42f);

                    IKTarget gaze;
                    gaze.active = true;
                    gaze.position = vs->landPos + glm::vec3(0.0f, 0.65f * sc, 0.0f);
                    gaze.weight = 0.55f * act.handWeight;
                    targetCtx.targets["LookAt"] = gaze;
                }
            }
        };
    } // namespace

    bool TryBuildContextualVaultState(ModelInstance& inst,
                                      const InteractionContext& ctx,
                                      ActiveInteractionState& outState,
                                      MotionWarpTarget& outWarp,
                                      bool& outWantWarp)
    {
        const Model* model = inst.GetModel().get();
        if (model == nullptr || FindClipBySubstring(*model, "SafetyVault_RM") < 0)
        {
            return false;
        }
        VaultProbeResult vp;
        if (!ProbeVaultObstacle(inst, ctx.collision, vp))
        {
            return false;
        }
        outState.entityId = inst.GetEntityId();
        outState.kind = StationKind::Vault;
        outState.stationType = "HandIK_Vault";
        outState.stationName = "ContextualVault";
        outState.phase = InteractionPhase::Enter;
        PopulateVaultState(inst, vp, ctx.settings, outState, outWarp, outWantWarp);
        return true;
    }

    std::unique_ptr<IInteractionHandler> CreateVaultInteractionHandler()
    {
        return std::make_unique<VaultInteractionHandler>();
    }
} // namespace RAnimation
