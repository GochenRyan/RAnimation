#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <Model/ModelInstance.h>
#include <Collision/CollisionSystem.h>
#include <AnimGraph/AnimGraphInstance.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        // Decision 3B: Scopes Station 05 Wall Brace & Shimmy strictly to the Station 05 bay
        // (covers the full 2.9 m wall X=[-10.45..-7.55], Z=[-1.445..-1.215] without leaking into adjacent bays).
        bool IsInWallBay(const glm::vec3& pos, const glm::vec3& stationOrigin)
        {
            return std::fabs(pos.x - stationOrigin.x) <= 2.40f &&
                   std::fabs(pos.z - stationOrigin.z) <= 2.20f;
        }

        // Sphere-casts for a true vertical wall (|normal.y| < 0.25), smoothing over small wall reliefs (e.g. Height_tick).
        bool ProbeVerticalWall(CollisionSystem& col,
                               const glm::vec3& from,
                               const glm::vec3& dirUnit,
                               float maxDist,
                               float sphereRadius,
                               glm::vec3& outPt,
                               glm::vec3& outNormalHoriz,
                               float& outDist)
        {
            TerrainRayHit hit;
            if (!col.SphereCastTerrain(from, from + dirUnit * maxDist, sphereRadius, hit, false) || !hit.hit)
            {
                return false;
            }
            if (std::fabs(hit.normal.y) >= 0.25f)
            {
                return false;
            }
            glm::vec3 nHoriz(hit.normal.x, 0.0f, hit.normal.z);
            const float nLen = glm::length(nHoriz);
            if (nLen < 1e-4f)
            {
                return false;
            }
            nHoriz /= nLen;
            if (glm::dot(nHoriz, -dirUnit) < 0.20f)
            {
                return false;
            }
            outPt = hit.point;
            outNormalHoriz = nHoriz;
            outDist = glm::length(hit.point - from);
            return true;
        }

        // Decision 2A: Probes perpendicular right, left, and forward from stable chest height to detect the
        // nearest real vertical wall plane, selects the natural hand with strong hysteresis (no side-flipping),
        // and confirms an ergonomic on-wall contact point with smooth forward lead (no wall-hugging jam or corner float).
        bool ProbeAutoWallBrace(ModelInstance& inst,
                                CollisionSystem& col,
                                int preferredSide,
                                int& outSide,
                                glm::vec3& outPt,
                                glm::vec3& outNormal,
                                float& outPerpDist)
        {
            const glm::vec3 pos = inst.GetWorldPosition();
            const float sc = std::max(1e-4f, inst.GetScale());
            const float yawRad = glm::radians(inst.GetRotation().y);
            const glm::vec3 charFwd = ForwardFromYaw(yawRad);
            const glm::vec3 charRight = RightFromYaw(yawRad);
            const float probeY = pos.y + 1.32f * sc;
            const glm::vec3 chestCenter(pos.x, probeY, pos.z);

            const float maxPerp = (preferredSide != 0) ? 0.68f : 0.64f;
            glm::vec3 rawPt(0.0f), wallN(0.0f, 0.0f, 1.0f);
            float bestPerp = maxPerp + 1.0f;
            bool foundWall = false;

            const glm::vec3 probeDirs[5] = {
                    charRight,
                    -charRight,
                    charFwd,
                    glm::normalize(charRight + charFwd * 0.55f),
                    glm::normalize(-charRight + charFwd * 0.55f),
            };
            for (const glm::vec3& dir : probeDirs)
            {
                glm::vec3 pt, nrm;
                float dist = 1e6f;
                if (ProbeVerticalWall(col, chestCenter, dir, 0.85f, 0.055f, pt, nrm, dist))
                {
                    const float perp = glm::dot(chestCenter - pt, nrm);
                    if (perp >= 0.22f && perp <= maxPerp && perp < bestPerp)
                    {
                        bestPerp = perp;
                        rawPt = pt;
                        wallN = nrm;
                        foundWall = true;
                    }
                }
            }
            if (!foundWall)
            {
                return false;
            }

            // Reject walls strictly behind the character's back (those belong to Back-to-Wall Shimmy, not Auto Brace).
            if (glm::dot(charFwd, -wallN) < -0.35f)
            {
                return false;
            }

            // Hysteresis side selection: wall on right (+1), wall on left (-1), facing wall straight-on keeps preferredSide.
            const float rightIntoWall = glm::dot(charRight, -wallN);
            int chosenSide = 0;
            if (preferredSide == 1)
            {
                chosenSide = (rightIntoWall < -0.22f) ? -1 : 1;
            }
            else if (preferredSide == -1)
            {
                chosenSide = (rightIntoWall > 0.22f) ? 1 : -1;
            }
            else
            {
                chosenSide = (rightIntoWall >= -0.05f) ? 1 : -1;
            }

            // Compute ergonomic contact point directly on the wall plane: project active shoulder onto wall
            // and apply a smooth forward lead along the wall tangent so close-wall stances never jam the elbow.
            glm::vec3 alongWallFwd = charFwd - wallN * glm::dot(charFwd, wallN);
            const float alongLen = glm::length(alongWallFwd);
            alongWallFwd = (alongLen > 1e-3f) ? (alongWallFwd / alongLen) : glm::vec3(0.0f);

            const glm::vec3 sideShoulder = chestCenter + charRight * (static_cast<float>(chosenSide) * 0.19f * sc);
            const float shPerp = glm::dot(sideShoulder - rawPt, wallN);
            const glm::vec3 projPt = sideShoulder - wallN * shPerp;
            const float sideFactor = std::fabs(rightIntoWall);
            const float leadDist = std::clamp(0.20f - 0.30f * (bestPerp - 0.30f), 0.06f, 0.20f) * sideFactor * sc;
            const glm::vec3 desiredPt = projPt + alongWallFwd * leadDist;

            // Confirm solid vertical wall directly behind the ergonomic contact point (clean corner retract!).
            glm::vec3 confPt(0.0f), confN(0.0f, 0.0f, 1.0f);
            float confDist = 1e6f;
            if (!ProbeVerticalWall(col, desiredPt + wallN * 0.25f, -wallN, 0.45f, 0.055f, confPt, confN, confDist))
            {
                return false;
            }

            // Final arm-reach sanity check from real shoulder height (1.42 m) to wrist target.
            const glm::vec3 shWorld(sideShoulder.x, pos.y + 1.42f * sc, sideShoulder.z);
            const float reachDist = glm::length(confPt - shWorld);
            if (reachDist > 0.62f * sc)
            {
                return false;
            }

            outSide = chosenSide;
            outPt = confPt;
            outNormal = confN;
            outPerpDist = bestPerp;
            return true;
        }

        // Finds the nearest vertical wall around the character for manual Back-to-Wall Shimmy entry (Decision 1B).
        bool ProbeNearestWallForShimmy(const glm::vec3& charPos,
                                       const glm::vec3& stationOrigin,
                                       CollisionSystem& col,
                                       float maxDist,
                                       glm::vec3& outPt,
                                       glm::vec3& outNormal,
                                       float& outDist)
        {
            const glm::vec3 probeOrigin(charPos.x, charPos.y + 1.15f, charPos.z);
            glm::vec3 bestPt(0.0f), bestN(0.0f, 0.0f, 1.0f);
            float bestD = maxDist;
            bool found = false;

            auto tryDir = [&](const glm::vec3& rawDir)
            {
                glm::vec3 d(rawDir.x, 0.0f, rawDir.z);
                const float len = glm::length(d);
                if (len < 1e-4f) return;
                d /= len;
                glm::vec3 pt, nrm;
                float dist = 1e6f;
                if (ProbeVerticalWall(col, probeOrigin, d, maxDist, 0.06f, pt, nrm, dist) && dist < bestD)
                {
                    bestD = dist;
                    bestPt = pt;
                    bestN = nrm;
                    found = true;
                }
            };

            tryDir(stationOrigin - charPos);
            for (int k = 0; k < 8; ++k)
            {
                const float ang = static_cast<float>(k) * (glm::two_pi<float>() / 8.0f);
                tryDir(glm::vec3(std::cos(ang), 0.0f, std::sin(ang)));
            }
            if (found)
            {
                outPt = bestPt;
                outNormal = bestN;
                outDist = bestD;
            }
            return found;
        }

        class WallInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Wall; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& /*st*/,
                                            const InteractionContext& /*ctx*/) const override
            {
                // Place cleanly 0.56 m in front of the 2.9 m Station 05 wall face (Z=-1.215) facing parallel along the wall.
                return glm::vec3(0.0f, 0.0f, -0.15f);
            }

            bool EvaluateProximityTrigger(ModelInstance& inst,
                                          const StaticIKStation& st,
                                          float /*maxRange*/,
                                          const InteractionContext& ctx,
                                          int& outPropIndex,
                                          float& outDist) const override
            {
                const glm::vec3 pos = inst.GetWorldPosition();
                // Decision 1B + 3B: Allow U-key Back-to-Wall Shimmy anywhere along the full 2.9 m Station 05 wall!
                if (!IsInWallBay(pos, st.position))
                {
                    return false;
                }
                float wallDist = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
                bool wallOk = true;
                if (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes())
                {
                    glm::vec3 wPt, wN;
                    wallOk = ProbeNearestWallForShimmy(pos, st.position, *ctx.collision, 1.65f, wPt, wN, wallDist);
                }
                if (!wallOk)
                {
                    return false;
                }
                outPropIndex = -1;
                outDist = wallDist;
                return true;
            }

            bool ValidateAndPrepareStart(ModelInstance& inst,
                                         const StaticIKStation& st,
                                         bool autoTriggered,
                                         int /*propIndex*/,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& outWarp,
                                         bool& outWantWarp) const override
            {
                const glm::vec3 curPos = inst.GetWorldPosition();
                const bool hasColTerrain =
                        (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes());
                int preWallSide = 0;
                glm::vec3 preWallPt = st.position;
                glm::vec3 preWallN(0.0f, 0.0f, 1.0f);
                float preWallDist = 0.5f;

                if (hasColTerrain)
                {
                    if (autoTriggered)
                    {
                        if (!ProbeAutoWallBrace(inst, *ctx.collision, 0, preWallSide, preWallPt, preWallN, preWallDist))
                        {
                            return false;
                        }
                    }
                    else
                    {
                        if (!ProbeNearestWallForShimmy(curPos, st.position, *ctx.collision, 1.65f, preWallPt, preWallN, preWallDist))
                        {
                            return false;
                        }
                    }
                }

                auto& ws = outState.payload.emplace<WallState>();
                ws.stationOriginWorld = st.position;

                if (autoTriggered)
                {
                    // Decision 2A + 3B: Contextual dual-hand Auto Wall Brace (smooth IK + open flat palm, zero frozen forward clip).
                    outWantWarp = false;
                    ws.shimmyMode = false;
                    outState.rootControlled = false;
                    outState.primarySlotName.clear();
                    outState.phase = InteractionPhase::Hold;
                    if (hasColTerrain)
                    {
                        ws.braceSide = preWallSide;
                        outState.anchorWorld = preWallPt;
                        outState.surfaceNormalWorld = preWallN;
                        if (preWallSide > 0)
                        {
                            ws.posR = preWallPt;
                            ws.normalR = preWallN;
                            ws.validR = true;
                            ws.weightR = 0.05f;
                        }
                        else
                        {
                            ws.posL = preWallPt;
                            ws.normalL = preWallN;
                            ws.validL = true;
                            ws.weightL = 0.05f;
                        }
                    }
                }
                else
                {
                    // Decision 1B: Manual U-trigger enters Back-to-Wall Shimmy along the wall with BOTH palms planted flush!
                    const glm::vec3 wallPt = preWallPt;
                    const glm::vec3 wallN = preWallN;
                    const float outwardYaw = std::atan2(-wallN.x, -wallN.z);
                    const glm::vec3 standPos(wallPt.x + wallN.x * 0.34f, curPos.y, wallPt.z + wallN.z * 0.34f);
                    outWarp.worldPosition = standPos;
                    outWarp.worldYawRad = outwardYaw;
                    // Entering Back-to-Wall Shimmy while facing the wall requires a full 180 deg turn.
                    outWarp.maxRotationWarpDeg = 180.0f;
                    outWarp.warpStartSec = 0.0f;
                    outWarp.warpEndSec = 0.35f;
                    outState.targetYawRad = outwardYaw;
                    ws.shimmyMode = true;
                    ws.shimmyWallNormal = wallN;
                    ws.shimmyDirMode = 0;
                    ws.shimmyPushOutTimer = 0.0f;
                    outState.anchorWorld = wallPt;
                    outState.surfaceNormalWorld = wallN;
                    outState.primarySlotName = "FullBody";
                    outState.rootControlled = true;
                    outState.phase = InteractionPhase::Hold;
                }
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& /*ctx*/) const override
            {
                const WallState* ws = state.Wall();
                if (ws != nullptr && ws->shimmyMode)
                {
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Idle_Loop", true, 0.15f, 0.20f, false, false);
                }
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                WallState* ws = act.Wall();
                if (ws == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                const float dt = in.dt;
                const glm::vec3 pos = inst.GetWorldPosition();
                const float horizSpeed = (act.hasPrevCharPos && dt > 1e-4f)
                                                 ? (glm::length(glm::vec2(pos.x - act.prevCharPos.x, pos.z - act.prevCharPos.z)) / dt)
                                                 : 0.0f;
                act.prevCharPos = pos;
                act.hasPrevCharPos = true;

                if (ws->shimmyMode)
                {
                    // Decision 1B: Back-to-Wall Shimmy — WASD A/D moves laterally along wall, both palms press flush!
                    const bool isPossessed = IsPossessedPlayer(inst, ctx.characters);
                    const glm::vec2 moveIn = isPossessed ? in.moveInput : glm::vec2(0.0f);

                    glm::vec3 wallN = ws->shimmyWallNormal;
                    wallN.y = 0.0f;
                    wallN = (glm::length(wallN) > 1e-4f) ? glm::normalize(wallN) : glm::vec3(0.0f, 0.0f, 1.0f);
                    // Canonical forward is +wallN; character's right is cross(wallN, +Y).
                    const glm::vec3 wallRight = glm::normalize(glm::cross(wallN, glm::vec3(0.0f, 1.0f, 0.0f)));

                    if (!act.warp.IsActive())
                    {
                        // Pushing forward (W) away from wall smoothly detaches Shimmy after 0.25 s.
                        if (moveIn.y > 0.45f)
                        {
                            ws->shimmyPushOutTimer += dt;
                            if (ws->shimmyPushOutTimer >= 0.25f)
                            {
                                ctx.system.StopInteraction(inst, ctx.collision);
                                return true;
                            }
                        }
                        else
                        {
                            ws->shimmyPushOutTimer = 0.0f;
                        }

                        int desiredMode = 0;
                        const char* desiredClip = "Idle_Loop";
                        bool allowMove = false;
                        if (std::fabs(moveIn.x) > 0.15f)
                        {
                            const float dirSign = (moveIn.x > 0.0f) ? 1.0f : -1.0f;
                            const glm::vec3 stepDelta = wallRight * (moveIn.x * 0.72f * dt);
                            const glm::vec3 edgeCheckPos = pos + stepDelta + wallRight * (dirSign * 0.24f);
                            glm::vec3 cPt, cN;
                            float cDist = 1e6f;
                            if (!in.hasTerrain ||
                                ProbeVerticalWall(*ctx.collision,
                                                  glm::vec3(edgeCheckPos.x, pos.y + 1.15f, edgeCheckPos.z) + wallN * 0.15f,
                                                  -wallN,
                                                  0.90f,
                                                  0.06f,
                                                  cPt,
                                                  cN,
                                                  cDist))
                            {
                                allowMove = true;
                                if (in.hasTerrain)
                                {
                                    CapsuleSweepResult sw;
                                    ctx.collision->CapsuleSweepMove(pos,
                                                                    glm::vec3(stepDelta.x, 0.0f, stepDelta.z),
                                                                    0.28f,
                                                                    1.75f,
                                                                    ctx.collision->GetSettings().maxStepHeight,
                                                                    ctx.collision->GetSettings().maxSlopeAngleDeg,
                                                                    true,
                                                                    sw);
                                    glm::vec3 nextP = sw.endFootPos;
                                    // Adhere back cleanly at 0.34 m off wall face & adapt yaw to wall normal
                                    glm::vec3 aPt, aN;
                                    float aDist = 1e6f;
                                    if (ProbeVerticalWall(*ctx.collision,
                                                          glm::vec3(nextP.x, nextP.y + 1.15f, nextP.z) + wallN * 0.15f,
                                                          -wallN,
                                                          0.90f,
                                                          0.06f,
                                                          aPt,
                                                          aN,
                                                          aDist))
                                    {
                                        ws->shimmyWallNormal = glm::normalize(DampVec3(wallN, aN, 0.08f, dt));
                                        const glm::vec3 desiredBack = aPt + aN * 0.34f;
                                        const float depthErr = glm::dot(desiredBack - nextP, aN);
                                        nextP += aN * (depthErr * (1.0f - std::exp(-10.0f * dt)));
                                        glm::vec3 rot = inst.GetRotation();
                                        rot.y = glm::degrees(std::atan2(-ws->shimmyWallNormal.x, -ws->shimmyWallNormal.z));
                                        inst.SetRotation(rot);
                                    }
                                    inst.SetTranslation(nextP);
                                }
                                else
                                {
                                    inst.SetTranslation(pos + stepDelta);
                                }
                                desiredMode = (moveIn.x < 0.0f) ? 1 : 2;
                                desiredClip = (moveIn.x < 0.0f) ? "Walk_L_Loop" : "Walk_R_Loop";
                            }
                        }
                        if (!allowMove)
                        {
                            desiredMode = 0;
                            desiredClip = "Idle_Loop";
                        }
                        if (desiredMode != ws->shimmyDirMode)
                        {
                            const float shimmyRate = (desiredMode == 0) ? 1.0f : 0.65f;
                            const int played = PlayClipOnSlot(inst, "FullBody", desiredClip, true, 0.16f, 0.16f, false, false, shimmyRate);
                            if (played >= 0)
                            {
                                act.activeClipIndex = played;
                                ws->shimmyDirMode = desiredMode;
                            }
                        }
                    }

                    // Independently probe wall surface behind BOTH left & right sides at relaxed hip height
                    // (pos.y + 0.94*sc, ±0.44 m wide, standDist = 0.34 m).
                    const glm::vec3 curP = inst.GetWorldPosition();
                    const float sc = std::max(1e-4f, inst.GetScale());
                    const float yawR = glm::radians(inst.GetRotation().y);
                    const glm::vec3 cFwd = ForwardFromYaw(yawR);
                    const glm::vec3 cRight = RightFromYaw(yawR);
                    const float palmY = curP.y + 0.94f * sc;

                    auto updateShimmyHand = [&](float sideSign, glm::vec3& ioPos, glm::vec3& ioNrm, bool& ioValid, float& ioW)
                    {
                        const glm::vec3 probeBase = glm::vec3(curP.x, palmY, curP.z) + cRight * (sideSign * 0.44f * sc);
                        glm::vec3 hPt = probeBase - cFwd * (0.34f * sc);
                        glm::vec3 hN = cFwd;
                        float hDist = 0.34f;
                        bool hitOk = true;
                        if (in.hasTerrain)
                        {
                            hitOk = ProbeVerticalWall(*ctx.collision, probeBase + cFwd * 0.25f, -cFwd, 0.90f, 0.06f, hPt, hN, hDist);
                        }
                        if (hitOk)
                        {
                            if (!ioValid)
                            {
                                ioPos = hPt;
                                ioNrm = hN;
                                ioValid = true;
                            }
                            else
                            {
                                ioPos = DampVec3(ioPos, hPt, 0.045f, dt);
                                ioNrm = glm::normalize(DampVec3(ioNrm, hN, 0.045f, dt));
                            }
                        }
                        const float targetW = (!act.warp.IsActive() && hitOk) ? 1.0f : (hitOk ? 0.5f : 0.0f);
                        ioW = DampFloat(ioW, targetW, 0.08f, dt);
                    };
                    updateShimmyHand(-1.0f, ws->posL, ws->normalL, ws->validL, ws->weightL);
                    updateShimmyHand(+1.0f, ws->posR, ws->normalR, ws->validR, ws->weightR);
                    act.handWeight = std::max(ws->weightL, ws->weightR);
                    if (ws->validL && ws->validR)
                    {
                        act.anchorWorld = 0.5f * (ws->posL + ws->posR);
                        act.surfaceNormalWorld = glm::normalize(ws->normalL + ws->normalR);
                    }
                    return false;
                }

                // Decision 2A + 3B: Contextual Dual-Hand Auto Wall Brace inside Station 05 bay
                const AnimGraphInstance* gCur = inst.GetGraph();
                const bool isAirborne = (gCur != nullptr && gCur->IKTargets().isAirborne);
                const bool inBay = IsInWallBay(pos, ws->stationOriginWorld);
                float targetWL = 0.0f;
                float targetWR = 0.0f;

                if (inBay && !isAirborne && horizSpeed < 3.4f && in.hasTerrain)
                {
                    int hitSide = 0;
                    glm::vec3 hitPt(0.0f), hitN(0.0f, 0.0f, 1.0f);
                    float perpDist = 1e6f;
                    if (ProbeAutoWallBrace(inst, *ctx.collision, ws->braceSide, hitSide, hitPt, hitN, perpDist))
                    {
                        ws->braceSide = hitSide;
                        act.anchorWorld = hitPt;
                        act.surfaceNormalWorld = hitN;
                        if (hitSide > 0)
                        {
                            if (!ws->validR) { ws->posR = hitPt; ws->normalR = hitN; ws->validR = true; }
                            else { ws->posR = DampVec3(ws->posR, hitPt, 0.045f, dt); ws->normalR = glm::normalize(DampVec3(ws->normalR, hitN, 0.045f, dt)); }
                            targetWR = 1.0f;
                        }
                        else
                        {
                            if (!ws->validL) { ws->posL = hitPt; ws->normalL = hitN; ws->validL = true; }
                            else { ws->posL = DampVec3(ws->posL, hitPt, 0.045f, dt); ws->normalL = glm::normalize(DampVec3(ws->normalL, hitN, 0.045f, dt)); }
                            targetWL = 1.0f;
                        }
                    }
                }

                ws->weightL = DampFloat(ws->weightL, targetWL, (targetWL > ws->weightL) ? 0.08f : 0.06f, dt);
                ws->weightR = DampFloat(ws->weightR, targetWR, (targetWR > ws->weightR) ? 0.08f : 0.06f, dt);
                act.handWeight = std::max(ws->weightL, ws->weightR);

                if (act.elapsedSec > 0.25f && ws->weightL < 0.01f && ws->weightR < 0.01f)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }
                return false;
            }

            void ApplyTargetsPreEval(ModelInstance& inst,
                                     const ActiveInteractionState& act,
                                     IKTargetContext& targetCtx,
                                     const InteractionContext& ctx) const override
            {
                const WallState* ws = act.Wall();
                if (ws == nullptr) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(1e-4f, inst.GetScale());
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);
                const float palmThick = std::clamp(ctx.settings.handNormalOffset, 0.020f, 0.065f) * sc;
                const float palmCenterAlongFingers = 0.085f * sc;

                if (ws->shimmyMode)
                {
                    // Decision 1B: Back-to-Wall Shimmy — BOTH palms press dead-flat beside hips (Y ≈ 0.94 m, ±0.44 m,
                    // standDist = 0.34 m) with relaxed elbows (+12 cm wall clearance, zero chicken-wing)
                    // and fingers pointing DOWN & slightly outward.
                    const glm::vec3 upL = glm::normalize(glm::vec3(0.0f, -0.97f, 0.0f) - charRight * 0.24f);
                    const glm::vec3 upR = glm::normalize(glm::vec3(0.0f, -0.97f, 0.0f) + charRight * 0.24f);
                    const glm::vec3 sPoleL = charPos + glm::vec3(0.0f, 1.20f * sc, 0.0f) - charRight * (0.42f * sc) - charFwd * (0.32f * sc);
                    const glm::vec3 sPoleR = charPos + glm::vec3(0.0f, 1.20f * sc, 0.0f) + charRight * (0.42f * sc) - charFwd * (0.32f * sc);
                    if (ws->validL && ws->weightL > 1e-3f)
                    {
                        targetCtx.targets["HandL"] = BuildSurfaceHandTarget(
                                ws->posL, ws->normalL, upL, palmThick, ws->weightL, sPoleL, true, true, false, palmCenterAlongFingers);
                        targetCtx.openPalmAlphaL = ws->weightL;
                    }
                    if (ws->validR && ws->weightR > 1e-3f)
                    {
                        targetCtx.targets["HandR"] = BuildSurfaceHandTarget(
                                ws->posR, ws->normalR, upR, palmThick, ws->weightR, sPoleR, true, true, true, palmCenterAlongFingers);
                        targetCtx.openPalmAlphaR = ws->weightR;
                    }
                }
                else
                {
                    // Decision 2A + 3B: Contextual Dual-Hand Auto Wall Brace (chest-level horizontal-back elbow pole
                    // strictly on character side of wall so forearm never inverts or clips, palm dead flush on wall).
                    if (ws->validL && ws->weightL > 1e-3f)
                    {
                        glm::vec3 fwdWallL = charFwd - ws->normalL * glm::dot(charFwd, ws->normalL);
                        const glm::vec3 upL = glm::normalize(
                                glm::vec3(0.0f, 0.92f, 0.0f) +
                                (glm::length(fwdWallL) > 1e-3f ? glm::normalize(fwdWallL) * 0.39f : glm::vec3(0.0f)));
                        const glm::vec3 bPoleL =
                                charPos + glm::vec3(0.0f, 1.36f * sc, 0.0f) - charRight * (0.24f * sc) - charFwd * (0.36f * sc) + ws->normalL * (0.22f * sc);
                        targetCtx.targets["HandL"] = BuildSurfaceHandTarget(
                                ws->posL, ws->normalL, upL, palmThick, ws->weightL, bPoleL, true, true, false, palmCenterAlongFingers);
                        targetCtx.openPalmAlphaL = ws->weightL;
                    }
                    if (ws->validR && ws->weightR > 1e-3f)
                    {
                        glm::vec3 fwdWallR = charFwd - ws->normalR * glm::dot(charFwd, ws->normalR);
                        const glm::vec3 upR = glm::normalize(
                                glm::vec3(0.0f, 0.92f, 0.0f) +
                                (glm::length(fwdWallR) > 1e-3f ? glm::normalize(fwdWallR) * 0.39f : glm::vec3(0.0f)));
                        const glm::vec3 bPoleR =
                                charPos + glm::vec3(0.0f, 1.36f * sc, 0.0f) + charRight * (0.24f * sc) - charFwd * (0.36f * sc) + ws->normalR * (0.22f * sc);
                        targetCtx.targets["HandR"] = BuildSurfaceHandTarget(
                                ws->posR, ws->normalR, upR, palmThick, ws->weightR, bPoleR, true, true, true, palmCenterAlongFingers);
                        targetCtx.openPalmAlphaR = ws->weightR;
                    }
                }
            }
        };
    } // namespace

    bool TryAutoWallBraceProbe(ModelInstance& inst, const StaticIKStation& st, CollisionSystem& col)
    {
        if (!IsInWallBay(inst.GetWorldPosition(), st.position))
        {
            return false;
        }
        int side = 0;
        glm::vec3 hPt(0.0f), hN(0.0f, 0.0f, 1.0f);
        float sDist = 1e6f;
        return ProbeAutoWallBrace(inst, col, 0, side, hPt, hN, sDist);
    }

    std::unique_ptr<IInteractionHandler> CreateWallInteractionHandler()
    {
        return std::make_unique<WallInteractionHandler>();
    }
} // namespace RAnimation
