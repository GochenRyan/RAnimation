#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>
#include <limits>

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

        // Station 09 (2A): Calibrated palm-down handrail drape orientation for BOTH hand_l and hand_r!
        //   hand_r: +X = dorsal (up & slightly outward -> palm -X faces down & inward over rail crown),
        //           +Y = fingers forward along rail slope & gently draping outward, +Z = thumb inward (-r).
        //   hand_l: +X = palmar (down & slightly inward over rail crown),
        //           +Y = fingers forward along rail slope & gently draping outward, +Z = thumb inward (+r).
        glm::quat BuildHandrailHandRotWorld(bool isRightHand, const glm::vec3& railFwd, const glm::vec3& railUp)
        {
            const glm::vec3 f = (glm::length(railFwd) > 1e-4f) ? glm::normalize(railFwd) : glm::vec3(0.0f, 0.0f, -1.0f);
            glm::vec3 u = railUp - f * glm::dot(railUp, f);
            u = (glm::length(u) > 1e-4f) ? glm::normalize(u) : glm::vec3(0.0f, 1.0f, 0.0f);
            if (u.y < 0.0f) u = -u;
            const glm::vec3 r = glm::normalize(glm::cross(f, u));

            auto makeBasis = [](const glm::vec3& rawX, const glm::vec3& rawY) -> glm::quat
            {
                const glm::vec3 bx = glm::normalize(rawX);
                glm::vec3 by = rawY - bx * glm::dot(rawY, bx);
                by = (glm::length(by) > 1e-4f) ? glm::normalize(by) : glm::vec3(0.0f, 0.0f, -1.0f);
                const glm::vec3 bz = glm::normalize(glm::cross(bx, by));
                return glm::normalize(glm::quat_cast(glm::mat3(bx, by, bz)));
            };

            if (isRightHand)
            {
                return makeBasis(+0.968f * u + 0.25f * r, 0.954f * f + 0.30f * r);
            }
            return makeBasis(-0.968f * u + 0.25f * r, 0.954f * f - 0.30f * r);
        }

        // Station 09 (1C + 3A): Dual-side contextual handrail probe:
        //   Priority 1: Authored StaticHandrail polylines (RAIL_* from LevelStatics) -> millimeter-accurate tube crown,
        //               smooth bend tangent across slope-to-landing transitions, strict endpoint & same-side gating.
        //   Priority 2: Generalized top-down sphere-cast fallback when no authored handrail lies within 3.0 m.
        bool ProbeContextualHandrail(ModelInstance& inst,
                                     const std::vector<StaticHandrail>& handrails,
                                     CollisionSystem* col,
                                     int preferredSide,
                                     float horizSpeed,
                                     bool allowLeft,
                                     bool allowRight,
                                     int& outSide,
                                     glm::vec3& outContactTop,
                                     glm::vec3& outRailFwd,
                                     glm::vec3& outRailUp)
        {
            // Decision 3A: Sprint / fast run never glues arm to handrail; aiming/both-hands-busy skips immediately.
            if (horizSpeed > 2.85f || (!allowLeft && !allowRight))
            {
                return false;
            }
            const glm::vec3 charPos = inst.GetWorldPosition();
            const float sc = std::max(1e-4f, inst.GetScale());
            const float yawRad = glm::radians(inst.GetRotation().y);
            const glm::vec3 charFwd = ForwardFromYaw(yawRad);
            const glm::vec3 charRight = RightFromYaw(yawRad);
            const float baseLeadDist = glm::mix(0.14f, 0.20f, std::clamp(horizSpeed / 1.5f, 0.0f, 1.0f)) * sc;
            const bool hasTerrain = (col != nullptr && col->IsInitialized() && col->HasTerrainMeshes());

            bool hasNearbyAuthoredRail = false;
            for (const StaticHandrail& rail : handrails)
            {
                if (rail.points.size() < 2) continue;
                for (size_t i = 0; i + 1 < rail.points.size(); ++i)
                {
                    const glm::vec2 a(rail.points[i].x, rail.points[i].z);
                    const glm::vec2 b(rail.points[i + 1].x, rail.points[i + 1].z);
                    const glm::vec2 ab = b - a;
                    const float ab2 = glm::dot(ab, ab);
                    const float t = (ab2 > 1e-6f) ? std::clamp(glm::dot(glm::vec2(charPos.x, charPos.z) - a, ab) / ab2, 0.0f, 1.0f) : 0.0f;
                    const glm::vec2 cp = a + ab * t;
                    if (glm::length(cp - glm::vec2(charPos.x, charPos.z)) <= 3.0f * sc)
                    {
                        hasNearbyAuthoredRail = true;
                        break;
                    }
                }
                if (hasNearbyAuthoredRail) break;
            }

            bool found = false;
            float bestScore = 1e6f;

            if (hasNearbyAuthoredRail)
            {
                const int sides[2] = {-1, +1};
                for (int s : sides)
                {
                    if ((s < 0 && !allowLeft) || (s > 0 && !allowRight)) continue;
                    const glm::vec3 shoulderW = charPos + glm::vec3(0.0f, 1.42f * sc, 0.0f) + charRight * (static_cast<float>(s) * 0.19f * sc);
                    const glm::vec3 hipRefBase = charPos + glm::vec3(0.0f, 0.96f * sc, 0.0f) +
                                                 charRight * (static_cast<float>(s) * 0.24f * sc);

                    for (const StaticHandrail& rail : handrails)
                    {
                        if (rail.points.size() < 2) continue;
                        auto projectOnRail = [&](const glm::vec3& queryPt, size_t& outSeg, float& outT, glm::vec3& outPt)
                        {
                            float bestD2 = std::numeric_limits<float>::max();
                            outSeg = 0;
                            outT = 0.0f;
                            outPt = rail.points.front();
                            for (size_t i = 0; i + 1 < rail.points.size(); ++i)
                            {
                                const glm::vec3& a = rail.points[i];
                                const glm::vec3& b = rail.points[i + 1];
                                const glm::vec3 ab = b - a;
                                const float ab2 = glm::dot(ab, ab);
                                const float t = (ab2 > 1e-6f) ? std::clamp(glm::dot(queryPt - a, ab) / ab2, 0.0f, 1.0f) : 0.0f;
                                const glm::vec3 p = a + ab * t;
                                const float d2 = glm::dot(queryPt - p, queryPt - p);
                                if (d2 < bestD2)
                                {
                                    bestD2 = d2;
                                    outSeg = i;
                                    outT = t;
                                    outPt = p;
                                }
                            }
                        };

                        size_t preSeg = 0;
                        float preT = 0.0f;
                        glm::vec3 prePt(0.0f);
                        projectOnRail(hipRefBase, preSeg, preT, prePt);
                        const glm::vec3 preAB = rail.points[preSeg + 1] - rail.points[preSeg];
                        const float preLen = glm::length(preAB);
                        if (preLen < 1e-4f) continue;
                        glm::vec3 preDir = preAB / preLen;
                        if (glm::dot(preDir, charFwd) < 0.0f) preDir = -preDir;
                        const float slopeLeadDist =
                                (preDir.y < -0.10f) ? (-0.02f * sc) : ((preDir.y > 0.10f) ? baseLeadDist : (0.14f * sc));
                        const glm::vec3 refPt = hipRefBase + charFwd * slopeLeadDist;

                        size_t bestSeg = 0;
                        float bestT = 0.0f;
                        glm::vec3 bestPt(0.0f);
                        projectOnRail(refPt, bestSeg, bestT, bestPt);

                        // Reject strictly past either rail endpoint (> 4 cm beyond P0 or Pn — zero rubber-band!).
                        const glm::vec3 segAB = rail.points[bestSeg + 1] - rail.points[bestSeg];
                        const float segLen = glm::length(segAB);
                        if (segLen < 1e-4f) continue;
                        const glm::vec3 segDir = segAB / segLen;
                        if (bestSeg == 0)
                        {
                            const float signedDistStart = glm::dot(refPt - rail.points.front(), segDir);
                            if (signedDistStart < -0.04f * sc) continue;
                        }
                        if (bestSeg + 2 == rail.points.size())
                        {
                            const float signedDistEnd = glm::dot(refPt - rail.points.back(), segDir);
                            if (signedDistEnd > +0.04f * sc) continue;
                        }

                        // Smooth tangent across interior bends (e.g. 28.9 deg stair slope -> 0 deg top landing).
                        glm::vec3 tangent = segDir;
                        constexpr float kCornerBlendM = 0.14f;
                        if (bestSeg > 0 && bestT * segLen < kCornerBlendM)
                        {
                            const glm::vec3 prevAB = rail.points[bestSeg] - rail.points[bestSeg - 1];
                            if (glm::length(prevAB) > 1e-4f)
                            {
                                const float u = std::clamp(bestT * segLen / kCornerBlendM, 0.0f, 1.0f);
                                const float w = 0.5f + 0.5f * (u * u * (3.0f - 2.0f * u));
                                tangent = glm::normalize(glm::mix(glm::normalize(prevAB), segDir, w));
                            }
                        }
                        else if (bestSeg + 2 < rail.points.size() && (1.0f - bestT) * segLen < kCornerBlendM)
                        {
                            const glm::vec3 nextAB = rail.points[bestSeg + 2] - rail.points[bestSeg + 1];
                            if (glm::length(nextAB) > 1e-4f)
                            {
                                const float u = std::clamp((1.0f - bestT) * segLen / kCornerBlendM, 0.0f, 1.0f);
                                const float w = 0.5f + 0.5f * (u * u * (3.0f - 2.0f * u));
                                tangent = glm::normalize(glm::mix(glm::normalize(nextAB), segDir, w));
                            }
                        }

                        const glm::vec3 toRailXZ(bestPt.x - charPos.x, 0.0f, bestPt.z - charPos.z);
                        const float latDist = glm::length(toRailXZ);
                        const float maxLat = (preferredSide == s) ? (0.60f * sc) : (0.56f * sc);
                        if (latDist < 0.20f * sc || latDist > maxLat) continue;
                        if (glm::dot(toRailXZ / latDist, charRight * static_cast<float>(s)) < 0.42f) continue;

                        if (bestPt.y < charPos.y + 0.62f * sc || bestPt.y > charPos.y + 1.28f * sc) continue;

                        glm::vec3 railHoriz(tangent.x, 0.0f, tangent.z);
                        const float hLen = glm::length(railHoriz);
                        if (hLen < 1e-4f) continue;
                        railHoriz /= hLen;
                        if (std::fabs(glm::dot(railHoriz, charFwd)) < 0.48f) continue;

                        glm::vec3 railFwd = (glm::dot(tangent, charFwd) >= 0.0f) ? tangent : -tangent;
                        glm::vec3 railUp = glm::vec3(0.0f, 1.0f, 0.0f) - railFwd * glm::dot(glm::vec3(0.0f, 1.0f, 0.0f), railFwd);
                        railUp = (glm::length(railUp) > 1e-4f) ? glm::normalize(railUp) : glm::vec3(0.0f, 1.0f, 0.0f);

                        const glm::vec3 contactTop = bestPt + glm::vec3(0.0f, rail.tubeRadius, 0.0f);
                        const glm::quat candHandRot = BuildHandrailHandRotWorld(s > 0, railFwd, railUp);
                        const glm::vec3 localPalmOff = (s > 0) ? glm::vec3(-0.030f, 0.088f, 0.0f) : glm::vec3(+0.030f, 0.088f, 0.0f);
                        const glm::vec3 wristGoal = contactTop - candHandRot * (localPalmOff * sc);
                        const float wristReach = glm::length(wristGoal - shoulderW);
                        if (wristReach > 0.58f * sc) continue;

                        const float crownDist = glm::length(contactTop - shoulderW);
                        if (hasTerrain && crownDist > 0.14f * sc)
                        {
                            TerrainRayHit blockHit;
                            const glm::vec3 seg = contactTop - shoulderW;
                            const glm::vec3 rayEnd = shoulderW + seg * ((crownDist - 0.09f * sc) / crownDist);
                            if (col->RayCastTerrain(shoulderW, rayEnd, blockHit, false) && blockHit.hit && blockHit.fraction < 0.90f)
                            {
                                continue;
                            }
                        }

                        const float score = latDist - ((preferredSide == s) ? (0.06f * sc) : 0.0f);
                        if (score < bestScore)
                        {
                            bestScore = score;
                            outSide = s;
                            outContactTop = contactTop;
                            outRailFwd = railFwd;
                            outRailUp = railUp;
                            found = true;
                        }
                    }
                }
                return found;
            }

            // Fallback (1C): Generalized top-down sphere-cast rail probe when no authored RAIL_ metadata exists nearby.
            if (!hasTerrain)
            {
                return false;
            }
            const float leadDist = baseLeadDist;
            const int sides[2] = {-1, +1};
            const float latOffsets[3] = {0.34f, 0.44f, 0.52f};
            for (int s : sides)
            {
                if ((s < 0 && !allowLeft) || (s > 0 && !allowRight)) continue;
                const glm::vec3 shoulderW = charPos + glm::vec3(0.0f, 1.42f * sc, 0.0f) + charRight * (static_cast<float>(s) * 0.19f * sc);
                for (float latOff : latOffsets)
                {
                    const glm::vec3 probeXZ = charPos + charRight * (static_cast<float>(s) * latOff * sc) + charFwd * leadDist;
                    const glm::vec3 castFrom(probeXZ.x, charPos.y + 1.32f * sc, probeXZ.z);
                    const glm::vec3 castTo(probeXZ.x, charPos.y + 0.68f * sc, probeXZ.z);
                    TerrainRayHit hitC;
                    if (!col->SphereCastTerrain(castFrom, castTo, 0.055f * sc, hitC, false) || !hitC.hit || hitC.normal.y < 0.55f)
                    {
                        continue;
                    }
                    if (hitC.point.y < charPos.y + 0.68f * sc || hitC.point.y > charPos.y + 1.24f * sc)
                    {
                        continue;
                    }
                    TerrainRayHit hitF, hitB;
                    const glm::vec3 fwdOff = charFwd * (0.14f * sc);
                    const bool okF = col->SphereCastTerrain(castFrom + fwdOff, castTo + fwdOff, 0.055f * sc, hitF, false) &&
                                     hitF.hit && hitF.normal.y >= 0.55f && std::fabs(hitF.point.y - hitC.point.y) <= 0.12f * sc;
                    const bool okB = col->SphereCastTerrain(castFrom - fwdOff, castTo - fwdOff, 0.055f * sc, hitB, false) &&
                                     hitB.hit && hitB.normal.y >= 0.55f && std::fabs(hitB.point.y - hitC.point.y) <= 0.12f * sc;
                    if (!okF || !okB)
                    {
                        continue;
                    }
                    const float reachDist = glm::length(hitC.point - shoulderW);
                    if (reachDist > 0.60f * sc)
                    {
                        continue;
                    }
                    const glm::vec3 railFwd = glm::normalize(hitF.point - hitB.point);
                    glm::vec3 railUp = hitC.normal - railFwd * glm::dot(hitC.normal, railFwd);
                    railUp = (glm::length(railUp) > 1e-4f) ? glm::normalize(railUp) : glm::vec3(0.0f, 1.0f, 0.0f);
                    const float score = latOff * sc - ((preferredSide == s) ? (0.06f * sc) : 0.0f);
                    if (score < bestScore)
                    {
                        bestScore = score;
                        outSide = s;
                        outContactTop = hitC.point;
                        outRailFwd = railFwd;
                        outRailUp = railUp;
                        found = true;
                    }
                }
            }
            return found;
        }

        class HandrailInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Handrail; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& /*st*/,
                                            const InteractionContext& /*ctx*/) const override
            {
                // Place cleanly at the foot of Station 09 stairs aligned with the right handrail, ready to walk straight up.
                return glm::vec3(+0.38f, 0.0f, +1.35f);
            }

            bool ValidateAndPrepareStart(ModelInstance& inst,
                                         const StaticIKStation& /*st*/,
                                         bool /*autoTriggered*/,
                                         int /*propIndex*/,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& /*outWarp*/,
                                         bool& outWantWarp) const override
            {
                bool isArmed = false;
                bool isAiming = false;
                float speed = 0.0f;
                QueryArmedAimState(inst, ctx.characters, isArmed, isAiming, speed);
                const bool allowRailL = !isAiming;
                const bool allowRailR = !isArmed && !isAiming;

                int side = 0;
                glm::vec3 cTop(0.0f), rFwd(0.0f, 0.0f, -1.0f), rUp(0.0f, 1.0f, 0.0f);
                if (!ProbeContextualHandrail(
                            inst, ctx.handrails, ctx.collision, 0, 0.0f, allowRailL, allowRailR,
                            side, cTop, rFwd, rUp))
                {
                    return false;
                }

                auto& hs = outState.payload.emplace<HandrailState>();
                outWantWarp = false;
                outState.rootControlled = false;
                outState.primarySlotName.clear();
                outState.phase = InteractionPhase::Hold;
                hs.side = side;
                outState.anchorWorld = cTop;
                outState.surfaceNormalWorld = rUp;
                if (side > 0)
                {
                    hs.posR = cTop;
                    hs.fwdR = rFwd;
                    hs.upR = rUp;
                    hs.validR = true;
                    hs.weightR = 0.05f;
                }
                else
                {
                    hs.posL = cTop;
                    hs.fwdL = rFwd;
                    hs.upL = rUp;
                    hs.validL = true;
                    hs.weightL = 0.05f;
                }
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& /*ctx*/) const override
            {
                HandrailState* hs = state.Handrail();
                if (hs == nullptr) return;
                if (hs->side > 0)
                {
                    hs->fingerGripClipR = PlayClipOnSlot(inst, "RightHandFingers", "Grip_CaseHandle_R", false, 0.12f, 0.16f, false, true, 0.0f);
                    ScrubHandFingersClosure(inst, "RightHandFingers", hs->fingerGripClipR, 0.06f);
                }
                else
                {
                    hs->fingerGripClipL = PlayClipOnSlot(inst, "LeftHandFingers", "Grip_CaseHandle_L", false, 0.12f, 0.16f, false, true, 0.0f);
                    ScrubHandFingersClosure(inst, "LeftHandFingers", hs->fingerGripClipL, 0.06f);
                }
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                HandrailState* hs = act.Handrail();
                if (hs == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                const float dt = in.dt;
                const glm::vec3 pos = inst.GetWorldPosition();
                const float posSpeed = (act.hasPrevCharPos && dt > 1e-4f)
                                               ? (glm::length(glm::vec2(pos.x - act.prevCharPos.x, pos.z - act.prevCharPos.z)) / dt)
                                               : 0.0f;
                act.prevCharPos = pos;
                act.hasPrevCharPos = true;
                const float horizSpeed = std::max(in.ctrlSpeed, posSpeed);

                const AnimGraphInstance* gCur = inst.GetGraph();
                const bool isAirborneNow = (gCur != nullptr && gCur->IKTargets().isAirborne);
                const bool allowRailL = !in.isAiming;
                const bool allowRailR = !in.isArmed && !in.isAiming;

                float targetWL = 0.0f;
                float targetWR = 0.0f;

                if (!isAirborneNow)
                {
                    int hitSide = 0;
                    glm::vec3 cTop(0.0f), rFwd(0.0f, 0.0f, -1.0f), rUp(0.0f, 1.0f, 0.0f);
                    if (ProbeContextualHandrail(
                                inst, ctx.handrails, ctx.collision, hs->side, horizSpeed, allowRailL, allowRailR,
                                hitSide, cTop, rFwd, rUp))
                    {
                        hs->side = hitSide;
                        act.anchorWorld = cTop;
                        act.surfaceNormalWorld = rUp;
                        if (hitSide > 0)
                        {
                            if (!hs->validR)
                            {
                                hs->posR = cTop;
                                hs->fwdR = rFwd;
                                hs->upR = rUp;
                                hs->validR = true;
                            }
                            else
                            {
                                hs->posR = DampVec3(hs->posR, cTop, 0.035f, dt);
                                hs->fwdR = glm::normalize(DampVec3(hs->fwdR, rFwd, 0.045f, dt));
                                hs->upR = glm::normalize(DampVec3(hs->upR, rUp, 0.045f, dt));
                            }
                            if (hs->fingerGripClipR < 0)
                            {
                                hs->fingerGripClipR = PlayClipOnSlot(inst, "RightHandFingers", "Grip_CaseHandle_R", false, 0.12f, 0.16f, false, true, 0.0f);
                            }
                            targetWR = 1.0f;
                        }
                        else
                        {
                            if (!hs->validL)
                            {
                                hs->posL = cTop;
                                hs->fwdL = rFwd;
                                hs->upL = rUp;
                                hs->validL = true;
                            }
                            else
                            {
                                hs->posL = DampVec3(hs->posL, cTop, 0.035f, dt);
                                hs->fwdL = glm::normalize(DampVec3(hs->fwdL, rFwd, 0.045f, dt));
                                hs->upL = glm::normalize(DampVec3(hs->upL, rUp, 0.045f, dt));
                            }
                            if (hs->fingerGripClipL < 0)
                            {
                                hs->fingerGripClipL = PlayClipOnSlot(inst, "LeftHandFingers", "Grip_CaseHandle_L", false, 0.12f, 0.16f, false, true, 0.0f);
                            }
                            targetWL = 1.0f;
                        }
                    }
                }

                hs->weightL = DampFloat(hs->weightL, targetWL, (targetWL > hs->weightL) ? 0.09f : 0.065f, dt);
                hs->weightR = DampFloat(hs->weightR, targetWR, (targetWR > hs->weightR) ? 0.09f : 0.065f, dt);
                act.handWeight = std::max(hs->weightL, hs->weightR);

                if (hs->fingerGripClipL >= 0)
                {
                    ScrubHandFingersClosure(inst, "LeftHandFingers", hs->fingerGripClipL, glm::mix(0.06f, 0.44f, hs->weightL));
                }
                if (hs->fingerGripClipR >= 0)
                {
                    ScrubHandFingersClosure(inst, "RightHandFingers", hs->fingerGripClipR, glm::mix(0.06f, 0.44f, hs->weightR));
                }

                if (act.elapsedSec > 0.15f && hs->weightL < 0.01f && hs->weightR < 0.01f)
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
                const HandrailState* hs = act.Handrail();
                if (hs == nullptr) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(1e-4f, inst.GetScale());
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);

                targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.28f);
                if (hs->validL && hs->weightL > 1e-3f)
                {
                    const glm::quat qHandL = BuildHandrailHandRotWorld(false, hs->fwdL, hs->upL);
                    const glm::vec3 wristGoalL = hs->posL - qHandL * (glm::vec3(+0.030f, 0.088f, 0.0f) * sc);
                    const glm::vec3 rPoleL =
                            charPos + glm::vec3(0.0f, 1.18f * sc, 0.0f) - charRight * (0.38f * sc) - charFwd * (0.34f * sc);
                    targetCtx.targets["HandL"] = BuildPropGraspTarget(wristGoalL, qHandL, true, hs->weightL, rPoleL, true);
                }
                if (hs->validR && hs->weightR > 1e-3f)
                {
                    const glm::quat qHandR = BuildHandrailHandRotWorld(true, hs->fwdR, hs->upR);
                    const glm::vec3 wristGoalR = hs->posR - qHandR * (glm::vec3(-0.030f, 0.088f, 0.0f) * sc);
                    const glm::vec3 rPoleR =
                            charPos + glm::vec3(0.0f, 1.18f * sc, 0.0f) + charRight * (0.38f * sc) - charFwd * (0.34f * sc);
                    targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoalR, qHandR, true, hs->weightR, rPoleR, true);
                }
            }
        };
    } // namespace

    bool TryAutoHandrailProbe(ModelInstance& inst,
                              const std::vector<StaticHandrail>& handrails,
                              CollisionSystem& col,
                              float ctrlSpeed,
                              bool allowLeft,
                              bool allowRight)
    {
        int side = 0;
        glm::vec3 cTop(0.0f), rFwd(0.0f, 0.0f, -1.0f), rUp(0.0f, 1.0f, 0.0f);
        return ProbeContextualHandrail(inst, handrails, &col, 0, ctrlSpeed, allowLeft, allowRight, side, cTop, rFwd, rUp);
    }

    std::unique_ptr<IInteractionHandler> CreateHandrailInteractionHandler()
    {
        return std::make_unique<HandrailInteractionHandler>();
    }
} // namespace RAnimation
