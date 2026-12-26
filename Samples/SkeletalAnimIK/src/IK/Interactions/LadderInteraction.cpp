#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <glm/gtc/constants.hpp>

#include <IK/HandReach.h>
#include <IK/IKInteractionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <Model/ModelInstance.h>
#include <Collision/CollisionSystem.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        // Station 10 (2A): Calibrated overhand horizontal ladder rung grip for BOTH hand_l and hand_r!
        glm::quat BuildLadderRungHandRotWorld(bool isRightHand, const glm::vec3& frontNormal)
        {
            const glm::vec3 fn = (glm::length(frontNormal) > 1e-4f)
                                         ? glm::normalize(glm::vec3(frontNormal.x, 0.0f, frontNormal.z))
                                         : glm::vec3(0.0f, 0.0f, 1.0f);
            const glm::vec3 intoLadder = -fn;
            const glm::vec3 u(0.0f, 1.0f, 0.0f);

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
                return makeBasis(+0.78f * u - 0.62f * intoLadder, +0.62f * u + 0.78f * intoLadder);
            }
            return makeBasis(-0.78f * u + 0.62f * intoLadder, +0.62f * u + 0.78f * intoLadder);
        }

        // Station 10 (3A): Vertical side-stile slide grip (palms inward wrapping outer stiles, thumbs UP).
        glm::quat BuildLadderStileHandRotWorld(const glm::vec3& frontNormal)
        {
            const glm::vec3 fn = (glm::length(frontNormal) > 1e-4f)
                                         ? glm::normalize(glm::vec3(frontNormal.x, 0.0f, frontNormal.z))
                                         : glm::vec3(0.0f, 0.0f, 1.0f);
            const glm::vec3 intoLadder = -fn;
            const glm::vec3 u(0.0f, 1.0f, 0.0f);
            const glm::vec3 r = glm::normalize(glm::cross(intoLadder, u));
            const glm::vec3 bx = r;
            const glm::vec3 by = glm::normalize(intoLadder * 0.96f + u * 0.28f);
            const glm::vec3 bz = glm::normalize(glm::cross(bx, by));
            return glm::normalize(glm::quat_cast(glm::mat3(bx, by, bz)));
        }

        struct LadderLimbPose
        {
            glm::vec3 handLPos{0.0f};
            glm::vec3 handRPos{0.0f};
            glm::vec3 footLPos{0.0f};
            glm::vec3 footRPos{0.0f};
            float handWeightL = 1.0f;
            float handWeightR = 1.0f;
            float footWeightL = 1.0f;
            float footWeightR = 1.0f;
            float stileAlphaL = 0.0f;
            float stileAlphaR = 0.0f;
            float handLArc = 0.0f;
            float handRArc = 0.0f;
            bool preserveGroundFootIK = false;
        };

        // Station 10 (2A + 3A): Unified, C1-continuous 4-limb ladder choreography across ALL 5 stages.
        LadderLimbPose EvaluateLadderLimbPose(const LadderState& ls, float charY, float scale)
        {
            LadderLimbPose out;
            const glm::vec3 fn = (glm::length(ls.frontNormal) > 1e-4f)
                                         ? glm::normalize(glm::vec3(ls.frontNormal.x, 0.0f, ls.frontNormal.z))
                                         : glm::vec3(0.0f, 0.0f, 1.0f);
            const glm::vec3 intoLadder = -fn;
            const glm::vec3 ladRight = glm::normalize(glm::cross(intoLadder, glm::vec3(0.0f, 1.0f, 0.0f)));
            const float rungSp = std::max(0.15f, ls.rungSpacing);
            const float halfGripX = std::clamp(0.36f * ls.width, 0.14f, 0.24f);
            const float halfFootX = std::clamp(0.28f * ls.width, 0.11f, 0.18f);
            const float halfStileX = 0.5f * ls.width;
            const int maxRungIdx = std::max(
                    2, static_cast<int>(std::round((ls.topCenter.y - ls.bottomCenter.y) / rungSp)));
            const glm::vec3 baseXZ(ls.bottomCenter.x, 0.0f, ls.bottomCenter.z);
            const float footUp = ls.rungRadius + 0.098f * scale;
            const float ankleH = 0.104f * scale;
            const float bottomFloorY = std::max(0.0f, ls.bottomCenter.y - rungSp);
            const float stileTopY = ls.topCenter.y + 0.54f * scale;

            auto rungY = [&](int idx) -> float
            {
                const int clamped = std::clamp(idx, 0, maxRungIdx);
                return ls.bottomCenter.y + static_cast<float>(clamped) * rungSp;
            };
            auto footOnRung = [&](int idx, bool isRight, float arcOut = 0.0f) -> glm::vec3
            {
                const float sgn = isRight ? 1.0f : -1.0f;
                return baseXZ + glm::vec3(0.0f, rungY(idx) + footUp, 0.0f) +
                       ladRight * (sgn * halfFootX) + fn * ((0.095f + arcOut * 0.090f) * scale);
            };
            auto handOnStile = [&](float y, bool isRight) -> glm::vec3
            {
                const float sgn = isRight ? 1.0f : -1.0f;
                const float yc = std::clamp(y, ls.bottomCenter.y + 0.30f, stileTopY);
                return baseXZ + glm::vec3(0.0f, yc, 0.0f) +
                       ladRight * (sgn * (halfStileX + 0.010f)) + fn * (0.016f * scale);
            };
            auto handForVirtualRung = [&](int idx, bool isRight, float& outStile) -> glm::vec3
            {
                const float sgn = isRight ? 1.0f : -1.0f;
                if (idx <= maxRungIdx)
                {
                    outStile = 0.0f;
                    return baseXZ + glm::vec3(0.0f, rungY(idx), 0.0f) + ladRight * (sgn * halfGripX);
                }
                outStile = 1.0f;
                const float y = std::min(stileTopY, ls.bottomCenter.y + static_cast<float>(idx) * rungSp);
                return handOnStile(y, isRight);
            };
            auto arcStepOverTopRung = [&](const glm::vec3& fromP, const glm::vec3& toP, float t, float clearY) -> glm::vec3
            {
                const float s = SmoothStep01(t);
                const float lift = std::sin(glm::pi<float>() * std::clamp(t, 0.0f, 1.0f));
                glm::vec3 p = glm::mix(fromP, toP, s);
                const float minArcY = std::max(p.y, clearY);
                p.y = glm::mix(p.y, minArcY, lift);
                return p;
            };

            if (ls.stage == 0)
            {
                if (!ls.topMount)
                {
                    const float u = std::clamp(ls.stageElapsedSec / 0.48f, 0.0f, 1.0f);
                    float stL = 0.0f, stR = 0.0f;
                    out.handLPos = handForVirtualRung(4, false, stL);
                    out.handRPos = handForVirtualRung(5, true, stR);
                    out.stileAlphaL = stL;
                    out.stileAlphaR = stR;
                    out.handWeightL = SmoothStep01(u / 0.36f);
                    out.handWeightR = SmoothStep01(u / 0.36f);

                    if (u < 0.36f)
                    {
                        out.preserveGroundFootIK = true;
                        out.footWeightL = 0.0f;
                        out.footWeightR = 0.0f;
                        return out;
                    }

                    const glm::vec3 floorL = baseXZ + glm::vec3(0.0f, bottomFloorY + ankleH, 0.0f) -
                                             ladRight * halfFootX + fn * (0.30f * scale);
                    const glm::vec3 floorR = baseXZ + glm::vec3(0.0f, bottomFloorY + ankleH, 0.0f) +
                                             ladRight * halfFootX + fn * (0.30f * scale);
                    const glm::vec3 rungL = footOnRung(1, false);
                    const glm::vec3 rungR = footOnRung(0, true);

                    const float tR = std::clamp((u - 0.36f) / 0.34f, 0.0f, 1.0f);
                    const float tL = std::clamp((u - 0.54f) / 0.46f, 0.0f, 1.0f);
                    out.footRPos = glm::mix(floorR, rungR, SmoothStep01(tR)) +
                                   (glm::vec3(0.0f, 0.09f * scale, 0.0f) + fn * (0.06f * scale)) * std::sin(glm::pi<float>() * tR);
                    out.footLPos = glm::mix(floorL, rungL, SmoothStep01(tL)) +
                                   (glm::vec3(0.0f, 0.11f * scale, 0.0f) + fn * (0.08f * scale)) * std::sin(glm::pi<float>() * tL);
                    out.footWeightR = SmoothStep01((u - 0.36f) / 0.12f);
                    out.footWeightL = SmoothStep01((u - 0.36f) / 0.12f);
                    return out;
                }
                else
                {
                    const float u = std::clamp(ls.stageElapsedSec / 1.28f, 0.0f, 1.0f);
                    const float deckY = ls.mountStartPos.y;
                    const float topRungClearY = ls.topCenter.y + 0.24f * scale;
                    const glm::vec3 deckL = baseXZ + glm::vec3(0.0f, deckY + ankleH, 0.0f) -
                                            ladRight * halfFootX - fn * (0.44f * scale);
                    const glm::vec3 deckR = baseXZ + glm::vec3(0.0f, deckY + ankleH, 0.0f) +
                                            ladRight * halfFootX - fn * (0.28f * scale);
                    const int topFootLIdx = std::max(1, maxRungIdx - 2);
                    const int topFootRIdx = std::max(0, maxRungIdx - 3);
                    const glm::vec3 rungL = footOnRung(topFootLIdx, false);
                    const glm::vec3 rungR = footOnRung(topFootRIdx, true);

                    const float hSlide = SmoothStep01((u - 0.70f) / 0.30f);
                    out.handLPos = handOnStile(glm::mix(stileTopY, ls.topCenter.y + 0.30f * scale, hSlide), false);
                    out.handRPos = handOnStile(stileTopY, true);
                    out.stileAlphaL = 1.0f;
                    out.stileAlphaR = 1.0f;
                    const float hw = SmoothStep01((u - 0.36f) / 0.16f);
                    out.handWeightL = hw;
                    out.handWeightR = hw;

                    if (u < 0.38f)
                    {
                        out.preserveGroundFootIK = true;
                        out.footWeightL = 0.0f;
                        out.footWeightR = 0.0f;
                        return out;
                    }

                    const float fw = SmoothStep01((u - 0.38f) / 0.10f);
                    out.footWeightL = fw;
                    out.footWeightR = fw;
                    if (u < 0.72f)
                    {
                        const float tL = (u - 0.38f) / 0.34f;
                        out.footRPos = deckR;
                        out.footLPos = arcStepOverTopRung(deckL, rungL, tL, topRungClearY);
                    }
                    else
                    {
                        const float tR = (u - 0.72f) / 0.28f;
                        out.footLPos = rungL;
                        out.footRPos = arcStepOverTopRung(deckR, rungR, tR, topRungClearY);
                    }
                    return out;
                }
            }

            if (ls.stage == 2)
            {
                const float u = std::clamp(ls.stageElapsedSec / std::max(0.1f, ls.dismountDur), 0.0f, 1.0f);
                const float deckY = ls.mountEndPos.y;
                const float topRungClearY = ls.topCenter.y + 0.24f * scale;
                const int topFootLIdx = std::max(1, maxRungIdx - 2);
                const int topFootRIdx = std::max(0, maxRungIdx - 3);
                const glm::vec3 rungL = footOnRung(topFootLIdx, false);
                const glm::vec3 rungR = footOnRung(topFootRIdx, true);
                const glm::vec3 deckR = baseXZ + glm::vec3(0.0f, deckY + ankleH, 0.0f) +
                                        ladRight * halfFootX - fn * (0.28f * scale);
                const glm::vec3 deckL = baseXZ + glm::vec3(0.0f, deckY + ankleH, 0.0f) -
                                        ladRight * halfFootX - fn * (0.46f * scale);

                const float hUp = SmoothStep01(u / 0.38f);
                out.handLPos = handOnStile(glm::mix(ls.topCenter.y + 0.30f * scale, stileTopY, hUp), false);
                out.handRPos = handOnStile(stileTopY, true);
                out.stileAlphaL = 1.0f;
                out.stileAlphaR = 1.0f;
                const float hw = 1.0f - SmoothStep01((u - 0.62f) / 0.26f);
                out.handWeightL = hw;
                out.handWeightR = hw;

                const float fw = 1.0f - SmoothStep01((u - 0.84f) / 0.16f);
                out.footWeightL = fw;
                out.footWeightR = fw;
                if (u < 0.46f)
                {
                    const float tR = u / 0.46f;
                    out.footLPos = rungL;
                    out.footRPos = arcStepOverTopRung(rungR, deckR, tR, topRungClearY);
                }
                else
                {
                    const float tL = std::clamp((u - 0.46f) / 0.38f, 0.0f, 1.0f);
                    out.footRPos = deckR;
                    out.footLPos = arcStepOverTopRung(rungL, deckL, tL, topRungClearY);
                }
                return out;
            }

            if (ls.stage == 3)
            {
                const float u = std::clamp(ls.stageElapsedSec / std::max(0.1f, ls.dismountDur), 0.0f, 1.0f);
                float stL = 0.0f, stR = 0.0f;
                out.handLPos = handForVirtualRung(4, false, stL);
                out.handRPos = handForVirtualRung(5, true, stR);
                out.stileAlphaL = stL;
                out.stileAlphaR = stR;
                const float hw = 1.0f - SmoothStep01(u / 0.52f);
                out.handWeightL = hw;
                out.handWeightR = hw;

                const glm::vec3 rungL = footOnRung(1, false);
                const glm::vec3 rungR = footOnRung(0, true);
                const glm::vec3 floorL = baseXZ + glm::vec3(0.0f, ls.mountEndPos.y + ankleH, 0.0f) -
                                         ladRight * halfFootX + fn * (0.58f * scale);
                const glm::vec3 floorR = baseXZ + glm::vec3(0.0f, ls.mountEndPos.y + ankleH, 0.0f) +
                                         ladRight * halfFootX + fn * (0.58f * scale);
                const float tL = std::clamp(u / 0.56f, 0.0f, 1.0f);
                const float tR = std::clamp((u - 0.38f) / 0.52f, 0.0f, 1.0f);
                out.footLPos = glm::mix(rungL, floorL, SmoothStep01(tL)) +
                               (glm::vec3(0.0f, 0.08f * scale, 0.0f) + fn * (0.06f * scale)) * std::sin(glm::pi<float>() * tL);
                out.footRPos = glm::mix(rungR, floorR, SmoothStep01(tR)) +
                               (glm::vec3(0.0f, 0.07f * scale, 0.0f) + fn * (0.05f * scale)) * std::sin(glm::pi<float>() * tR);
                const float fw = 1.0f - SmoothStep01((u - 0.80f) / 0.20f);
                out.footWeightL = fw;
                out.footWeightR = fw;
                return out;
            }

            if (ls.sliding)
            {
                const float handY = std::clamp(charY + 1.38f * scale, ls.bottomCenter.y + 0.30f, stileTopY);
                const float footY = std::clamp(charY + 0.04f * scale, ls.bottomCenter.y - 0.12f, ls.topCenter.y - 0.70f);
                out.handLPos = handOnStile(handY, false);
                out.handRPos = handOnStile(handY, true);
                out.stileAlphaL = 1.0f;
                out.stileAlphaR = 1.0f;
                out.footLPos = baseXZ + glm::vec3(0.0f, footY + ankleH, 0.0f) - ladRight * (halfStileX - 0.05f) + fn * (0.14f * scale);
                out.footRPos = baseXZ + glm::vec3(0.0f, footY + ankleH, 0.0f) + ladRight * (halfStileX - 0.05f) + fn * (0.14f * scale);
                return out;
            }

            const float p = std::max(0.0f, ls.progress);
            const int cycle = static_cast<int>(std::floor(p * 0.5f));
            const float u = p - 2.0f * static_cast<float>(cycle);

            if (u < 1.0f)
            {
                const float s = SmoothStep01(u);
                const float arc = std::sin(glm::pi<float>() * u);
                const int hl0 = 4 + 2 * cycle;
                const int hl1 = hl0 + 2;
                const int hr = 5 + 2 * cycle;
                const int fl = 1 + 2 * cycle;
                const int fr0 = 0 + 2 * cycle;
                const int fr1 = fr0 + 2;

                float stL0 = 0.0f, stL1 = 0.0f, stR = 0.0f;
                const glm::vec3 pHL0 = handForVirtualRung(hl0, false, stL0);
                const glm::vec3 pHL1 = handForVirtualRung(hl1, false, stL1);
                out.handLPos = glm::mix(pHL0, pHL1, s) + fn * (arc * 0.085f * scale);
                out.handRPos = handForVirtualRung(hr, true, stR);
                out.stileAlphaL = glm::mix(stL0, stL1, s);
                out.stileAlphaR = stR;
                out.handLArc = arc;
                out.handRArc = 0.0f;

                out.footLPos = footOnRung(fl, false);
                out.footRPos = glm::mix(footOnRung(fr0, true), footOnRung(fr1, true), s) + fn * (arc * 0.090f * scale);
            }
            else
            {
                const float v = u - 1.0f;
                const float s = SmoothStep01(v);
                const float arc = std::sin(glm::pi<float>() * v);
                const int hl = 6 + 2 * cycle;
                const int hr0 = 5 + 2 * cycle;
                const int hr1 = hr0 + 2;
                const int fl0 = 1 + 2 * cycle;
                const int fl1 = fl0 + 2;
                const int fr = 2 + 2 * cycle;

                float stL = 0.0f, stR0 = 0.0f, stR1 = 0.0f;
                const glm::vec3 pHR0 = handForVirtualRung(hr0, true, stR0);
                const glm::vec3 pHR1 = handForVirtualRung(hr1, true, stR1);
                out.handLPos = handForVirtualRung(hl, false, stL);
                out.handRPos = glm::mix(pHR0, pHR1, s) + fn * (arc * 0.085f * scale);
                out.stileAlphaL = stL;
                out.stileAlphaR = glm::mix(stR0, stR1, s);
                out.handLArc = 0.0f;
                out.handRArc = arc;

                out.footLPos = glm::mix(footOnRung(fl0, false), footOnRung(fl1, false), s) + fn * (arc * 0.090f * scale);
                out.footRPos = footOnRung(fr, true);
            }
            return out;
        }

        class LadderInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Ladder; }

            bool TryCustomTeleport(ModelInstance& inst,
                                   const StaticIKStation& /*st*/,
                                   const InteractionContext& ctx) const override
            {
                if (ctx.ladders.empty())
                {
                    return false;
                }
                const StaticLadder& lad = ctx.ladders.front();
                glm::vec3 tp = glm::vec3(lad.bottomCenter.x, 0.01f, lad.bottomCenter.z) + lad.frontNormal * 0.72f;
                if (ctx.collision != nullptr && ctx.collision->IsInitialized() && ctx.collision->HasTerrainMeshes())
                {
                    TerrainRayHit hit;
                    if (ctx.collision->RayCastTerrain(tp + glm::vec3(0, 1.2f, 0), tp - glm::vec3(0, 2.0f, 0), hit, false) && hit.hit)
                    {
                        tp.y = hit.point.y;
                    }
                }
                inst.SetTranslation(tp);
                glm::vec3 rot = inst.GetRotation();
                rot.y = glm::degrees(std::atan2(lad.frontNormal.x, lad.frontNormal.z));
                inst.SetRotation(rot);
                return true;
            }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& /*st*/,
                                            const InteractionContext& /*ctx*/) const override
            {
                return glm::vec3(0.0f, 0.0f, 0.75f);
            }

            bool EvaluateProximityTrigger(ModelInstance& inst,
                                          const StaticIKStation& st,
                                          float maxRange,
                                          const InteractionContext& ctx,
                                          int& outPropIndex,
                                          float& outDist) const override
            {
                const glm::vec3 pos = inst.GetWorldPosition();
                if (!ctx.ladders.empty())
                {
                    float minLadD = std::numeric_limits<float>::max();
                    for (const StaticLadder& lad : ctx.ladders)
                    {
                        const glm::vec3 ref = (pos.y >= lad.topCenter.y - 0.55f) ? lad.topCenter : lad.bottomCenter;
                        const float dl = glm::length(glm::vec2(ref.x - pos.x, ref.z - pos.z));
                        minLadD = std::min(minLadD, dl);
                    }
                    if (minLadD < maxRange)
                    {
                        outPropIndex = -1;
                        outDist = minLadD;
                        return true;
                    }
                    return false;
                }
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
                                         MotionWarpTarget& /*outWarp*/,
                                         bool& outWantWarp) const override
            {
                const glm::vec3 curPos = inst.GetWorldPosition();
                const float curYawRad = glm::radians(inst.GetRotation().y);
                const float charScale = std::max(1e-4f, inst.GetScale());

                StaticLadder lad;
                bool foundAuthored = false;
                float bestLadD = 3.5f;
                for (const StaticLadder& cand : ctx.ladders)
                {
                    const float d = glm::length(glm::vec2(cand.bottomCenter.x - curPos.x, cand.bottomCenter.z - curPos.z));
                    if (d < bestLadD)
                    {
                        bestLadD = d;
                        lad = cand;
                        foundAuthored = true;
                    }
                }
                if (!foundAuthored)
                {
                    lad.name = st.name;
                    lad.frontNormal = glm::vec3(0.0f, 0.0f, 1.0f);
                    lad.bottomCenter = glm::vec3(st.position.x, 0.306f, st.position.z);
                    lad.topCenter = glm::vec3(st.position.x, 2.406f, st.position.z);
                    lad.rungRadius = 0.019f;
                    lad.rungSpacing = 0.30f;
                    lad.width = 0.52f;
                    lad.topLandingDepth = 0.58f;
                }

                const float climbBaseY = std::max(0.0f, lad.bottomCenter.y + 0.02f * charScale);
                const float climbSpanY = std::max(0.60f, (lad.topCenter.y - 0.88f * charScale) - climbBaseY);
                const float maxProg = std::max(1.0f, std::round(climbSpanY / std::max(0.15f, lad.rungSpacing)));
                const bool isTopMount = (curPos.y >= lad.topCenter.y - 0.55f);

                const glm::vec3 fn = glm::normalize(glm::vec3(lad.frontNormal.x, 0.0f, lad.frontNormal.z));
                const float climbYawRad = std::atan2(fn.x, fn.z);
                const float startProg = isTopMount ? maxProg : 0.0f;
                const float startClimbY = climbBaseY + startProg * lad.rungSpacing;
                const glm::vec3 climbStandPos(
                        lad.bottomCenter.x + fn.x * (0.32f * charScale),
                        startClimbY,
                        lad.bottomCenter.z + fn.z * (0.32f * charScale));

                outWantWarp = false;
                outState.rootControlled = true;
                outState.usingRootMotion = false;
                outState.phase = InteractionPhase::Enter;
                outState.anchorWorld = lad.bottomCenter;
                outState.surfaceNormalWorld = fn;
                outState.targetYawRad = climbYawRad;
                outState.primarySlotName = "FullBody";

                auto& ls = outState.payload.emplace<LadderState>();
                ls.stage = 0;
                ls.topMount = isTopMount;
                ls.sliding = false;
                ls.dirMode = 0;
                ls.progress = startProg;
                ls.maxProgress = maxProg;
                ls.stageElapsedSec = 0.0f;
                ls.rungSpacing = lad.rungSpacing;
                ls.rungRadius = lad.rungRadius;
                ls.width = lad.width;
                ls.topLandingDepth = lad.topLandingDepth;
                ls.bottomCenter = lad.bottomCenter;
                ls.topCenter = lad.topCenter;
                ls.frontNormal = fn;
                ls.mountStartPos = curPos;
                ls.mountEndPos = climbStandPos;
                ls.mountStartYawRad = curYawRad;
                ls.mountEndYawRad = climbYawRad;
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& /*ctx*/) const override
            {
                LadderState* ls = state.Ladder();
                if (ls == nullptr) return;
                state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Idle_Loop", true, 0.14f, 0.18f, false, false);
                ls->fingerGripClipL = PlayClipOnSlot(inst, "LeftHandFingers", "Grip_CaseHandle_L", false, 0.14f, 0.16f, false, true, 0.0f);
                ls->fingerGripClipR = PlayClipOnSlot(inst, "RightHandFingers", "Grip_CaseHandle_R", false, 0.14f, 0.16f, false, true, 0.0f);
                ScrubHandFingersClosure(inst, "LeftHandFingers", ls->fingerGripClipL, 0.08f);
                ScrubHandFingersClosure(inst, "RightHandFingers", ls->fingerGripClipR, 0.08f);
            }

            bool OnRequestExit(ModelInstance& inst,
                               ActiveInteractionState& act,
                               const InteractionContext& ctx) const override
            {
                // #7: Match Space dismount — push cleanly +0.28 m off rungs before releasing capsule so Jolt never clips!
                if (const LadderState* ls = act.Ladder(); ls != nullptr && ls->stage == 1)
                {
                    const float sc = std::max(0.1f, inst.GetScale());
                    glm::vec3 fn(ls->frontNormal.x, 0.0f, ls->frontNormal.z);
                    fn = (glm::length(fn) > 1e-4f) ? glm::normalize(fn) : glm::vec3(0.0f, 0.0f, 1.0f);
                    inst.SetTranslation(inst.GetWorldPosition() + fn * (0.28f * sc));
                }
                ctx.system.StopInteraction(inst, ctx.collision);
                return true;
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                LadderState* ls = act.Ladder();
                if (ls == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                const float dt = in.dt;
                const float sc = std::max(0.1f, inst.GetScale());
                const bool isPossessed =
                        (ctx.characters == nullptr) ? true : IsPossessedPlayer(inst, ctx.characters);
                const glm::vec2 moveIn = isPossessed ? in.moveInput : glm::vec2(0.0f);
                const bool fastMod = isPossessed && in.fastMod;
                const bool jumpOut = isPossessed && in.jumpPressed;

                const glm::vec3 fn = (glm::length(ls->frontNormal) > 1e-4f)
                                             ? glm::normalize(glm::vec3(ls->frontNormal.x, 0.0f, ls->frontNormal.z))
                                             : glm::vec3(0.0f, 0.0f, 1.0f);
                const glm::vec3 ladRight = glm::normalize(glm::cross(-fn, glm::vec3(0.0f, 1.0f, 0.0f)));
                const float bottomFloorY = std::max(0.0f, ls->bottomCenter.y - ls->rungSpacing);
                const float climbBaseY = std::max(0.0f, ls->bottomCenter.y + 0.02f * sc);

                auto lerpYawRad = [](float a, float b, float t) -> float
                {
                    float d = b - a;
                    while (d > glm::pi<float>()) d -= glm::two_pi<float>();
                    while (d < -glm::pi<float>()) d += glm::two_pi<float>();
                    return a + d * t;
                };

                ls->stageElapsedSec += dt;

                if (ls->stage == 0)
                {
                    const float dur = ls->topMount ? 1.28f : 0.48f;
                    const float u = std::clamp(ls->stageElapsedSec / dur, 0.0f, 1.0f);
                    glm::vec3 curP;
                    float yawS = SmoothStep01(u);
                    if (ls->topMount)
                    {
                        const float deckY = ls->mountStartPos.y;
                        const glm::vec3 edgeTurnPos(
                                ls->topCenter.x - fn.x * (0.44f * sc),
                                deckY,
                                ls->topCenter.z - fn.z * (0.44f * sc));
                        const glm::vec3 stepOutPos(
                                ls->topCenter.x + fn.x * (0.14f * sc),
                                deckY - 0.28f * sc,
                                ls->topCenter.z + fn.z * (0.14f * sc));
                        if (u < 0.38f)
                        {
                            const float pA = SmoothStep01(u / 0.38f);
                            curP = glm::mix(ls->mountStartPos, edgeTurnPos, pA);
                            yawS = pA;
                        }
                        else if (u < 0.72f)
                        {
                            const float pB = SmoothStep01((u - 0.38f) / 0.34f);
                            curP = glm::mix(edgeTurnPos, stepOutPos, pB);
                            yawS = 1.0f;
                        }
                        else
                        {
                            const float pC = SmoothStep01((u - 0.72f) / 0.28f);
                            curP = glm::mix(stepOutPos, ls->mountEndPos, pC);
                            yawS = 1.0f;
                        }
                    }
                    else
                    {
                        const glm::vec3 baseFloorPos(
                                ls->mountEndPos.x,
                                ls->mountStartPos.y,
                                ls->mountEndPos.z);
                        if (u < 0.36f)
                        {
                            const float pA = SmoothStep01(u / 0.36f);
                            curP = glm::mix(ls->mountStartPos, baseFloorPos, pA);
                            yawS = pA;
                        }
                        else
                        {
                            const float pB = SmoothStep01((u - 0.36f) / 0.64f);
                            curP = glm::mix(baseFloorPos, ls->mountEndPos, pB);
                            yawS = 1.0f;
                        }
                    }
                    inst.SetTranslation(curP);
                    glm::vec3 rot = inst.GetRotation();
                    rot.y = glm::degrees(lerpYawRad(ls->mountStartYawRad, ls->mountEndYawRad, yawS));
                    inst.SetRotation(rot);

                    const LadderLimbPose lp = EvaluateLadderLimbPose(*ls, curP.y, sc);
                    act.handWeight = std::max(lp.handWeightL, lp.handWeightR);
                    ScrubHandFingersClosure(inst, "LeftHandFingers", ls->fingerGripClipL, glm::mix(0.08f, 0.88f, lp.handWeightL));
                    ScrubHandFingersClosure(inst, "RightHandFingers", ls->fingerGripClipR, glm::mix(0.08f, 0.88f, lp.handWeightR));

                    if (u >= 1.0f)
                    {
                        ls->stage = 1;
                        ls->stageElapsedSec = 0.0f;
                        act.phase = InteractionPhase::Hold;
                        act.handWeight = 1.0f;
                    }
                    return false;
                }

                if (ls->stage == 1)
                {
                    act.handWeight = 1.0f;
                    if (jumpOut)
                    {
                        const glm::vec3 curW = inst.GetWorldPosition();
                        inst.SetTranslation(curW + fn * (0.28f * sc));
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }

                    int desiredDir = 0;
                    if (moveIn.y > 0.15f)
                    {
                        ls->sliding = false;
                        ls->progress += 2.35f * moveIn.y * dt;
                        desiredDir = 1;
                    }
                    else if (moveIn.y < -0.15f && fastMod)
                    {
                        ls->sliding = true;
                        ls->progress += 8.8f * moveIn.y * dt;
                        desiredDir = 3;
                    }
                    else if (moveIn.y < -0.15f)
                    {
                        ls->sliding = false;
                        ls->progress += 2.35f * moveIn.y * dt;
                        desiredDir = 2;
                    }
                    else
                    {
                        ls->sliding = false;
                        const float restProg = std::clamp(std::round(ls->progress), 0.0f, ls->maxProgress);
                        ls->progress = DampFloat(ls->progress, restProg, 0.075f, dt);
                        desiredDir = 0;
                    }
                    ls->dirMode = desiredDir;

                    if (ls->progress >= ls->maxProgress && moveIn.y > 0.15f)
                    {
                        ls->progress = ls->maxProgress;
                        ls->sliding = false;
                        ls->stage = 2;
                        ls->stageElapsedSec = 0.0f;
                        ls->dismountDur = 1.05f;
                        act.phase = InteractionPhase::Exit;
                        ls->mountStartPos = inst.GetWorldPosition();
                        glm::vec3 topDest = ls->topCenter - fn * (ls->topLandingDepth * sc);
                        topDest.y = ls->topCenter.y - 0.006f;
                        if (in.hasTerrain)
                        {
                            TerrainRayHit th;
                            if (ctx.collision->RayCastTerrain(
                                        glm::vec3(topDest.x, ls->topCenter.y + 0.60f, topDest.z),
                                        glm::vec3(topDest.x, ls->topCenter.y - 0.60f, topDest.z),
                                        th,
                                        false) &&
                                th.hit && th.normal.y >= 0.70f)
                            {
                                topDest.y = th.point.y;
                            }
                        }
                        ls->mountEndPos = topDest;
                    }
                    else if (ls->progress <= 0.02f && moveIn.y < -0.15f)
                    {
                        ls->progress = 0.0f;
                        ls->sliding = false;
                        ls->stage = 3;
                        ls->stageElapsedSec = 0.0f;
                        ls->dismountDur = 0.44f;
                        act.phase = InteractionPhase::Exit;
                        ls->mountStartPos = inst.GetWorldPosition();
                        glm::vec3 botDest(
                                ls->bottomCenter.x + fn.x * (0.64f * sc),
                                bottomFloorY,
                                ls->bottomCenter.z + fn.z * (0.64f * sc));
                        if (in.hasTerrain)
                        {
                            TerrainRayHit bh;
                            if (ctx.collision->RayCastTerrain(
                                        glm::vec3(botDest.x, bottomFloorY + 0.80f, botDest.z),
                                        glm::vec3(botDest.x, bottomFloorY - 0.80f, botDest.z),
                                        bh,
                                        false) &&
                                bh.hit)
                            {
                                botDest.y = bh.point.y;
                            }
                        }
                        ls->mountEndPos = botDest;
                    }
                    else
                    {
                        ls->progress = std::clamp(ls->progress, 0.0f, ls->maxProgress);
                        const float curY = climbBaseY + ls->progress * ls->rungSpacing;
                        const float swayPhase = glm::pi<float>() * ls->progress;
                        const float latSway = ls->sliding ? 0.0f : (-std::sin(swayPhase) * 0.018f * sc);
                        inst.SetTranslation(
                                glm::vec3(ls->bottomCenter.x, curY, ls->bottomCenter.z) +
                                fn * (0.32f * sc) + ladRight * latSway);
                        glm::vec3 rot = inst.GetRotation();
                        rot.y = glm::degrees(ls->mountEndYawRad);
                        inst.SetRotation(rot);

                        const LadderLimbPose lp = EvaluateLadderLimbPose(*ls, curY, sc);
                        const float gripL = ls->sliding ? 0.62f : glm::mix(0.90f, 0.36f, lp.handLArc);
                        const float gripR = ls->sliding ? 0.62f : glm::mix(0.90f, 0.36f, lp.handRArc);
                        ScrubHandFingersClosure(inst, "LeftHandFingers", ls->fingerGripClipL, gripL);
                        ScrubHandFingersClosure(inst, "RightHandFingers", ls->fingerGripClipR, gripR);
                    }
                    return false;
                }

                if (ls->stage == 2)
                {
                    const float u = std::clamp(ls->stageElapsedSec / std::max(0.1f, ls->dismountDur), 0.0f, 1.0f);
                    const float deckY = ls->mountEndPos.y;
                    const glm::vec3 topLipPos(
                            ls->topCenter.x + fn.x * (0.14f * sc),
                            deckY - 0.24f * sc,
                            ls->topCenter.z + fn.z * (0.14f * sc));
                    const glm::vec3 onDeckPos(
                            ls->topCenter.x - fn.x * (0.46f * sc),
                            deckY,
                            ls->topCenter.z - fn.z * (0.46f * sc));
                    glm::vec3 curP;
                    if (u < 0.46f)
                    {
                        curP = glm::mix(ls->mountStartPos, topLipPos, SmoothStep01(u / 0.46f));
                    }
                    else if (u < 0.84f)
                    {
                        curP = glm::mix(topLipPos, onDeckPos, SmoothStep01((u - 0.46f) / 0.38f));
                    }
                    else
                    {
                        curP = glm::mix(onDeckPos, ls->mountEndPos, SmoothStep01((u - 0.84f) / 0.16f));
                    }
                    inst.SetTranslation(curP);
                    const LadderLimbPose lp = EvaluateLadderLimbPose(*ls, curP.y, sc);
                    act.handWeight = std::max(lp.handWeightL, lp.handWeightR);
                    ScrubHandFingersClosure(inst, "LeftHandFingers", ls->fingerGripClipL, glm::mix(0.08f, 0.88f, lp.handWeightL));
                    ScrubHandFingersClosure(inst, "RightHandFingers", ls->fingerGripClipR, glm::mix(0.08f, 0.88f, lp.handWeightR));
                    if (u >= 1.0f)
                    {
                        inst.SetTranslation(ls->mountEndPos);
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }
                    return false;
                }

                // Stage 3: BottomDismount (0.44 s)
                const float u = std::clamp(ls->stageElapsedSec / std::max(0.1f, ls->dismountDur), 0.0f, 1.0f);
                const float s = SmoothStep01(u);
                const glm::vec3 curP = glm::mix(ls->mountStartPos, ls->mountEndPos, s);
                inst.SetTranslation(curP);
                const LadderLimbPose lp = EvaluateLadderLimbPose(*ls, curP.y, sc);
                act.handWeight = std::max(lp.handWeightL, lp.handWeightR);
                ScrubHandFingersClosure(inst, "LeftHandFingers", ls->fingerGripClipL, glm::mix(0.08f, 0.88f, lp.handWeightL));
                ScrubHandFingersClosure(inst, "RightHandFingers", ls->fingerGripClipR, glm::mix(0.08f, 0.88f, lp.handWeightR));
                if (u >= 1.0f)
                {
                    inst.SetTranslation(ls->mountEndPos);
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
                const LadderState* ls = act.Ladder();
                if (ls == nullptr) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(0.1f, inst.GetScale());
                const LadderLimbPose lp = EvaluateLadderLimbPose(*ls, charPos.y, sc);
                const glm::vec3 fn = (glm::length(ls->frontNormal) > 1e-4f)
                                             ? glm::normalize(glm::vec3(ls->frontNormal.x, 0.0f, ls->frontNormal.z))
                                             : glm::vec3(0.0f, 0.0f, 1.0f);
                const glm::vec3 ladRight = glm::normalize(glm::cross(-fn, glm::vec3(0.0f, 1.0f, 0.0f)));

                if (!lp.preserveGroundFootIK)
                {
                    targetCtx.targets.erase("FootL");
                    targetCtx.targets.erase("FootR");
                    targetCtx.pelvisOffsetY = 0.0f;
                }
                targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.35f);

                const glm::quat qRungL = BuildLadderRungHandRotWorld(false, fn);
                const glm::quat qRungR = BuildLadderRungHandRotWorld(true, fn);
                const glm::quat qStile = BuildLadderStileHandRotWorld(fn);
                const glm::quat qHandL = glm::normalize(glm::slerp(qRungL, qStile, std::clamp(lp.stileAlphaL, 0.0f, 1.0f)));
                const glm::quat qHandR = glm::normalize(glm::slerp(qRungR, qStile, std::clamp(lp.stileAlphaR, 0.0f, 1.0f)));
                const glm::vec3 gripOffL = glm::mix(glm::vec3(+0.024f, 0.088f, 0.0f), glm::vec3(+0.024f, 0.085f, 0.0f), lp.stileAlphaL);
                const glm::vec3 gripOffR = glm::mix(glm::vec3(-0.024f, 0.088f, 0.0f), glm::vec3(-0.024f, 0.085f, 0.0f), lp.stileAlphaR);
                const glm::vec3 wristL = lp.handLPos - qHandL * (gripOffL * sc);
                const glm::vec3 wristR = lp.handRPos - qHandR * (gripOffR * sc);

                const glm::vec3 ladElbowL = charPos + glm::vec3(0.0f, 1.08f * sc, 0.0f) - ladRight * (0.24f * sc) + fn * (0.22f * sc);
                const glm::vec3 ladElbowR = charPos + glm::vec3(0.0f, 1.08f * sc, 0.0f) + ladRight * (0.24f * sc) + fn * (0.22f * sc);
                const float kneePoleY = ((ls->stage == 0 && ls->topMount) || ls->stage == 2) ? 1.06f : 0.78f;
                const glm::vec3 ladKneeL = charPos + glm::vec3(0.0f, kneePoleY * sc, 0.0f) - ladRight * (0.17f * sc) - fn * (0.65f * sc);
                const glm::vec3 ladKneeR = charPos + glm::vec3(0.0f, kneePoleY * sc, 0.0f) + ladRight * (0.17f * sc) - fn * (0.65f * sc);

                if (lp.handWeightL > 1e-3f)
                {
                    targetCtx.targets["HandL"] = BuildPropGraspTarget(wristL, qHandL, true, lp.handWeightL, ladElbowL, true);
                }
                if (lp.handWeightR > 1e-3f)
                {
                    targetCtx.targets["HandR"] = BuildPropGraspTarget(wristR, qHandR, true, lp.handWeightR, ladElbowR, true);
                }

                if (!lp.preserveGroundFootIK)
                {
                    if (lp.footWeightL > 1e-3f)
                    {
                        IKTarget fL = BuildPropGraspTarget(lp.footLPos, glm::quat(1, 0, 0, 0), false, lp.footWeightL, ladKneeL, true);
                        fL.additiveTerrainDelta = false;
                        fL.hasGroundNormal = true;
                        fL.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        fL.groundNormalWeight = 0.95f;
                        targetCtx.targets["FootL"] = fL;
                    }
                    if (lp.footWeightR > 1e-3f)
                    {
                        IKTarget fR = BuildPropGraspTarget(lp.footRPos, glm::quat(1, 0, 0, 0), false, lp.footWeightR, ladKneeR, true);
                        fR.additiveTerrainDelta = false;
                        fR.hasGroundNormal = true;
                        fR.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        fR.groundNormalWeight = 0.95f;
                        targetCtx.targets["FootR"] = fR;
                    }
                }

                const float gazeW = 0.50f * std::max(lp.handWeightL, lp.handWeightR);
                if (gazeW > 1e-3f)
                {
                    const float lookDY = (ls->dirMode == 2 || ls->sliding || (ls->stage == 0 && ls->topMount)) ? 1.05f : 1.90f;
                    IKTarget gaze;
                    gaze.active = true;
                    gaze.position = glm::vec3(ls->bottomCenter.x, charPos.y + lookDY * sc, ls->bottomCenter.z);
                    gaze.weight = gazeW;
                    targetCtx.targets["LookAt"] = gaze;
                }
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateLadderInteractionHandler()
    {
        return std::make_unique<LadderInteractionHandler>();
    }
} // namespace RAnimation
