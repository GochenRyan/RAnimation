#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>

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

        // Station 12 FullBodyIK_Seat (1A + 2A + 3A): Real-time chair & desk geometry probe.
        struct SeatProbeResult
        {
            glm::vec3 seatCenter{0.0f};
            glm::vec3 seatFwd{0.0f, 0.0f, -1.0f};
            glm::vec3 seatRight{1.0f, 0.0f, 0.0f};
            float seatYawRad = 0.0f;
            float seatTopY = 0.456f;
            float seatFloorY = 0.0f;
            float seatPelvisDeltaY = 0.0f;
            glm::vec3 seatRootPos{0.0f};
            glm::vec3 sideStandPos{0.0f};
            int sideSign = -1;
            bool hasDesk = false;
            float deskTopY = 0.76f;
            float deskFrontDist = 0.44f;
            float deskMaxDist = 1.08f;
            float deskHalfW = 0.68f;
        };

        void ProbeSeatAndDesk(const StaticIKStation& st,
                              const glm::vec3& curPos,
                              float sc,
                              CollisionSystem* col,
                              SeatProbeResult& out)
        {
            const bool hasCol = (col != nullptr && col->IsInitialized() && col->HasTerrainMeshes());
            glm::vec3 fwd(st.forward.x, 0.0f, st.forward.z);
            fwd = (glm::length(fwd) > 1e-4f) ? glm::normalize(fwd) : glm::vec3(0.0f, 0.0f, -1.0f);
            const glm::vec3 right = glm::normalize(glm::cross(fwd, glm::vec3(0.0f, 1.0f, 0.0f)));

            out.seatFwd = fwd;
            out.seatRight = right;
            out.seatYawRad = std::atan2(-fwd.x, -fwd.z);
            out.seatTopY = st.position.y;
            out.seatFloorY = curPos.y;

            if (hasCol)
            {
                TerrainRayHit sh;
                if (col->RayCastTerrain(
                            glm::vec3(st.position.x, st.position.y + 0.35f * sc, st.position.z),
                            glm::vec3(st.position.x, st.position.y - 0.55f * sc, st.position.z),
                            sh,
                            false) &&
                    sh.hit && sh.normal.y >= 0.72f && sh.point.y >= st.position.y - 0.25f * sc)
                {
                    out.seatTopY = sh.point.y;
                }

                const glm::vec3 footProbeXZ = glm::vec3(st.position.x, 0.0f, st.position.z) + fwd * (0.44f * sc);
                TerrainRayHit fh;
                if (col->RayCastTerrain(
                            glm::vec3(footProbeXZ.x, out.seatTopY - 0.08f * sc, footProbeXZ.z),
                            glm::vec3(footProbeXZ.x, out.seatTopY - 1.35f * sc, footProbeXZ.z),
                            fh,
                            false) &&
                    fh.hit && fh.normal.y >= 0.72f)
                {
                    out.seatFloorY = fh.point.y;
                }

                bool foundDesk = false;
                float firstHitD = 0.0f;
                float lastHitD = 0.0f;
                float deskY = 0.0f;
                for (float d = 0.38f * sc; d <= 1.25f * sc; d += 0.08f * sc)
                {
                    const glm::vec3 pXZ = glm::vec3(st.position.x, 0.0f, st.position.z) + fwd * d;
                    TerrainRayHit dh;
                    if (col->RayCastTerrain(
                                glm::vec3(pXZ.x, out.seatFloorY + 1.18f * sc, pXZ.z),
                                glm::vec3(pXZ.x, out.seatTopY + 0.14f * sc, pXZ.z),
                                dh,
                                false) &&
                        dh.hit && dh.normal.y >= 0.82f)
                    {
                        const float relH = dh.point.y - out.seatTopY;
                        if (relH >= 0.18f * sc && relH <= 0.52f * sc)
                        {
                            if (!foundDesk)
                            {
                                foundDesk = true;
                                deskY = dh.point.y;
                                firstHitD = d;
                                lastHitD = d;
                            }
                            else if (std::fabs(dh.point.y - deskY) <= 0.04f * sc)
                            {
                                lastHitD = d;
                            }
                        }
                    }
                    else if (foundDesk)
                    {
                        break;
                    }
                }

                if (foundDesk)
                {
                    float frontD = firstHitD;
                    for (float d = std::max(0.28f * sc, firstHitD - 0.08f * sc); d <= firstHitD; d += 0.015f * sc)
                    {
                        const glm::vec3 pXZ = glm::vec3(st.position.x, 0.0f, st.position.z) + fwd * d;
                        TerrainRayHit dh;
                        if (col->RayCastTerrain(
                                    glm::vec3(pXZ.x, deskY + 0.12f * sc, pXZ.z),
                                    glm::vec3(pXZ.x, deskY - 0.10f * sc, pXZ.z),
                                    dh,
                                    false) &&
                            dh.hit && dh.normal.y >= 0.82f && std::fabs(dh.point.y - deskY) <= 0.04f * sc)
                        {
                            frontD = d;
                            break;
                        }
                    }
                    float halfW = 0.32f * sc;
                    const float midD = std::min(frontD + 0.22f * sc, lastHitD);
                    for (float w = 0.28f * sc; w <= 0.85f * sc; w += 0.08f * sc)
                    {
                        bool bothOk = true;
                        for (float sgn : {-1.0f, +1.0f})
                        {
                            const glm::vec3 pXZ = glm::vec3(st.position.x, 0.0f, st.position.z) + fwd * midD + right * (sgn * w);
                            TerrainRayHit dh;
                            if (!col->RayCastTerrain(
                                        glm::vec3(pXZ.x, deskY + 0.12f * sc, pXZ.z),
                                        glm::vec3(pXZ.x, deskY - 0.10f * sc, pXZ.z),
                                        dh,
                                        false) ||
                                !dh.hit || dh.normal.y < 0.82f || std::fabs(dh.point.y - deskY) > 0.04f * sc)
                            {
                                bothOk = false;
                                break;
                            }
                        }
                        if (bothOk) halfW = w;
                        else break;
                    }
                    out.hasDesk = true;
                    out.deskTopY = deskY;
                    out.deskFrontDist = frontD;
                    out.deskMaxDist = std::max(frontD + 0.28f * sc, lastHitD);
                    out.deskHalfW = halfW;
                }
            }

            out.seatCenter = glm::vec3(st.position.x, out.seatTopY, st.position.z);
            out.seatPelvisDeltaY = std::clamp((out.seatTopY - out.seatFloorY) - 0.455f * sc, -0.14f * sc, +0.16f * sc);
            out.seatRootPos = glm::vec3(st.position.x, out.seatFloorY, st.position.z) + fwd * (0.26f * sc);

            const float curLat = glm::dot(glm::vec3(curPos.x - st.position.x, 0.0f, curPos.z - st.position.z), right);
            const int prefSide = (curLat >= 0.0f) ? +1 : -1;
            const int order[2] = {prefSide, -prefSide};
            out.sideSign = prefSide;
            out.sideStandPos = glm::vec3(st.position.x, out.seatFloorY, st.position.z) +
                               right * (static_cast<float>(prefSide) * 0.72f * sc) +
                               fwd * (0.12f * sc);

            if (hasCol)
            {
                for (int sgn : order)
                {
                    glm::vec3 cand = glm::vec3(st.position.x, out.seatFloorY, st.position.z) +
                                     right * (static_cast<float>(sgn) * 0.72f * sc) +
                                     fwd * (0.12f * sc);
                    TerrainRayHit fl;
                    if (!col->RayCastTerrain(
                                glm::vec3(cand.x, out.seatFloorY + 0.90f * sc, cand.z),
                                glm::vec3(cand.x, out.seatFloorY - 0.60f * sc, cand.z),
                                fl,
                                false) ||
                        !fl.hit || fl.normal.y < 0.72f || std::fabs(fl.point.y - out.seatFloorY) > 0.15f * sc)
                    {
                        continue;
                    }
                    cand.y = fl.point.y;
                    TerrainRayHit obs;
                    const bool blocked = col->SphereCastTerrain(
                            cand + glm::vec3(0.0f, 0.65f * sc, 0.0f),
                            cand + glm::vec3(0.0f, 1.30f * sc, 0.0f),
                            0.24f * sc,
                            obs,
                            false) && obs.hit;
                    if (!blocked)
                    {
                        out.sideSign = sgn;
                        out.sideStandPos = cand;
                        break;
                    }
                }
            }
        }

        // Station 12 (2A): Calibrated flat open-palm hand rotation resting DOWN onto a horizontal desk surface.
        glm::quat BuildSeatDeskHandRotWorld(bool isRight, const glm::vec3& seatFwd, const glm::vec3& seatRight)
        {
            const glm::vec3 up(0.0f, 1.0f, 0.0f);
            const glm::vec3 bx = isRight ? up : -up;
            const glm::vec3 by = glm::normalize(seatFwd * 0.99f + seatRight * (isRight ? -0.14f : +0.14f));
            const glm::vec3 bz = glm::normalize(glm::cross(bx, by));
            return glm::normalize(glm::quat_cast(glm::mat3(bx, by, bz)));
        }

        class SeatInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Seat; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation& st,
                                            const InteractionContext& /*ctx*/) const override
            {
                glm::vec3 sFwd(st.forward.x, 0.0f, st.forward.z);
                sFwd = (glm::length(sFwd) > 1e-4f) ? glm::normalize(sFwd) : glm::vec3(0.0f, 0.0f, -1.0f);
                const glm::vec3 sRight = glm::normalize(glm::cross(sFwd, glm::vec3(0.0f, 1.0f, 0.0f)));
                return -sRight * 0.88f + sFwd * 0.14f;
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

                SeatProbeResult sp;
                ProbeSeatAndDesk(st, curPos, charScale, ctx.collision, sp);

                auto& ss = outState.payload.emplace<SeatState>();
                ss.centerWorld = sp.seatCenter;
                ss.forward = sp.seatFwd;
                ss.right = sp.seatRight;
                ss.yawRad = sp.seatYawRad;
                ss.topY = sp.seatTopY;
                ss.floorY = sp.seatFloorY;
                ss.pelvisDeltaY = sp.seatPelvisDeltaY;
                ss.rootPos = sp.seatRootPos;
                ss.sideStandPos = sp.sideStandPos;
                ss.hasDesk = sp.hasDesk;
                ss.deskTopY = sp.deskTopY;
                ss.deskFrontDist = sp.deskFrontDist;
                ss.deskMaxDist = sp.deskMaxDist;
                ss.deskHalfW = sp.deskHalfW;
                ss.reachOffsetXZ = glm::vec2(0.0f);
                ss.reachActivity = 0.0f;
                ss.handAlpha = 0.0f;
                ss.footLockAlpha = 0.0f;
                ss.exitWalkStarted = false;
                ss.stageElapsedSec = 0.0f;

                outState.targetYawRad = sp.seatYawRad;
                outState.anchorWorld = sp.seatCenter;
                outState.surfaceNormalWorld = glm::vec3(0.0f, 1.0f, 0.0f);
                outState.primarySlotName = "FullBody";
                outState.usingRootMotion = false;
                outState.rootControlled = true;
                outWantWarp = false;

                const glm::vec3 rel = curPos - sp.seatCenter;
                const float relFwd = glm::dot(glm::vec3(rel.x, 0.0f, rel.z), sp.seatFwd);
                const float relLat = glm::dot(glm::vec3(rel.x, 0.0f, rel.z), sp.seatRight);
                const float distSide = glm::length(glm::vec2(sp.sideStandPos.x - curPos.x, sp.sideStandPos.z - curPos.z));

                if (distSide <= 0.14f * charScale)
                {
                    ss.stage = 1;
                    ss.slideStartPos = curPos;
                    ss.slideStartYawRad = curYawRad;
                }
                else
                {
                    ss.stage = 0;
                    ss.waypointIdx = 0;
                    if (relFwd < -0.18f * charScale && std::fabs(relLat) < 0.55f * charScale)
                    {
                        ss.waypoints[0] = glm::vec3(sp.seatCenter.x, sp.seatFloorY, sp.seatCenter.z) +
                                          sp.seatRight * (static_cast<float>(sp.sideSign) * 0.74f * charScale) -
                                          sp.seatFwd * (0.42f * charScale);
                        ss.waypoints[1] = sp.sideStandPos;
                        ss.waypointCount = 2;
                    }
                    else
                    {
                        ss.waypoints[0] = sp.sideStandPos;
                        ss.waypointCount = 1;
                    }
                }
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation& /*st*/,
                             ActiveInteractionState& state,
                             const InteractionContext& /*ctx*/) const override
            {
                const SeatState* ss = state.Seat();
                if (ss == nullptr) return;
                if (ss->stage == 1)
                {
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Enter", false, 0.14f, 0.18f, false, true, 1.0f);
                    if (state.activeClipIndex < 0)
                    {
                        state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Idle_Loop", true, 0.16f, 0.18f, false, false, 1.0f);
                    }
                }
                else
                {
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Loop", true, 0.12f, 0.14f, false, false, 1.15f);
                }
            }

            bool OnRequestExit(ModelInstance& inst,
                               ActiveInteractionState& act,
                               const InteractionContext& ctx) const override
            {
                SeatState* ss = act.Seat();
                if (ss == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }
                // #6: Cancel immediately if still standing beside chair (Stage 0 or very early Stage 1 before entering chair)
                if (ss->stage == 0 || (ss->stage == 1 && ss->stageElapsedSec < 0.25f))
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }
                if (ss->stage == 1 || ss->stage == 2)
                {
                    ss->stage = 3;
                    ss->stageElapsedSec = 0.0f;
                    ss->exitWalkStarted = false;
                    act.phase = InteractionPhase::Exit;
                    ss->slideStartPos = inst.GetWorldPosition();
                    ss->slideStartYawRad = glm::radians(inst.GetRotation().y);
                    act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Exit", false, 0.12f, 0.16f, false, true, 1.0f);
                    return true;
                }
                // Already playing Stage 3 SitExit
                return true;
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                SeatState* ss = act.Seat();
                if (ss == nullptr)
                {
                    ctx.system.StopInteraction(inst, ctx.collision);
                    return true;
                }

                const float dt = in.dt;
                const float sc = std::max(0.1f, inst.GetScale());
                const bool isPossessed =
                        (ctx.characters == nullptr) ? true : IsPossessedPlayer(inst, ctx.characters);
                const glm::vec2 moveIn = isPossessed ? in.moveInput : glm::vec2(0.0f);
                const bool jumpOut = isPossessed && in.jumpPressed;

                ss->stageElapsedSec += dt;

                if (ss->stage == 0)
                {
                    act.phase = InteractionPhase::Enter;
                    act.handWeight = 0.0f;
                    ss->handAlpha = 0.0f;
                    ss->footLockAlpha = 0.0f;

                    const glm::vec3 curW = inst.GetWorldPosition();
                    const int wpIdx = std::clamp(ss->waypointIdx, 0, std::max(0, ss->waypointCount - 1));
                    const bool isLastWp = (wpIdx >= ss->waypointCount - 1);
                    const glm::vec3 wp = ss->waypoints[wpIdx];
                    const glm::vec3 toWp(wp.x - curW.x, 0.0f, wp.z - curW.z);
                    const float distWp = glm::length(toWp);

                    if (distWp > 1e-4f)
                    {
                        const float stepLen = std::min(distWp, 1.48f * sc * dt);
                        MoveCapsuleXZ(inst, (toWp / distWp) * stepLen, sc, ctx.collision, in.hasTerrain);
                    }

                    float desiredYaw = ss->yawRad;
                    if (!isLastWp || distWp > 0.22f * sc)
                    {
                        if (distWp > 0.05f * sc)
                        {
                            desiredYaw = ComputeApproachYawRad(curW, wp);
                        }
                    }
                    TurnYawToward(inst, desiredYaw, 340.0f, dt);

                    if (!isLastWp && distWp < 0.16f * sc)
                    {
                        ++ss->waypointIdx;
                    }

                    const glm::vec3 postW = inst.GetWorldPosition();
                    const float distFinal = glm::length(glm::vec2(ss->sideStandPos.x - postW.x,
                                                                  ss->sideStandPos.z - postW.z));
                    float yawErrDeg = glm::degrees(ss->yawRad) - inst.GetRotation().y;
                    while (yawErrDeg > 180.0f) yawErrDeg -= 360.0f;
                    while (yawErrDeg < -180.0f) yawErrDeg += 360.0f;

                    if ((isLastWp && distFinal <= 0.08f * sc && std::fabs(yawErrDeg) <= 16.0f) ||
                        ss->stageElapsedSec >= 1.60f)
                    {
                        ss->stage = 1;
                        ss->stageElapsedSec = 0.0f;
                        ss->slideStartPos = postW;
                        ss->slideStartYawRad = glm::radians(inst.GetRotation().y);
                        act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Enter", false, 0.14f, 0.18f, false, true, 1.0f);
                        if (act.activeClipIndex < 0)
                        {
                            act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Idle_Loop", true, 0.16f, 0.18f, false, false, 1.0f);
                        }
                    }
                    return false;
                }

                if (ss->stage == 1)
                {
                    act.phase = InteractionPhase::Enter;
                    const float t = ss->stageElapsedSec;
                    const float posU = SmoothStep01(t / 0.58f);
                    const glm::vec3 curP = glm::mix(ss->slideStartPos, ss->rootPos, posU);
                    inst.SetTranslation(curP);

                    float dYaw = ss->yawRad - ss->slideStartYawRad;
                    while (dYaw > glm::pi<float>()) dYaw -= glm::two_pi<float>();
                    while (dYaw < -glm::pi<float>()) dYaw += glm::two_pi<float>();
                    inst.SetRotation(glm::vec3(0.0f, glm::degrees(ss->slideStartYawRad + dYaw * posU), 0.0f));

                    act.handWeight = SmoothStep01((t - 0.22f) / 0.40f);
                    ss->footLockAlpha = SmoothStep01((t - 0.28f) / 0.32f);
                    ss->handAlpha = ss->hasDesk ? SmoothStep01((t - 0.82f) / 0.40f) : 0.0f;

                    if (jumpOut)
                    {
                        if (t < 0.25f)
                        {
                            ctx.system.StopInteraction(inst, ctx.collision);
                            return true;
                        }
                        ss->stage = 3;
                        ss->stageElapsedSec = 0.0f;
                        ss->exitWalkStarted = false;
                        act.phase = InteractionPhase::Exit;
                        ss->slideStartPos = inst.GetWorldPosition();
                        ss->slideStartYawRad = glm::radians(inst.GetRotation().y);
                        act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Exit", false, 0.12f, 0.16f, false, true, 1.0f);
                    }
                    else if (t >= 1.26f)
                    {
                        ss->stage = 2;
                        ss->stageElapsedSec = 0.0f;
                        act.phase = InteractionPhase::Hold;
                        inst.SetTranslation(ss->rootPos);
                        inst.SetRotation(glm::vec3(0.0f, glm::degrees(ss->yawRad), 0.0f));
                        act.handWeight = 1.0f;
                        ss->footLockAlpha = 1.0f;
                        ss->handAlpha = ss->hasDesk ? 1.0f : 0.0f;
                        act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Idle_Loop", true, 0.16f, 0.18f, false, false, 1.0f);
                    }
                    return false;
                }

                if (ss->stage == 2)
                {
                    act.phase = InteractionPhase::Hold;
                    inst.SetTranslation(ss->rootPos);
                    inst.SetRotation(glm::vec3(0.0f, glm::degrees(ss->yawRad), 0.0f));
                    act.handWeight = 1.0f;
                    ss->footLockAlpha = 1.0f;

                    if (jumpOut)
                    {
                        ss->stage = 3;
                        ss->stageElapsedSec = 0.0f;
                        ss->exitWalkStarted = false;
                        act.phase = InteractionPhase::Exit;
                        ss->slideStartPos = ss->rootPos;
                        ss->slideStartYawRad = ss->yawRad;
                        act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Sitting_Exit", false, 0.12f, 0.16f, false, true, 1.0f);
                    }
                    else
                    {
                        const float restFwdFromSeat = ss->deskFrontDist + 0.13f * sc;
                        const float maxFwdExtra = ss->hasDesk
                                                          ? std::clamp(ss->deskMaxDist - 0.14f * sc - restFwdFromSeat, 0.16f * sc, 0.26f * sc)
                                                          : (0.28f * sc);
                        const float maxBackExtra = 0.05f * sc;
                        const float restLatR = 0.24f * sc;
                        const float maxRightExtra = ss->hasDesk
                                                            ? std::clamp(ss->deskHalfW - 0.12f * sc - restLatR, 0.12f * sc, 0.28f * sc)
                                                            : (0.26f * sc);
                        const float maxLeftExtra = ss->hasDesk
                                                           ? std::clamp(ss->deskHalfW - 0.12f * sc + restLatR, 0.18f * sc, 0.36f * sc)
                                                           : (0.30f * sc);

                        glm::vec2 desiredOff(0.0f);
                        desiredOff.x = (moveIn.x >= 0.0f) ? (moveIn.x * maxRightExtra) : (moveIn.x * maxLeftExtra);
                        desiredOff.y = (moveIn.y >= 0.0f) ? (moveIn.y * maxFwdExtra) : (moveIn.y * maxBackExtra);
                        const bool hasInput = (glm::length(moveIn) > 0.10f);
                        const float hl = hasInput ? 0.13f : 0.18f;
                        ss->reachOffsetXZ.x = DampFloat(ss->reachOffsetXZ.x, desiredOff.x, hl, dt);
                        ss->reachOffsetXZ.y = DampFloat(ss->reachOffsetXZ.y, desiredOff.y, hl, dt);
                        const float reachMag = std::clamp(glm::length(ss->reachOffsetXZ) / std::max(0.18f * sc, 1e-3f), 0.0f, 1.0f);
                        ss->reachActivity = DampFloat(ss->reachActivity, hasInput ? std::max(0.35f, reachMag) : reachMag, 0.10f, dt);

                        const float targetHandA = ss->hasDesk ? 1.0f : (ss->reachActivity > 0.04f ? 1.0f : 0.0f);
                        ss->handAlpha = DampFloat(ss->handAlpha, targetHandA, 0.10f, dt);
                    }
                    return false;
                }

                // Stage 3: SitExit (1.38 s)
                act.phase = InteractionPhase::Exit;
                const float t = ss->stageElapsedSec;
                ss->reachOffsetXZ.x = DampFloat(ss->reachOffsetXZ.x, 0.0f, 0.06f, dt);
                ss->reachOffsetXZ.y = DampFloat(ss->reachOffsetXZ.y, 0.0f, 0.06f, dt);
                ss->reachActivity = DampFloat(ss->reachActivity, 0.0f, 0.06f, dt);
                ss->handAlpha = DampFloat(ss->handAlpha, 0.0f, 0.055f, dt);
                act.handWeight = 1.0f - SmoothStep01(t / 0.30f);
                ss->footLockAlpha = 1.0f - SmoothStep01((t - 0.56f) / 0.22f);

                if (t >= 0.88f && !ss->exitWalkStarted)
                {
                    ss->exitWalkStarted = true;
                    act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Loop", true, 0.14f, 0.18f, false, false, 1.05f);
                }

                const float outU = SmoothStep01((t - 0.62f) / 0.72f);
                inst.SetTranslation(glm::mix(ss->slideStartPos, ss->sideStandPos, outU));
                const float exitDistXZ = glm::length(glm::vec2(
                        ss->sideStandPos.x - ss->slideStartPos.x,
                        ss->sideStandPos.z - ss->slideStartPos.z));
                if (outU > 0.15f && exitDistXZ > 0.08f * sc)
                {
                    const float stepYaw = ComputeApproachYawRad(ss->slideStartPos, ss->sideStandPos);
                    TurnYawToward(inst, stepYaw, 220.0f, dt);
                }

                if (t >= 1.38f)
                {
                    inst.SetTranslation(ss->sideStandPos);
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
                const SeatState* ss = act.Seat();
                if (ss == nullptr || ss->stage < 1) return;

                const glm::vec3 charPos = inst.GetWorldPosition();
                const float sc = std::max(0.1f, inst.GetScale());
                const glm::vec3 sFwd = ss->forward;
                const glm::vec3 sRight = ss->right;

                const float latFromChair = std::fabs(glm::dot(
                        glm::vec3(charPos.x - ss->centerWorld.x, 0.0f, charPos.z - ss->centerWorld.z), sRight));
                const bool shieldChairFootIK = (ss->footLockAlpha > 0.01f) || (ss->stage == 1) ||
                                               (ss->stage == 2) ||
                                               (ss->stage == 3 && latFromChair < 0.60f * sc);
                if (shieldChairFootIK)
                {
                    targetCtx.targets.erase("FootL");
                    targetCtx.targets.erase("FootR");
                    targetCtx.pelvisOffsetY = 0.0f;

                    if (ss->footLockAlpha > 0.01f)
                    {
                        const float ankleY = ss->floorY + 0.098f * sc;
                        const glm::vec3 footLPos(
                                ss->rootPos.x - sRight.x * (0.16f * sc) + sFwd.x * (0.13f * sc),
                                ankleY,
                                ss->rootPos.z - sRight.z * (0.16f * sc) + sFwd.z * (0.13f * sc));
                        const glm::vec3 footRPos(
                                ss->rootPos.x + sRight.x * (0.20f * sc) + sFwd.x * (0.13f * sc),
                                ankleY,
                                ss->rootPos.z + sRight.z * (0.20f * sc) + sFwd.z * (0.13f * sc));
                        const glm::vec3 kneeL = ss->rootPos - sRight * (0.18f * sc) + sFwd * (0.65f * sc) + glm::vec3(0.0f, 0.56f * sc, 0.0f);
                        const glm::vec3 kneeR = ss->rootPos + sRight * (0.20f * sc) + sFwd * (0.65f * sc) + glm::vec3(0.0f, 0.56f * sc, 0.0f);

                        IKTarget fL = BuildPropGraspTarget(footLPos, glm::quat(1, 0, 0, 0), false, ss->footLockAlpha, kneeL, true);
                        fL.additiveTerrainDelta = false;
                        fL.hasGroundNormal = true;
                        fL.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        fL.groundNormalWeight = 0.95f;
                        targetCtx.targets["FootL"] = fL;

                        IKTarget fR = BuildPropGraspTarget(footRPos, glm::quat(1, 0, 0, 0), false, ss->footLockAlpha, kneeR, true);
                        fR.additiveTerrainDelta = false;
                        fR.hasGroundNormal = true;
                        fR.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        fR.groundNormalWeight = 0.95f;
                        targetCtx.targets["FootR"] = fR;
                    }
                }

                const bool wantPBIK = (ss->stage == 2) ||
                                      (ss->stage == 1 && ss->handAlpha > 0.01f) ||
                                      (ss->stage == 3 && ss->handAlpha > 0.01f);
                if (wantPBIK)
                {
                    targetCtx.enableFullBodySolver = true;
                    targetCtx.fullBodySolver = IKSolverType::PBIK;
                    targetCtx.fullBodyLockRoot = true;
                    targetCtx.fullBodyPelvisStiffness = glm::mix(0.32f, 0.20f, ss->reachActivity);
                    targetCtx.fullBodyComPullWeight = 0.08f;
                    targetCtx.fullBodyMaxIterations = 16;
                }
                if (std::fabs(ss->pelvisDeltaY) > 1e-4f && act.handWeight > 0.01f)
                {
                    targetCtx.pelvisOffsetY = ss->pelvisDeltaY * act.handWeight;
                    targetCtx.forcePelvisDrop = true;
                }

                if (ss->handAlpha > 1e-3f)
                {
                    const glm::quat qHandL = BuildSeatDeskHandRotWorld(false, sFwd, sRight);
                    const glm::quat qHandR = BuildSeatDeskHandRotWorld(true, sFwd, sRight);
                    const glm::vec3 seatBaseXZ(ss->centerWorld.x, 0.0f, ss->centerWorld.z);

                    if (ss->hasDesk)
                    {
                        const float restFwd = ss->deskFrontDist + 0.13f * sc;
                        const float surfY = ss->deskTopY;
                        const glm::vec3 palmL = seatBaseXZ + sFwd * restFwd - sRight * (0.24f * sc) + glm::vec3(0.0f, surfY, 0.0f);
                        const float minFwd = ss->deskFrontDist + 0.06f * sc;
                        const float maxFwd = std::max(minFwd, ss->deskMaxDist - 0.08f * sc);
                        const float rFwd = std::clamp(restFwd + ss->reachOffsetXZ.y, minFwd, maxFwd);
                        const float maxLat = std::max(0.0f, ss->deskHalfW - 0.10f * sc);
                        const float rLat = std::clamp(0.24f * sc + ss->reachOffsetXZ.x, -maxLat, +maxLat);
                        const float hoverLift = 0.006f * sc * ss->reachActivity;
                        const glm::vec3 palmR = seatBaseXZ + sFwd * rFwd + sRight * rLat + glm::vec3(0.0f, surfY + hoverLift, 0.0f);

                        const glm::vec3 wristL = palmL - qHandL * (glm::vec3(+0.030f, 0.085f, 0.0f) * sc);
                        const glm::vec3 wristR = palmR - qHandR * (glm::vec3(-0.030f, 0.085f, 0.0f) * sc);
                        const glm::vec3 seatElbowL = seatBaseXZ + glm::vec3(0.0f, surfY - 0.14f * sc, 0.0f) -
                                                     sRight * (0.42f * sc) + sFwd * (0.06f * sc);
                        const glm::vec3 seatElbowR = seatBaseXZ + glm::vec3(0.0f, surfY - 0.14f * sc, 0.0f) +
                                                     sRight * (0.42f * sc) + sFwd * (0.06f * sc);

                        targetCtx.targets["HandL"] = BuildPropGraspTarget(wristL, qHandL, true, ss->handAlpha, seatElbowL, true);
                        targetCtx.targets["HandR"] = BuildPropGraspTarget(wristR, qHandR, true, ss->handAlpha, seatElbowR, true);
                        targetCtx.openPalmAlphaL = ss->handAlpha;
                        targetCtx.openPalmAlphaR = ss->handAlpha;
                        targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.48f);

                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = glm::mix(seatBaseXZ + sFwd * (restFwd + 0.20f * sc) + glm::vec3(0.0f, surfY + 0.10f * sc, 0.0f),
                                                 palmR,
                                                 std::clamp(0.35f + 0.65f * ss->reachActivity, 0.0f, 1.0f));
                        gaze.weight = (0.45f + 0.35f * ss->reachActivity) * ss->handAlpha;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                    else
                    {
                        const glm::vec3 palmR = seatBaseXZ + sFwd * (0.44f * sc + ss->reachOffsetXZ.y) +
                                                sRight * (0.22f * sc + ss->reachOffsetXZ.x) +
                                                glm::vec3(0.0f, ss->topY + 0.34f * sc, 0.0f);
                        const glm::vec3 wristR = palmR - qHandR * (glm::vec3(-0.030f, 0.085f, 0.0f) * sc);
                        const glm::vec3 seatElbowR = seatBaseXZ + glm::vec3(0.0f, ss->topY + 0.22f * sc, 0.0f) +
                                                     sRight * (0.42f * sc) + sFwd * (0.06f * sc);
                        targetCtx.targets["HandR"] = BuildPropGraspTarget(wristR, qHandR, true, ss->handAlpha, seatElbowR, true);
                        targetCtx.openPalmAlphaR = ss->handAlpha;
                        targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.45f);

                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = palmR;
                        gaze.weight = 0.65f * ss->handAlpha;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateSeatInteractionHandler()
    {
        return std::make_unique<SeatInteractionHandler>();
    }
} // namespace RAnimation
