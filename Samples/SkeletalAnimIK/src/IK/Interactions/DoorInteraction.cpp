#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include <Collision/CollisionSystem.h>
#include <IK/IKInteractionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <IK/Interactions/InteractionPropManager.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        struct DoorRestFrame
        {
            glm::vec3 hingePos{0.0f};
            glm::vec3 right{1.0f, 0.0f, 0.0f};
            glm::vec3 front{0.0f, 0.0f, 1.0f};
            glm::vec3 center{0.0f};
            float width = 1.0f;
        };

        DoorRestFrame ComputeDoorRestFrame(const InteractiveProp& handle, const InteractiveProp* leaf)
        {
            DoorRestFrame f;
            if (leaf != nullptr)
            {
                f.hingePos = leaf->restPosition;
                f.right = glm::normalize(leaf->restRotation * glm::vec3(1.0f, 0.0f, 0.0f));
                f.front = glm::normalize(leaf->restRotation * glm::vec3(0.0f, 0.0f, 1.0f));
                f.width = std::max(0.60f, 2.0f * leaf->halfExtents.x);
                f.center = f.hingePos + f.right * (0.5f * f.width);
            }
            else
            {
                f.right = glm::normalize(handle.restRotation * glm::vec3(1.0f, 0.0f, 0.0f));
                f.front = glm::normalize(handle.restRotation * glm::vec3(0.0f, 0.0f, 1.0f));
                f.width = 1.0f;
                f.hingePos = handle.restPosition - f.right * 0.85f;
                f.center = f.hingePos + f.right * 0.50f;
            }
            return f;
        }

        bool CanTriggerClosedDoorFromSide(const glm::vec3& charPos,
                                          const InteractiveProp& handle,
                                          const InteractiveProp* leaf,
                                          CollisionSystem* collision)
        {
            const DoorRestFrame df = ComputeDoorRestFrame(handle, leaf);
            const glm::vec3 rel(charPos.x - df.center.x, 0.0f, charPos.z - df.center.z);
            if (glm::dot(rel, df.front) < 0.05f) return false;
            if (collision != nullptr && collision->IsInitialized() && collision->HasTerrainMeshes())
            {
                const glm::vec3 chestFrom = charPos + glm::vec3(0.0f, 1.25f, 0.0f);
                const glm::vec3 aimPt = handle.GripWorldR() + df.front * 0.06f;
                const glm::vec3 seg = aimPt - chestFrom;
                const float segLen = glm::length(seg);
                if (segLen > 0.14f)
                {
                    TerrainRayHit hit;
                    const glm::vec3 rayEnd = chestFrom + seg * ((segLen - 0.06f) / segLen);
                    if (collision->RayCastTerrain(chestFrom, rayEnd, hit, false) && hit.hit && hit.fraction < 0.88f)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        glm::quat BuildDoorLeverHandRotWorld(const InteractiveProp& handle)
        {
            const glm::vec3 handZ(-1.0f, 0.0f, 0.0f);
            const glm::vec3 handY = glm::normalize(glm::vec3(0.0f, -0.34f, -0.94f));
            const glm::vec3 handX = glm::normalize(glm::cross(handY, handZ));
            const glm::quat qHandInLever = glm::normalize(glm::quat_cast(glm::mat3(handX, handY, handZ)));
            return glm::normalize(handle.rotation * qHandInLever);
        }

        class DoorInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::DoorHandle; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation&, const InteractionContext&) const override
            {
                return glm::vec3(-0.35f, 0.0f, 0.65f);
            }

            bool EvaluateProximityTrigger(ModelInstance& inst,
                                          const StaticIKStation& st,
                                          float maxRange,
                                          const InteractionContext& ctx,
                                          int& outPropIndex,
                                          float& outDist) const override
            {
                const glm::vec3 pos = inst.GetWorldPosition();
                const EntityId requester = inst.GetEntityId();
                const auto& props = ctx.props.Props();

                int bestProp = -1;
                float bestD = maxRange;
                bool hasAny = false;
                for (size_t pi = 0; pi < props.size(); ++pi)
                {
                    const InteractiveProp& p = props[pi];
                    if (p.stationType != st.stationType || p.kind != InteractivePropKind::DoorHandle) continue;
                    hasAny = true;
                    if (!p.IsAvailableFor(requester)) continue;
                    const InteractiveProp* leafCand =
                            (p.pairedDoorLeafIndex >= 0 && static_cast<size_t>(p.pairedDoorLeafIndex) < props.size())
                                    ? &props[static_cast<size_t>(p.pairedDoorLeafIndex)]
                                    : nullptr;
                    const DoorRestFrame df = ComputeDoorRestFrame(p, leafCand);
                    const float dCenter = glm::length(glm::vec2(df.center.x - pos.x, df.center.z - pos.z));
                    float dLeaf = dCenter;
                    if (leafCand != nullptr)
                    {
                        const glm::vec3 liveMid = leafCand->position + leafCand->rotation * glm::vec3(0.50f * df.width, 0.0f, 0.0f);
                        dLeaf = glm::length(glm::vec2(liveMid.x - pos.x, liveMid.z - pos.z));
                    }
                    const float d = std::min(dCenter, dLeaf);
                    if (d >= bestD) continue;
                    const bool isOpenNow = (leafCand != nullptr && (leafCand->doorIsOpen || leafCand->doorOpenAngleDeg > 20.0f));
                    if (!isOpenNow && !CanTriggerClosedDoorFromSide(pos, p, leafCand, ctx.collision))
                    {
                        continue;
                    }
                    bestD = d;
                    bestProp = static_cast<int>(pi);
                }
                if (bestProp >= 0)
                {
                    outPropIndex = bestProp;
                    outDist = bestD;
                    return true;
                }
                if (!hasAny)
                {
                    const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
                    if (d < maxRange)
                    {
                        outPropIndex = -1;
                        outDist = d;
                        return true;
                    }
                }
                return false;
            }

            bool ValidateAndPrepareStart(ModelInstance& inst,
                                         const StaticIKStation& st,
                                         bool,
                                         int propIndex,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& outWarp,
                                         bool& outWantWarp) const override
            {
                const glm::vec3 curPos = inst.GetWorldPosition();
                const auto& props = ctx.props.Props();
                const InteractiveProp* handlePtr = (propIndex >= 0) ? &props[static_cast<size_t>(propIndex)] : nullptr;
                const InteractiveProp* leafPtr =
                        (handlePtr != nullptr && handlePtr->pairedDoorLeafIndex >= 0 &&
                         static_cast<size_t>(handlePtr->pairedDoorLeafIndex) < props.size())
                                ? &props[static_cast<size_t>(handlePtr->pairedDoorLeafIndex)]
                                : nullptr;

                const bool isOpenNow = (leafPtr != nullptr && (leafPtr->doorIsOpen || leafPtr->doorOpenAngleDeg > 20.0f));
                if (handlePtr != nullptr && !isOpenNow)
                {
                    if (!CanTriggerClosedDoorFromSide(curPos, *handlePtr, leafPtr, ctx.collision))
                    {
                        return false;
                    }
                }

                const DoorRestFrame df = (handlePtr != nullptr)
                                                 ? ComputeDoorRestFrame(*handlePtr, leafPtr)
                                                 : DoorRestFrame{st.position - glm::vec3(0.85f, 0.0f, 0.0f),
                                                                 glm::vec3(1.0f, 0.0f, 0.0f),
                                                                 glm::vec3(0.0f, 0.0f, 1.0f),
                                                                 st.position - glm::vec3(0.35f, 0.0f, 0.0f),
                                                                 1.0f};
                const float sideDot = glm::dot(glm::vec3(curPos.x - df.center.x, 0.0f, curPos.z - df.center.z), df.front);

                DoorState ds{};
                if (!isOpenNow)
                {
                    ds.closingMode = false;
                    ds.closeFromBack = false;
                    ds.startAngleDeg = (leafPtr != nullptr) ? leafPtr->doorOpenAngleDeg : 0.0f;
                    outState.anchorWorld = (handlePtr != nullptr) ? handlePtr->GripWorldR() : st.position;

                    const glm::vec3 standPos(df.hingePos.x + df.right.x * 0.52f + df.front.x * 0.44f,
                                             curPos.y,
                                             df.hingePos.z + df.right.z * 0.52f + df.front.z * 0.44f);
                    outState.targetYawRad = ComputeApproachYawRad(standPos, standPos - df.front);
                    outWarp.worldPosition = standPos;
                    outWarp.worldYawRad = outState.targetYawRad;
                    outWarp.warpStartSec = 0.0f;
                    outWarp.warpEndSec = 0.26f;
                    outWantWarp = ctx.settings.enableMotionWarping;

                    ds.stepBackActive = true;
                    ds.stepBackFrom = standPos;
                    ds.stepBackTo = standPos - df.front * 0.12f;
                }
                else
                {
                    outWantWarp = false;
                    outState.rootControlled = true;
                    ds.closingMode = true;
                    ds.closeFromBack = (sideDot < 0.0f);
                    ds.startAngleDeg = leafPtr->doorOpenAngleDeg;
                    ds.closeStage = 0;
                    ds.stageElapsedSec = 0.0f;
                    ds.armAnimPlayed = false;
                    outState.anchorWorld = leafPtr->position + leafPtr->rotation * glm::vec3(0.50f, 1.12f, 0.0f);

                    if (ds.closeFromBack)
                    {
                        const glm::vec3 leafFront = glm::normalize(leafPtr->rotation * glm::vec3(0.0f, 0.0f, 1.0f));
                        const float charSideOfLeaf = glm::dot(
                                glm::vec3(curPos.x - leafPtr->position.x, 0.0f, curPos.z - leafPtr->position.z), leafFront);
                        const glm::vec3 pushStand(df.hingePos.x - df.right.x * 0.21f - df.front.x * 0.81f,
                                                  curPos.y,
                                                  df.hingePos.z - df.right.z * 0.21f - df.front.z * 0.81f);
                        const glm::vec3 pushDir = glm::normalize(df.right * 0.927f + df.front * 0.375f);
                        ds.pullStartPos = pushStand;
                        ds.pullEndPos = pushStand + df.right * 0.18f + df.front * 0.08f;
                        ds.exitEndPos = ds.pullEndPos;
                        ds.pullStartYawRad = ComputeApproachYawRad(pushStand, pushStand + pushDir);
                        ds.pullEndYawRad = ComputeApproachYawRad(
                                ds.pullEndPos,
                                ds.pullEndPos + glm::normalize(df.right * 0.78f + df.front * 0.62f));
                        outState.targetYawRad = ds.pullStartYawRad;
                        ds.panelLocalX = 0.72f;
                        ds.waypointIdx = 0;
                        if (charSideOfLeaf > 0.02f)
                        {
                            ds.waypoints[0] = glm::vec3(df.hingePos.x + df.right.x * 0.59f - df.front.x * 1.33f,
                                                        curPos.y,
                                                        df.hingePos.z + df.right.z * 0.59f - df.front.z * 1.33f);
                            ds.waypoints[1] = glm::vec3(df.hingePos.x - df.right.x * 0.09f - df.front.x * 1.33f,
                                                        curPos.y,
                                                        df.hingePos.z - df.right.z * 0.09f - df.front.z * 1.33f);
                            ds.waypoints[2] = pushStand;
                            ds.waypointCount = 3;
                        }
                        else
                        {
                            ds.waypoints[0] = pushStand;
                            ds.waypointCount = 1;
                        }
                    }
                    else
                    {
                        const glm::vec3 graspStand(df.hingePos.x + df.right.x * 0.60f - df.front.x * 0.44f,
                                                   curPos.y,
                                                   df.hingePos.z + df.right.z * 0.60f - df.front.z * 0.44f);
                        const glm::vec3 pullEnd(df.hingePos.x + df.right.x * 0.57f + df.front.x * 0.19f,
                                                curPos.y,
                                                df.hingePos.z + df.right.z * 0.57f + df.front.z * 0.19f);
                        const glm::vec3 exitEnd(df.hingePos.x + df.right.x * 0.55f + df.front.x * 0.47f,
                                                curPos.y,
                                                df.hingePos.z + df.right.z * 0.55f + df.front.z * 0.47f);
                        const glm::vec3 leverBarWorld = (handlePtr != nullptr) ? handlePtr->GripWorldR() : outState.anchorWorld;
                        ds.pullStartPos = graspStand;
                        ds.pullEndPos = pullEnd;
                        ds.exitEndPos = exitEnd;
                        ds.pullStartYawRad = ComputeApproachYawRad(graspStand, leverBarWorld);
                        ds.pullEndYawRad = ComputeApproachYawRad(pullEnd, pullEnd - df.front * 0.99f - df.right * 0.14f);
                        outState.targetYawRad = ds.pullStartYawRad;
                        ds.waypoints[0] = graspStand;
                        ds.waypointCount = 1;
                        ds.waypointIdx = 0;
                    }
                }
                outState.payload = ds;
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation&,
                             ActiveInteractionState& state,
                             const InteractionContext& ctx) const override
            {
                DoorState* ds = state.Door();
                if (ds == nullptr) return;
                if (state.propIndex >= 0)
                {
                    ctx.props.Props()[static_cast<size_t>(state.propIndex)].occupiedEntity = state.entityId;
                }
                if (!ds->closingMode)
                {
                    state.primarySlotName = "RightHandFingers";
                    state.activeClipIndex = PlayClipOnSlot(inst, "RightHandFingers", "Grip_DoorLever_R", false, 0.18f, 0.20f, false, true, 0.0f);
                    ScrubRightHandFingersClosure(inst, state.activeClipIndex, 0.06f);
                    PlayClipOnSlot(inst, "RightArm", "Interact_R", false, 0.12f, 0.22f, false, false, 1.95f);
                }
                else if (ds->closeFromBack)
                {
                    state.primarySlotName = "FullBody";
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Loop", true, 0.14f, 0.16f, false, false, 1.30f);
                }
                else
                {
                    state.primarySlotName = "FullBody";
                    state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Loop", true, 0.14f, 0.16f, false, false, 1.25f);
                    const int gripClip = PlayClipOnSlot(inst, "RightHandFingers", "Grip_DoorLever_R", false, 0.18f, 0.18f, false, true, 0.0f);
                    ScrubRightHandFingersClosure(inst, gripClip, 0.06f);
                }
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                DoorState* ds = act.Door();
                if (ds == nullptr) return false;
                auto& props = ctx.props.Props();
                InteractiveProp* handlePtr = (act.propIndex >= 0 && static_cast<size_t>(act.propIndex) < props.size())
                                                     ? &props[static_cast<size_t>(act.propIndex)]
                                                     : nullptr;
                InteractiveProp* leafPtr =
                        (handlePtr != nullptr && handlePtr->pairedDoorLeafIndex >= 0 &&
                         static_cast<size_t>(handlePtr->pairedDoorLeafIndex) < props.size())
                                ? &props[static_cast<size_t>(handlePtr->pairedDoorLeafIndex)]
                                : nullptr;

                if (!ds->closingMode)
                {
                    const float t = act.elapsedSec;
                    const float tPrev = act.prevElapsedSec;
                    act.handWeight = EvaluateContactWindowWeight(t, 0.22f, 0.76f, 0.18f, 0.20f);
                    const float wrapU = SmoothStep01((t - 0.16f) / 0.14f);
                    const float releaseU = SmoothStep01((t - 0.68f) / 0.14f);
                    ScrubRightHandFingersClosure(inst, act.activeClipIndex, glm::mix(0.06f, 0.90f, wrapU * (1.0f - releaseU)));

                    if (handlePtr != nullptr)
                    {
                        const float pressUp = SmoothStep01((t - 0.28f) / 0.18f);
                        const float pressRel = SmoothStep01((t - 0.62f) / 0.16f);
                        handlePtr->leverAngleDeg = 35.0f * pressUp * (1.0f - pressRel);
                    }
                    if (leafPtr != nullptr)
                    {
                        if (t >= 0.46f && t < 0.78f)
                        {
                            leafPtr->doorIsOpen = true;
                            leafPtr->doorTargetAngleDeg = 75.0f;
                            leafPtr->doorHandDriven = true;
                            leafPtr->doorOpenAngleDeg = glm::mix(ds->startAngleDeg, 22.0f, SmoothStep01((t - 0.46f) / 0.32f));
                            leafPtr->doorAngularVelDeg = 175.0f;
                        }
                        else if (t >= 0.78f)
                        {
                            leafPtr->doorIsOpen = true;
                            leafPtr->doorTargetAngleDeg = 75.0f;
                            leafPtr->doorHandDriven = false;
                        }
                    }

                    const float prevU = SmoothStep01((tPrev - 0.46f) / 0.30f);
                    const float currU = SmoothStep01((t - 0.46f) / 0.30f);
                    if (ds->stepBackActive && currU > prevU + 1e-6f)
                    {
                        MoveCapsuleXZ(inst, (ds->stepBackTo - ds->stepBackFrom) * (currU - prevU), 1.0f, ctx.collision, in.hasTerrain);
                    }
                    if (t >= 0.96f)
                    {
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }
                    return false;
                }

                // 3-stage manual close
                const Model* model = inst.GetModel().get();
                const int gripClipIdx = (model != nullptr) ? FindClipBySubstring(*model, "Grip_DoorLever_R") : -1;
                ds->stageElapsedSec += in.dt;

                if (ds->closeStage == 0)
                {
                    const glm::vec3 curW = inst.GetWorldPosition();
                    const bool isLastWp = (ds->waypointIdx >= ds->waypointCount - 1);
                    const glm::vec3 wp = ds->waypoints[std::clamp(ds->waypointIdx, 0, std::max(0, ds->waypointCount - 1))];
                    const glm::vec3 toWp(wp.x - curW.x, 0.0f, wp.z - curW.z);
                    const float distWp = glm::length(toWp);
                    const float walkSpeed = ds->closeFromBack ? 1.75f : 1.50f;
                    if (distWp > 1e-4f)
                    {
                        MoveCapsuleXZ(inst, (toWp / distWp) * std::min(distWp, walkSpeed * in.dt), 1.0f, ctx.collision, in.hasTerrain);
                    }
                    float desiredYaw = ds->pullStartYawRad;
                    if ((!isLastWp || distWp > 0.24f) && distWp > 0.05f)
                    {
                        desiredYaw = ComputeApproachYawRad(curW, wp);
                    }
                    TurnYawToward(inst, desiredYaw, 360.0f, in.dt);
                    if (!isLastWp && distWp < 0.16f) ++ds->waypointIdx;

                    const float distFinal = glm::length(glm::vec2(ds->pullStartPos.x - curW.x, ds->pullStartPos.z - curW.z));
                    if (isLastWp && distFinal < 0.36f)
                    {
                        if (!ds->armAnimPlayed)
                        {
                            PlayClipOnSlot(inst, "RightArm", "Interact_R", false, 0.14f, 0.22f, false, false, 1.85f);
                            ds->armAnimPlayed = true;
                        }
                        const float reachU = SmoothStep01((0.36f - distFinal) / 0.32f);
                        act.handWeight = std::max(act.handWeight, reachU);
                        if (!ds->closeFromBack && gripClipIdx >= 0)
                        {
                            ScrubRightHandFingersClosure(inst, gripClipIdx, glm::mix(0.06f, 0.90f, reachU));
                        }
                    }
                    else
                    {
                        act.handWeight = DampFloat(act.handWeight, 0.0f, 0.08f, in.dt);
                    }

                    float yawErrDeg = glm::degrees(ds->pullStartYawRad) - inst.GetRotation().y;
                    while (yawErrDeg > 180.0f) yawErrDeg -= 360.0f;
                    while (yawErrDeg < -180.0f) yawErrDeg += 360.0f;
                    if ((isLastWp && distFinal <= 0.06f && std::fabs(yawErrDeg) <= 14.0f) || ds->stageElapsedSec >= 1.65f)
                    {
                        ds->closeStage = 1;
                        ds->stageElapsedSec = 0.0f;
                        ds->pullStartPos = inst.GetWorldPosition();
                        ds->pullStartYawRad = glm::radians(inst.GetRotation().y);
                        act.handWeight = 1.0f;
                        if (!ds->armAnimPlayed)
                        {
                            PlayClipOnSlot(inst, "RightArm", "Interact_R", false, 0.12f, 0.22f, false, false, 1.85f);
                            ds->armAnimPlayed = true;
                        }
                        if (!ds->closeFromBack)
                        {
                            if (gripClipIdx >= 0) ScrubRightHandFingersClosure(inst, gripClipIdx, 0.90f);
                            act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Bwd_Loop", true, 0.12f, 0.16f, false, false, 1.35f);
                        }
                        else
                        {
                            act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Walk_Loop", true, 0.12f, 0.20f, false, false, 0.90f);
                        }
                    }
                }
                else if (ds->closeStage == 1)
                {
                    const float stageDur = ds->closeFromBack ? 0.36f : 0.48f;
                    const float uPrev = SmoothStep01((ds->stageElapsedSec - in.dt) / stageDur);
                    const float uCurr = SmoothStep01(ds->stageElapsedSec / stageDur);
                    act.handWeight = 1.0f;

                    MoveCapsuleXZ(inst, (ds->pullEndPos - ds->pullStartPos) * (uCurr - uPrev), 1.0f, ctx.collision, in.hasTerrain);
                    float dYaw = ds->pullEndYawRad - ds->pullStartYawRad;
                    while (dYaw > glm::pi<float>()) dYaw -= glm::two_pi<float>();
                    while (dYaw < -glm::pi<float>()) dYaw += glm::two_pi<float>();
                    inst.SetRotation(glm::vec3(0.0f, glm::degrees(ds->pullStartYawRad + dYaw * uCurr), 0.0f));

                    if (!ds->closeFromBack && gripClipIdx >= 0)
                    {
                        ScrubRightHandFingersClosure(inst, gripClipIdx, glm::mix(0.90f, 0.25f, SmoothStep01((uCurr - 0.85f) / 0.15f)));
                    }
                    if (leafPtr != nullptr)
                    {
                        const float handTargetAngle = std::min(ds->startAngleDeg, ds->closeFromBack ? 42.0f : 34.0f);
                        leafPtr->doorIsOpen = false;
                        leafPtr->doorTargetAngleDeg = 0.0f;
                        leafPtr->doorHandDriven = true;
                        leafPtr->doorOpenAngleDeg = glm::mix(ds->startAngleDeg, handTargetAngle, uCurr);
                        leafPtr->doorAngularVelDeg = ds->closeFromBack ? -175.0f : -145.0f;
                    }
                    if (ds->stageElapsedSec >= stageDur)
                    {
                        ds->closeStage = 2;
                        ds->stageElapsedSec = 0.0f;
                        ds->pullStartPos = inst.GetWorldPosition();
                        if (leafPtr != nullptr)
                        {
                            leafPtr->doorIsOpen = false;
                            leafPtr->doorTargetAngleDeg = 0.0f;
                            leafPtr->doorHandDriven = false;
                        }
                        if (ds->closeFromBack)
                        {
                            act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Idle_Loop", true, 0.22f, 0.20f, false, false, 1.0f);
                        }
                    }
                }
                else
                {
                    const float stageDur = ds->closeFromBack ? 0.28f : 0.34f;
                    const float uPrev = SmoothStep01((ds->stageElapsedSec - in.dt) / 0.22f);
                    const float uCurr = SmoothStep01(ds->stageElapsedSec / 0.22f);
                    const float fadeU = SmoothStep01(ds->stageElapsedSec / 0.24f);
                    act.handWeight = 1.0f - fadeU;

                    if (!ds->closeFromBack)
                    {
                        MoveCapsuleXZ(inst, (ds->exitEndPos - ds->pullStartPos) * (uCurr - uPrev), 1.0f, ctx.collision, in.hasTerrain);
                        const DoorRestFrame df = (handlePtr != nullptr) ? ComputeDoorRestFrame(*handlePtr, leafPtr) : DoorRestFrame{};
                        TurnYawToward(inst, ComputeApproachYawRad(ds->exitEndPos, ds->exitEndPos - df.front), 180.0f, in.dt);
                        if (gripClipIdx >= 0) ScrubRightHandFingersClosure(inst, gripClipIdx, glm::mix(0.25f, 0.06f, fadeU));
                        if (ds->stageElapsedSec >= 0.22f && ds->stageElapsedSec - in.dt < 0.22f)
                        {
                            act.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Idle_Loop", true, 0.16f, 0.18f, false, false, 1.0f);
                        }
                    }
                    if (ds->stageElapsedSec >= stageDur)
                    {
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }
                }
                return false;
            }

            void ApplyTargetsPreEval(ModelInstance& inst,
                                     const ActiveInteractionState& act,
                                     IKTargetContext& targetCtx,
                                     const InteractionContext& ctx) const override
            {
                const DoorState* ds = act.Door();
                if (ds == nullptr || act.propIndex < 0) return;

                const auto& props = ctx.props.Props();
                const InteractiveProp& handle = props[static_cast<size_t>(act.propIndex)];
                const InteractiveProp* leafPtr =
                        (handle.pairedDoorLeafIndex >= 0 && static_cast<size_t>(handle.pairedDoorLeafIndex) < props.size())
                                ? &props[static_cast<size_t>(handle.pairedDoorLeafIndex)]
                                : nullptr;
                const glm::vec3 charPos = inst.GetWorldPosition();
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);
                const float sc = std::max(1e-4f, inst.GetScale());
                targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, 0.48f);

                if (!ds->closingMode)
                {
                    const glm::quat qHandWorld = BuildDoorLeverHandRotWorld(handle);
                    const glm::vec3 barWorld = handle.GripWorldR();
                    const glm::vec3 leverFront = glm::normalize(handle.rotation * glm::vec3(0.0f, 0.0f, 1.0f));
                    const float appS = SmoothStep01((act.elapsedSec - 0.16f) / 0.12f);
                    const glm::vec3 gripGoal = barWorld + (leverFront * 0.055f + glm::vec3(0.0f, 0.050f, 0.0f)) * (1.0f - appS);
                    const glm::vec3 wristGoal = handle.hasHandGripPoseR
                                                        ? (gripGoal - qHandWorld * (handle.handGripOffsetLocalR * sc))
                                                        : gripGoal;
                    const glm::vec3 doorPoleR = charPos + glm::vec3(0.0f, 1.08f * sc, 0.0f) + charRight * (0.48f * sc) - charFwd * (0.30f * sc);
                    targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoal, qHandWorld, true, act.handWeight, doorPoleR, true);

                    const DoorRestFrame df = ComputeDoorRestFrame(handle, leafPtr);
                    const float gazeShift = std::clamp((act.elapsedSec - 0.50f) / 0.35f, 0.0f, 1.0f);
                    const glm::vec3 doorwayLook = df.center + glm::vec3(0.0f, 1.45f * sc, 0.0f) - df.front * 1.40f;
                    IKTarget gaze;
                    gaze.active = true;
                    gaze.position = glm::mix(barWorld, doorwayLook, gazeShift);
                    gaze.weight = 0.80f * act.handWeight;
                    targetCtx.targets["LookAt"] = gaze;
                }
                else if (leafPtr != nullptr)
                {
                    if (ds->closeFromBack)
                    {
                        const float leafHalfT = std::clamp(leafPtr->halfExtents.z, 0.025f, 0.040f);
                        const glm::vec3 leafFront = glm::normalize(leafPtr->rotation * glm::vec3(0.0f, 0.0f, 1.0f));
                        const float palmThick = std::clamp(ctx.settings.handNormalOffset, 0.024f, 0.055f) * sc;
                        const glm::vec3 panelPt = leafPtr->position + leafPtr->rotation * glm::vec3(ds->panelLocalX, 1.18f, -leafHalfT);
                        const glm::vec3 pushPoleR = charPos + glm::vec3(0.0f, 1.12f * sc, 0.0f) + charRight * (0.42f * sc) - charFwd * (0.28f * sc);
                        if (act.handWeight > 1e-3f)
                        {
                            targetCtx.targets["HandR"] = BuildSurfaceHandTarget(
                                    panelPt, -leafFront, glm::vec3(0.0f, 1.0f, 0.0f), palmThick, act.handWeight, pushPoleR, true, true, true, 0.085f * sc);
                            targetCtx.openPalmAlphaR = act.handWeight;
                        }
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = panelPt;
                        gaze.weight = 0.75f * std::max(0.45f, act.handWeight);
                        targetCtx.targets["LookAt"] = gaze;
                    }
                    else
                    {
                        const glm::quat qHandWorld = BuildDoorLeverHandRotWorld(handle);
                        const glm::vec3 barWorld = handle.GripWorldR();
                        const glm::vec3 leverFront = glm::normalize(handle.rotation * glm::vec3(0.0f, 0.0f, 1.0f));
                        const float preFrac = (ds->closeStage == 0) ? (1.0f - act.handWeight) : 0.0f;
                        const glm::vec3 gripGoal = barWorld + (leverFront * 0.06f + glm::vec3(0.0f, 0.04f, 0.0f)) * preFrac;
                        const glm::vec3 wristGoal = handle.hasHandGripPoseR
                                                            ? (gripGoal - qHandWorld * (handle.handGripOffsetLocalR * sc))
                                                            : gripGoal;
                        const glm::vec3 pullPoleR = charPos + glm::vec3(0.0f, 1.08f * sc, 0.0f) + charRight * (0.48f * sc) - charFwd * (0.30f * sc);
                        if (act.handWeight > 1e-3f)
                        {
                            targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoal, qHandWorld, true, act.handWeight, pullPoleR, true);
                        }
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = barWorld;
                        gaze.weight = 0.75f * std::max(0.45f, act.handWeight);
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateDoorInteractionHandler()
    {
        return std::make_unique<DoorInteractionHandler>();
    }
} // namespace RAnimation
