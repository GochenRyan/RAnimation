#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <glm/gtc/constants.hpp>

#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKMath.h>
#include <IK/Interactions/InteractionCommon.h>
#include <IK/Interactions/InteractionPropManager.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        glm::quat BuildCupHoldHandRotWorld(const glm::vec3& charFwd, const glm::vec3& charRight)
        {
            const glm::vec3 handZ(0.0f, 1.0f, 0.0f);
            glm::vec3 handY = charFwd * 0.84f - charRight * 0.54f;
            handY.y = 0.0f;
            const float lenY = glm::length(handY);
            handY = (lenY > 1e-5f) ? (handY / lenY) : glm::vec3(0.0f, 0.0f, -1.0f);
            const glm::vec3 handX = glm::normalize(glm::cross(handY, handZ));
            return glm::normalize(glm::quat_cast(glm::mat3(handX, handY, handZ)));
        }

        glm::quat BuildTopPinchHandRotWorld(const glm::vec3& charFwd, const glm::vec3& charRight)
        {
            const glm::vec3 handX(0.0f, 1.0f, 0.0f);
            glm::vec3 handY = charFwd * 0.84f - charRight * 0.54f;
            handY.y = 0.0f;
            const float lenY = glm::length(handY);
            handY = (lenY > 1e-5f) ? (handY / lenY) : glm::vec3(0.0f, 0.0f, -1.0f);
            const glm::vec3 handZ = glm::normalize(glm::cross(handX, handY));
            return glm::normalize(glm::quat_cast(glm::mat3(handX, handY, handZ)));
        }

        glm::quat BuildCupArchetypeHoldHandRotWorld(const InteractiveProp& cup,
                                                    const glm::vec3& charFwd,
                                                    const glm::vec3& charRight)
        {
            return (cup.graspArchetype == GraspArchetype::TopPinch)
                           ? BuildTopPinchHandRotWorld(charFwd, charRight)
                           : BuildCupHoldHandRotWorld(charFwd, charRight);
        }

        glm::quat BuildCupReachHandRotWorld(const InteractiveProp& cup,
                                            const glm::vec3& charFwd,
                                            const glm::vec3& charRight)
        {
            if (cup.graspArchetype == GraspArchetype::TopPinch)
            {
                return BuildTopPinchHandRotWorld(charFwd, charRight);
            }
            const glm::quat holdRot = BuildCupHoldHandRotWorld(charFwd, charRight);
            if (cup.graspArchetype == GraspArchetype::CylinderWrap || !cup.hasHandGripPoseR)
            {
                return holdRot;
            }
            const glm::quat exactReach = glm::normalize(cup.rotation * glm::inverse(cup.gripRotationLocalR));
            const glm::vec3 exactHandY = exactReach * glm::vec3(0.0f, 1.0f, 0.0f);
            return (glm::dot(exactHandY, charFwd) > 0.25f) ? exactReach : holdRot;
        }

        glm::vec3 ComputePreGraspOffsetWorld(const InteractiveProp& cup,
                                             const glm::vec3& charPos,
                                             const glm::vec3& charFwd,
                                             const glm::vec3& charRight)
        {
            if (cup.graspArchetype == GraspArchetype::TopPinch)
            {
                return glm::vec3(0.0f, 0.105f, 0.0f);
            }
            if (cup.graspArchetype == GraspArchetype::CylinderWrap)
            {
                glm::vec3 approachDir = charRight * 0.65f - charFwd * 0.76f;
                approachDir.y = 0.0f;
                const float len = glm::length(approachDir);
                approachDir = (len > 1e-5f) ? (approachDir / len) : charRight;
                return approachDir * (0.075f + 0.5f * cup.autoBoundsRadius) + glm::vec3(0.0f, 0.035f, 0.0f);
            }
            glm::vec3 handleAxis = cup.rotation * glm::vec3(cup.gripOffsetLocalR.x, 0.0f, cup.gripOffsetLocalR.z);
            handleAxis.y = 0.0f;
            const float hLen = glm::length(handleAxis);
            const glm::vec3 approachDir = (hLen > 1e-4f) ? (handleAxis / hLen) : charRight;
            glm::vec3 dirToChar(charPos.x - cup.position.x, 0.0f, charPos.z - cup.position.z);
            const float dLen = glm::length(dirToChar);
            dirToChar = (dLen > 1e-4f) ? (dirToChar / dLen) : (-charFwd);
            if (glm::dot(approachDir, dirToChar) < -0.20f)
            {
                return glm::vec3(0.0f, 0.125f, 0.0f) + dirToChar * 0.045f;
            }
            return approachDir * 0.085f + glm::vec3(0.0f, 0.035f, 0.0f);
        }

        class CupInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::Cup; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation&, const InteractionContext&) const override
            {
                return glm::vec3(0.0f, 0.0f, 0.68f);
            }

            bool EvaluateProximityTrigger(ModelInstance& inst,
                                          const StaticIKStation& st,
                                          float maxRange,
                                          const InteractionContext& ctx,
                                          int& outPropIndex,
                                          float& outDist) const override
            {
                const float limit = std::min(maxRange, ctx.settings.cupInteractRange);
                const float warpCap = std::min(ctx.settings.maxTranslationWarp, ctx.settings.cupMaxTranslationWarp);
                const glm::vec3 pos = inst.GetWorldPosition();
                const EntityId requester = inst.GetEntityId();
                const auto& props = ctx.props.Props();

                int bestProp = -1;
                float bestD = limit;
                bool hasAny = false;
                for (size_t pi = 0; pi < props.size(); ++pi)
                {
                    const InteractiveProp& p = props[pi];
                    if (p.stationType != st.stationType) continue;
                    hasAny = true;
                    if (!p.IsAvailableFor(requester)) continue;
                    const glm::vec3 anchor = p.attachable ? p.position : st.position;
                    const float d = glm::length(glm::vec2(anchor.x - pos.x, anchor.z - pos.z));
                    if (d >= bestD) continue;
                    if (!ctx.props.CanReachProp(pos, p, warpCap, ctx.collision)) continue;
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
                    if (d < limit)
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
                                         bool autoTriggered,
                                         int propIndex,
                                         const InteractionContext& ctx,
                                         ActiveInteractionState& outState,
                                         MotionWarpTarget& outWarp,
                                         bool& outWantWarp) const override
            {
                const glm::vec3 curPos = inst.GetWorldPosition();
                const auto& props = ctx.props.Props();
                if (propIndex >= 0 && !autoTriggered)
                {
                    const float warpCap = std::min(ctx.settings.maxTranslationWarp, ctx.settings.cupMaxTranslationWarp);
                    if (!ctx.props.CanReachProp(curPos, props[static_cast<size_t>(propIndex)], warpCap, ctx.collision))
                    {
                        return false;
                    }
                }
                const glm::vec3 propPos = (propIndex >= 0) ? props[static_cast<size_t>(propIndex)].position : st.position;
                const bool isGroundCup = (propPos.y < curPos.y + 0.50f);

                CupCarryState cc{};
                cc.isGroundPickup = isGroundCup;
                outState.payload = cc;
                outState.anchorWorld = propPos;
                outState.targetYawRad = ComputeApproachYawRad(curPos, propPos);

                const glm::vec3 dirToChar = glm::normalize(
                        glm::vec3(curPos.x - propPos.x, 0.0f, curPos.z - propPos.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
                outWarp.worldPosition = glm::vec3(propPos.x, curPos.y, propPos.z) + dirToChar * 0.55f;
                outWarp.worldYawRad = outState.targetYawRad;
                outWarp.maxTranslationWarp = std::min(ctx.settings.maxTranslationWarp, ctx.settings.cupMaxTranslationWarp);
                outWarp.warpStartSec = 0.0f;
                outWarp.warpEndSec = isGroundCup ? 0.55f : 0.45f;
                outWantWarp = ctx.settings.enableMotionWarping;
                return true;
            }

            void CommitStart(ModelInstance& inst,
                             const StaticIKStation&,
                             ActiveInteractionState& state,
                             const InteractionContext& ctx) const override
            {
                CupCarryState* cc = state.CupCarry();
                if (cc == nullptr) return;
                if (state.propIndex >= 0)
                {
                    InteractiveProp& cupProp = ctx.props.Props()[static_cast<size_t>(state.propIndex)];
                    cupProp.occupiedEntity = state.entityId;
                    if (cupProp.settling)
                    {
                        cupProp.position = cupProp.settleToPos;
                        cupProp.rotation = cupProp.settleToRot;
                        cupProp.settling = false;
                    }
                }
                state.primarySlotName = "RightHandFingers";
                state.activeClipIndex = PlayClipOnSlot(inst, "RightHandFingers", "Grip_CupHandle_R", false, 0.15f, 0.2f, false, true, 0.0f);
                ScrubRightHandFingersClosure(inst, state.activeClipIndex, 0.08f);
                if (cc->isGroundPickup && PlayClipOnSlot(inst, "FullBody", "PickUp_Kneeling", false, 0.15f, 0.25f, false, false) >= 0)
                {
                    cc->preGraspEndSec = 0.58f;
                    cc->contactTimeSec = 0.85f;
                    cc->liftDurSec = 0.58f;
                    state.rootControlled = true;
                }
                else
                {
                    cc->isGroundPickup = false;
                    cc->preGraspEndSec = 0.28f;
                    cc->contactTimeSec = 0.50f;
                    cc->liftDurSec = 0.35f;
                    PlayClipOnSlot(inst, "UpperBody", "PickUp_Table_R", false, 0.15f, 0.25f, false, false);
                    ctx.system.MarkUpperBodyOwned(inst);
                }
            }

            bool UpdatePreAnimation(ModelInstance& inst,
                                    ActiveInteractionState& act,
                                    const InteractionUpdateInput& in,
                                    const InteractionContext& ctx) const override
            {
                CupCarryState* cc = act.CupCarry();
                if (cc == nullptr) return false;
                const float preGraspEndSec = cc->preGraspEndSec;
                const float contactSec = cc->contactTimeSec;
                const float fadeInDur = cc->isGroundPickup ? 0.22f : 0.18f;

                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, preGraspEndSec, std::numeric_limits<float>::infinity(), fadeInDur, 0.15f);
                const float targetClosure = (act.propIndex >= 0)
                                                    ? ctx.props.Props()[static_cast<size_t>(act.propIndex)].targetFingerClosure
                                                    : 1.0f;
                const float approachSmooth = SmoothStep01((act.elapsedSec - preGraspEndSec) / std::max(1e-3f, contactSec - preGraspEndSec));
                ScrubRightHandFingersClosure(inst, act.activeClipIndex, glm::mix(0.08f, targetClosure, approachSmooth));

                if (cc->isGroundPickup && act.rootControlled)
                {
                    const AnimSlot* fbSlot = inst.GetGraph() ? inst.GetGraph()->FindSlot("FullBody") : nullptr;
                    if (act.elapsedSec >= 1.55f || (act.elapsedSec >= contactSec + 0.35f && (fbSlot == nullptr || fbSlot->IsIdle())))
                    {
                        act.rootControlled = false;
                    }
                }

                if (act.propIndex >= 0 && act.elapsedSec >= contactSec - 1e-4f)
                {
                    InteractiveProp& cup = ctx.props.Props()[static_cast<size_t>(act.propIndex)];
                    if (!cup.attached && (cup.occupiedEntity == kInvalidEntityId || cup.occupiedEntity == inst.GetEntityId()))
                    {
                        const glm::vec3 curCharPos = inst.GetWorldPosition();
                        const float contactDistXZ = glm::length(glm::vec2(cup.position.x - curCharPos.x, cup.position.z - curCharPos.z));
                        bool shoulderOutOfReach = false;
                        const std::shared_ptr<Model> model = inst.GetModel();
                        if (inst.HasCleanCpuPose() && model && model->HasIKRig())
                        {
                            const int32_t uaR = model->GetIKRig().FindSemanticNode("upperarm_r");
                            const auto& pv = inst.MutableCpuPose();
                            if (uaR >= 0 && static_cast<size_t>(uaR) < pv.size())
                            {
                                std::vector<glm::mat4> gTmp;
                                Pose pView{const_cast<Transform*>(pv.data()), static_cast<uint32_t>(pv.size())};
                                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), pView, gTmp);
                                if (static_cast<size_t>(uaR) < gTmp.size())
                                {
                                    const glm::vec3 shoulderWorld = glm::vec3(inst.GetLocalTransformMatrix() * gTmp[static_cast<size_t>(uaR)][3]);
                                    shoulderOutOfReach = (glm::length(cup.GripWorldR() - shoulderWorld) > 0.96f);
                                }
                            }
                        }
                        if (in.hasTerrain && (contactDistXZ > 0.85f || shoulderOutOfReach))
                        {
                            ctx.system.StopInteraction(inst, ctx.collision);
                            return true;
                        }
                        const float yawRad = glm::radians(inst.GetRotation().y);
                        cc->attachCaptured = true;
                        cc->attachTimeSec = act.elapsedSec;
                        cc->attachStartGripWorld = cup.GripWorldR();
                        cc->attachStartHandRotWorld = BuildCupReachHandRotWorld(cup, ForwardFromYaw(yawRad), RightFromYaw(yawRad));
                        cup.settling = false;
                        cup.attached = true;
                        cup.attachedEntity = inst.GetEntityId();
                        cup.occupiedEntity = inst.GetEntityId();
                    }
                    else if (cup.attached && cup.attachedEntity != inst.GetEntityId())
                    {
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }
                    act.phase = InteractionPhase::Hold;
                }
                return false;
            }

            void ApplyTargetsPreEval(ModelInstance& inst,
                                     const ActiveInteractionState& act,
                                     IKTargetContext& targetCtx,
                                     const InteractionContext& ctx) const override
            {
                const CupCarryState* cc = act.CupCarry();
                if (cc == nullptr || act.propIndex < 0) return;

                const InteractiveProp& cup = ctx.props.Props()[static_cast<size_t>(act.propIndex)];
                const bool attachedToMe = cup.attached && cup.attachedEntity == inst.GetEntityId();
                const glm::vec3 charPos = inst.GetWorldPosition();
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);
                const glm::vec3 poleR = charPos + glm::vec3(0.0f, 1.1f, 0.0f) + charRight * 0.45f - charFwd * 0.35f;

                const glm::vec3 holdOffsetChest = (cup.graspArchetype == GraspArchetype::TopPinch)
                                                          ? glm::vec3(0.18f, -0.10f, -0.34f)
                                                          : glm::vec3(0.18f, -0.05f, -0.34f);
                const glm::vec3 poleOffsetChest(0.48f, -0.16f, 0.32f);
                const glm::quat holdHandRotModel = BuildCupArchetypeHoldHandRotWorld(
                        cup, glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(1.0f, 0.0f, 0.0f));
                const glm::quat holdHandRotWorld = BuildCupArchetypeHoldHandRotWorld(cup, charFwd, charRight);

                const glm::vec3 cupGripWorld = cup.GripWorldR();
                const float liftDurSec = cc->liftDurSec;
                float lookAtWeight = 0.85f * act.handWeight;
                const float liftU = (attachedToMe && cc->attachCaptured)
                                            ? std::clamp((act.elapsedSec - cc->attachTimeSec) / std::max(1e-3f, liftDurSec), 0.0f, 1.0f)
                                            : (attachedToMe ? 1.0f : 0.0f);

                if (attachedToMe && liftU >= 1.0f - 1e-4f)
                {
                    const glm::vec3 wristOffsetChest = cup.hasHandGripPoseR
                                                               ? (holdOffsetChest - holdHandRotModel * cup.handGripOffsetLocalR)
                                                               : holdOffsetChest;
                    IKTarget holdTgt = BuildPropGraspTarget(
                            wristOffsetChest, holdHandRotModel, cup.hasHandGripPoseR, act.handWeight, poleOffsetChest, true);
                    holdTgt.space = IKTargetSpace::BoneYawAligned;
                    holdTgt.referenceBone = "spine_03";
                    targetCtx.targets["HandR"] = holdTgt;

                    const float gazeFade = cc->attachCaptured
                                                   ? (1.0f - std::clamp((act.elapsedSec - (cc->attachTimeSec + liftDurSec)) / 0.35f, 0.0f, 1.0f))
                                                   : 0.0f;
                    lookAtWeight = 0.85f * act.handWeight * gazeFade;
                    if (lookAtWeight > 1e-3f)
                    {
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = charPos + glm::vec3(0.0f, 1.22f, 0.0f) + charFwd * 0.34f + charRight * 0.18f;
                        gaze.weight = lookAtWeight;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
                else
                {
                    glm::vec3 targetGripWorld = cupGripWorld;
                    glm::quat targetHandRot = BuildCupReachHandRotWorld(cup, charFwd, charRight);
                    const float sc = std::max(1e-4f, inst.GetScale());

                    if (attachedToMe)
                    {
                        glm::vec3 chestWorld = charPos + glm::vec3(0.0f, 1.27f * sc, 0.0f);
                        if (inst.HasCleanCpuPose() && inst.GetModel() && inst.GetModel()->HasIKRig())
                        {
                            const Model& mdl = *inst.GetModel();
                            const int32_t sp3 = mdl.GetIKRig().FindSemanticNode("spine_03");
                            const auto& pv = inst.MutableCpuPose();
                            if (sp3 >= 0 && static_cast<size_t>(sp3) < pv.size())
                            {
                                std::vector<glm::mat4> gTmp;
                                Pose pView{const_cast<Transform*>(pv.data()), static_cast<uint32_t>(pv.size())};
                                ComputeModelSpaceGlobals(mdl.GetNodeParentIndices(), mdl.GetBindPose(), pView, gTmp);
                                if (static_cast<size_t>(sp3) < gTmp.size())
                                {
                                    chestWorld = glm::vec3(inst.GetLocalTransformMatrix() * gTmp[static_cast<size_t>(sp3)][3]);
                                }
                            }
                        }
                        const glm::vec3 holdGripWorld = chestWorld +
                                                        charRight * (holdOffsetChest.x * sc) +
                                                        glm::vec3(0.0f, holdOffsetChest.y * sc, 0.0f) -
                                                        charFwd * (holdOffsetChest.z * sc);
                        const float liftSmooth = SmoothStep01(liftU);
                        const float liftArcY = cc->attachCaptured ? (0.045f * std::sin(glm::pi<float>() * liftU)) : 0.0f;
                        targetGripWorld = cc->attachCaptured
                                                  ? (glm::mix(cc->attachStartGripWorld, holdGripWorld, liftSmooth) + glm::vec3(0.0f, liftArcY, 0.0f))
                                                  : holdGripWorld;
                        targetHandRot = cc->attachCaptured
                                                ? glm::normalize(glm::slerp(cc->attachStartHandRotWorld, holdHandRotWorld, liftSmooth))
                                                : holdHandRotWorld;
                    }
                    else
                    {
                        const glm::vec3 preGraspWorld = cupGripWorld + ComputePreGraspOffsetWorld(cup, charPos, charFwd, charRight);
                        const float approachSmooth = SmoothStep01((act.elapsedSec - cc->preGraspEndSec) / std::max(1e-3f, cc->contactTimeSec - cc->preGraspEndSec));
                        targetGripWorld = glm::mix(preGraspWorld, cupGripWorld, approachSmooth);
                    }

                    if (!cc->isGroundPickup && targetGripWorld.y < charPos.y + 0.78f)
                    {
                        const float lowDrop = std::clamp(targetGripWorld.y - (charPos.y + 0.78f), -0.25f, 0.0f) * act.handWeight;
                        if (lowDrop < -1e-4f)
                        {
                            targetCtx.pelvisOffsetY = std::min(targetCtx.pelvisOffsetY, lowDrop);
                            targetCtx.forcePelvisDrop = true;
                        }
                    }

                    const glm::vec3 wristGoal = cup.hasHandGripPoseR
                                                        ? (targetGripWorld - targetHandRot * (cup.handGripOffsetLocalR * sc))
                                                        : targetGripWorld;
                    targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoal, targetHandRot, cup.hasHandGripPoseR, act.handWeight, poleR, true);
                    if (lookAtWeight > 1e-3f)
                    {
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = attachedToMe ? targetGripWorld : cupGripWorld;
                        gaze.weight = lookAtWeight;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateCupInteractionHandler()
    {
        return std::make_unique<CupInteractionHandler>();
    }
} // namespace RAnimation
