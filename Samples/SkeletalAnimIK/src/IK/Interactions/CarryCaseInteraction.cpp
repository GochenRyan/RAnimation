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

        void BuildCaseArchetypeHandRots(CaseGraspArchetype archetype,
                                        const glm::vec3& caseRight,
                                        const glm::vec3& caseFwd,
                                        glm::quat& outRotL,
                                        glm::quat& outRotR)
        {
            const glm::vec3 r = glm::normalize(caseRight);
            const glm::vec3 u(0.0f, 1.0f, 0.0f);
            glm::vec3 f = caseFwd - r * glm::dot(caseFwd, r);
            f = (glm::length(f) > 1e-4f) ? glm::normalize(f) : glm::normalize(glm::cross(u, r));

            switch (archetype)
            {
            case CaseGraspArchetype::SideHandlesOverhand:
            case CaseGraspArchetype::TopHandleSingle:
                outRotR = BuildCalibratedHandRotWorld(true, -r * 0.985f + u * 0.17f, -r * 0.17f - u * 0.985f);
                outRotL = BuildCalibratedHandRotWorld(false, +r * 0.985f + u * 0.17f, +r * 0.17f - u * 0.985f);
                break;
            case CaseGraspArchetype::SideHandlesUnderhand:
                outRotR = BuildCalibratedHandRotWorld(true, -r * 0.34f + u * 0.940f, -r * 0.44f + f * 0.898f);
                outRotL = BuildCalibratedHandRotWorld(false, +r * 0.34f + u * 0.940f, +r * 0.44f + f * 0.898f);
                break;
            case CaseGraspArchetype::BottomEdgeCradle:
                outRotR = BuildCalibratedHandRotWorld(true, -r * 0.52f + u * 0.854f, -r * 0.28f + f * 0.960f);
                outRotL = BuildCalibratedHandRotWorld(false, +r * 0.52f + u * 0.854f, +r * 0.28f + f * 0.960f);
                break;
            case CaseGraspArchetype::SideClamp:
            default:
                outRotR = BuildCalibratedHandRotWorld(true, -r, f * 0.954f - u * 0.30f);
                outRotL = BuildCalibratedHandRotWorld(false, +r, f * 0.954f - u * 0.30f);
                break;
            }
        }

        struct CaseHoldParams
        {
            glm::vec3 centerChest{0.0f, -0.35f, -0.38f};
            glm::vec3 poleLChest{-0.42f, -0.10f, 0.22f};
            glm::vec3 poleRChest{+0.42f, -0.10f, 0.22f};
            float clavicleWeight = 0.36f;
        };

        CaseHoldParams ComputeCaseHoldParams(const InteractiveProp& box)
        {
            CaseHoldParams hp;
            switch (box.caseArchetype)
            {
            case CaseGraspArchetype::SideHandlesOverhand:
                hp.centerChest = glm::vec3(0.0f, -0.35f, -0.38f);
                hp.poleLChest = glm::vec3(-0.42f, -0.10f, 0.22f);
                hp.poleRChest = glm::vec3(+0.42f, -0.10f, 0.22f);
                hp.clavicleWeight = 0.32f;
                break;
            case CaseGraspArchetype::SideHandlesUnderhand:
                hp.centerChest = glm::vec3(0.0f, -0.18f, -0.36f);
                hp.poleLChest = glm::vec3(-0.34f, -0.26f, 0.26f);
                hp.poleRChest = glm::vec3(+0.34f, -0.26f, 0.26f);
                hp.clavicleWeight = 0.36f;
                break;
            case CaseGraspArchetype::BottomEdgeCradle:
                hp.centerChest = glm::vec3(0.0f, -0.34f, -0.38f);
                hp.poleLChest = glm::vec3(-0.36f, -0.24f, 0.24f);
                hp.poleRChest = glm::vec3(+0.36f, -0.24f, 0.24f);
                hp.clavicleWeight = 0.38f;
                break;
            case CaseGraspArchetype::TopHandleSingle:
                hp.centerChest = glm::vec3(0.29f, -0.45f, -0.05f);
                hp.poleRChest = glm::vec3(0.42f, -0.14f, 0.24f);
                hp.clavicleWeight = 0.22f;
                break;
            case CaseGraspArchetype::SideClamp:
            default:
                hp.centerChest = glm::vec3(0.0f, -0.18f, -0.36f);
                hp.poleLChest = glm::vec3(-0.44f, -0.18f, 0.24f);
                hp.poleRChest = glm::vec3(+0.44f, -0.18f, 0.24f);
                hp.clavicleWeight = 0.34f;
                break;
            }
            return hp;
        }

        class CarryCaseInteractionHandler final : public IInteractionHandler
        {
        public:
            StationKind Kind() const override { return StationKind::TwoHandCase; }

            glm::vec3 ComputeTeleportOffset(const StaticIKStation&, const InteractionContext&) const override
            {
                return glm::vec3(0.0f, 0.0f, 0.72f);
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
                    if (p.stationType != st.stationType) continue;
                    hasAny = true;
                    if (!p.IsAvailableFor(requester)) continue;
                    const glm::vec3 anchor = p.attachable ? p.position : st.position;
                    const float d = glm::length(glm::vec2(anchor.x - pos.x, anchor.z - pos.z));
                    if (d >= bestD) continue;
                    if (!ctx.props.CanReachProp(pos, p, ctx.settings.maxTranslationWarp, ctx.collision)) continue;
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
                    if (!ctx.props.CanReachProp(curPos, props[static_cast<size_t>(propIndex)], ctx.settings.maxTranslationWarp, ctx.collision))
                    {
                        return false;
                    }
                }
                const InteractiveProp* casePtr = (propIndex >= 0) ? &props[static_cast<size_t>(propIndex)] : nullptr;
                const glm::vec3 propPos = (casePtr != nullptr) ? casePtr->position : st.position;
                const CaseGraspArchetype arch = (casePtr != nullptr) ? casePtr->caseArchetype : CaseGraspArchetype::SideHandlesOverhand;
                const bool isSingleHand = (arch == CaseGraspArchetype::TopHandleSingle) || (casePtr != nullptr && !casePtr->twoHanded);
                const bool isGroundCase = (propPos.y < curPos.y + 0.50f);

                CupCarryState cc{};
                cc.isGroundPickup = isGroundCase;
                outState.payload = cc;
                outState.anchorWorld = propPos;
                outState.targetYawRad = ComputeApproachYawRad(curPos, propPos);

                const glm::vec3 dirToChar = glm::normalize(
                        glm::vec3(curPos.x - propPos.x, 0.0f, curPos.z - propPos.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
                outWarp.worldPosition = glm::vec3(propPos.x, curPos.y, propPos.z) + dirToChar * (isSingleHand ? 0.48f : 0.54f);
                outWarp.worldYawRad = outState.targetYawRad;
                outWarp.warpStartSec = 0.0f;
                outWarp.warpEndSec = isGroundCase ? 0.52f : 0.42f;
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
                InteractiveProp* casePtr = (state.propIndex >= 0) ? &ctx.props.Props()[static_cast<size_t>(state.propIndex)] : nullptr;
                if (casePtr != nullptr)
                {
                    casePtr->occupiedEntity = state.entityId;
                    if (casePtr->settling)
                    {
                        casePtr->position = casePtr->settleToPos;
                        casePtr->rotation = casePtr->settleToRot;
                        casePtr->settling = false;
                    }
                }
                const CaseGraspArchetype arch = (casePtr != nullptr) ? casePtr->caseArchetype : CaseGraspArchetype::SideHandlesOverhand;
                const bool isSingleHand = (arch == CaseGraspArchetype::TopHandleSingle) || (casePtr != nullptr && !casePtr->twoHanded);
                const char* gripClipR = (arch == CaseGraspArchetype::BottomEdgeCradle || arch == CaseGraspArchetype::SideClamp)
                                                ? "Grip_BoxCradle_R"
                                                : "Grip_CaseHandle_R";
                const char* gripClipL = (arch == CaseGraspArchetype::BottomEdgeCradle || arch == CaseGraspArchetype::SideClamp)
                                                ? "Grip_BoxCradle_L"
                                                : "Grip_CaseHandle_L";

                cc->fingerGripClipR = PlayClipOnSlot(inst, "RightHandFingers", gripClipR, false, 0.14f, 0.20f, false, true, 0.0f);
                ScrubHandFingersClosure(inst, "RightHandFingers", cc->fingerGripClipR, 0.06f);
                if (!isSingleHand)
                {
                    cc->fingerGripClipL = PlayClipOnSlot(inst, "LeftHandFingers", gripClipL, false, 0.14f, 0.20f, false, true, 0.0f);
                    ScrubHandFingersClosure(inst, "LeftHandFingers", cc->fingerGripClipL, 0.06f);
                }
                else
                {
                    cc->fingerGripClipL = -1;
                }

                if (cc->isGroundPickup && PlayClipOnSlot(inst, "FullBody", "PickUp_Kneeling", false, 0.15f, 0.25f, false, false) >= 0)
                {
                    state.primarySlotName = "FullBody";
                    cc->preGraspEndSec = 0.55f;
                    cc->contactTimeSec = 0.85f;
                    cc->liftDurSec = 0.55f;
                    state.rootControlled = true;
                }
                else
                {
                    cc->isGroundPickup = false;
                    cc->preGraspEndSec = 0.28f;
                    cc->contactTimeSec = 0.52f;
                    cc->liftDurSec = 0.38f;
                    state.primarySlotName = "UpperBody";
                    int pickClip = PlayClipOnSlot(inst, "UpperBody", "PickUp_Table", false, 0.15f, 0.25f, false, false);
                    if (pickClip < 0) pickClip = PlayClipOnSlot(inst, "UpperBody", "PickUp_Table_R", false, 0.15f, 0.25f, false, false);
                    state.activeClipIndex = pickClip;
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
                auto& props = ctx.props.Props();
                const float fadeInDur = cc->isGroundPickup ? 0.22f : 0.18f;
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, cc->preGraspEndSec, std::numeric_limits<float>::infinity(), fadeInDur, 0.15f);

                const float targetClosure = (act.propIndex >= 0 && static_cast<size_t>(act.propIndex) < props.size())
                                                    ? props[static_cast<size_t>(act.propIndex)].targetFingerClosure
                                                    : 1.0f;
                const float appSmooth = SmoothStep01((act.elapsedSec - cc->preGraspEndSec) / std::max(1e-3f, cc->contactTimeSec - cc->preGraspEndSec));
                const float fingerU = glm::mix(0.06f, targetClosure, appSmooth);
                ScrubHandFingersClosure(inst, "RightHandFingers", cc->fingerGripClipR, fingerU);
                if (cc->fingerGripClipL >= 0)
                {
                    ScrubHandFingersClosure(inst, "LeftHandFingers", cc->fingerGripClipL, fingerU);
                }

                if (cc->isGroundPickup && act.rootControlled)
                {
                    const AnimSlot* fbSlot = inst.GetGraph() ? inst.GetGraph()->FindSlot("FullBody") : nullptr;
                    if (act.elapsedSec >= 1.55f || (act.elapsedSec >= cc->contactTimeSec + 0.35f && (fbSlot == nullptr || fbSlot->IsIdle())))
                    {
                        act.rootControlled = false;
                    }
                }

                if (act.propIndex >= 0 && act.elapsedSec >= cc->contactTimeSec - 1e-4f)
                {
                    InteractiveProp& box = props[static_cast<size_t>(act.propIndex)];
                    if (!box.attached && (box.occupiedEntity == kInvalidEntityId || box.occupiedEntity == inst.GetEntityId()))
                    {
                        const glm::vec3 curCharPos = inst.GetWorldPosition();
                        const float contactDistXZ = glm::length(glm::vec2(box.position.x - curCharPos.x, box.position.z - curCharPos.z));
                        if (in.hasTerrain && contactDistXZ > 1.05f)
                        {
                            ctx.system.StopInteraction(inst, ctx.collision);
                            return true;
                        }
                        cc->attachCaptured = true;
                        cc->attachTimeSec = act.elapsedSec;
                        cc->attachStartGripWorld = (box.twoHanded && box.caseArchetype != CaseGraspArchetype::TopHandleSingle)
                                                           ? (0.5f * (box.GripWorldL() + box.GripWorldR()))
                                                           : box.GripWorldR();
                        cc->attachStartHandRotWorld = box.rotation;
                        box.settling = false;
                        box.attached = true;
                        box.attachedEntity = inst.GetEntityId();
                        box.occupiedEntity = inst.GetEntityId();
                        act.phase = InteractionPhase::Hold;
                    }
                    else if (box.attached && box.attachedEntity != inst.GetEntityId())
                    {
                        ctx.system.StopInteraction(inst, ctx.collision);
                        return true;
                    }
                    else
                    {
                        act.phase = InteractionPhase::Hold;
                    }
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

                const InteractiveProp& box = ctx.props.Props()[static_cast<size_t>(act.propIndex)];
                const bool attachedToMe = box.attached && box.attachedEntity == inst.GetEntityId();
                const bool isSingleHand = (box.caseArchetype == CaseGraspArchetype::TopHandleSingle) || !box.twoHanded;
                const glm::vec3 charPos = inst.GetWorldPosition();
                const float yawRad = glm::radians(inst.GetRotation().y);
                const glm::vec3 charFwd = ForwardFromYaw(yawRad);
                const glm::vec3 charRight = RightFromYaw(yawRad);
                const float sc = std::max(1e-4f, inst.GetScale());
                const glm::vec3 poleR = charPos + glm::vec3(0.0f, 1.1f, 0.0f) + charRight * 0.45f - charFwd * 0.35f;
                const glm::vec3 poleL = charPos + glm::vec3(0.0f, 1.1f, 0.0f) - charRight * 0.45f - charFwd * 0.35f;

                const CaseHoldParams hp = ComputeCaseHoldParams(box);
                targetCtx.clavicleFollowWeight = std::max(ctx.settings.clavicleFollowWeight, hp.clavicleWeight);

                glm::quat holdHandRotLModel, holdHandRotRModel;
                BuildCaseArchetypeHandRots(box.caseArchetype, glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, -1.0f), holdHandRotLModel, holdHandRotRModel);
                glm::quat holdHandRotLWorld, holdHandRotRWorld;
                BuildCaseArchetypeHandRots(box.caseArchetype, charRight, charFwd, holdHandRotLWorld, holdHandRotRWorld);

                const float liftDurSec = std::max(1e-3f, cc->liftDurSec);
                const float liftU = (attachedToMe && cc->attachCaptured)
                                            ? std::clamp((act.elapsedSec - cc->attachTimeSec) / liftDurSec, 0.0f, 1.0f)
                                            : (attachedToMe ? 1.0f : 0.0f);

                auto resolveLiveChestWorld = [&]() -> glm::vec3
                {
                    glm::vec3 chestW = charPos + glm::vec3(0.0f, 1.27f * sc, 0.0f);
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
                                chestW = glm::vec3(inst.GetLocalTransformMatrix() * gTmp[static_cast<size_t>(sp3)][3]);
                            }
                        }
                    }
                    return chestW;
                };

                if (isSingleHand)
                {
                    if (attachedToMe && liftU >= 1.0f - 1e-4f)
                    {
                        const glm::vec3 wristRChest = box.hasHandGripPoseR
                                                              ? (hp.centerChest - holdHandRotRModel * box.handGripOffsetLocalR)
                                                              : hp.centerChest;
                        IKTarget tR = BuildPropGraspTarget(wristRChest, holdHandRotRModel, box.hasHandGripPoseR, act.handWeight, hp.poleRChest, true);
                        tR.space = IKTargetSpace::BoneYawAligned;
                        tR.referenceBone = "spine_03";
                        targetCtx.targets["HandR"] = tR;
                    }
                    else
                    {
                        const glm::quat srcRot = (attachedToMe && cc->attachCaptured) ? cc->attachStartHandRotWorld : box.rotation;
                        glm::vec3 boxFwd = glm::normalize(srcRot * glm::vec3(0.0f, 0.0f, -1.0f));
                        glm::vec3 boxRight = glm::normalize(srcRot * glm::vec3(1.0f, 0.0f, 0.0f));
                        if (glm::dot(boxFwd, charFwd) < 0.0f) { boxFwd = -boxFwd; boxRight = -boxRight; }
                        glm::quat reachRotL, reachRotR;
                        BuildCaseArchetypeHandRots(box.caseArchetype, boxRight, boxFwd, reachRotL, reachRotR);

                        glm::vec3 targetGripR = box.GripWorldR();
                        glm::quat targetRotR = reachRotR;
                        if (attachedToMe)
                        {
                            const glm::vec3 chestWorld = resolveLiveChestWorld();
                            const glm::vec3 holdWorld = chestWorld + charRight * (hp.centerChest.x * sc) +
                                                        glm::vec3(0.0f, hp.centerChest.y * sc, 0.0f) - charFwd * (hp.centerChest.z * sc);
                            const float liftSmooth = SmoothStep01(liftU);
                            targetGripR = glm::mix(cc->attachStartGripWorld, holdWorld, liftSmooth) +
                                          glm::vec3(0.0f, 0.04f * std::sin(glm::pi<float>() * liftU), 0.0f);
                            targetRotR = glm::normalize(glm::slerp(reachRotR, holdHandRotRWorld, liftSmooth));
                        }
                        else
                        {
                            const float appSmooth = SmoothStep01((act.elapsedSec - cc->preGraspEndSec) / std::max(1e-3f, cc->contactTimeSec - cc->preGraspEndSec));
                            targetGripR = box.GripWorldR() + glm::vec3(0.0f, 0.085f, 0.0f) * (1.0f - appSmooth);
                            targetCtx.clavicleFollowWeight = std::max(targetCtx.clavicleFollowWeight, 0.45f);
                        }
                        const glm::vec3 wristGoalR = box.hasHandGripPoseR
                                                             ? (targetGripR - targetRotR * (box.handGripOffsetLocalR * sc))
                                                             : targetGripR;
                        targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoalR, targetRotR, box.hasHandGripPoseR, act.handWeight, poleR, true);
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = targetGripR;
                        gaze.weight = 0.70f * act.handWeight;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
                else
                {
                    const float halfSpan = std::max(0.16f, 0.5f * std::fabs(box.gripOffsetLocalR.x - box.gripOffsetLocalL.x));
                    if (attachedToMe && liftU >= 1.0f - 1e-4f)
                    {
                        const glm::vec3 gripLChest = hp.centerChest - glm::vec3(halfSpan, 0.0f, 0.0f);
                        const glm::vec3 gripRChest = hp.centerChest + glm::vec3(halfSpan, 0.0f, 0.0f);
                        const glm::vec3 wristLChest = box.hasHandGripPoseL ? (gripLChest - holdHandRotLModel * box.handGripOffsetLocalL) : gripLChest;
                        const glm::vec3 wristRChest = box.hasHandGripPoseR ? (gripRChest - holdHandRotRModel * box.handGripOffsetLocalR) : gripRChest;
                        IKTarget tL = BuildPropGraspTarget(wristLChest, holdHandRotLModel, box.hasHandGripPoseL, act.handWeight, hp.poleLChest, true);
                        tL.space = IKTargetSpace::BoneYawAligned;
                        tL.referenceBone = "spine_03";
                        IKTarget tR = BuildPropGraspTarget(wristRChest, holdHandRotRModel, box.hasHandGripPoseR, act.handWeight, hp.poleRChest, true);
                        tR.space = IKTargetSpace::BoneYawAligned;
                        tR.referenceBone = "spine_03";
                        targetCtx.targets["HandL"] = tL;
                        targetCtx.targets["HandR"] = tR;

                        const float gazeFade = cc->attachCaptured
                                                       ? (1.0f - std::clamp((act.elapsedSec - (cc->attachTimeSec + liftDurSec)) / 0.35f, 0.0f, 1.0f))
                                                       : 0.0f;
                        const float gazeW = 0.70f * act.handWeight * gazeFade;
                        if (gazeW > 1e-3f)
                        {
                            IKTarget gaze;
                            gaze.active = true;
                            gaze.position = charPos + glm::vec3(0.0f, (1.27f + hp.centerChest.y) * sc, 0.0f) - charFwd * (hp.centerChest.z * sc);
                            gaze.weight = gazeW;
                            targetCtx.targets["LookAt"] = gaze;
                        }
                    }
                    else
                    {
                        const glm::quat srcRot = (attachedToMe && cc->attachCaptured) ? cc->attachStartHandRotWorld : box.rotation;
                        glm::vec3 caseRight = glm::normalize(srcRot * glm::vec3(1.0f, 0.0f, 0.0f));
                        glm::vec3 caseFwd = glm::normalize(srcRot * glm::vec3(0.0f, 0.0f, -1.0f));
                        glm::vec3 gripLWorld = box.GripWorldL();
                        glm::vec3 gripRWorld = box.GripWorldR();
                        if (glm::dot(caseRight, charRight) < 0.0f)
                        {
                            caseRight = -caseRight;
                            caseFwd = -caseFwd;
                            std::swap(gripLWorld, gripRWorld);
                        }

                        glm::vec3 targetGripL = gripLWorld;
                        glm::vec3 targetGripR = gripRWorld;
                        glm::quat targetHandRotL, targetHandRotR;
                        BuildCaseArchetypeHandRots(box.caseArchetype, caseRight, caseFwd, targetHandRotL, targetHandRotR);

                        if (attachedToMe)
                        {
                            const glm::vec3 chestWorld = resolveLiveChestWorld();
                            const glm::vec3 holdMidWorld = chestWorld + charRight * (hp.centerChest.x * sc) +
                                                           glm::vec3(0.0f, hp.centerChest.y * sc, 0.0f) - charFwd * (hp.centerChest.z * sc);
                            const float liftSmooth = SmoothStep01(liftU);
                            const glm::vec3 midWorld = glm::mix(cc->attachStartGripWorld, holdMidWorld, liftSmooth) +
                                                       glm::vec3(0.0f, 0.045f * std::sin(glm::pi<float>() * liftU), 0.0f);
                            glm::vec3 curRight = glm::mix(caseRight, charRight, liftSmooth);
                            curRight = (glm::length(curRight) > 1e-4f) ? glm::normalize(curRight) : charRight;
                            targetGripL = midWorld - curRight * (halfSpan * sc);
                            targetGripR = midWorld + curRight * (halfSpan * sc);
                            targetHandRotL = glm::normalize(glm::slerp(targetHandRotL, holdHandRotLWorld, liftSmooth));
                            targetHandRotR = glm::normalize(glm::slerp(targetHandRotR, holdHandRotRWorld, liftSmooth));

                            if (!cc->isGroundPickup && cc->attachStartGripWorld.y < charPos.y + 0.98f * sc)
                            {
                                const float startDrop = std::clamp(cc->attachStartGripWorld.y - (charPos.y + 0.98f * sc), -0.20f, 0.0f);
                                const float curDrop = startDrop * (1.0f - liftSmooth) * act.handWeight;
                                if (curDrop < -1e-4f)
                                {
                                    targetCtx.pelvisOffsetY = std::min(targetCtx.pelvisOffsetY, curDrop);
                                    targetCtx.forcePelvisDrop = true;
                                }
                            }
                        }
                        else
                        {
                            const float appSmooth = SmoothStep01((act.elapsedSec - cc->preGraspEndSec) / std::max(1e-3f, cc->contactTimeSec - cc->preGraspEndSec));
                            const float preUpY = (box.caseArchetype == CaseGraspArchetype::SideHandlesOverhand) ? 0.075f : 0.035f;
                            targetGripL = gripLWorld + (-caseRight * 0.085f + glm::vec3(0.0f, preUpY, 0.0f)) * (1.0f - appSmooth);
                            targetGripR = gripRWorld + (+caseRight * 0.085f + glm::vec3(0.0f, preUpY, 0.0f)) * (1.0f - appSmooth);
                            targetCtx.clavicleFollowWeight = std::max(targetCtx.clavicleFollowWeight, 0.55f);

                            if (!cc->isGroundPickup && 0.5f * (targetGripL.y + targetGripR.y) < charPos.y + 0.98f * sc)
                            {
                                const float lowDrop = std::clamp(0.5f * (targetGripL.y + targetGripR.y) - (charPos.y + 0.98f * sc), -0.20f, 0.0f) * act.handWeight;
                                if (lowDrop < -1e-4f)
                                {
                                    targetCtx.pelvisOffsetY = std::min(targetCtx.pelvisOffsetY, lowDrop);
                                    targetCtx.forcePelvisDrop = true;
                                }
                            }
                        }

                        const glm::vec3 wristGoalL = box.hasHandGripPoseL ? (targetGripL - targetHandRotL * (box.handGripOffsetLocalL * sc)) : targetGripL;
                        const glm::vec3 wristGoalR = box.hasHandGripPoseR ? (targetGripR - targetHandRotR * (box.handGripOffsetLocalR * sc)) : targetGripR;
                        targetCtx.targets["HandL"] = BuildPropGraspTarget(wristGoalL, targetHandRotL, box.hasHandGripPoseL, act.handWeight, poleL, true);
                        targetCtx.targets["HandR"] = BuildPropGraspTarget(wristGoalR, targetHandRotR, box.hasHandGripPoseR, act.handWeight, poleR, true);
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = 0.5f * (targetGripL + targetGripR);
                        gaze.weight = 0.75f * act.handWeight;
                        targetCtx.targets["LookAt"] = gaze;
                    }
                }
            }
        };
    } // namespace

    std::unique_ptr<IInteractionHandler> CreateCarryCaseInteractionHandler()
    {
        return std::make_unique<CarryCaseInteractionHandler>();
    }
} // namespace RAnimation
