#include <IK/IKInteractionSystem.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/AnimationSystem.h>
#include <Collision/CollisionSystem.h>
#include <IK/Interactions/InteractionCommon.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    using namespace InteractionCommon;

    IKInteractionSystem::IKInteractionSystem()
    {
        auto registerHandler = [this](std::unique_ptr<IInteractionHandler> h)
        {
            if (h)
            {
                const size_t idx = static_cast<size_t>(h->Kind());
                if (idx < mHandlers.size())
                {
                    mHandlers[idx] = std::move(h);
                }
            }
        };
        registerHandler(CreateCupInteractionHandler());
        registerHandler(CreateWallInteractionHandler());
        registerHandler(CreateDoorInteractionHandler());
        registerHandler(CreateCarryCaseInteractionHandler());
        registerHandler(CreateHandrailInteractionHandler());
        registerHandler(CreateLadderInteractionHandler());
        registerHandler(CreateVaultInteractionHandler());
        registerHandler(CreateSeatInteractionHandler());
        registerHandler(CreateRockClimbInteractionHandler());
    }

    uint64_t IKInteractionSystem::InstanceKey(const ModelInstance& inst) const
    {
        const EntityId id = inst.GetEntityId();
        if (id != kInvalidEntityId)
        {
            return id;
        }
        return reinterpret_cast<uint64_t>(&inst);
    }

    InteractionContext IKInteractionSystem::MakeContext(CollisionSystem* collisionOverride) const
    {
        return InteractionContext{
                const_cast<IKInteractionSystem&>(*this),
                const_cast<InteractionPropManager&>(mPropManager),
                mSettings,
                mHandrails,
                mLadders,
                collisionOverride != nullptr ? collisionOverride : mLastCollision,
                mLastCharacters};
    }

    const IInteractionHandler* IKInteractionSystem::HandlerFor(StationKind kind) const
    {
        const size_t idx = static_cast<size_t>(kind);
        if (idx >= mHandlers.size()) return nullptr;
        return mHandlers[idx].get();
    }

    void IKInteractionSystem::MarkUpperBodyOwned(const ModelInstance& inst)
    {
        mOwnedUpperBody.insert(InstanceKey(inst));
    }

    void IKInteractionSystem::SyncLocalLayerAlphas(ModelInstance& inst, uint64_t key, bool hasCharacterController)
    {
        AnimGraphInstance* graph = inst.GetGraph();
        if (graph == nullptr) return;
        const auto slotWeight = [&](const char* slotName) -> float
        {
            const AnimSlot* slot = graph->FindSlot(slotName);
            return slot != nullptr ? slot->MontageWeight() : 0.0f;
        };
        SetLocalLayerAlpha(inst, "RightArmLayer", slotWeight("RightArm"));
        SetLocalLayerAlpha(inst, "RightHandFingersLayer", slotWeight("RightHandFingers"));
        SetLocalLayerAlpha(inst, "LeftHandFingersLayer", slotWeight("LeftHandFingers"));
        if (mOwnedUpperBody.find(key) != mOwnedUpperBody.end())
        {
            const float ubW = slotWeight("UpperBody");
            if (ubW > 1e-4f)
            {
                SetLocalLayerAlpha(inst, "UpperBodyLayer", ubW);
            }
            else
            {
                if (!hasCharacterController)
                {
                    SetLocalLayerAlpha(inst, "UpperBodyLayer", 0.0f);
                }
                mOwnedUpperBody.erase(key);
            }
        }
    }

    void IKInteractionSystem::BeginWarpForState(ModelInstance& inst,
                                                const Model& model,
                                                ActiveInteractionState& state,
                                                const MotionWarpTarget& warpTgt) const
    {
        const glm::vec3 curPos = inst.GetWorldPosition();
        const float curYawRad = glm::radians(inst.GetRotation().y);
        const float charScale = std::max(1e-4f, inst.GetScale());
        const int32_t rootNode = model.HasIKRig() ? model.GetIKRig().FindSemanticNode("root") : 0;

        glm::vec3 expectedModelDelta(0.0f);
        float expectedYaw = 0.0f;
        if (state.usingRootMotion && state.activeClipIndex >= 0 &&
            static_cast<size_t>(state.activeClipIndex) < model.GetAnimClips().size() &&
            model.GetAnimClips()[static_cast<size_t>(state.activeClipIndex)])
        {
            const AnimClip& clip = *model.GetAnimClips()[static_cast<size_t>(state.activeClipIndex)];
            const RootMotionDelta rm = ExtractRootMotionDelta(model, clip, rootNode, 0.0f, warpTgt.warpEndSec, false);
            expectedModelDelta = rm.modelDeltaT;
            expectedYaw = rm.deltaYawRad;
        }
        state.warp.Begin(curPos, curYawRad, charScale, warpTgt, expectedModelDelta, expectedYaw);
    }

    void IKInteractionSystem::Reset(ModelAndInstanceData* scene)
    {
        if (scene != nullptr)
        {
            for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
            {
                if (!inst) continue;
                const uint64_t key = InstanceKey(*inst);
                if (mActive.find(key) != mActive.end() || mOwnedUpperBody.find(key) != mOwnedUpperBody.end())
                {
                    StopSlotsForInstance(*inst, 0.0f);
                    SetLocalLayerAlpha(*inst, "RightArmLayer", 0.0f);
                    SetLocalLayerAlpha(*inst, "RightHandFingersLayer", 0.0f);
                    SetLocalLayerAlpha(*inst, "LeftHandFingersLayer", 0.0f);
                    if (mOwnedUpperBody.find(key) != mOwnedUpperBody.end())
                    {
                        SetLocalLayerAlpha(*inst, "UpperBodyLayer", 0.0f);
                    }
                }
            }
        }
        mActive.clear();
        mOwnedUpperBody.clear();
        mStations.clear();
        mHandrails.clear();
        mLadders.clear();
        mStationsSynced = false;
        mPropManager.Reset(scene, mLastCollision);
        mLastCollision = nullptr;
        mLastCharacters = nullptr;
    }

    void IKInteractionSystem::SyncStationsFromScene(ModelAndInstanceData& scene)
    {
        if (mStationsSynced && !mPropManager.HasSceneChanged(scene))
        {
            return;
        }
        if (mStationsSynced)
        {
            for (auto it = mActive.begin(); it != mActive.end(); )
            {
                if (it->second.propIndex >= 0)
                {
                    for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
                    {
                        if (inst && InstanceKey(*inst) == it->first)
                        {
                            StopSlotsForInstance(*inst, 0.18f);
                            break;
                        }
                    }
                    it = mActive.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
        mStations.clear();
        mHandrails.clear();
        mLadders.clear();

        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            for (const StaticIKStation& st : layer.statics.ikStations) mStations.push_back(st);
            for (const StaticHandrail& rail : layer.statics.handrails) mHandrails.push_back(rail);
            for (const StaticLadder& lad : layer.statics.ladders) mLadders.push_back(lad);
        }

        mPropManager.SyncFromScene(scene, mStations);
        mStationsSynced = true;
    }

    void IKInteractionSystem::ResetProps(ModelAndInstanceData* scene)
    {
        for (auto it = mActive.begin(); it != mActive.end(); )
        {
            if (it->second.propIndex >= 0)
            {
                if (scene != nullptr)
                {
                    for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
                    {
                        if (inst && InstanceKey(*inst) == it->first)
                        {
                            StopSlotsForInstance(*inst, 0.18f);
                            break;
                        }
                    }
                }
                it = mActive.erase(it);
            }
            else
            {
                ++it;
            }
        }
        mPropManager.ResetProps(scene, mLastCollision);
    }

    void IKInteractionSystem::ApplyManualPropEdits(ModelAndInstanceData& scene)
    {
        mPropManager.ApplyManualPropEdits(scene);
    }

    bool IKInteractionSystem::TeleportToStation(ModelInstance& inst, int stationIndex, CollisionSystem* collision)
    {
        if (stationIndex < 0 || static_cast<size_t>(stationIndex) >= mStations.size())
        {
            return false;
        }
        StopInteraction(inst);

        const StaticIKStation& st = mStations[static_cast<size_t>(stationIndex)];
        const StationKind kind = ParseStationKind(st.stationType);
        const InteractionContext ctx = MakeContext(collision);
        const IInteractionHandler* handler = HandlerFor(kind);

        if (handler != nullptr && handler->TryCustomTeleport(inst, st, ctx))
        {
            return true;
        }

        glm::vec3 approachOffset(0.0f, 0.0f, 0.85f);
        if (handler != nullptr)
        {
            approachOffset = handler->ComputeTeleportOffset(st, ctx);
        }
        else if (st.stationType == "LookAt_GazeCenter")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.55f);
        }
        else if (st.stationType == "FootIK_Stairs" || st.stationType == "FootIK_Incline" || st.stationType == "FootIK_Terrain")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.0f);
        }

        glm::vec3 targetPos(st.position.x + approachOffset.x, 0.0f, st.position.z + approachOffset.z);
        if (collision != nullptr && collision->IsInitialized() && collision->HasTerrainMeshes())
        {
            TerrainRayHit hit;
            if (collision->RayCastTerrain(glm::vec3(targetPos.x, st.position.y + 1.5f, targetPos.z),
                                          glm::vec3(targetPos.x, -2.0f, targetPos.z),
                                          hit,
                                          false) && hit.hit)
            {
                targetPos.y = hit.point.y;
            }
        }

        const float yawRad = ComputeApproachYawRad(targetPos, st.position);
        inst.SetTranslation(targetPos);
        glm::vec3 rot = inst.GetRotation();
        rot.y = glm::degrees(yawRad);
        inst.SetRotation(rot);
        return true;
    }

    bool IKInteractionSystem::StartStation(ModelInstance& inst,
                                           int stationIndex,
                                           bool autoTriggered,
                                           int propIndexOverride,
                                           CollisionSystem* collision)
    {
        if (!mSettings.enabled || stationIndex < 0 || static_cast<size_t>(stationIndex) >= mStations.size())
        {
            return false;
        }
        std::shared_ptr<Model> model = inst.GetModel();
        if (!model || !model->HasIKRig() || !inst.IsCpuAuthoritative())
        {
            return false;
        }

        const StaticIKStation& st = mStations[static_cast<size_t>(stationIndex)];
        const StationKind kind = ParseStationKind(st.stationType);
        const IInteractionHandler* handler = HandlerFor(kind);
        if (handler == nullptr)
        {
            return false;
        }

        const glm::vec3 curPos = inst.GetWorldPosition();
        const EntityId requesterId = inst.GetEntityId();
        const bool isPropStation = (kind == StationKind::Cup ||
                                    kind == StationKind::TwoHandCase ||
                                    kind == StationKind::DoorHandle);
        int chosenPropIdx = -1;
        if (propIndexOverride >= 0)
        {
            const auto& props = mPropManager.Props();
            if (static_cast<size_t>(propIndexOverride) >= props.size())
            {
                return false;
            }
            const InteractiveProp& cand = props[static_cast<size_t>(propIndexOverride)];
            if (cand.stationType != st.stationType || !cand.IsAvailableFor(requesterId))
            {
                return false;
            }
            chosenPropIdx = propIndexOverride;
        }
        else if (isPropStation && mPropManager.FindPropForStation(st.stationType) >= 0)
        {
            chosenPropIdx = mPropManager.FindNearestPropForStation(st.stationType, curPos, requesterId);
            if (chosenPropIdx < 0)
            {
                return false;
            }
        }

        // Phase 1: Validate & prepare state BEFORE StopInteraction so failed probes never drop held props!
        const InteractionContext ctx = MakeContext(collision);
        ActiveInteractionState state;
        state.entityId = requesterId;
        state.kind = kind;
        state.stationName = st.name;
        state.stationType = st.stationType;
        state.phase = InteractionPhase::Enter;
        state.autoTriggered = autoTriggered;
        state.propIndex = chosenPropIdx;
        state.anchorWorld = st.position;
        state.surfaceNormalWorld = glm::vec3(0.0f, 0.0f, 1.0f);
        state.prevCharPos = curPos;
        state.hasPrevCharPos = true;

        MotionWarpTarget warpTgt;
        warpTgt.maxTranslationWarp = mSettings.maxTranslationWarp;
        warpTgt.maxRotationWarpDeg = mSettings.maxRotationWarpDeg;
        bool wantWarp = mSettings.enableMotionWarping;

        if (!handler->ValidateAndPrepareStart(inst, st, autoTriggered, chosenPropIdx, ctx, state, warpTgt, wantWarp))
        {
            return false;
        }

        // Phase 2: Stop previous interaction, commit clips/prop ownership, begin warp, and install active state.
        StopInteraction(inst, collision);
        handler->CommitStart(inst, st, state, ctx);
        if (wantWarp)
        {
            BeginWarpForState(inst, *model, state, warpTgt);
        }

        mActive[InstanceKey(inst)] = std::move(state);
        return true;
    }

    bool IKInteractionSystem::TryTriggerContextualVault(ModelInstance& inst, CollisionSystem* collision)
    {
        if (!mSettings.enabled || !inst.IsCpuAuthoritative()) return false;
        const uint64_t key = InstanceKey(inst);
        bool preemptAuto = false;
        if (auto it = mActive.find(key); it != mActive.end() && it->second.phase != InteractionPhase::None)
        {
            if (!it->second.autoTriggered)
            {
                return false;
            }
            preemptAuto = true;
        }
        if (AnimGraphInstance* g = inst.GetGraph())
        {
            if (g->IKTargets().isAirborne) return false;
        }
        std::shared_ptr<Model> model = inst.GetModel();
        if (!model) return false;

        const InteractionContext ctx = MakeContext(collision);
        ActiveInteractionState state;
        MotionWarpTarget warpTgt;
        bool wantWarp = mSettings.enableMotionWarping;
        if (!TryBuildContextualVaultState(inst, ctx, state, warpTgt, wantWarp))
        {
            return false;
        }

        if (preemptAuto)
        {
            StopInteraction(inst, ctx.collision);
        }
        const IInteractionHandler* vaultHandler = HandlerFor(StationKind::Vault);
        if (vaultHandler == nullptr) return false;

        StaticIKStation dummy{};
        vaultHandler->CommitStart(inst, dummy, state, ctx);
        if (state.activeClipIndex < 0)
        {
            return false;
        }
        if (wantWarp)
        {
            BeginWarpForState(inst, *model, state, warpTgt);
        }

        mActive[key] = std::move(state);
        return true;
    }

    bool IKInteractionSystem::TryTriggerContextualVault(ModelInstance& inst)
    {
        return TryTriggerContextualVault(inst, mLastCollision);
    }

    void IKInteractionSystem::RequestCarryDrop(ModelInstance& inst)
    {
        StopInteraction(inst, mLastCollision);
    }

    bool IKInteractionSystem::TriggerNearestStation(ModelInstance& inst, float maxRange, CollisionSystem* collision)
    {
        const uint64_t key = InstanceKey(inst);
        const InteractionContext ctx = MakeContext(collision);

        if (auto it = mActive.find(key); it != mActive.end() && it->second.phase != InteractionPhase::None && !it->second.autoTriggered)
        {
            if (const IInteractionHandler* handler = HandlerFor(it->second.kind))
            {
                if (handler->OnRequestExit(inst, it->second, ctx))
                {
                    return true;
                }
            }
            StopInteraction(inst, collision);
            return true;
        }

        if (mStations.empty())
        {
            return TryTriggerContextualVault(inst, collision);
        }

        const float limit = maxRange > 0.0f ? maxRange : mSettings.interactRange;
        int bestIdx = -1;
        int bestPropIdx = -1;
        float bestDist = limit;

        for (size_t i = 0; i < mStations.size(); ++i)
        {
            const StationKind kind = ParseStationKind(mStations[i].stationType);
            const IInteractionHandler* handler = HandlerFor(kind);
            if (handler == nullptr) continue;

            int candProp = -1;
            float candDist = std::numeric_limits<float>::max();
            if (handler->EvaluateProximityTrigger(inst, mStations[i], limit, ctx, candProp, candDist) &&
                candDist < bestDist)
            {
                bestDist = candDist;
                bestIdx = static_cast<int>(i);
                bestPropIdx = candProp;
            }
        }
        if (bestIdx < 0)
        {
            return TryTriggerContextualVault(inst, collision);
        }
        return StartStation(inst, bestIdx, false, bestPropIdx, collision);
    }

    void IKInteractionSystem::StopInteraction(ModelInstance& inst, CollisionSystem* collision)
    {
        const uint64_t key = InstanceKey(inst);
        mPropManager.DetachPropsForEntity(inst.GetEntityId(), collision, mLastCollision, true);
        StopSlotsForInstance(inst, 0.18f);
        mActive.erase(key);
    }

    bool IKInteractionSystem::IsControllingRoot(const ModelInstance& inst) const
    {
        auto it = mActive.find(InstanceKey(inst));
        return it != mActive.end() && it->second.phase != InteractionPhase::None &&
               (it->second.rootControlled || it->second.warp.IsActive());
    }

    bool IKInteractionSystem::IsTwoHandedCarrying(const ModelInstance& inst, float& outMaxSpeedMps) const
    {
        auto it = mActive.find(InstanceKey(inst));
        if (it == mActive.end() || it->second.phase == InteractionPhase::None || it->second.kind != StationKind::TwoHandCase)
        {
            return false;
        }
        const int pi = it->second.propIndex;
        const auto& props = mPropManager.Props();
        if (pi < 0 || static_cast<size_t>(pi) >= props.size())
        {
            return false;
        }
        const InteractiveProp& p = props[static_cast<size_t>(pi)];
        if (!p.attached || p.attachedEntity != inst.GetEntityId() || !p.twoHanded ||
            p.caseArchetype == CaseGraspArchetype::TopHandleSingle)
        {
            return false;
        }
        outMaxSpeedMps = (p.caseArchetype == CaseGraspArchetype::SideClamp) ? 1.85f : 1.45f;
        return true;
    }

    const ActiveInteractionState* IKInteractionSystem::GetInteraction(const ModelInstance& inst) const
    {
        auto it = mActive.find(InstanceKey(inst));
        return it != mActive.end() ? &it->second : nullptr;
    }

    void IKInteractionSystem::UpdatePreAnimation(float deltaTime,
                                                 ModelAndInstanceData& scene,
                                                 CollisionSystem& collision,
                                                 bool paused,
                                                 const CharacterSystem* characters,
                                                 glm::vec2 playerMoveInput,
                                                 bool playerFastMod,
                                                 bool playerJumpPressed)
    {
        SyncStationsFromScene(scene);
        mLastCollision = &collision;
        mLastCharacters = characters;
        if (paused)
        {
            mPropManager.RefreshRestPosesFromScene(scene);
            mPropManager.UpdateArticulatedAndSyncColliders(collision);
            return;
        }
        if (!mSettings.enabled)
        {
            return;
        }

        const float dt = std::max(0.0f, deltaTime);
        const bool hasTerrain = collision.IsInitialized() && collision.HasTerrainMeshes();
        const InteractionContext ctx = MakeContext(&collision);

        std::unordered_set<uint64_t> aliveKeys;

        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->IsCpuAuthoritative()) continue;
            std::shared_ptr<Model> model = inst->GetModel();
            if (!model || !model->HasIKRig() || scene.IsStaticLayerModel(model.get())) continue;

            const uint64_t key = InstanceKey(*inst);
            const Agent* agentPtr = (characters != nullptr) ? characters->FindByInstance(inst.get()) : nullptr;
            const bool hasController = (agentPtr != nullptr);
            bool isArmed = false;
            bool isAiming = false;
            float ctrlSpeed = 0.0f;
            QueryArmedAimState(*inst, characters, isArmed, isAiming, ctrlSpeed);
            aliveKeys.insert(key);

            auto it = mActive.find(key);

            // Auto proximity trigger for 05_Wall & 09_Handrail
            if (it == mActive.end() && mSettings.enableAutoWallHandrail && !mStations.empty())
            {
                const glm::vec3 pos = inst->GetWorldPosition();
                const AnimGraphInstance* gCheck = inst->GetGraph();
                const bool isAirborneNow = (gCheck != nullptr && gCheck->IKTargets().isAirborne);
                const bool allowRailL = !isAiming;
                const bool allowRailR = !isArmed && !isAiming;
                for (size_t si = 0; si < mStations.size(); ++si)
                {
                    const auto& st = mStations[si];
                    const StationKind kind = ParseStationKind(st.stationType);
                    if (kind == StationKind::Wall)
                    {
                        if (!isAirborneNow && hasTerrain && TryAutoWallBraceProbe(*inst, st, collision))
                        {
                            StartStation(*inst, static_cast<int>(si), true, -1, &collision);
                            it = mActive.find(key);
                            break;
                        }
                    }
                    else if (kind == StationKind::Handrail)
                    {
                        const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
                        if (!isAirborneNow && (!mHandrails.empty() || d <= 3.5f) &&
                            TryAutoHandrailProbe(*inst, mHandrails, collision, ctrlSpeed, allowRailL, allowRailR))
                        {
                            StartStation(*inst, static_cast<int>(si), true, -1, &collision);
                            it = mActive.find(key);
                            break;
                        }
                    }
                }
            }

            if (it == mActive.end())
            {
                SyncLocalLayerAlphas(*inst, key, hasController);
                continue;
            }

            ActiveInteractionState& act = it->second;
            act.prevElapsedSec = act.elapsedSec;
            act.elapsedSec += dt;

            // Sync clip clock, weight & loop flag from the actual AnimSlot
            float slotWeight = 1.0f;
            bool primarySlotIdle = false;
            bool hasMontageLoop = false;
            bool montageLoops = false;
            if (!act.primarySlotName.empty())
            {
                if (AnimGraphInstance* graph = inst->GetGraph())
                {
                    if (const AnimSlot* slot = graph->FindSlot(act.primarySlotName))
                    {
                        if (const MontagePlayback* cur = slot->Current())
                        {
                            act.prevClipTimeSec = cur->Time();
                            act.clipTimeSec = act.prevClipTimeSec + dt;
                            slotWeight = slot->MontageWeight();
                            hasMontageLoop = true;
                            montageLoops = cur->Desc().loop;
                        }
                        else
                        {
                            primarySlotIdle = true;
                            act.prevClipTimeSec = act.clipTimeSec;
                            act.clipTimeSec += dt;
                            slotWeight = 0.0f;
                        }
                    }
                }
            }
            else
            {
                act.prevClipTimeSec = act.clipTimeSec;
                act.clipTimeSec += dt;
            }

            const int32_t rootNode = model->GetIKRig().FindSemanticNode("root");
            const AnimClip* activeClip = (act.activeClipIndex >= 0 &&
                                          static_cast<size_t>(act.activeClipIndex) < model->GetAnimClips().size())
                                                 ? model->GetAnimClips()[static_cast<size_t>(act.activeClipIndex)].get()
                                                 : nullptr;
            const float clipDur = activeClip != nullptr ? ClipDurationSeconds(*activeClip) : 1.5f;

            // 1) Root Motion extraction (A-tier runtime delta)
            glm::vec3 worldDeltaPos(0.0f);
            float worldDeltaYaw = 0.0f;
            const bool warpActiveAtStart = act.warp.IsActive();
            if (act.usingRootMotion && mSettings.enableRootMotion && activeClip != nullptr && activeClip->HasRootMotion())
            {
                const bool looped = hasMontageLoop ? montageLoops : activeClip->GetClipLoop();
                const float sampleCurr = (looped && clipDur > 1e-4f) ? std::fmod(act.clipTimeSec, clipDur) : std::min(act.clipTimeSec, clipDur);
                const float samplePrev = (looped && clipDur > 1e-4f) ? std::fmod(act.prevClipTimeSec, clipDur) : std::min(act.prevClipTimeSec, clipDur);
                const RootMotionDelta rm = ExtractRootMotionDelta(*model, *activeClip, rootNode, samplePrev, sampleCurr, looped);
                const float rmYawRad = warpActiveAtStart ? act.warp.State().startWorldYawRad : glm::radians(inst->GetRotation().y);
                const float rmScale = warpActiveAtStart ? 1.0f : slotWeight;
                worldDeltaPos += RootMotionModelToWorld(rm.modelDeltaT, rmYawRad, inst->GetScale()) * rmScale;
                worldDeltaYaw += rm.deltaYawRad * rmScale;
            }

            // 2) Motion Warping residual step
            if (act.warp.IsActive())
            {
                glm::vec3 warpDPos(0.0f);
                float warpDYaw = 0.0f;
                act.warp.Step(act.prevElapsedSec, act.elapsedSec, warpDPos, warpDYaw);
                worldDeltaPos += warpDPos;
                worldDeltaYaw += warpDYaw;
            }

            if (glm::length(worldDeltaPos) > 1e-6f || std::fabs(worldDeltaYaw) > 1e-6f)
            {
                const glm::vec3 curWPos = inst->GetWorldPosition();
                const bool isClimbOrVault = (act.kind == StationKind::Ladder ||
                                             act.kind == StationKind::RockFace ||
                                             act.kind == StationKind::Vault ||
                                             act.kind == StationKind::Seat);
                const glm::vec3 deltaXZ(worldDeltaPos.x, 0.0f, worldDeltaPos.z);
                if (hasTerrain && !isClimbOrVault && glm::length(deltaXZ) > 1e-6f)
                {
                    CapsuleSweepResult sweep;
                    collision.CapsuleSweepMove(curWPos,
                                               deltaXZ,
                                               0.28f,
                                               1.75f,
                                               collision.GetSettings().maxStepHeight,
                                               collision.GetSettings().maxSlopeAngleDeg,
                                               true,
                                               sweep);
                    inst->SetTranslation(sweep.endFootPos + glm::vec3(0.0f, worldDeltaPos.y, 0.0f));
                }
                else
                {
                    inst->SetTranslation(curWPos + worldDeltaPos);
                }
                glm::vec3 rot = inst->GetRotation();
                rot.y += glm::degrees(worldDeltaYaw);
                inst->SetRotation(rot);
            }

            // 3) Dispatch per-station pre-animation update
            InteractionUpdateInput in;
            in.dt = dt;
            in.hasTerrain = hasTerrain;
            in.primarySlotIdle = primarySlotIdle;
            in.clipDur = clipDur;
            in.moveInput = playerMoveInput;
            in.fastMod = playerFastMod;
            in.jumpPressed = playerJumpPressed;
            in.isArmed = isArmed;
            in.isAiming = isAiming;
            in.ctrlSpeed = ctrlSpeed;
            in.hasController = hasController;

            if (const IInteractionHandler* handler = HandlerFor(act.kind))
            {
                handler->UpdatePreAnimation(*inst, act, in, ctx);
            }

            SyncLocalLayerAlphas(*inst, key, hasController);
        }

        // Cleanup stale interactions for removed or A -> B downgraded instances
        for (auto it = mActive.begin(); it != mActive.end(); )
        {
            if (aliveKeys.find(it->first) == aliveKeys.end())
            {
                for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
                {
                    if (inst && InstanceKey(*inst) == it->first)
                    {
                        StopSlotsForInstance(*inst, 0.0f);
                        SetLocalLayerAlpha(*inst, "RightArmLayer", 0.0f);
                        SetLocalLayerAlpha(*inst, "RightHandFingersLayer", 0.0f);
                        SetLocalLayerAlpha(*inst, "LeftHandFingersLayer", 0.0f);
                        if (mOwnedUpperBody.find(it->first) != mOwnedUpperBody.end() &&
                            (characters == nullptr || characters->FindByInstance(inst.get()) == nullptr))
                        {
                            SetLocalLayerAlpha(*inst, "UpperBodyLayer", 0.0f);
                        }
                        break;
                    }
                }
                mPropManager.DetachPropsForEntity(it->second.entityId, &collision, mLastCollision, false);
                it = mActive.erase(it);
            }
            else
            {
                ++it;
            }
        }
        for (auto it = mOwnedUpperBody.begin(); it != mOwnedUpperBody.end(); )
        {
            if (aliveKeys.find(*it) == aliveKeys.end()) it = mOwnedUpperBody.erase(it);
            else ++it;
        }

        mPropManager.UpdateRuntime(dt, mSettings.animateGazeTarget, mSettings.gazeTargetSpeed, scene, collision);
    }

    void IKInteractionSystem::ApplyTargetsPreEval(ModelAndInstanceData& scene)
    {
        if (!mSettings.enabled) return;
        const InteractionContext ctx = MakeContext(mLastCollision);

        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->IsCpuAuthoritative()) continue;
            AnimGraphInstance* graph = inst->GetGraph();
            if (graph == nullptr) continue;

            IKTargetContext& targetCtx = graph->IKTargets();
            targetCtx.clavicleFollowWeight = mSettings.clavicleFollowWeight;
            targetCtx.forcePelvisDrop = false;
            targetCtx.openPalmAlphaL = 0.0f;
            targetCtx.openPalmAlphaR = 0.0f;

            auto it = mActive.find(InstanceKey(*inst));
            if (it == mActive.end() || it->second.phase == InteractionPhase::None)
            {
                // Station 14_Gaze: smoothly blend LookAt onto cruising GazeTarget prop when approaching
                const glm::vec3 charPos = inst->GetWorldPosition();
                for (const InteractiveProp& p : mPropManager.Props())
                {
                    if (p.kind != InteractivePropKind::GazeTarget) continue;
                    const float dist = glm::length(glm::vec2(p.position.x - charPos.x, p.position.z - charPos.z));
                    if (dist < 4.4f)
                    {
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = p.position;
                        gaze.weight = std::clamp((4.4f - dist) / 1.2f, 0.0f, 1.0f);
                        targetCtx.targets["LookAt"] = gaze;
                        break;
                    }
                }
                continue;
            }

            const ActiveInteractionState& act = it->second;
            if (const IInteractionHandler* handler = HandlerFor(act.kind))
            {
                handler->ApplyTargetsPreEval(*inst, act, targetCtx, ctx);
            }
        }
    }

    void IKInteractionSystem::UpdateAttachedProps(ModelAndInstanceData& scene)
    {
        mPropManager.UpdateAttachedProps(scene);
    }

    void IKInteractionSystem::BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const
    {
        if (!mSettings.enabled || !mSettings.showStationsAndProps) return;

        for (const StaticIKStation& st : mStations)
        {
            const bool isIter2 = IsInteractiveStationKind(ParseStationKind(st.stationType));
            const glm::vec3 col = isIter2 ? glm::vec3(0.25f, 0.85f, 1.0f) : glm::vec3(0.55f, 0.55f, 0.65f);
            DrawRingXZ(out, glm::vec3(st.position.x, 0.03f, st.position.z), 0.35f, col, 16);
            DrawCross3(out, st.position, 0.08f, col);
        }

        mPropManager.BuildDebugLines(out);

        for (const auto& [key, act] : mActive)
        {
            if (act.warp.IsActive())
            {
                const glm::vec3 wp = act.warp.State().target.worldPosition;
                DrawRingXZ(out, wp + glm::vec3(0.0f, 0.05f, 0.0f), 0.25f, glm::vec3(1.0f, 0.2f, 1.0f), 16);
            }
        }
        (void)scene;
    }
} // namespace RAnimation
