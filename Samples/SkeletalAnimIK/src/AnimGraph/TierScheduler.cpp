#include <AnimGraph/TierScheduler.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/gtc/constants.hpp>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimationSystem.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <Model/ClipSampling.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Tools/Camera.h>
#include <Tools/DebugLines.h>

namespace RAnimation
{
    namespace
    {
        constexpr float kDefaultCharacterHeight = 1.8f;
        constexpr float kDefaultBoundingRadius = 1.1f;

        void DrawHorizontalRing(DebugLineList& out, const glm::vec3& center, float radius, const glm::vec3& color, int segments = 32)
        {
            const float twoPi = glm::two_pi<float>();
            glm::vec3 prev(center.x + radius, center.y, center.z);
            for (int i = 1; i <= segments; ++i)
            {
                const float a = twoPi * static_cast<float>(i) / static_cast<float>(segments);
                const glm::vec3 p(center.x + std::cos(a) * radius, center.y, center.z + std::sin(a) * radius);
                out.Line(prev, p, color);
                prev = p;
            }
        }

        // Extracts camera world position from the inverse of viewMatrix.
        glm::vec3 CameraWorldPosition(const CameraCommon& cam)
        {
            const glm::mat4 invView = glm::inverse(cam.viewMatrix);
            return glm::vec3(invView[3]);
        }

        // View-space bounding sphere visibility & projected vertical screen ratio using the model's
        // canonical local bounds (falls back to 1.8 m / 1.1 m if bounds are unavailable).
        // Immune to reversed-Z clip conventions because it operates directly in right-handed view space (-Z forward).
        void EvaluateCameraMetrics(const CameraCommon& cam,
                                   float aspect,
                                   ModelInstance& instance,
                                   const glm::vec3& camWorldPos,
                                   float& outDist,
                                   float& outScreenRatio,
                                   bool& outInFrustum)
        {
            const float safeScale = std::max(0.05f, instance.GetScale());
            std::shared_ptr<Model> model = instance.GetModel();
            const ModelLocalBounds bounds = model ? model->GetLocalBounds() : ModelLocalBounds{};

            float radius = kDefaultBoundingRadius * safeScale;
            glm::vec3 sphereCenter = instance.GetWorldPosition() + glm::vec3(0.0f, 0.5f * kDefaultCharacterHeight * safeScale, 0.0f);
            if (bounds.valid)
            {
                radius = bounds.sphereRadius * safeScale;
                sphereCenter = glm::vec3(instance.GetLocalTransformMatrix() * glm::vec4(bounds.sphereCenter, 1.0f));
            }

            outDist = glm::length(sphereCenter - camWorldPos);

            const glm::vec4 viewPos4 = cam.viewMatrix * glm::vec4(sphereCenter, 1.0f);
            const glm::vec3 v = glm::vec3(viewPos4);
            const float depth = -v.z; // RH view looks down -Z

            if (depth + radius < cam.nearZ || depth - radius > cam.farZ)
            {
                outInFrustum = false;
                outScreenRatio = 0.0f;
                return;
            }

            const float safeAspect = std::max(0.1f, aspect);
            if (cam.projection == ProjectionType::Orthographic)
            {
                const float halfH = std::max(0.01f, cam.orthoHalfHeight);
                const float halfW = halfH * safeAspect;
                outInFrustum = (std::fabs(v.x) <= halfW + radius) && (std::fabs(v.y) <= halfH + radius);
                outScreenRatio = std::clamp((2.0f * radius) / (2.0f * halfH), 0.0f, 2.0f);
            }
            else
            {
                const float tanHalfFov = std::tan(glm::radians(std::clamp(cam.fovDeg, 10.0f, 170.0f)) * 0.5f);
                const float safeDepth = std::max(depth, cam.nearZ);
                const float halfH = safeDepth * tanHalfFov;
                const float halfW = halfH * safeAspect;
                // Conservative frustum plane check using slope-adjusted sphere radius.
                const float secY = std::sqrt(1.0f + tanHalfFov * tanHalfFov);
                const float tanHalfX = tanHalfFov * safeAspect;
                const float secX = std::sqrt(1.0f + tanHalfX * tanHalfX);
                outInFrustum = (std::fabs(v.y) <= halfH + radius * secY) && (std::fabs(v.x) <= halfW + radius * secX);
                outScreenRatio = halfH > 1e-4f ? std::clamp(radius / halfH, 0.0f, 2.0f) : 1.0f;
            }
        }

        EvalMode TierFromOverride(TierOverride ov)
        {
            switch (ov)
            {
            case TierOverride::PinA:
                return EvalMode::PerCharacter;
            case TierOverride::PinB:
                return EvalMode::PerNpc;
            case TierOverride::PinC:
                return EvalMode::Tracks;
            default:
                return EvalMode::PerNpc;
            }
        }

        CollisionLevel DefaultCollisionForTier(EvalMode tier)
        {
            if (EvalModeIsCpuAuthoritative(tier))
            {
                return CollisionLevel::PerBone;
            }
            if (tier == EvalMode::PerNpc)
            {
                return CollisionLevel::RootCapsule;
            }
            return CollisionLevel::None;
        }

        CollisionLevel ResolveCollisionLevel(EvalMode tier, CollisionMode mode, CollisionOverride ov)
        {
            switch (ov)
            {
            case CollisionOverride::None:
                return CollisionLevel::None;
            case CollisionOverride::RootCapsule:
                return CollisionLevel::RootCapsule;
            case CollisionOverride::PerBone:
                return CollisionLevel::PerBone;
            case CollisionOverride::Auto:
            default:
                break;
            }
            switch (mode)
            {
            case CollisionMode::ForcePerBone:
                return CollisionLevel::PerBone;
            case CollisionMode::ForceRootCapsule:
                return CollisionLevel::RootCapsule;
            case CollisionMode::ForceNone:
                return CollisionLevel::None;
            case CollisionMode::Auto:
            default:
                return DefaultCollisionForTier(tier);
            }
        }

        void HandleTierTransition(ModelInstance& instance,
                                  EvalMode prevTier,
                                  EvalMode nextTier,
                                  const ModelAndInstanceData& scene)
        {
            if (prevTier == nextTier)
            {
                return;
            }
            std::shared_ptr<Model> model = instance.GetModel();
            if (!model || model->GetAnimClips().empty())
            {
                return;
            }

            // B/A -> C: extract dominant clip & phase and store in transient runtime track handoff
            // (never mutate serialized InstanceSettings).
            if (nextTier == EvalMode::Tracks && prevTier != EvalMode::Tracks)
            {
                AnimGraphInstance* graph = instance.GetGraph();
                int clipIdx = -1;
                float timeSec = 0.0f;
                if (graph != nullptr && graph->ExtractDominantClip(clipIdx, timeSec) &&
                    clipIdx >= 0 && static_cast<size_t>(clipIdx) < model->GetAnimClips().size())
                {
                    const AnimClip& clip = *model->GetAnimClips()[static_cast<size_t>(clipIdx)];
                    const float duration = ClipDurationSeconds(clip);
                    float handoffPhase = instance.GetEffectiveTrackPhase();
                    if (duration > 1e-4f)
                    {
                        // TrackClipTimeSec = fmod(globalTime + bucket/phases * duration, duration)
                        // Pick phase in [0,1) so bucket/phases matches (timeSec - globalTime) / duration.
                        float desiredPhase = std::fmod((timeSec - scene.miTrackGlobalTimeSec) / duration, 1.0f);
                        if (desiredPhase < 0.0f)
                        {
                            desiredPhase += 1.0f;
                        }
                        const int phases = std::max(1, scene.miTrackPhases);
                        const int bucket = static_cast<int>(std::lround(desiredPhase * static_cast<float>(phases))) % phases;
                        handoffPhase = (static_cast<float>(bucket) + 0.5f) / static_cast<float>(phases);
                    }
                    instance.SetRuntimeTrackHandoff(static_cast<uint32_t>(clipIdx), handoffPhase);
                }
            }
            // C -> B/A: clear transient C handoff, ensure graph exists and seed matching ClipPlayers from track time.
            else if (prevTier == EvalMode::Tracks && nextTier != EvalMode::Tracks)
            {
                const int trackClip = instance.GetTrackClip();
                const float trackTime = instance.GetTrackTimeSec();
                instance.ClearRuntimeTrackHandoff();
                AnimGraphInstance* graph = instance.EnsureGraph(nextTier, scene.miTrackGlobalTimeSec);
                if (graph != nullptr)
                {
                    graph->SeedFromTrack(trackClip, trackTime);
                }
            }
        }
    } // namespace

    void TierScheduler::Reset()
    {
        mClockSec = 0.0;
        mRecentSwitches.clear();
        mPreviousTier.clear();
    }

    void TierScheduler::Update(float deltaTime,
                               ModelAndInstanceData& scene,
                               const CameraRig& cameraRig,
                               float aspect,
                               CharacterSystem* characters,
                               CollisionMode collisionMode)
    {
        if (scene.miResetTierScheduler)
        {
            Reset();
            scene.miResetTierScheduler = false;
        }

        mClockSec += std::max(0.0, static_cast<double>(deltaTime));

        TierSchedulerSettings& cfg = scene.miTierSettings;
        // Enforce monotonic hysteresis invariants (demote >= promote).
        cfg.aTierCap = std::max(0, cfg.aTierCap);
        cfg.bTierCap = std::max(0, cfg.bTierCap);
        cfg.aPromoteDist = std::max(0.5f, cfg.aPromoteDist);
        cfg.aDemoteDist = std::max(cfg.aPromoteDist, cfg.aDemoteDist);
        cfg.bPromoteDist = std::max(cfg.aDemoteDist, cfg.bPromoteDist);
        cfg.bDemoteDist = std::max(cfg.bPromoteDist, cfg.bDemoteDist);
        cfg.cMaxScreenRatio = std::clamp(cfg.cMaxScreenRatio, 0.005f, 1.0f);
        cfg.cMinCount = std::max(0, cfg.cMinCount);

        const CameraCommon& cam = cameraRig.ActiveCommon();
        const glm::vec3 camWorldPos = CameraWorldPosition(cam);
        const EntityId possessedId = characters != nullptr ? characters->Possessed() : kInvalidEntityId;

        if (cfg.freezeScheduling)
        {
            int countA = 0;
            int countB = 0;
            int countC = 0;
            std::array<int, kTierReasonCount> reasonCounts{};
            for (const std::shared_ptr<ModelInstance>& instPtr : scene.miModelInstances)
            {
                if (!instPtr || !scene.IsCharacterInstance(instPtr.get()))
                {
                    continue;
                }
                ModelInstance* inst = instPtr.get();
                float dist = 0.0f;
                float screenRatio = 0.0f;
                bool inFrustum = true;
                EvaluateCameraMetrics(cam,
                                      aspect,
                                      *inst,
                                      camWorldPos,
                                      dist,
                                      screenRatio,
                                      inFrustum);
                inst->SetSchedulerMetrics(dist, screenRatio, inFrustum);

                const EvalMode tier = inst->GetEffectiveEvalMode();
                if (EvalModeIsCpuAuthoritative(tier))
                {
                    ++countA;
                }
                else if (tier == EvalMode::PerNpc)
                {
                    ++countB;
                }
                else
                {
                    ++countC;
                }
                const size_t rIdx = static_cast<size_t>(inst->GetTierReason());
                if (rIdx < kTierReasonCount)
                {
                    ++reasonCounts[rIdx];
                }
            }
            while (!mRecentSwitches.empty() && (mClockSec - mRecentSwitches.front().timeSec) > 1.0)
            {
                mRecentSwitches.pop_front();
            }
            int switchesLastSec = 0;
            for (const SwitchEvent& e : mRecentSwitches)
            {
                switchesLastSec += e.count;
            }
            scene.miTierStats.tierACount = countA;
            scene.miTierStats.tierBCount = countB;
            scene.miTierStats.tierCCount = countC;
            scene.miTierStats.switchesThisFrame = 0;
            scene.miTierStats.switchesLastSec = switchesLastSec;
            scene.miTierStats.illegalCpuPoseCalls = ModelInstance::GetIllegalCpuPoseCalls();
            scene.miTierStats.reasonCounts = reasonCounts;
            return;
        }

        ModelInstance* followPtr = nullptr;
        if (scene.miFollowInstance >= 0 && scene.miFollowInstance < static_cast<int>(scene.miModelInstances.size()))
        {
            followPtr = scene.miModelInstances[static_cast<size_t>(scene.miFollowInstance)].get();
        }

        struct Candidate
        {
            ModelInstance* instance = nullptr;
            bool isAgent = false;
            bool trsReady = false;
            bool pinned = false;
            bool isHero = false; // possessed or followed
            float dist = 0.0f;
            float screenRatio = 0.0f;
            bool inFrustum = true;
            EvalMode prevTier = EvalMode::PerCharacter;
            EvalMode tier = EvalMode::PerCharacter;
            TierReason reason = TierReason::None;
        };

        std::vector<Candidate> candidates;
        candidates.reserve(scene.miModelInstances.size());

        // 1) Gather all character instances and compute camera metrics + initial desired tier.
        for (const std::shared_ptr<ModelInstance>& instPtr : scene.miModelInstances)
        {
            if (!instPtr || !scene.IsCharacterInstance(instPtr.get()))
            {
                continue;
            }
            ModelInstance* inst = instPtr.get();
            std::shared_ptr<Model> model = inst->GetModel();
            Candidate c;
            c.instance = inst;
            c.trsReady = model->IsTrsTexReady() && model->TrsTexGpu().IsReady();
            c.isAgent = (characters != nullptr && characters->FindByInstance(inst) != nullptr) ||
                        inst->GetAgentConfig().has_value();

            const EntityId entityId = inst->GetEntityId();
            auto prevIt = entityId != kInvalidEntityId ? mPreviousTier.find(entityId) : mPreviousTier.end();
            c.prevTier = prevIt != mPreviousTier.end() ? prevIt->second : inst->GetEffectiveEvalMode();

            EvaluateCameraMetrics(cam,
                                  aspect,
                                  *inst,
                                  camWorldPos,
                                  c.dist,
                                  c.screenRatio,
                                  c.inFrustum);
            inst->SetSchedulerMetrics(c.dist, c.screenRatio, c.inFrustum);

            const bool isPossessed = (possessedId != kInvalidEntityId && inst->GetEntityId() == possessedId);
            const bool isFollowed = (followPtr == inst);
            c.isHero = isPossessed || isFollowed;

            // Priority 1: per-instance manual override.
            if (inst->GetTierOverride() != TierOverride::Auto)
            {
                c.pinned = true;
                c.tier = TierFromOverride(inst->GetTierOverride());
                c.reason = TierReason::ManualPin;
            }
            // Priority 2: global forced mode (benchmark / verification / debug lock).
            else if (cfg.mode != TierScheduleMode::Auto)
            {
                c.pinned = true;
                switch (cfg.mode)
                {
                case TierScheduleMode::ForceA:
                    c.tier = EvalMode::PerCharacter;
                    break;
                case TierScheduleMode::ForceB:
                    c.tier = EvalMode::PerNpc;
                    break;
                case TierScheduleMode::ForceC:
                    c.tier = EvalMode::Tracks;
                    break;
                default:
                    c.tier = EvalMode::PerCharacter;
                    break;
                }
                c.reason = TierReason::GlobalForce;
            }
            // Priority 3: hero promotion (Possessed / Followed -> A-tier).
            else if (isPossessed)
            {
                c.tier = EvalMode::PerCharacter;
                c.reason = TierReason::Possessed;
            }
            else if (isFollowed)
            {
                c.tier = EvalMode::PerCharacter;
                c.reason = TierReason::Followed;
            }
            // Priority 4: distance + screen ratio + frustum with hysteresis.
            else
            {
                if (cfg.demoteOffScreen && !c.inFrustum)
                {
                    c.tier = EvalMode::Tracks;
                    c.reason = TierReason::OffScreen;
                }
                else
                {
                    const bool wasA = EvalModeIsCpuAuthoritative(c.prevTier);
                    const bool wasC = (c.prevTier == EvalMode::Tracks);
                    const float aThresh = wasA ? cfg.aDemoteDist : cfg.aPromoteDist;
                    const float bThresh = wasC ? cfg.bPromoteDist : cfg.bDemoteDist;
                    const float cScreenThresh = wasC ? (cfg.cMaxScreenRatio * 1.15f) : cfg.cMaxScreenRatio;

                    if (c.dist <= aThresh)
                    {
                        c.tier = EvalMode::PerCharacter;
                        c.reason = TierReason::Distance;
                    }
                    else if (c.dist <= bThresh)
                    {
                        c.tier = EvalMode::PerNpc;
                        c.reason = TierReason::Distance;
                    }
                    else if (c.screenRatio <= cScreenThresh)
                    {
                        c.tier = EvalMode::Tracks;
                        c.reason = TierReason::ScreenRatio;
                    }
                    else
                    {
                        // Far in distance, but still visually large on screen -> keep in B.
                        c.tier = EvalMode::PerNpc;
                        c.reason = TierReason::ScreenRatio;
                    }
                }
            }

            candidates.push_back(c);
        }

        // 2) Enforce A-tier and B-tier budget caps (only in Auto mode for non-pinned instances).
        // Hero instances (Possessed/Followed) sort ahead of regular distance-promoted candidates.
        if (cfg.mode == TierScheduleMode::Auto)
        {
            std::vector<size_t> aIndices;
            for (size_t i = 0; i < candidates.size(); ++i)
            {
                if (!candidates[i].pinned && EvalModeIsCpuAuthoritative(candidates[i].tier))
                {
                    aIndices.push_back(i);
                }
            }
            if (static_cast<int>(aIndices.size()) > cfg.aTierCap)
            {
                std::sort(aIndices.begin(), aIndices.end(), [&](size_t lhs, size_t rhs)
                {
                    if (candidates[lhs].isHero != candidates[rhs].isHero)
                    {
                        return candidates[lhs].isHero > candidates[rhs].isHero;
                    }
                    if (candidates[lhs].dist != candidates[rhs].dist)
                    {
                        return candidates[lhs].dist < candidates[rhs].dist;
                    }
                    return candidates[lhs].instance->GetEntityId() < candidates[rhs].instance->GetEntityId();
                });
                for (size_t k = static_cast<size_t>(cfg.aTierCap); k < aIndices.size(); ++k)
                {
                    Candidate& c = candidates[aIndices[k]];
                    if (!c.isHero) // Possessed/Followed always stay A
                    {
                        c.tier = EvalMode::PerNpc;
                        c.reason = TierReason::BudgetCap;
                    }
                }
            }

            std::vector<size_t> bIndices;
            for (size_t i = 0; i < candidates.size(); ++i)
            {
                if (!candidates[i].pinned && candidates[i].tier == EvalMode::PerNpc)
                {
                    bIndices.push_back(i);
                }
            }
            if (static_cast<int>(bIndices.size()) > cfg.bTierCap)
            {
                std::sort(bIndices.begin(), bIndices.end(), [&](size_t lhs, size_t rhs)
                {
                    if (candidates[lhs].isAgent != candidates[rhs].isAgent)
                    {
                        return candidates[lhs].isAgent > candidates[rhs].isAgent;
                    }
                    if (candidates[lhs].dist != candidates[rhs].dist)
                    {
                        return candidates[lhs].dist < candidates[rhs].dist;
                    }
                    return candidates[lhs].instance->GetEntityId() < candidates[rhs].instance->GetEntityId();
                });
                for (size_t k = static_cast<size_t>(cfg.bTierCap); k < bIndices.size(); ++k)
                {
                    Candidate& c = candidates[bIndices[k]];
                    if (!c.isAgent)
                    {
                        c.tier = EvalMode::Tracks;
                        c.reason = TierReason::BudgetCap;
                    }
                }
            }

            // Active Agents floor: Agents with a state machine/controller never drop to C-tier (decision 2A).
            for (Candidate& c : candidates)
            {
                if (!c.pinned && c.isAgent && c.tier == EvalMode::Tracks)
                {
                    c.tier = EvalMode::PerNpc;
                    c.reason = TierReason::AgentFloor;
                }
            }

            // C-tier minimum instance threshold: if fewer than cMinCount instances are in C (per model),
            // keep them in B so C-tier tracks never overhead-invert on tiny crowds.
            if (cfg.cMinCount > 0)
            {
                std::unordered_map<const Model*, int> cCountByModel;
                for (const Candidate& c : candidates)
                {
                    if (c.tier == EvalMode::Tracks)
                    {
                        ++cCountByModel[c.instance->GetModel().get()];
                    }
                }
                for (Candidate& c : candidates)
                {
                    if (c.tier == EvalMode::Tracks && !c.pinned &&
                        cCountByModel[c.instance->GetModel().get()] < cfg.cMinCount)
                    {
                        c.tier = EvalMode::PerNpc;
                        c.reason = TierReason::MinCrowdThreshold;
                    }
                }
            }
        }

        // 3) Hard capability fallbacks:
        //    - Models without a ready .trstex cannot run GPU B/C -> force CPU-auth A.
        //    - PerBone collision requires an authoritative CPU pose (Decision R1A): if ForcePerBone or
        //      per-instance CollisionOverride::PerBone resolves to PerBone on a GPU-auth tier, promote to A.
        for (Candidate& c : candidates)
        {
            if (EvalModeUsesTrsTexture(c.tier) && !c.trsReady)
            {
                c.tier = EvalMode::PerCharacter;
                c.reason = TierReason::NoTrsTexFallback;
            }
            const CollisionLevel colLevel =
                    ResolveCollisionLevel(c.tier, collisionMode, c.instance->GetCollisionOverride());
            if (colLevel == CollisionLevel::PerBone && !EvalModeIsCpuAuthoritative(c.tier))
            {
                c.tier = EvalMode::PerCharacter;
                c.reason = TierReason::CollisionPromote;
            }
        }

        // 4) Commit per-instance policies, trigger smooth transitions, and collect stats.
        int countA = 0;
        int countB = 0;
        int countC = 0;
        int switchesThisFrame = 0;
        std::array<int, kTierReasonCount> reasonCounts{};
        std::unordered_map<EntityId, EvalMode> nextPrevious;
        nextPrevious.reserve(candidates.size());

        for (Candidate& c : candidates)
        {
            const EntityId entityId = c.instance->GetEntityId();
            const bool hadPrev = entityId != kInvalidEntityId && mPreviousTier.find(entityId) != mPreviousTier.end();
            if (hadPrev && c.prevTier != c.tier)
            {
                ++switchesThisFrame;
                HandleTierTransition(*c.instance, c.prevTier, c.tier, scene);
            }
            c.instance->SetEffectiveEvalMode(c.tier);
            c.instance->SetTierReason(c.reason);
            c.instance->SetCollisionLevel(ResolveCollisionLevel(c.tier, collisionMode, c.instance->GetCollisionOverride()));
            c.instance->SetIkLevel(IkLevel::None); // reserved for upcoming IK phase

            if (entityId != kInvalidEntityId)
            {
                nextPrevious[entityId] = c.tier;
            }

            if (EvalModeIsCpuAuthoritative(c.tier))
            {
                ++countA;
            }
            else if (c.tier == EvalMode::PerNpc)
            {
                ++countB;
            }
            else
            {
                ++countC;
            }
            const size_t rIdx = static_cast<size_t>(c.reason);
            if (rIdx < kTierReasonCount)
            {
                ++reasonCounts[rIdx];
            }
        }
        mPreviousTier.swap(nextPrevious);

        if (switchesThisFrame > 0)
        {
            mRecentSwitches.push_back({mClockSec, switchesThisFrame});
        }
        while (!mRecentSwitches.empty() && (mClockSec - mRecentSwitches.front().timeSec) > 1.0)
        {
            mRecentSwitches.pop_front();
        }
        int switchesLastSec = 0;
        for (const SwitchEvent& e : mRecentSwitches)
        {
            switchesLastSec += e.count;
        }

        scene.miTierStats.tierACount = countA;
        scene.miTierStats.tierBCount = countB;
        scene.miTierStats.tierCCount = countC;
        scene.miTierStats.switchesThisFrame = switchesThisFrame;
        scene.miTierStats.switchesLastSec = switchesLastSec;
        scene.miTierStats.illegalCpuPoseCalls = ModelInstance::GetIllegalCpuPoseCalls();
        scene.miTierStats.reasonCounts = reasonCounts;

        // Keep legacy miEvalMode synced with forced mode for CLI / stats displays.
        switch (cfg.mode)
        {
        case TierScheduleMode::ForceA:
            scene.miEvalMode = EvalMode::PerCharacter;
            break;
        case TierScheduleMode::ForceB:
            scene.miEvalMode = EvalMode::PerNpc;
            break;
        case TierScheduleMode::ForceC:
            scene.miEvalMode = EvalMode::Tracks;
            break;
        case TierScheduleMode::Auto:
        default:
            break;
        }
    }

    void TierScheduler::AppendDebugLines(const ModelAndInstanceData& scene,
                                         const CameraRig& cameraRig,
                                         DebugLineList& outLines) const
    {
        const TierSchedulerSettings& cfg = scene.miTierSettings;
        if (!cfg.showTierVisuals && !cfg.showTierDistanceRings)
        {
            return;
        }

        const glm::vec3 kTierAGreen(0.2f, 0.95f, 0.35f);
        const glm::vec3 kTierBYellow(1.0f, 0.85f, 0.15f);
        const glm::vec3 kTierCGray(0.6f, 0.62f, 0.68f);

        if (cfg.showTierVisuals)
        {
            for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
            {
                if (!inst || !scene.IsCharacterInstance(inst.get()))
                {
                    continue;
                }
                const EvalMode tier = inst->GetEffectiveEvalMode();
                const glm::vec3 color = EvalModeIsCpuAuthoritative(tier)
                                                ? kTierAGreen
                                                : (tier == EvalMode::PerNpc ? kTierBYellow : kTierCGray);
                const glm::vec3 p = inst->GetWorldPosition();
                const float s = std::max(0.2f, inst->GetScale());
                const std::shared_ptr<Model> model = inst->GetModel();
                const float overheadY =
                        (model && model->GetLocalBounds().valid) ? (model->GetLocalBounds().aabbMax.y + 0.18f) : 2.0f;
                DrawHorizontalRing(outLines, p + glm::vec3(0.0f, 0.04f, 0.0f), 0.45f * s, color, 16);
                // Small overhead marker bar so tier is readable even in dense crowds.
                const glm::vec3 headTop = p + glm::vec3(0.0f, overheadY * s, 0.0f);
                outLines.Line(headTop - glm::vec3(0.18f * s, 0.0f, 0.0f), headTop + glm::vec3(0.18f * s, 0.0f, 0.0f), color);
                outLines.Line(headTop - glm::vec3(0.0f, 0.0f, 0.18f * s), headTop + glm::vec3(0.0f, 0.0f, 0.18f * s), color);
            }
        }

        if (cfg.showTierDistanceRings)
        {
            const glm::vec3 camPos = CameraWorldPosition(cameraRig.ActiveCommon());
            const glm::vec3 center(camPos.x, 0.06f, camPos.z);
            DrawHorizontalRing(outLines, center, cfg.aPromoteDist, kTierAGreen, 48);
            DrawHorizontalRing(outLines, center, cfg.aDemoteDist, glm::vec3(0.1f, 0.55f, 0.25f), 48);
            DrawHorizontalRing(outLines, center, cfg.bPromoteDist, kTierBYellow, 64);
            DrawHorizontalRing(outLines, center, cfg.bDemoteDist, glm::vec3(0.65f, 0.50f, 0.10f), 64);
        }
    }
} // namespace RAnimation
