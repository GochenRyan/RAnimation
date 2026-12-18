#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include <IK/IKTypes.h>
#include <Tools/DebugLines.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class CollisionSystem;
    class Model;
    class ModelInstance;
    struct CameraRig;

    struct IKFrameStats
    {
        uint32_t aTierActive = 0;
        uint32_t bTierGpuActive = 0;
        uint32_t cTierSkipped = 0;
        uint32_t rayCastsThisFrame = 0;
        double prepareUs = 0.0;
    };

    // Layer 2 & Layer 3 IK Coordinator:
    //   - Runs AFTER Phase 1 root collision and BEFORE AnimationSystem::Update
    //   - Probes terrain for Foot IK (every frame on A-tier; throttled every 2..4 frames on B-tier, Decision 4A)
    //   - Computes temporally smoothed foot deltas, pelvis drop, and Look-At/Gaze targets
    //   - Populates each instance's AnimGraphInstance::IKTargets() blackboard (Decision 5A)
    //   - Never touches CPU poses on B/C tiers (guarantees illegalCpuPose == 0)
    //   - Emits DebugLines for targets, probes, pole vectors, and joint limits
    class IKSystem final
    {
    public:
        void PrepareTargets(float deltaTime,
                            ModelAndInstanceData& scene,
                            CollisionSystem& collision,
                            const CameraRig& cameraRig);

        void BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const;

        IKRuntimeSettings& GetSettings() { return mSettings; }
        const IKRuntimeSettings& GetSettings() const { return mSettings; }
        const IKFrameStats& LastStats() const { return mStats; }
        glm::vec3 CurrentGazeTarget() const { return mCurrentGazeWorld; }

        void ResetRuntimeState();

    private:
        struct FootProbeRecord
        {
            glm::vec3 rayStart = glm::vec3(0.0f);
            glm::vec3 rayEnd = glm::vec3(0.0f);
            glm::vec3 hitPoint = glm::vec3(0.0f);
            glm::vec3 hitNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            bool hit = false;
        };

        struct InstanceState
        {
            const Model* lastModel = nullptr;
            bool initialized = false;
            float rawLeftDeltaY = 0.0f;
            float rawRightDeltaY = 0.0f;
            glm::vec3 rawLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 rawRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            bool leftHit = false;
            bool rightHit = false;

            float smoothLeftDeltaY = 0.0f;
            float smoothRightDeltaY = 0.0f;
            glm::vec3 smoothLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 smoothRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            float smoothPelvisOffsetY = 0.0f;
            glm::vec3 smoothGazeTarget = glm::vec3(0.0f, 1.5f, 0.0f);

            FootProbeRecord leftProbe{};
            FootProbeRecord rightProbe{};
            uint32_t lastSeenFrame = 0;
        };

        struct CachedModelFeet
        {
            uint64_t rigRevision = 0;
            size_t nodeCount = 0;
            int32_t leftFootNode = -1;
            int32_t rightFootNode = -1;
            glm::vec3 bindLeftPos = glm::vec3(0.1f, 0.1f, 0.0f);
            glm::vec3 bindRightPos = glm::vec3(-0.1f, 0.1f, 0.0f);
        };

        const CachedModelFeet& GetCachedModelFeet(const Model& model);

        IKRuntimeSettings mSettings{};
        IKFrameStats mStats{};
        std::unordered_map<uint64_t, InstanceState> mStates;
        std::unordered_map<const Model*, CachedModelFeet> mModelFeetCache;
        uint32_t mFrameCounter = 0;
        float mOrbitTime = 0.0f;
        glm::vec3 mCurrentGazeWorld = glm::vec3(-3.0f, 1.55f, 10.5f);
    };
} // namespace RAnimation
