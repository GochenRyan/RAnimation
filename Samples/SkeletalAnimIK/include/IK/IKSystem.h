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

        void BuildDebugLines(DebugLineList& out, DebugLineList& outXRay, const ModelAndInstanceData& scene) const;

        // Swappable FootProbe dispatcher (Decision 3B): testable standalone and shared across A/B tiers.
        static void EvaluateFootProbe(FootProbeMode mode,
                                      const FootProbeQuery& query,
                                      CollisionSystem& collision,
                                      FootProbeResult& out,
                                      uint32_t& ioQueryCount);

        IKRuntimeSettings& GetSettings() { return mSettings; }
        const IKRuntimeSettings& GetSettings() const { return mSettings; }
        const IKFrameStats& LastStats() const { return mStats; }
        glm::vec3 CurrentGazeTarget() const { return mCurrentGazeWorld; }

        void ResetRuntimeState();

    private:
        struct FootProbeRecord
        {
            FootProbeResult result{};
            bool locked = false;
            glm::vec3 lockedAnchorWorld = glm::vec3(0.0f);
            glm::vec3 appliedPullBackXZ = glm::vec3(0.0f);
        };

        struct FootLockState
        {
            bool locked = false;
            float lockAlpha = 0.0f;
            glm::vec3 prevPreIKWorld = glm::vec3(0.0f);
            bool hasPrevPreIK = false;
            glm::vec3 lockedAnkleXZ = glm::vec3(0.0f);
            float lockedGroundY = 0.0f;
            glm::vec3 lockedNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 lockedPullBackXZ = glm::vec3(0.0f);
            float lockedToeRollRad = 0.0f;
        };

        struct InstanceState
        {
            const Model* lastModel = nullptr;
            bool initialized = false;
            uint64_t lastProbeConfigHash = 0;
            float rawLeftDeltaY = 0.0f;
            float rawRightDeltaY = 0.0f;
            float rawLeftUnclampedDeltaY = 0.0f;
            float rawRightUnclampedDeltaY = 0.0f;
            glm::vec3 rawLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 rawRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 rawLeftPullBackXZ = glm::vec3(0.0f);
            glm::vec3 rawRightPullBackXZ = glm::vec3(0.0f);
            float rawLeftToeRollRad = 0.0f;
            float rawRightToeRollRad = 0.0f;
            bool leftHit = false;
            bool rightHit = false;

            float smoothLeftDeltaY = 0.0f;
            float smoothRightDeltaY = 0.0f;
            float smoothLeftLedgeWeight = 1.0f;
            float smoothRightLedgeWeight = 1.0f;
            glm::vec3 smoothLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 smoothRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 smoothLeftPullBackXZ = glm::vec3(0.0f);
            glm::vec3 smoothRightPullBackXZ = glm::vec3(0.0f);
            float smoothLeftToeRollRad = 0.0f;
            float smoothRightToeRollRad = 0.0f;
            float smoothPelvisOffsetY = 0.0f;
            float footIKGroundAlpha = 1.0f; // 1 = grounded, smoothly fades to 0 while airborne and back on touchdown
            bool wasAirborne = false;
            glm::vec3 prevRootWorldPos = glm::vec3(0.0f);
            bool hasPrevRootPos = false;
            glm::vec3 smoothGazeTarget = glm::vec3(0.0f, 1.5f, 0.0f);

            FootLockState leftLock{};
            FootLockState rightLock{};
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
            int32_t leftBallNode = -1;
            int32_t rightBallNode = -1;
            glm::vec3 bindLeftPos = glm::vec3(-0.09f, 0.1037f, 0.036f);
            glm::vec3 bindRightPos = glm::vec3(0.09f, 0.1037f, 0.036f);
            glm::vec3 bindLeftBallPos = glm::vec3(-0.09f, 0.0152f, -0.113f);
            glm::vec3 bindRightBallPos = glm::vec3(0.09f, 0.0152f, -0.113f);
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
