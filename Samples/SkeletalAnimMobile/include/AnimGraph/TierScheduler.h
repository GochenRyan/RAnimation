#pragma once

#include <deque>
#include <unordered_map>

#include <AnimGraph/EvalMode.h>
#include <AnimGraph/TierPolicy.h>
#include <Model/EntityId.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class CharacterSystem;
    struct CameraRig;
    struct DebugLineList;
    class ModelInstance;

    // Unified per-frame scheduler that assigns each character instance's orthogonal policy bits:
    //   - evalTier (A / B / C)
    //   - collisionLevel (PerBone / RootCapsule / None)
    //   - ikLevel (reserved: None today)
    // Runs BEFORE updateAgents so CharacterController::ResolveNodes, AnimationSystem, CollisionSystem
    // and HybridEvalComputePass all agree on the same per-instance tier for the frame.
    class TierScheduler final
    {
    public:
        void Update(float deltaTime,
                    ModelAndInstanceData& scene,
                    const CameraRig& cameraRig,
                    float aspect,
                    CharacterSystem* characters,
                    CollisionMode collisionMode);

        // Appends tier color rings (Show Tier Visuals) and/or camera hysteresis circles (Show Tier Distance Rings).
        void AppendDebugLines(const ModelAndInstanceData& scene,
                              const CameraRig& cameraRig,
                              DebugLineList& outLines) const;

        void Reset();

    private:
        struct SwitchEvent
        {
            double timeSec = 0.0;
            int count = 0;
        };

        double mClockSec = 0.0;
        std::deque<SwitchEvent> mRecentSwitches;
        std::unordered_map<EntityId, EvalMode> mPreviousTier;
    };
} // namespace RAnimation
