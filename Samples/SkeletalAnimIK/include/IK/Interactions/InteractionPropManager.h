#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include <IK/Interactions/InteractionTypes.h>
#include <Model/EntityId.h>
#include <Model/LevelStatics.h>
#include <Tools/DebugLines.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class CollisionSystem;
    class ModelInstance;

    // Dedicated interactive prop manager extracted from IKInteractionSystem:
    //   - Discovers & syncs scene ModelInstances with PropConfig (Cup/Tumbler/TeaBowl, DoorLeaf/DoorLever, CarryCase/Boxes, GazeTarget)
    //   - Computes auto-grasp archetype offsets from ModelLocalBounds
    //   - Runs articulated door spring-damper physics & dynamic Jolt door leaf collider sync
    //   - Handles 5-point flat-footprint drop placement & smooth settling on detach
    //   - Updates attached prop transforms from animated A-tier hand bones post-evaluation
    class InteractionPropManager final
    {
    public:
        void Reset(ModelAndInstanceData* scene, CollisionSystem* lastCollision);
        bool HasSceneChanged(const ModelAndInstanceData& scene) const;
        bool SyncFromScene(ModelAndInstanceData& scene, const std::vector<StaticIKStation>& stations);
        void RefreshRestPosesFromScene(const ModelAndInstanceData& scene);
        void ResetProps(ModelAndInstanceData* scene = nullptr, CollisionSystem* lastCollision = nullptr);
        void ApplyManualPropEdits(ModelAndInstanceData& scene);
        void UpdateArticulatedAndSyncColliders(CollisionSystem& collision);

        void UpdateRuntime(float dt,
                           bool animateGazeTarget,
                           float gazeTargetSpeed,
                           ModelAndInstanceData& scene,
                           CollisionSystem& collision);
        void UpdateAttachedProps(ModelAndInstanceData& scene);
        void PushPropsToScene(ModelAndInstanceData& scene);

        int FindPropForStation(const std::string& stationType) const;
        int FindNearestPropForStation(const std::string& stationType,
                                      const glm::vec3& worldPos,
                                      EntityId requester = kInvalidEntityId) const;
        bool CanReachProp(const glm::vec3& charPos,
                          const InteractiveProp& prop,
                          float maxWarpDist,
                          CollisionSystem* collision,
                          CollisionSystem* fallbackCollision = nullptr) const;
        void DetachPropsForEntity(EntityId id,
                                  CollisionSystem* collision = nullptr,
                                  CollisionSystem* fallbackCollision = nullptr,
                                  bool smoothSettle = true);

        void BuildDebugLines(DebugLineList& out) const;

        std::vector<InteractiveProp>& Props() { return mProps; }
        const std::vector<InteractiveProp>& Props() const { return mProps; }

    private:
        uint64_t ComputeScenePropSignature(const ModelAndInstanceData& scene) const;
        void UpdateDoorPhysics(float dt);
        void UpdateArticulatedDoorProps();
        void SyncDoorColliders(CollisionSystem& collision) const;

        std::vector<InteractiveProp> mProps;
        uint64_t mLastPropSignature = 0;
        float mGazeCruiseTime = 0.0f;
    };
} // namespace RAnimation
