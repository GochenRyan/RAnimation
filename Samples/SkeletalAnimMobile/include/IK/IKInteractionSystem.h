#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <glm/glm.hpp>

#include <Agent/ICharacterInteractionBridge.h>
#include <IK/Interactions/IInteractionHandler.h>
#include <IK/Interactions/InteractionPropManager.h>
#include <IK/Interactions/InteractionTypes.h>
#include <Model/EntityId.h>
#include <Model/LevelStatics.h>
#include <Tools/DebugLines.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class CharacterSystem;
    class CollisionSystem;
    class ModelInstance;

    // Layer 2/3 Contact_Lab interaction coordinator:
    //   - Owns active per-character interaction state and dispatches lifecycle hooks to 9 modular IInteractionHandlers
    //   - Delegates dynamic prop discovery, door physics, drop settling & hand-bone tracking to InteractionPropManager
    //   - Runs A-tier-only Root Motion extraction, Motion Warping, local BoneMask layer sync & Station 14 GazeTarget LookAt
    //   - Implements ICharacterInteractionBridge for clean, single-pointer integration with CharacterSystem
    class IKInteractionSystem final : public ICharacterInteractionBridge
    {
    public:
        IKInteractionSystem();

        void SetDefaultCollision(CollisionSystem* collision) { mLastCollision = collision; }

        void Reset(ModelAndInstanceData* scene = nullptr);
        void SyncStationsFromScene(ModelAndInstanceData& scene);

        void UpdatePreAnimation(float deltaTime,
                                ModelAndInstanceData& scene,
                                CollisionSystem& collision,
                                bool paused = false,
                                const CharacterSystem* characters = nullptr,
                                glm::vec2 playerMoveInput = glm::vec2(0.0f),
                                bool playerFastMod = false,
                                bool playerJumpPressed = false);

        void ApplyTargetsPreEval(ModelAndInstanceData& scene);
        void UpdateAttachedProps(ModelAndInstanceData& scene);
        void BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const;

        bool TeleportToStation(ModelInstance& inst, int stationIndex, CollisionSystem* collision = nullptr);
        bool StartStation(ModelInstance& inst,
                          int stationIndex,
                          bool autoTriggered = false,
                          int propIndexOverride = -1,
                          CollisionSystem* collision = nullptr);
        bool TriggerNearestStation(ModelInstance& inst, float maxRange = -1.0f, CollisionSystem* collision = nullptr);
        bool TryTriggerContextualVault(ModelInstance& inst, CollisionSystem* collision);
        void StopInteraction(ModelInstance& inst, CollisionSystem* collision = nullptr);

        // Called by handlers (Cup / CarryCase) when they play on UpperBodyLayer.
        void MarkUpperBodyOwned(const ModelInstance& inst);

        // ICharacterInteractionBridge
        bool IsControllingRoot(const ModelInstance& inst) const override;
        bool IsTwoHandedCarrying(const ModelInstance& inst, float& outMaxSpeedMps) const override;
        void RequestCarryDrop(ModelInstance& inst) override;
        bool TryTriggerContextualVault(ModelInstance& inst) override;

        const ActiveInteractionState* GetInteraction(const ModelInstance& inst) const;

        void ResetProps(ModelAndInstanceData* scene = nullptr);
        void ApplyManualPropEdits(ModelAndInstanceData& scene);

        const std::vector<StaticIKStation>& Stations() const { return mStations; }
        const std::vector<StaticHandrail>& Handrails() const { return mHandrails; }
        const std::vector<StaticLadder>& Ladders() const { return mLadders; }
        std::vector<InteractiveProp>& Props() { return mPropManager.Props(); }
        const std::vector<InteractiveProp>& Props() const { return mPropManager.Props(); }
        IKInteractionSettings& Settings() { return mSettings; }
        const IKInteractionSettings& Settings() const { return mSettings; }

    private:
        uint64_t InstanceKey(const ModelInstance& inst) const;
        InteractionContext MakeContext(CollisionSystem* collisionOverride = nullptr) const;
        const IInteractionHandler* HandlerFor(StationKind kind) const;
        void SyncLocalLayerAlphas(ModelInstance& inst, uint64_t key, bool hasCharacterController);
        void BeginWarpForState(ModelInstance& inst,
                               const Model& model,
                               ActiveInteractionState& state,
                               const MotionWarpTarget& warpTgt) const;

        IKInteractionSettings mSettings;
        InteractionPropManager mPropManager;
        std::array<std::unique_ptr<IInteractionHandler>, static_cast<size_t>(StationKind::Count)> mHandlers;

        std::vector<StaticIKStation> mStations;
        std::vector<StaticHandrail> mHandrails;
        std::vector<StaticLadder> mLadders;
        std::unordered_map<uint64_t, ActiveInteractionState> mActive;
        std::unordered_set<uint64_t> mOwnedUpperBody;
        bool mStationsSynced = false;
        CollisionSystem* mLastCollision = nullptr;
        const CharacterSystem* mLastCharacters = nullptr;
    };
} // namespace RAnimation
