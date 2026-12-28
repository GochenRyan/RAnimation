#pragma once

#include <memory>
#include <vector>

#include <glm/glm.hpp>

#include <IK/Interactions/InteractionTypes.h>
#include <IK/IKTypes.h>
#include <Model/LevelStatics.h>

namespace RAnimation
{
    class CharacterSystem;
    class CollisionSystem;
    class IKInteractionSystem;
    class InteractionPropManager;
    class ModelInstance;

    struct InteractionContext
    {
        IKInteractionSystem& system;
        InteractionPropManager& props;
        const IKInteractionSettings& settings;
        const std::vector<StaticHandrail>& handrails;
        const std::vector<StaticLadder>& ladders;
        CollisionSystem* collision = nullptr;
        const CharacterSystem* characters = nullptr;
    };

    struct InteractionUpdateInput
    {
        float dt = 0.0f;
        bool hasTerrain = false;
        bool primarySlotIdle = false;
        float clipDur = 1.5f;
        glm::vec2 moveInput = glm::vec2(0.0f);
        bool fastMod = false;
        bool jumpPressed = false;
        bool isArmed = false;
        bool isAiming = false;
        float ctrlSpeed = 0.0f;
        bool hasController = false;
    };

    // Unified per-station interaction lifecycle interface.
    // Eliminates scattered 1,000-line stationType string switches and structurally guarantees:
    //   - Pre-StopInteraction gating (PrepareStart runs BEFORE stopping any current interaction!)
    //   - Explicit graceful U-exit handling (OnRequestExit lives right beside Start/Update/Apply!)
    class IInteractionHandler
    {
    public:
        virtual ~IInteractionHandler() = default;

        virtual StationKind Kind() const = 0;

        // Optional custom teleport logic (e.g. Ladder front-normal placement); returns true if handled.
        virtual bool TryCustomTeleport(ModelInstance& inst,
                                       const StaticIKStation& st,
                                       const InteractionContext& ctx) const
        {
            (void)inst;
            (void)st;
            (void)ctx;
            return false;
        }

        // Default approach offset from st.position used by TeleportToStation when TryCustomTeleport returns false.
        virtual glm::vec3 ComputeTeleportOffset(const StaticIKStation& st,
                                                const InteractionContext& ctx) const
        {
            (void)st;
            (void)ctx;
            return glm::vec3(0.0f, 0.0f, 1.05f);
        }

        // Proximity evaluation during TriggerNearestStation (returns true if station is eligible + outputs priority distance).
        // Prop-driven stations (Cup, Case, Door) set outPropIndex >= 0; non-prop stations leave outPropIndex = -1.
        virtual bool EvaluateProximityTrigger(ModelInstance& inst,
                                              const StaticIKStation& st,
                                              float maxRange,
                                              const InteractionContext& ctx,
                                              int& outPropIndex,
                                              float& outDist) const;

        // Phase 1 of StartStation (guaranteed BEFORE StopInteraction):
        // Validates physical reach / obstacle / wall / rail probes and populates outState/outWarp without mutating slots.
        virtual bool ValidateAndPrepareStart(ModelInstance& inst,
                                             const StaticIKStation& st,
                                             bool autoTriggered,
                                             int propIndex,
                                             const InteractionContext& ctx,
                                             ActiveInteractionState& outState,
                                             MotionWarpTarget& outWarp,
                                             bool& outWantWarp) const = 0;

        // Phase 2 of StartStation (runs AFTER StopInteraction):
        // Plays initial clips on AnimSlots and reserves props / local layers.
        virtual void CommitStart(ModelInstance& inst,
                                 const StaticIKStation& st,
                                 ActiveInteractionState& state,
                                 const InteractionContext& ctx) const = 0;

        // Steps station state machine pre-animation. Returns true if interaction finished and called StopInteraction.
        virtual bool UpdatePreAnimation(ModelInstance& inst,
                                        ActiveInteractionState& act,
                                        const InteractionUpdateInput& in,
                                        const InteractionContext& ctx) const = 0;

        // Injects station IK targets (HandL/HandR/FootL/FootR/LookAt/PBIK/pelvis) into IKTargetContext.
        virtual void ApplyTargetsPreEval(ModelInstance& inst,
                                         const ActiveInteractionState& act,
                                         IKTargetContext& targetCtx,
                                         const InteractionContext& ctx) const = 0;

        // Handles manual U-key toggle while active.
        // Return true if handled gracefully (e.g. Stage 3 SitExit / RockFace Exit / Ladder push-off);
        // return false to perform default StopInteraction().
        virtual bool OnRequestExit(ModelInstance& inst,
                                   ActiveInteractionState& act,
                                   const InteractionContext& ctx) const
        {
            (void)inst;
            (void)act;
            (void)ctx;
            return false;
        }
    };

    // Per-station handler factory declarations (implemented in src/IK/Interactions/*Interaction.cpp)
    std::unique_ptr<IInteractionHandler> CreateCupInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateWallInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateDoorInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateCarryCaseInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateHandrailInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateLadderInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateVaultInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateSeatInteractionHandler();
    std::unique_ptr<IInteractionHandler> CreateRockClimbInteractionHandler();

    // Shared contextual queries exposed by Wall / Handrail / Vault modules for auto-trigger & Space vault
    bool TryAutoWallBraceProbe(ModelInstance& inst, const StaticIKStation& st, CollisionSystem& col);
    bool TryAutoHandrailProbe(ModelInstance& inst,
                              const std::vector<StaticHandrail>& handrails,
                              CollisionSystem& col,
                              float ctrlSpeed,
                              bool allowLeft,
                              bool allowRight);
    bool TryBuildContextualVaultState(ModelInstance& inst,
                                      const InteractionContext& ctx,
                                      ActiveInteractionState& outState,
                                      MotionWarpTarget& outWarp,
                                      bool& outWantWarp);
} // namespace RAnimation
