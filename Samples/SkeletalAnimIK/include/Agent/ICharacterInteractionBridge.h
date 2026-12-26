#pragma once

namespace RAnimation
{
    class ModelInstance;

    // Narrow bridge between CharacterSystem locomotion/commands and IKInteractionSystem.
    // Replaces ad-hoc std::function callback wiring with a single explicit contract.
    class ICharacterInteractionBridge
    {
    public:
        virtual ~ICharacterInteractionBridge() = default;

        // True while an active station owns the character's root transform (e.g. Ladder/Vault/Seat/RockFace/Warp).
        virtual bool IsControllingRoot(const ModelInstance& inst) const = 0;

        // True while carrying a two-handed heavy box (routes LocoSelect -> carry, caps speed, disables sprint/weapon).
        virtual bool IsTwoHandedCarrying(const ModelInstance& inst, float& outMaxSpeedMps) const = 0;

        // Requests safe prop drop when the player presses Jump while carrying a two-handed box.
        virtual void RequestCarryDrop(ModelInstance& inst) = 0;

        // Attempts contextual parkour vault when pressing Jump facing a valid waist-high obstacle.
        virtual bool TryTriggerContextualVault(ModelInstance& inst) = 0;
    };
} // namespace RAnimation
