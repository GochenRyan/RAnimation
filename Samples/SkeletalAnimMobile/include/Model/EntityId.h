#pragma once

#include <cstdint>
#include <string>

#include <glm/vec3.hpp>

namespace RAnimation
{
    // Stable instance identity. Survives scene USD round trips (customData ranim:entityId), so blackboard
    // entity references, contact events and checkpoint saves can name an instance across sessions.
    // 0 = not assigned yet; SceneEditor hands out ids when an instance enters the scene.
    using EntityId = uint64_t;
    inline constexpr EntityId kInvalidEntityId = 0;

    // Per-instance agent configuration authored in the level (customData ranim:agent). An instance without
    // one is a plain animated crowd member. Values are stored and round-tripped here; the behaviour layer
    // interprets them.
    struct AgentConfig
    {
        std::string tree;              // behaviour tree asset, relative to Assets/SkeletalAnimIK
        float tickHz = 0.0f;           // 0 = the tree's own default
        float proximityRadius = 8.0f;  // perception.player.inRange
        float fovHalfDeg = 60.0f;      // perception.player.inFov
        float sightRange = 20.0f;      // perception.player.inFov / visible
        bool possessed = false;        // the player controls this agent when the level starts (at most one)

        bool operator==(const AgentConfig&) const = default;
    };

    // Per-instance dynamic interactive prop metadata authored in the level (customData ranim:prop).
    // Bound at runtime by IKInteractionSystem to drive real StaticMeshDrawPass ModelInstances.
    struct PropConfig
    {
        std::string kind;          // "Cup" | "Tumbler" | "TeaBowl" | "DoorLeaf" | "DoorLever" | "CarryCase" | "GazeTarget"
        std::string stationType;   // "HandIK_Cup" | "HandIK_DoorHandle" | "TwoHandIK_Case" | "LookAt_GazeCenter"
        std::string gripArchetype; // "" / "HandleGrip" | "CylinderWrap" | "TopPinch"
        glm::vec3 gripOffsetLocalR = glm::vec3(0.0f);
        glm::vec3 gripOffsetLocalL = glm::vec3(0.0f);
        glm::vec3 handGripOffsetLocalR = glm::vec3(0.0f);     // wrist -> palm/finger grasp point in hand_r local space
        glm::vec3 handGripOffsetLocalL = glm::vec3(0.0f);     // wrist -> palm/finger grasp point in hand_l local space
        glm::vec3 gripRotationEulerLocalR = glm::vec3(0.0f);  // XYZ Euler deg: R_prop = R_handR * EulerXYZ(gripRotationEulerLocalR)
        glm::vec3 gripRotationEulerLocalL = glm::vec3(0.0f);  // XYZ Euler deg: R_prop = R_handL * EulerXYZ(gripRotationEulerLocalL)
        glm::vec3 parentLocalOffset = glm::vec3(0.0f); // local offset from parent prop pivot (e.g. DoorLever on DoorLeaf)
        EntityId parentEntity = kInvalidEntityId;      // linked parent prop entityId (e.g. DoorLeaf)
        bool twoHanded = false;
        bool attachable = true;

        bool operator==(const PropConfig&) const = default;
    };
} // namespace RAnimation
