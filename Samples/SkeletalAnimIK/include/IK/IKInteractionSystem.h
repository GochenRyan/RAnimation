#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <IK/HandReach.h>
#include <IK/MotionWarping.h>
#include <Model/EntityId.h>
#include <Model/LevelStatics.h>
#include <Tools/DebugLines.h>

struct ModelAndInstanceData;

namespace RAnimation
{
    class CharacterSystem;
    class CollisionSystem;
    class ModelInstance;

    enum class InteractivePropKind : uint8_t
    {
        Cup = 0,
        DoorHandle = 1,
        Case = 2,
        DoorLeaf = 3,
        GazeTarget = 4,
    };

    // Dynamic interactive prop bound to a real scene ModelInstance (Cup, DoorLeaf, DoorLever, CarryCase).
    struct InteractiveProp
    {
        std::string name;
        std::string stationType;
        InteractivePropKind kind = InteractivePropKind::Cup;
        EntityId propEntityId = kInvalidEntityId;       // bound ModelInstance EntityId in scene
        EntityId parentPropEntityId = kInvalidEntityId; // optional linked parent prop (e.g. DoorLever -> DoorLeaf)
        int pairedDoorLeafIndex = -1;                   // resolved index into mProps for DoorHandle -> DoorLeaf

        glm::vec3 restPosition = glm::vec3(0.0f);
        glm::quat restRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::quat restLocalRelRot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); // relative rest rotation to paired DoorLeaf
        glm::vec3 position = glm::vec3(0.0f);
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 halfExtents = glm::vec3(0.05f);
        glm::vec3 gripOffsetLocalR = glm::vec3(0.0f);
        glm::vec3 gripOffsetLocalL = glm::vec3(0.0f);
        glm::vec3 parentLocalOffset = glm::vec3(0.0f);
        bool twoHanded = false;
        bool attachable = true;

        // Runtime attachment & door/lever articulation state
        bool attached = false;
        EntityId attachedEntity = kInvalidEntityId;
        EntityId occupiedEntity = kInvalidEntityId;
        float leverAngleDeg = 0.0f;    // DoorHandle rotation around local +Z (+35 deg pushes -X bar down)
        float doorOpenAngleDeg = 0.0f; // DoorLeaf swing around local +Y (+65 deg pushes leaf into -Z)

        glm::vec3 GripWorldR() const { return position + rotation * gripOffsetLocalR; }
        glm::vec3 GripWorldL() const { return position + rotation * gripOffsetLocalL; }
    };

    enum class InteractionPhase : uint8_t
    {
        None = 0,
        Enter = 1,
        Hold = 2,
        Exit = 3,
    };

    struct ActiveInteractionState
    {
        EntityId entityId = kInvalidEntityId;
        std::string stationName;
        std::string stationType;
        std::string primarySlotName;
        InteractionPhase phase = InteractionPhase::None;
        int propIndex = -1;

        float prevElapsedSec = 0.0f;
        float elapsedSec = 0.0f;
        float prevClipTimeSec = 0.0f;
        float clipTimeSec = 0.0f;
        int activeClipIndex = -1;
        bool usingRootMotion = false;
        bool rootControlled = false;
        bool autoTriggered = false;
        float handWeight = 0.0f;
        float rightArmLayerAlpha = 0.0f;
        float rightHandLayerAlpha = 0.0f;
        float smoothRungL = 0.0f;
        float smoothRungR = 0.0f;
        bool rungInitialized = false;

        // Iter 3: 13_RockFace 4-limb surface probes & WASD climbing state
        int climbDirMode = 0; // 0=Idle, 1=Up, 2=Down, 3=Left, 4=Right
        glm::vec3 climbBaseAnchor = glm::vec3(0.0f);
        glm::vec3 climbHoldPos[4] = {};    // 0=HandL, 1=HandR, 2=FootL, 3=FootR
        glm::vec3 climbHoldNormal[4] = {};
        bool climbHoldValid[4] = {false, false, false, false};

        glm::vec3 anchorWorld = glm::vec3(0.0f);
        glm::vec3 surfaceNormalWorld = glm::vec3(0.0f, 0.0f, 1.0f);
        float targetYawRad = 0.0f;

        MotionWarpingController warp;
    };

    struct IKInteractionSettings
    {
        bool enabled = true;
        bool enableAutoWallHandrail = true; // Auto Enter->Hold_Loop->Exit when walking near 05_Wall / 09_Railway
        bool enableMotionWarping = true;
        bool enableRootMotion = true;
        bool animateGazeTarget = true;     // Iter 3: Station 14_Gaze cruising PBR target sphere
        float gazeTargetSpeed = 0.8f;
        bool showStationsAndProps = false; // Optional debug overlay (station rings, grip anchors & warp targets)

        float interactRange = 2.2f;
        float autoSlideRange = 1.25f;
        float clavicleFollowWeight = 0.25f;
        float handNormalOffset = 0.045f;
        float maxTranslationWarp = 1.5f;
        float maxRotationWarpDeg = 120.0f;
    };

    // Layer 2/3 Contact_Lab interaction coordinator (Decisions 1A, 2A, 3A, 4A):
    //   - Parses LevelStatics::ikStations from Contact_Lab.static.usda
    //   - Manages dynamic interactive props (Cup, DoorHandle, Case) with hand attachment
    //   - Runs A-tier-only Root Motion extraction, Motion Warping, Hand Reach/Grasp & local-layer BoneMask slots
    //   - Provides both U-key proximity trigger and UI one-click teleport/trigger
    class IKInteractionSystem final
    {
    public:
        void Reset(ModelAndInstanceData* scene = nullptr);
        void SyncStationsFromScene(ModelAndInstanceData& scene);

        // Pre-animation update: steps active interactions, Root Motion, Motion Warping, local AnimSlots,
        // and auto wall/handrail proximity slides. Runs ONLY on CPU-authoritative A-tier instances.
        // When paused (Edit Mode), skips interaction stepping and syncs editor edits back to prop rest poses.
        void UpdatePreAnimation(float deltaTime,
                                ModelAndInstanceData& scene,
                                CollisionSystem& collision,
                                bool paused = false,
                                const CharacterSystem* characters = nullptr,
                                glm::vec2 playerMoveInput = glm::vec2(0.0f));

        // Post-IK target injection: writes HandL/HandR/Seat targets & consumeRootMotion into IKTargetContext
        // right after IKSystem::PrepareTargets and right before AnimationSystem::Update.
        void ApplyTargetsPreEval(ModelAndInstanceData& scene);

        // Post-animation update: updates attached prop transforms from animated A-tier hand bones.
        void UpdateAttachedProps(ModelAndInstanceData& scene);

        // Appends 3D wireframes for interactive props, grip points, station rings & warp targets.
        void BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const;

        // Dual triggers (Decision 2A)
        bool TeleportToStation(ModelInstance& inst, int stationIndex, CollisionSystem* collision = nullptr);
        bool StartStation(ModelInstance& inst, int stationIndex, bool autoTriggered = false);
        bool TriggerNearestStation(ModelInstance& inst, float maxRange = -1.0f);
        void StopInteraction(ModelInstance& inst);

        // Returns true while an active Root Motion / Motion Warping interaction owns the instance's root.
        bool IsControllingRoot(const ModelInstance& inst) const;
        const ActiveInteractionState* GetInteraction(const ModelInstance& inst) const;

        void ResetProps(ModelAndInstanceData* scene = nullptr);
        // Immediately applies manual UI prop edits (Pos / Door Open / Lever Angle) to scene ModelInstances,
        // even when interactions are disabled or Edit Mode is paused.
        void ApplyManualPropEdits(ModelAndInstanceData& scene);
        const std::vector<StaticIKStation>& Stations() const { return mStations; }
        std::vector<InteractiveProp>& Props() { return mProps; }
        const std::vector<InteractiveProp>& Props() const { return mProps; }
        IKInteractionSettings& Settings() { return mSettings; }
        const IKInteractionSettings& Settings() const { return mSettings; }

    private:
        uint64_t InstanceKey(const ModelInstance& inst) const;
        int FindPropForStation(const std::string& stationType) const;
        void DetachPropsForEntity(EntityId id);
        void StopSlotsForInstance(ModelInstance& inst, float blendOutSec);
        void SyncLocalLayerAlphas(ModelInstance& inst, uint64_t key, bool hasCharacterController);
        void UpdateArticulatedDoorProps();
        void PushPropsToScene(ModelAndInstanceData& scene);
        void RefreshRestPosesFromScene(const ModelAndInstanceData& scene);
        uint64_t ComputeScenePropSignature(const ModelAndInstanceData& scene) const;
        void SetLocalLayerAlpha(ModelInstance& inst, const char* layerName, float alpha);
        int PlayClipOnSlot(ModelInstance& inst,
                           const char* slotName,
                           const std::string& clipSubstr,
                           bool loop,
                           float blendIn,
                           float blendOut,
                           bool consumeRootMotion = false,
                           bool holdLastFrame = false);

        IKInteractionSettings mSettings{};
        std::vector<StaticIKStation> mStations;
        std::vector<InteractiveProp> mProps;
        std::unordered_map<uint64_t, ActiveInteractionState> mActive;
        std::unordered_set<uint64_t> mOwnedUpperBody;
        uint64_t mLastPropSignature = 0;
        float mGazeCruiseTime = 0.0f;
        bool mStationsSynced = false;
    };
} // namespace RAnimation
