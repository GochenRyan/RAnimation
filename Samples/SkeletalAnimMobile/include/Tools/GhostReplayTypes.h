#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <Agent/AgentIntent.h>
#include <Agent/CharacterSignals.h>
#include <Model/EntityId.h>

namespace RAnimation
{
    class Model;

    enum class GhostStyle : uint8_t
    {
        Rim = 0,
        Wireframe = 1,
        RimAndWireframe = 2,
    };

    enum class GhostDisplayMode : uint8_t
    {
        Off = 0,
        LiveTrail = 1,
        RangeSpread = 2,
        ABCompare = 3,
    };

    enum class GhostSampleMode : uint8_t
    {
        ByFrames = 0,
        BySeconds = 1,
        ByDistance = 2,
    };

    enum class ReplayMode : uint8_t
    {
        Idle = 0,
        Recording = 1,
        Replaying = 2,
        Frozen = 3,
    };

    enum class ReplayCommandKind : uint8_t
    {
        Jump = 0,
        Action = 1,
        CancelAction = 2,
        Die = 3,
        ToggleWeapon = 4,
        Interact = 5,
        StationInteract = 6,
    };

    struct GhostDrawItem
    {
        const Model* model = nullptr;
        std::vector<glm::mat4> skinMatrices;
        glm::vec4 color = glm::vec4(0.2f, 0.8f, 1.0f, 0.45f);
        float rimPower = 2.2f;
        float fillAlpha = 0.14f;
        bool isBaseline = false;
    };

    struct GhostRenderList
    {
        static constexpr uint32_t kMaxGhosts = 32;
        static constexpr uint32_t kMaxBonesPerGhost = 128;

        GhostStyle style = GhostStyle::Rim;
        std::vector<GhostDrawItem> items;

        void Clear() { items.clear(); }
        bool Empty() const { return items.empty(); }
    };

    struct ReplayCommandEvent
    {
        int frame = 0;
        ReplayCommandKind type = ReplayCommandKind::Jump;
        std::string montage;
    };

    struct ReplayInputFrame
    {
        CharacterInput input{};
        glm::vec2 rawMove = glm::vec2(0.0f);

        bool NearlyEquals(const ReplayInputFrame& o, float eps = 1e-4f) const
        {
            auto eq = [eps](float a, float b) { return std::abs(a - b) <= eps; };
            return eq(input.moveX, o.input.moveX) &&
                   eq(input.moveY, o.input.moveY) &&
                   eq(input.turn, o.input.turn) &&
                   input.run == o.input.run &&
                   input.sprint == o.input.sprint &&
                   input.crouch == o.input.crouch &&
                   input.aim == o.input.aim &&
                   eq(input.aimPitch, o.input.aimPitch) &&
                   input.hasTargetYaw == o.input.hasTargetYaw &&
                   (!input.hasTargetYaw || (eq(input.targetYawDeg, o.input.targetYawDeg) &&
                                            eq(input.targetYawRateDeg, o.input.targetYawRateDeg))) &&
                   eq(rawMove.x, o.rawMove.x) &&
                   eq(rawMove.y, o.rawMove.y);
        }
    };

    struct ReplayCameraPreset
    {
        std::string name = "overview";
        glm::vec3 position = glm::vec3(0.0f, 1.8f, 4.0f);
        float yawDeg = 0.0f;
        float pitchDeg = -10.0f;
        float fov = 55.0f;
        int frame = -1; // -1 = end of replay (full range ghost capture)
    };

    struct ReplayStartState
    {
        bool hasStartState = false;
        glm::vec3 position = glm::vec3(0.0f);
        float yawDeg = 0.0f;
        bool grounded = true;
        float speed = 0.0f;
        float verticalVelocity = 0.0f;
        bool crouch = false;
        bool weaponArmed = false;
        float gazeOrbitPhaseSec = 0.0f;
    };

    struct ReplayAssertions
    {
        float maxPosJumpCm = -1.0f;    // <= 0 disables assertion
        float maxRotJumpDeg = -1.0f;   // <= 0 disables assertion
        float maxAbPosDiffCm = -1.0f;  // <= 0 disables assertion
        float maxAbRotDiffDeg = -1.0f; // <= 0 disables assertion
    };

    struct ReplayClip
    {
        int version = 1;
        std::string name = "unnamed_replay";
        std::string scenePath;
        EntityId entityId = 1;
        float fixedDt = 1.0f / 60.0f;
        int totalFrames = 0;
        ReplayStartState startState{};
        std::vector<ReplayInputFrame> frames;
        std::vector<ReplayCommandEvent> commands;
        std::vector<ReplayCameraPreset> cameras;
        ReplayAssertions assertions{};
    };

    struct PoseFrameSnapshot
    {
        int frameIndex = 0;
        float timeSec = 0.0f;
        glm::vec3 rootPosition = glm::vec3(0.0f);
        float rootYawDeg = 0.0f;
        std::string stateName;
        std::vector<glm::mat4> skinMatrices;
        std::vector<glm::vec3> boneWorldPos;
        std::vector<glm::quat> boneWorldRot;
    };

    struct PoseTrack
    {
        float fixedDt = 1.0f / 60.0f;
        std::vector<std::string> boneNames;
        std::vector<PoseFrameSnapshot> frames;

        void Clear()
        {
            boneNames.clear();
            frames.clear();
        }
        bool Empty() const { return frames.empty(); }
        int FrameCount() const { return static_cast<int>(frames.size()); }
    };

    struct ReplayAnalysisReport
    {
        std::string replayName;
        int framesSimulated = 0;
        float fixedDt = 1.0f / 60.0f;
        int boneCount = 0;

        float maxBonePosJumpCm = 0.0f;
        std::string maxBonePosJumpBone;
        int maxBonePosJumpFrame = -1;

        float maxBoneRotJumpDeg = 0.0f;
        std::string maxBoneRotJumpBone;
        int maxBoneRotJumpFrame = -1;

        float maxRootPosJumpCm = 0.0f;
        float rootTravelMeters = 0.0f;

        bool abEnabled = false;
        int abComparedFrames = 0;
        float abMaxPosDiffCm = 0.0f;
        std::string abMaxPosDiffBone;
        int abMaxPosDiffFrame = -1;
        float abMeanPosDiffCm = 0.0f;
        float abMaxRotDiffDeg = 0.0f;
        std::string abMaxRotDiffBone;
        int abMaxRotDiffFrame = -1;

        std::vector<std::pair<int, std::string>> stateTransitions;
        bool assertionsPassed = true;
        std::vector<std::string> failedAssertions;
    };

    struct GhostVisualSettings
    {
        GhostDisplayMode displayMode = GhostDisplayMode::Off;
        GhostStyle style = GhostStyle::Rim;
        GhostSampleMode sampleMode = GhostSampleMode::ByFrames;
        int ghostCount = 10;
        int frameStep = 8;
        float secondStep = 0.14f;
        float distanceStep = 0.28f;
        float opacity = 0.78f;
        float rimPower = 1.65f;
        float fillAlpha = 0.28f;
        bool showBoneTrails = true;
        bool instantReplayEnabled = true;
        int instantReplayMaxFrames = 600; // 10 s at 60 fps
        float fixedDt = 1.0f / 60.0f;
    };
} // namespace RAnimation
