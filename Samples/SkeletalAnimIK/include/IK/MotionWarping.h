#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include <glm/glm.hpp>

namespace RAnimation
{
    class AnimClip;
    class Model;

    // Canonical model-space (Y-up, metres) root motion delta extracted between two clip timestamps.
    struct RootMotionDelta
    {
        glm::vec3 modelDeltaT = glm::vec3(0.0f);
        float deltaYawRad = 0.0f;
    };

    // Evaluates a smoothstep [0..1] contact/IK weight window over [windowStart, windowEnd]
    // with symmetric or asymmetric fade-in / fade-out ramps.
    float EvaluateContactWindowWeight(float timeSec,
                                      float windowStartSec,
                                      float windowEndSec,
                                      float fadeInSec = 0.15f,
                                      float fadeOutSec = 0.15f);

    // Evaluates a contact window directly from named markers on `clip` (falls back to defaultFractions if absent).
    float EvaluateClipMarkerWindow(const AnimClip& clip,
                                   float timeSec,
                                   std::string_view startMarker,
                                   std::string_view endMarker,
                                   float fadeInSec = 0.15f,
                                   float fadeOutSec = 0.15f);

    // Extracts gimbal-lock-free canonical +Y yaw delta (radians) from two root-local rotations under `parentRot`.
    float ExtractCanonicalYawDeltaRad(const glm::quat& parentRot, const glm::quat& r0, const glm::quat& r1);

    // Extracts canonical model-space (Y-up, metres) root motion delta on `rootNode` over [prevTimeSec, currTimeSec].
    // Handles wrap-around cleanly when `looped == true && currTimeSec < prevTimeSec`.
    RootMotionDelta ExtractRootMotionDelta(const Model& model,
                                           const AnimClip& clip,
                                           int32_t rootNode,
                                           float prevTimeSec,
                                           float currTimeSec,
                                           bool looped = false);

    // Converts a canonical model-space root delta into world-space displacement using the character's yaw & scale.
    glm::vec3 RootMotionModelToWorld(const glm::vec3& modelDeltaT, float characterYawRad, float characterScale = 1.0f);

    struct MotionWarpTarget
    {
        glm::vec3 worldPosition = glm::vec3(0.0f);
        float worldYawRad = 0.0f;
        float warpStartSec = 0.0f;
        float warpEndSec = 0.5f;
        float maxTranslationWarp = 1.5f;   // metres; safety guard against teleporting from too far
        float maxRotationWarpDeg = 120.0f; // degrees; safety guard against violent spin
        bool warpVertical = false;         // true for Vault/Climb/Ladder; false for ground-level XZ alignment
    };

    struct MotionWarpState
    {
        bool active = false;
        bool rejected = false;   // true if residual exceeded safety limits (no warp applied)
        bool clamped = false;
        MotionWarpTarget target{};
        float startWorldYawRad = 0.0f;
        glm::vec3 totalResidualPos = glm::vec3(0.0f);
        float totalResidualYawRad = 0.0f;
        glm::vec3 appliedPos = glm::vec3(0.0f);
        float appliedYawRad = 0.0f;
    };

    // Layer 3 Motion Warping: smoothly distributes the positional and rotational residual between a clip's
    // authored root trajectory and a world sync anchor across [warpStartSec, warpEndSec].
    class MotionWarpingController
    {
    public:
        // Computes the residual from (startWorldPos, startWorldYawRad) + unwarped clip RM over [0, warpEndSec]
        // to target. Returns false if the residual exceeds safety limits (target is too far).
        bool Begin(const glm::vec3& startWorldPos,
                   float startWorldYawRad,
                   float characterScale,
                   const MotionWarpTarget& target,
                   const glm::vec3& expectedUnwarpedModelDelta = glm::vec3(0.0f),
                   float expectedUnwarpedYawRad = 0.0f);

        // Advances the warp across [prevTimeSec, currTimeSec] and outputs incremental world translation & yaw.
        void Step(float prevTimeSec, float currTimeSec, glm::vec3& outDeltaWorldPos, float& outDeltaYawRad);

        void Reset() { mState = MotionWarpState{}; }
        const MotionWarpState& State() const { return mState; }
        bool IsActive() const { return mState.active; }

    private:
        static float SmoothStep01(float x);
        static float WrapAngleRad(float rad);

        MotionWarpState mState{};
    };
} // namespace RAnimation
