#pragma once

#include <string>
#include <string_view>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <IK/HandReach.h>
#include <IK/IKMath.h>
#include <IK/Interactions/InteractionTypes.h>
#include <IK/MotionWarping.h>
#include <Model/ClipSampling.h>
#include <Tools/DebugLines.h>

namespace RAnimation
{
    class AnimClip;
    class CharacterSystem;
    class CollisionSystem;
    class Model;
    class ModelInstance;

    // Shared pure math, hand-basis calibration, AnimSlot & capsule helpers used across all station handlers.
    namespace InteractionCommon
    {
        float SmoothStep01(float x);

        // Canonical engine forward is -Z = (-sin(yaw), 0, -cos(yaw)).
        float YawFromForward(const glm::vec3& fwdXZ);
        glm::vec3 ForwardFromYaw(float yawRad);
        glm::vec3 RightFromYaw(float yawRad);
        float ComputeApproachYawRad(const glm::vec3& from, const glm::vec3& to);
        void TurnYawToward(ModelInstance& inst, float targetYawRad, float maxDegPerSec, float dt);
        void MoveCapsuleXZ(ModelInstance& inst, const glm::vec3& deltaXZ, float scale, CollisionSystem* collision, bool hasTerrain);

        // Unified calibrated UAL_Mannequin hand orientation builder:
        //   hand_r: local -X = palm outward normal, local +Y = finger tips, local +Z = thumb inward
        //   hand_l: local +X = palm outward normal, local +Y = finger tips, local +Z = thumb inward
        glm::quat BuildCalibratedHandRotWorld(bool isRightHand,
                                              const glm::vec3& palmOutWorld,
                                              const glm::vec3& fingersDirWorld);

        int FindClipBySubstring(const Model& model, const std::string& substr);

        // AnimGraph slot & local BoneMask layer helpers
        void SetLocalLayerAlpha(ModelInstance& inst, const char* layerName, float alpha);
        int PlayClipOnSlot(ModelInstance& inst,
                           const char* slotName,
                           const std::string& clipSubstr,
                           bool loop,
                           float blendIn,
                           float blendOut,
                           bool consumeRootMotion = false,
                           bool holdLastFrame = false,
                           float playRate = 1.0f);
        void StopSlotsForInstance(ModelInstance& inst, float blendOutSec);
        void ScrubHandFingersClosure(ModelInstance& inst, const char* slotName, int gripClipIdx, float closure01);
        void ScrubRightHandFingersClosure(ModelInstance& inst, int gripClipIdx, float closure01);

        // Shared Armed/Aiming & player possession query
        bool IsPossessedPlayer(const ModelInstance& inst, const CharacterSystem* characters);
        void QueryArmedAimState(const ModelInstance& inst,
                                const CharacterSystem* characters,
                                bool& outIsArmed,
                                bool& outIsAiming,
                                float& outSpeed);

        // Shared debug wireframe primitives
        void DrawCross3(DebugLineList& out, const glm::vec3& p, float r, const glm::vec3& col);
        void DrawRingXZ(DebugLineList& out, const glm::vec3& center, float radius, const glm::vec3& col, int segs = 20);
        void DrawWireBox(DebugLineList& out, const glm::vec3& c, const glm::quat& q, const glm::vec3& h, const glm::vec3& col);
    } // namespace InteractionCommon
} // namespace RAnimation
