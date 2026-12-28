#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <AnimGraph/Pose.h>
#include <IK/IKTypes.h>

namespace RAnimation
{
    class Model;
    class IKRigAsset;

    // Layer 2 Hand Reach / Grasp helper parameters.
    struct HandReachParams
    {
        float clavicleFollowWeight = 0.25f; // fraction of reach rotation shared into clavicle (0..0.45)
        float handNormalOffset = 0.045f;    // wrist-to-palm thickness offset along surface normal (metres)
        float maxClavicleAngleDeg = 22.0f;  // safety clamp on procedural clavicle follow
    };

    // Gently rotates the shoulder clavicle (`clavicle_l` or `clavicle_r`) toward a hand target before
    // running the arm IK chain, improving upper-body naturalness and reach envelope while respecting
    // the clavicle's calibrated Swing-Twist joint limit.
    void ApplyClavicleFollow(const Model& model,
                             const IKRigAsset& rig,
                             bool isRightArm,
                             const IKTarget& target,
                             const glm::mat4& instanceWorldInv,
                             float followWeight,
                             float maxAngleDeg,
                             Pose& inoutPose);

    // Builds an IKTarget for surface contact (e.g. WallTouch, Shimmy, Handrail_Slide) by offsetting the
    // contact point outward along `surfaceNormal` by `handNormalOffset` so the palm rests flush on the surface.
    // When `alignPalmRotation` is true, aligns hand_r (+X back / -X palm) or hand_l (-X back / +X palm) flush
    // against `surfaceNormalWorld` with fingers along the tangent projection of `referenceUpWorld`, and shifts
    // wrist back along -fingersDir by `palmCenterAlongFingers` so the palm center lands on `hitPointWorld`.
    IKTarget BuildSurfaceHandTarget(const glm::vec3& hitPointWorld,
                                    const glm::vec3& surfaceNormalWorld,
                                    const glm::vec3& referenceUpWorld,
                                    float handNormalOffset,
                                    float weight,
                                    const glm::vec3& poleWorld,
                                    bool hasPole = false,
                                    bool alignPalmRotation = false,
                                    bool isRightHand = true,
                                    float palmCenterAlongFingers = 0.0f);

    // Builds an IKTarget for prop grasp (e.g. Cup, DoorHandle, Case left/right handle).
    IKTarget BuildPropGraspTarget(const glm::vec3& gripPointWorld,
                                  const glm::quat& gripRotWorld,
                                  bool alignRotation,
                                  float weight,
                                  const glm::vec3& poleWorld,
                                  bool hasPole = false);
} // namespace RAnimation
