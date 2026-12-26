#pragma once

#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <AnimGraph/Pose.h>
#include <IK/IKTypes.h>

namespace RAnimation
{
    class Model;
    class IKRigAsset;

    // ---- Layer 0: Math, Space Conversion, Joint Limits, Temporal Filters & Procedural Twist --------------

    // Computes model-space global matrices (node 0..N-1) from local Pose without instance world transform.
    void ComputeModelSpaceGlobals(const std::vector<int32_t>& parentIndices,
                                  const std::vector<Transform>& bindPose,
                                  const Pose& pose,
                                  std::vector<glm::mat4>& outGlobals);

    // Recomputes model-space global matrices along a single chain from root to end after modifying local TRS.
    void RecomputeSubtreeGlobals(const std::vector<int32_t>& parentIndices,
                                 const std::vector<Transform>& bindPose,
                                 const Pose& pose,
                                 std::vector<glm::mat4>& inoutGlobals);

    // Exact Swing-Twist decomposition: q = qSwing * qTwist, where qTwist rotates around unitAxis.
    void DecomposeSwingTwist(const glm::quat& q,
                             const glm::vec3& unitAxis,
                             glm::quat& outSwing,
                             glm::quat& outTwist,
                             float& outTwistAngleRad);

    // Clamps localRot relative to restRot using either Hinge or asymmetric 4-quadrant elliptical SwingTwist.
    glm::quat ClampJointRotation(const glm::quat& restRot,
                                 const glm::quat& localRot,
                                 const IKJointLimit& limit,
                                 bool* outHitLimit = nullptr);

    // Shortest-arc rotation taking unit vector `from` to `to` (handles anti-parallel safely).
    glm::quat RotationBetweenVectors(const glm::vec3& from, const glm::vec3& to);

    // Elliptical split Pitch/Roll foot-slope tilt clamp around lateral (r = f x u) and forward (f) axes.
    glm::quat ComputeClampedFootTilt(const glm::vec3& curFootUp,
                                     const glm::vec3& curFootFwd,
                                     const glm::vec3& targetNormal,
                                     float maxPitchRad,
                                     float maxRollRad,
                                     bool& outHitLimit);

    // Exponential half-life temporal smoothers (Layer 0.3).
    float DampFloat(float current, float target, float halfLifeSec, float dt, float maxSpeed = 0.0f);
    glm::vec3 DampVec3(const glm::vec3& current, const glm::vec3& target, float halfLifeSec, float dt, float maxSpeed = 0.0f);
    glm::quat DampQuat(const glm::quat& current, const glm::quat& target, float halfLifeSec, float dt);

    // Applies all procedural Twist drivers (distal +ratio and proximal -ratio) to Pose in place.
    void ApplyProceduralTwist(const Model& model, const IKRigAsset& rig, Pose& pose, float weight = 1.0f);

    // Runtime left/right pose mirroring across canonical YZ symmetry plane (X -> -X), invariant to bone bind rolls (Decision 2A).
    void ApplyPoseMirrorX(const Model& model, Pose& inoutPose, float alpha);

    // Resolves a BoneYawAligned or BoneLocal IKTarget into World space using the current pre-IK pose (Decision 3B).
    IKTarget ResolveIKTargetToWorld(const Model& model,
                                    const IKRigAsset& rig,
                                    const Pose& pose,
                                    const IKTargetContext& ctx,
                                    const IKTarget& target);

    // Smoothly opens all finger descendants of hand_l/hand_r toward flat bind-pose palm (+ thumb flattening)
    // so both left and right hands rest flush on flat walls during Wall Brace & Shimmy (zero new anim assets).
    void ApplyOpenPalmFingers(const Model& model,
                              const IKRigAsset& rig,
                              bool isRightHand,
                              float alpha,
                              Pose& inoutPose);

    // Evaluates a GpuIKInstanceWork record identically on the CPU (used by RendererVerify --verify, Decision 6A).
    void EvaluateGpuIKWorkCpuMirror(const std::vector<int32_t>& parentIndices,
                                    const std::vector<Transform>& bindPose,
                                    const GpuIKInstanceWork& work,
                                    Transform* inoutLocalPose);
} // namespace RAnimation
