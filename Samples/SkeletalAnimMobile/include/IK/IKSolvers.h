#pragma once

#include <vector>

#include <AnimGraph/Pose.h>
#include <IK/IKTypes.h>

namespace RAnimation
{
    class Model;
    class IKRigAsset;

    // ---- Layer 1: Core IK Solvers ------------------------------------------------------------------------

    // Analytical Two-Bone IK (exact law of cosines + softExtensionStart + Pole Vector + optional split Pitch/Roll ground align).
    IKSolverTelemetry SolveTwoBoneIK(const Model& model,
                                     const IKRigAsset& rig,
                                     const IKChainDesc& chain,
                                     const IKTarget& target,
                                     const glm::mat4& instanceWorldInv,
                                     Pose& inoutPose,
                                     bool alignGroundNormal = false,
                                     float maxFootPitchRad = 0.61f,
                                     float maxFootRollRad = -1.0f);

    // Multi-bone weighted Aim / Look-At IK (deadZone, fadeOut, clampAngle, upAxis stabilization, per-bone limits).
    IKSolverTelemetry SolveAimIK(const Model& model,
                                 const IKRigAsset& rig,
                                 const IKChainDesc& chain,
                                 const IKTarget& target,
                                 const glm::mat4& instanceWorldInv,
                                 Pose& inoutPose);

    // Cyclic Coordinate Descent (CCD) iterative solver with per-joint limits and damping.
    IKSolverTelemetry SolveCCDIK(const Model& model,
                                 const IKRigAsset& rig,
                                 const IKChainDesc& chain,
                                 const IKTarget& target,
                                 const glm::mat4& instanceWorldInv,
                                 Pose& inoutPose);

    // Forward And Backward Reaching Inverse Kinematics (FABRIK) solver with joint limit projection.
    IKSolverTelemetry SolveFABRIK(const Model& model,
                                  const IKRigAsset& rig,
                                  const IKChainDesc& chain,
                                  const IKTarget& target,
                                  const glm::mat4& instanceWorldInv,
                                  Pose& inoutPose);

    // Cubic Hermite Spline IK solver with arc-length resampling, twist distribution & joint limits (Iter 3).
    IKSolverTelemetry SolveSplineIK(const Model& model,
                                    const IKRigAsset& rig,
                                    const IKChainDesc& chain,
                                    const IKTarget& target,
                                    const glm::mat4& instanceWorldInv,
                                    Pose& inoutPose);

    // Single-chain Position-Based IK (mass/stiffness-weighted PBD distance & pole projection, Iter 3).
    IKSolverTelemetry SolvePBIK(const Model& model,
                                const IKRigAsset& rig,
                                const IKChainDesc& chain,
                                const IKTarget& target,
                                const glm::mat4& instanceWorldInv,
                                Pose& inoutPose);

    // Single-chain Damped Least Squares Jacobian IK with exact null-space posture prior (Iter 3).
    IKSolverTelemetry SolveJacobianDLS(const Model& model,
                                       const IKRigAsset& rig,
                                       const IKChainDesc& chain,
                                       const IKTarget& target,
                                       const glm::mat4& instanceWorldInv,
                                       Pose& inoutPose);

    // Multi-effector Full-Body IK (PBIK consensus or coupled Cholesky Jacobian DLS across pelvis/spine/4 limbs, Iter 3).
    IKSolverTelemetry SolveFullBodyIK(const Model& model,
                                      const IKRigAsset& rig,
                                      const IKTargetContext& ctx,
                                      Pose& inoutPose,
                                      IKSolverType solverOverride = IKSolverType::Count,
                                      float alpha = 1.0f);

    // Dispatches any chain to its currently selected solver (supports hot-swapping across all 7 solvers in UI).
    IKSolverTelemetry SolveChainIK(const Model& model,
                                   const IKRigAsset& rig,
                                   const IKChainDesc& chain,
                                   const IKTarget& target,
                                   const glm::mat4& instanceWorldInv,
                                   Pose& inoutPose,
                                   bool alignGroundNormal = false,
                                   float maxFootPitchRad = 0.61f,
                                   float maxFootRollRad = -1.0f);
} // namespace RAnimation
