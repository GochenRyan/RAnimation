#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <AnimGraph/Pose.h>

namespace RAnimation
{
    enum class IKSolverType : uint8_t
    {
        TwoBone = 0,
        Aim,
        CCD,
        FABRIK,
        Spline,
        PBIK,
        JacobianDLS,
        Count
    };

    inline const char* IKSolverTypeName(IKSolverType t)
    {
        switch (t)
        {
            case IKSolverType::TwoBone: return "TwoBone";
            case IKSolverType::Aim: return "Aim";
            case IKSolverType::CCD: return "CCD";
            case IKSolverType::FABRIK: return "FABRIK";
            case IKSolverType::Spline: return "Spline";
            case IKSolverType::PBIK: return "PBIK";
            case IKSolverType::JacobianDLS: return "JacobianDLS";
            default: return "TwoBone";
        }
    }

    inline IKSolverType ParseIKSolverType(const std::string& s)
    {
        if (s == "Aim" || s == "LookAt") return IKSolverType::Aim;
        if (s == "CCD") return IKSolverType::CCD;
        if (s == "FABRIK") return IKSolverType::FABRIK;
        if (s == "Spline") return IKSolverType::Spline;
        if (s == "PBIK") return IKSolverType::PBIK;
        if (s == "JacobianDLS" || s == "Jacobian") return IKSolverType::JacobianDLS;
        return IKSolverType::TwoBone;
    }

    enum class IKLimitType : uint8_t
    {
        None = 0,
        Hinge,
        SwingTwist
    };

    enum class TwistDriverMode : uint8_t
    {
        DistalChild = 0, // e.g. lowerarm_twist follows +0.5 * twist(hand relative to lowerarm)
        ProximalSelf     // e.g. upperarm_twist follows -0.5 * twist(upperarm relative to parent)
    };

    struct IKJointLimit
    {
        std::string bone;
        int32_t nodeIndex = -1;
        IKLimitType type = IKLimitType::None;

        // Hinge parameters
        glm::vec3 hingeAxis = glm::vec3(1.0f, 0.0f, 0.0f);
        float minAngleDeg = 0.0f;
        float maxAngleDeg = 145.0f;

        // Asymmetric elliptical Swing-Twist parameters (around twistAxis)
        glm::vec3 twistAxis = glm::vec3(0.0f, 1.0f, 0.0f);
        float swingPosXDeg = 45.0f;
        float swingNegXDeg = 45.0f;
        float swingPosZDeg = 45.0f;
        float swingNegZDeg = 45.0f;
        float twistMinDeg = -45.0f;
        float twistMaxDeg = 45.0f;

        // Multi-bone solver weighting & soft-limit cushion
        float stiffness = 0.25f;
        float softness = 0.15f;
    };

    struct IKTwistDriver
    {
        std::string drivenBone;
        std::string parentBone;
        std::string sourceBone;
        int32_t drivenNode = -1;
        int32_t parentNode = -1;
        int32_t sourceNode = -1;
        TwistDriverMode mode = TwistDriverMode::DistalChild;
        glm::vec3 twistAxis = glm::vec3(0.0f, 1.0f, 0.0f);
        float ratio = 0.5f;
    };

    struct IKChainDesc
    {
        std::string name;
        IKSolverType solver = IKSolverType::TwoBone;
        std::string targetName;
        std::vector<std::string> bones;
        std::vector<int32_t> nodeIndices;
        std::vector<float> boneWeights; // Used by Aim/LookAt & multi-bone chains

        // Two-Bone & general chain parameters
        glm::vec3 defaultPoleLocal = glm::vec3(0.0f, 0.0f, 1.0f);
        float weight = 1.0f;
        float softExtensionStart = 0.96f;
        bool allowStretch = false;
        float maxStretchRatio = 1.02f;

        // Aim / Look-At parameters
        glm::vec3 aimAxis = glm::vec3(0.0f, 0.0f, 1.0f);
        glm::vec3 upAxis = glm::vec3(0.0f, 1.0f, 0.0f);
        float clampAngleDeg = 75.0f;
        float deadZoneDeg = 4.0f;
        float fadeOutAngleDeg = 115.0f;

        // Iterative solver parameters (CCD / FABRIK / PBIK / JacobianDLS)
        int maxIterations = 12;
        float tolerance = 0.002f;
        float dampingLambda = 0.1f;

        // Iter 3: Spline / Jacobian DLS / PBIK dedicated parameters
        float splineTangentScale = 0.35f;
        float splineTwistDistribution = 1.0f;
        bool splinePreserveLength = true;
        float jacobianNullSpaceWeight = 0.15f;
        float jacobianStepScale = 0.7f;
        float pbikPelvisStiffness = 0.35f;
        float pbikComPullWeight = 0.25f;
        bool pbikLockRoot = false;

        bool enabled = true;
    };

    struct IKMetrics
    {
        float footHeightOffset = 0.1037f;
        float handNormalOffset = 0.045f;
        float pelvisRestHeight = 0.9167f;
        glm::vec3 headAimAxis = glm::vec3(0.0f, 0.0325f, 0.9995f);
        glm::vec3 headUpAxis = glm::vec3(0.0f, 0.9995f, -0.0325f);
        glm::vec3 footUpAxis = glm::vec3(0.0f, -0.5107f, -0.8598f);
        glm::vec3 footForwardAxis = glm::vec3(0.0f, 0.8598f, -0.5107f);
    };

    // Runtime dynamic target written by Layer 3 probes / gameplay or UI Manual Target override (Decision 5A).
    struct IKTarget
    {
        bool active = false;
        glm::vec3 position = glm::vec3(0.0f); // World space
        bool hasRotation = false;
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); // World space
        bool hasPole = false;
        glm::vec3 polePosition = glm::vec3(0.0f); // World space
        bool hasGroundNormal = false;
        glm::vec3 groundNormal = glm::vec3(0.0f, 1.0f, 0.0f); // World space
        bool additiveTerrainDelta = false; // When true, Foot IK adds terrainDeltaY to un-IK'd anim foot height (preserves gait arc)
        float terrainDeltaY = 0.0f;        // World-space terrain height delta relative to character root
        float weight = 1.0f;
    };

    struct IKSolverTelemetry
    {
        std::string chainName;
        IKSolverType solver = IKSolverType::TwoBone;
        int iterations = 0;
        float positionErrorMm = 0.0f;
        float angleErrorDeg = 0.0f;
        float solveTimeUs = 0.0f;
        bool hitLimit = false;
        bool ranOnGpu = false;
        bool active = false;
    };

    struct IKRuntimeSettings;

    // Per-instance runtime target blackboard passed into AnimGraphInstance (Decision 5A).
    struct IKTargetContext
    {
        const IKRuntimeSettings* settings = nullptr;
        std::unordered_map<std::string, IKTarget> targets;
        std::unordered_map<std::string, IKTarget> manualOverrides; // UI Sandbox overrides (never dirties .animgraph)
        glm::mat4 instanceWorld = glm::mat4(1.0f);
        glm::mat4 instanceWorldInv = glm::mat4(1.0f);
        float instanceScale = 1.0f;
        float deltaTime = 1.0f / 60.0f;

        // Layer 2 pelvis drop (model space Y offset) computed by Foot IK and applied before leg solves.
        float pelvisOffsetY = 0.0f;
        float pelvisOffsetWeight = 1.0f;
        std::string pelvisDriverChain; // Informational hint; first active foot chain applies pelvisOffsetY
        bool pelvisOffsetApplied = false;
        float appliedPelvisDy = 0.0f;

        // Iter 2: when true (e.g. FullBodyIK_Seat), apply pelvisOffsetY even if Foot IK is disabled or ungrounded.
        bool forcePelvisDrop = false;
        // Iter 2: clavicle follow weight for Hand Reach IK (0..0.45).
        float clavicleFollowWeight = 0.25f;

        // Iter 3: A-tier runtime Full-Body Multi-Effector IK state (Decision 1A: keeps B-tier 100% GPU).
        bool enableFullBodySolver = false;
        bool fullBodySolvedThisFrame = false;
        IKSolverType fullBodySolver = IKSolverType::PBIK;
        bool fullBodyLockRoot = false;
        float fullBodyPelvisStiffness = 0.35f;
        float fullBodyComPullWeight = 0.25f;
        float fullBodyDampingLambda = 0.15f;
        float fullBodyNullSpaceWeight = 0.15f;
        int fullBodyMaxIterations = 12;
        glm::vec3 comDesiredOffsetModel = glm::vec3(0.0f);

        // Per-frame telemetry collected during evaluation.
        std::vector<IKSolverTelemetry> telemetry;

        // Optional pre-IK animation pose snapshot captured before the first IK node (used by UI Solver Benchmark).
        bool capturePreIKPose = false;
        std::vector<Transform> preIKPoseSnapshot;

        const IKTarget* FindTarget(const std::string& name) const
        {
            if (auto it = manualOverrides.find(name); it != manualOverrides.end() && it->second.active)
            {
                return &it->second;
            }
            if (auto it = targets.find(name); it != targets.end() && it->second.active)
            {
                return &it->second;
            }
            return nullptr;
        }
    };

    // Live-tunable global/scene IK settings exposed in UI (all take effect immediately).
    struct IKRuntimeSettings
    {
        bool enabled = true;
        bool enableFootIK = true;
        bool enableLookAt = true;
        bool enableTwist = true;
        bool enableBTierGpuIK = true; // Decision 1A: B-tier runs GPU Compute IK (TwoBone/Aim/Twist)

        // Iter 3: A-tier Full-Body Multi-Effector IK (PBIK / JacobianDLS, Decision 1A)
        bool enableFullBodyIK = false;
        IKSolverType fullBodySolver = IKSolverType::PBIK;
        bool fullBodyLockRoot = false;
        float fullBodyPelvisStiffness = 0.35f;
        float fullBodyComPullWeight = 0.25f;
        float fullBodyDampingLambda = 0.15f;
        float fullBodyNullSpaceWeight = 0.15f;
        int fullBodyMaxIterations = 12;

        // Foot / Ground IK (Layer 2.1 + Layer 3.1/3.2)
        IKSolverType footSolver = IKSolverType::TwoBone;
        float footWeight = 1.0f;
        float footHeightOffset = 0.1037f;
        float maxStepUp = 0.45f;
        float maxStepDown = 0.45f;
        float pelvisOffsetWeight = 1.0f;
        float maxFootPitchDeg = 35.0f;
        float maxFootRollDeg = 20.0f;
        float toeBendWeight = 0.4f;
        float softExtensionStart = 0.96f;
        float footHalfLifeSec = 0.06f;
        float pelvisHalfLifeSec = 0.08f;
        float footProbeRayUp = 0.55f;
        float footProbeRayDown = 0.70f;
        int bTierProbeInterval = 3; // Decision 4A: B-tier probes every 2..4 frames

        // Look-At / Gaze (Layer 2.3)
        float lookAtWeight = 1.0f;
        float deadZoneDeg = 4.0f;
        float maxHeadAngleDeg = 65.0f;
        float fadeOutAngleDeg = 115.0f;
        float headHalfLifeSec = 0.10f;
        bool gazeUseOrbitTarget = true;
        bool gazeFollowCamera = false;
        glm::vec3 gazeManualTarget = glm::vec3(-3.0f, 1.55f, 10.5f);
        float gazeOrbitSpeed = 0.7f;

        // Debug visualization toggles
        bool showTargets = true;
        bool showProbes = false;
        bool showLimits = false;
        bool showPoles = false;
    };

    // ---- GPU IK Compute Pass command layout (16-byte aligned, mirrored in gpu_ik.cs.hlsl) ----------------
    // Supports Decision 1A/3A/6A: B-tier executes TwoBone (legs) + Aim (LookAt) + Twist on GPU without CPU pose.
    constexpr uint32_t kGpuIkMaxTwoBone = 2;
    constexpr uint32_t kGpuIkMaxAimNodes = 4;
    constexpr uint32_t kGpuIkMaxTwist = 8;

    struct GpuIKTwoBoneCmd
    {
        uint32_t rootNode = 0;
        uint32_t midNode = 0;
        uint32_t endNode = 0;
        uint32_t flags = 0; // bit0: active, bit1: alignGroundNormal, bit2: additiveTerrainDelta, bit3: poleIsPosition

        glm::vec4 targetModelAndWeight = glm::vec4(0.0f);   // xyz = target pos (or (0,dy,0) when bit2), w = weight [0..1]
        glm::vec4 poleModelAndSoftExt = glm::vec4(0.0f, 0.0f, 1.0f, 0.96f); // xyz = pole dir (or polePos when bit3), w = softExtensionStart
        glm::vec4 groundNormalModelAndMaxTilt = glm::vec4(0.0f, 1.0f, 0.0f, 0.61f); // xyz = normal in model space, w = maxTiltRad
        glm::vec4 footUpLocalAndFootHeight = glm::vec4(0.0f, -0.5107f, -0.8598f, 0.1037f); // xyz = footUpLocal, w = footHeightOffset
    };
    static_assert(sizeof(GpuIKTwoBoneCmd) == 80, "GpuIKTwoBoneCmd must match HLSL layout");

    struct GpuIKAimCmd
    {
        uint32_t nodeCount = 0; // 0 = inactive, 1..4 active chain nodes
        float fadeOutRad = 2.0071286f; // ~115 deg: smooth fade-out to 0 behind character
        uint32_t _pad1 = 0;
        uint32_t _pad2 = 0;

        glm::uvec4 nodes = glm::uvec4(0);
        glm::vec4 weights = glm::vec4(0.0f);
        glm::vec4 targetModelAndWeight = glm::vec4(0.0f);  // xyz = target in model space, w = overall weight
        glm::vec4 aimAxisAndClampRad = glm::vec4(0.0f, 0.0f, 1.0f, 1.3f);
        glm::vec4 upAxisAndDeadZoneRad = glm::vec4(0.0f, 1.0f, 0.0f, 0.07f);
    };
    static_assert(sizeof(GpuIKAimCmd) == 96, "GpuIKAimCmd must match HLSL layout");

    struct GpuIKTwistCmd
    {
        uint32_t drivenNode = 0;
        uint32_t sourceNode = 0;
        uint32_t active = 0;
        float ratio = 0.0f;

        glm::vec4 twistAxisAndAlpha = glm::vec4(0.0f, 1.0f, 0.0f, 1.0f); // xyz = axis, w = blend alpha [0..1]
        glm::vec4 restSourceRot = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f); // xyzw
        glm::vec4 restDrivenRot = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f); // xyzw
    };
    static_assert(sizeof(GpuIKTwistCmd) == 64, "GpuIKTwistCmd must match HLSL layout");

    struct GpuIKInstanceWork
    {
        uint32_t outputBase = 0;      // offset into g_localTrs (work.outputBase)
        uint32_t nodeCount = 0;       // nodes per instance
        uint32_t nodeParentOffset = 0;// offset into g_parentMatrixIndices
        uint32_t pelvisNode = 0;      // pelvis node index (0 = skip pelvis offset)

        glm::vec4 pelvisOffsetModelAndFlags = glm::vec4(0.0f); // xyz = model-space pelvis offset, w = hasPelvisOffset (>0.5)
        GpuIKTwoBoneCmd twoBone[kGpuIkMaxTwoBone]{};
        GpuIKAimCmd aim{};
        GpuIKTwistCmd twist[kGpuIkMaxTwist]{};
    };
    static_assert(sizeof(GpuIKInstanceWork) == 32 + 80 * 2 + 96 + 64 * 8, "GpuIKInstanceWork must match HLSL layout");
} // namespace RAnimation
