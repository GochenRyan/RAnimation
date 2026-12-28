#pragma once

#include <array>
#include <cstdint>

namespace RAnimation
{
    enum class CollisionLevel : uint8_t
    {
        None = 0,
        RootCapsule,
        PerBone
    };

    inline const char* CollisionLevelName(CollisionLevel level)
    {
        switch (level)
        {
        case CollisionLevel::None:
            return "None";
        case CollisionLevel::RootCapsule:
            return "RootCapsule";
        case CollisionLevel::PerBone:
            return "PerBone";
        default:
            return "?";
        }
    }

    enum class CollisionMode : uint8_t
    {
        Auto = 0,
        ForcePerBone,
        ForceRootCapsule,
        ForceNone
    };

    inline const char* CollisionModeName(CollisionMode mode)
    {
        switch (mode)
        {
        case CollisionMode::Auto:
            return "Auto (Follow Tier)";
        case CollisionMode::ForcePerBone:
            return "Force All PerBone";
        case CollisionMode::ForceRootCapsule:
            return "Force All RootCapsule";
        case CollisionMode::ForceNone:
            return "Force None";
        default:
            return "?";
        }
    }

    // Reserved for upcoming IK landing (CPU full IK for A, GPU analytic IK for B).
    enum class IkLevel : uint8_t
    {
        None = 0,
        GpuAnalytic,
        CpuFull
    };

    inline const char* IkLevelName(IkLevel level)
    {
        switch (level)
        {
        case IkLevel::None:
            return "None";
        case IkLevel::GpuAnalytic:
            return "GpuAnalytic";
        case IkLevel::CpuFull:
            return "CpuFull";
        default:
            return "?";
        }
    }

    enum class TierScheduleMode : uint8_t
    {
        Auto = 0,
        ForceA,
        ForceB,
        ForceC
    };

    inline const char* TierScheduleModeName(TierScheduleMode mode)
    {
        switch (mode)
        {
        case TierScheduleMode::Auto:
            return "Auto (Budgeted)";
        case TierScheduleMode::ForceA:
            return "Force A (CPU Auth)";
        case TierScheduleMode::ForceB:
            return "Force B (GPU PerNpc)";
        case TierScheduleMode::ForceC:
            return "Force C (GPU Tracks)";
        default:
            return "?";
        }
    }

    enum class TierOverride : uint8_t
    {
        Auto = 0,
        PinA,
        PinB,
        PinC
    };

    inline const char* TierOverrideName(TierOverride ov)
    {
        switch (ov)
        {
        case TierOverride::Auto:
            return "Auto";
        case TierOverride::PinA:
            return "Pin A";
        case TierOverride::PinB:
            return "Pin B";
        case TierOverride::PinC:
            return "Pin C";
        default:
            return "?";
        }
    }

    enum class CollisionOverride : uint8_t
    {
        Auto = 0,
        None,
        RootCapsule,
        PerBone
    };

    inline const char* CollisionOverrideName(CollisionOverride ov)
    {
        switch (ov)
        {
        case CollisionOverride::Auto:
            return "Auto";
        case CollisionOverride::None:
            return "None";
        case CollisionOverride::RootCapsule:
            return "RootCapsule";
        case CollisionOverride::PerBone:
            return "PerBone";
        default:
            return "?";
        }
    }

    enum class TierReason : uint8_t
    {
        None = 0,
        ManualPin,
        GlobalForce,
        Possessed,
        Followed,
        Distance,
        ScreenRatio,
        OffScreen,
        BudgetCap,
        AgentFloor,
        MinCrowdThreshold,
        NoTrsTexFallback,
        CollisionPromote,
        Count
    };

    inline constexpr size_t kTierReasonCount = static_cast<size_t>(TierReason::Count);

    inline const char* TierReasonName(TierReason reason)
    {
        switch (reason)
        {
        case TierReason::None:
            return "-";
        case TierReason::ManualPin:
            return "Manual Pin";
        case TierReason::GlobalForce:
            return "Global Force";
        case TierReason::Possessed:
            return "Possessed";
        case TierReason::Followed:
            return "Followed";
        case TierReason::Distance:
            return "Distance";
        case TierReason::ScreenRatio:
            return "Screen Ratio";
        case TierReason::OffScreen:
            return "Off-Screen";
        case TierReason::BudgetCap:
            return "Budget Cap";
        case TierReason::AgentFloor:
            return "Agent Floor";
        case TierReason::MinCrowdThreshold:
            return "C Min Count";
        case TierReason::NoTrsTexFallback:
            return "No .trstex";
        case TierReason::CollisionPromote:
            return "PerBone Collision";
        default:
            return "?";
        }
    }

    struct TierSchedulerSettings
    {
        TierScheduleMode mode = TierScheduleMode::Auto;
        int aTierCap = 8;
        int bTierCap = 64;
        float aPromoteDist = 15.0f;
        float aDemoteDist = 18.0f;
        float bPromoteDist = 35.0f;
        float bDemoteDist = 42.0f;
        float cMaxScreenRatio = 0.05f;
        bool demoteOffScreen = true;
        int cMinCount = 8;
        bool freezeScheduling = false; // lock current A/B/C assignments for up-close Free camera inspection
        bool showTierVisuals = false;
        bool showTierDistanceRings = false;
    };

    struct TierSchedulerStats
    {
        int tierACount = 0;
        int tierBCount = 0;
        int tierCCount = 0;
        int switchesThisFrame = 0;
        int switchesLastSec = 0;
        uint64_t illegalCpuPoseCalls = 0;
        uint32_t activeTracks = 0;
        uint32_t totalPossibleTracks = 0;
        std::array<int, kTierReasonCount> reasonCounts{};
    };
} // namespace RAnimation
