#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <variant>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <IK/MotionWarping.h>
#include <Model/EntityId.h>

namespace RAnimation
{
    enum class StationKind : uint8_t
    {
        None = 0,
        Cup = 1,
        Wall = 2,
        DoorHandle = 3,
        TwoHandCase = 4,
        Handrail = 5,
        Ladder = 6,
        Vault = 7,
        Seat = 8,
        RockFace = 9,
        Count = 10,
    };

    inline StationKind ParseStationKind(std::string_view stationType)
    {
        if (stationType == "HandIK_Cup") return StationKind::Cup;
        if (stationType == "HandIK_Wall") return StationKind::Wall;
        if (stationType == "HandIK_DoorHandle") return StationKind::DoorHandle;
        if (stationType == "TwoHandIK_Case") return StationKind::TwoHandCase;
        if (stationType == "HandIK_Handrail") return StationKind::Handrail;
        if (stationType == "ClimbIK_Ladder") return StationKind::Ladder;
        if (stationType == "HandIK_Vault") return StationKind::Vault;
        if (stationType == "FullBodyIK_Seat") return StationKind::Seat;
        if (stationType == "ClimbIK_RockFace") return StationKind::RockFace;
        return StationKind::None;
    }

    inline bool IsInteractiveStationKind(StationKind kind)
    {
        return kind != StationKind::None && static_cast<size_t>(kind) < static_cast<size_t>(StationKind::Count);
    }

    enum class InteractivePropKind : uint8_t
    {
        Cup = 0,
        DoorHandle = 1,
        Case = 2,
        DoorLeaf = 3,
        GazeTarget = 4,
    };

    enum class GraspArchetype : uint8_t
    {
        HandleGrip = 0,   // Side handle mug / kettle (fingers wrap handle loop, approach along handle outward axis)
        CylinderWrap = 1, // Handleless tumbler / glass / bottle / can (palm wraps side wall, auto-sized from bounds)
        TopPinch = 2,     // Low bowl / teacup / small tabletop object (palm-down top-down pinch, auto-sized from bounds)
    };

    enum class CaseGraspArchetype : uint8_t
    {
        SideHandlesOverhand = 0,  // Plan A: waist/hip-height vertical overhand neutral hook around side handles (CarryCase)
        SideHandlesUnderhand = 1, // Plan B: navel-height supinated underhand cradle under side handles (AmmoCrate)
        BottomEdgeCradle = 2,     // Handleless crate/box: auto-derived bottom side corners (WoodenCrate)
        TopHandleSingle = 3,      // Single right-hand side carry by centered top handle (ToolBox)
        SideClamp = 4,            // Light narrow box (< 0.35 m): flat inward palms on mid-sides
    };

    // Dynamic interactive prop bound to a real scene ModelInstance (Cup, DoorLeaf, DoorLever, CarryCase/AmmoCrate/WoodenCrate/ToolBox).
    struct InteractiveProp
    {
        std::string name;
        std::string stationType;
        InteractivePropKind kind = InteractivePropKind::Cup;
        GraspArchetype graspArchetype = GraspArchetype::HandleGrip;
        CaseGraspArchetype caseArchetype = CaseGraspArchetype::SideHandlesOverhand;
        glm::vec3 autoBoundsHalfExtents = glm::vec3(0.25f, 0.19f, 0.18f);
        float autoBoundsRadius = 0.04f;
        float autoBoundsHeight = 0.10f;
        float localBottomOffsetY = 0.0f;
        float targetFingerClosure = 1.0f;
        EntityId propEntityId = kInvalidEntityId;
        EntityId parentPropEntityId = kInvalidEntityId;
        int pairedDoorLeafIndex = -1;

        glm::vec3 restPosition = glm::vec3(0.0f);
        glm::quat restRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::quat restLocalRelRot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 position = glm::vec3(0.0f);
        glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 halfExtents = glm::vec3(0.05f);
        glm::vec3 gripOffsetLocalR = glm::vec3(0.0f);
        glm::vec3 gripOffsetLocalL = glm::vec3(0.0f);
        glm::vec3 handGripOffsetLocalR = glm::vec3(0.0f);
        glm::vec3 handGripOffsetLocalL = glm::vec3(0.0f);
        glm::quat gripRotationLocalR = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::quat gripRotationLocalL = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        bool hasHandGripPoseR = false;
        bool hasHandGripPoseL = false;
        glm::vec3 parentLocalOffset = glm::vec3(0.0f);
        bool twoHanded = false;
        bool attachable = true;

        // Runtime attachment, release settling & door/lever articulation state
        bool attached = false;
        EntityId attachedEntity = kInvalidEntityId;
        EntityId occupiedEntity = kInvalidEntityId;
        bool settling = false;
        glm::vec3 settleFromPos = glm::vec3(0.0f);
        glm::quat settleFromRot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 settleToPos = glm::vec3(0.0f);
        glm::quat settleToRot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        float settleElapsedSec = 0.0f;
        float settleDurationSec = 0.22f;
        float leverAngleDeg = 0.0f;
        float doorOpenAngleDeg = 0.0f;
        float doorTargetAngleDeg = 0.0f;
        float doorAngularVelDeg = 0.0f;
        bool doorIsOpen = false;
        bool doorHandDriven = false;

        glm::vec3 GripWorldR() const { return position + rotation * gripOffsetLocalR; }
        glm::vec3 GripWorldL() const { return position + rotation * gripOffsetLocalL; }
        bool IsAvailableFor(EntityId requester) const
        {
            return !attached && (occupiedEntity == kInvalidEntityId || occupiedEntity == requester);
        }
    };

    enum class InteractionPhase : uint8_t
    {
        None = 0,
        Enter = 1,
        Hold = 2,
        Exit = 3,
    };

    // Per-station strongly typed payloads (replaces 101-field monolithic ActiveInteractionState).

    struct CupCarryState
    {
        bool isGroundPickup = false;
        float preGraspEndSec = 0.28f;
        float contactTimeSec = 0.50f;
        float liftDurSec = 0.35f;
        bool attachCaptured = false;
        float attachTimeSec = 0.0f;
        glm::vec3 attachStartGripWorld = glm::vec3(0.0f);
        glm::quat attachStartHandRotWorld = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        int fingerGripClipL = -1;
        int fingerGripClipR = -1;
    };

    struct WallState
    {
        bool shimmyMode = false;
        int braceSide = 0; // -1 = Left, +1 = Right, 0 = none
        int shimmyDirMode = 0; // 0 = Idle, 1 = Walk_L_Loop, 2 = Walk_R_Loop
        float shimmyPushOutTimer = 0.0f;
        glm::vec3 stationOriginWorld = glm::vec3(0.0f);
        glm::vec3 shimmyWallNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        glm::vec3 posL = glm::vec3(0.0f);
        glm::vec3 normalL = glm::vec3(0.0f, 0.0f, 1.0f);
        bool validL = false;
        float weightL = 0.0f;
        glm::vec3 posR = glm::vec3(0.0f);
        glm::vec3 normalR = glm::vec3(0.0f, 0.0f, 1.0f);
        bool validR = false;
        float weightR = 0.0f;
    };

    struct DoorState
    {
        bool closingMode = false;
        bool closeFromBack = false;
        float startAngleDeg = 0.0f;
        float panelLocalX = 0.72f;
        bool stepBackActive = false;
        glm::vec3 stepBackFrom = glm::vec3(0.0f);
        glm::vec3 stepBackTo = glm::vec3(0.0f);
        int closeStage = 0; // 0=walk to grasp/push stand, 1=pull/push door, 2=release & step clear
        float stageElapsedSec = 0.0f;
        glm::vec3 waypoints[3] = {glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f)};
        int waypointCount = 0;
        int waypointIdx = 0;
        glm::vec3 pullStartPos = glm::vec3(0.0f);
        glm::vec3 pullEndPos = glm::vec3(0.0f);
        glm::vec3 exitEndPos = glm::vec3(0.0f);
        float pullStartYawRad = 0.0f;
        float pullEndYawRad = 0.0f;
        bool armAnimPlayed = false;
    };

    struct HandrailState
    {
        int side = 0; // -1 = Left, +1 = Right, 0 = none
        glm::vec3 posL = glm::vec3(0.0f);
        glm::vec3 fwdL = glm::vec3(0.0f, 0.0f, -1.0f);
        glm::vec3 upL = glm::vec3(0.0f, 1.0f, 0.0f);
        bool validL = false;
        float weightL = 0.0f;
        glm::vec3 posR = glm::vec3(0.0f);
        glm::vec3 fwdR = glm::vec3(0.0f, 0.0f, -1.0f);
        glm::vec3 upR = glm::vec3(0.0f, 1.0f, 0.0f);
        bool validR = false;
        float weightR = 0.0f;
        int fingerGripClipL = -1;
        int fingerGripClipR = -1;
    };

    struct LadderState
    {
        int stage = 0; // 0=Mount(Bottom/Top), 1=Climb/Slide, 2=TopDismount, 3=BottomDismount
        bool topMount = false;
        bool sliding = false;
        int dirMode = 0; // 0=Idle, 1=Up, 2=Down, 3=Slide
        float progress = 0.0f;
        float maxProgress = 4.1f;
        float stageElapsedSec = 0.0f;
        float dismountDur = 0.65f;
        float rungSpacing = 0.30f;
        float rungRadius = 0.019f;
        float width = 0.52f;
        float topLandingDepth = 0.58f;
        glm::vec3 bottomCenter = glm::vec3(0.0f);
        glm::vec3 topCenter = glm::vec3(0.0f);
        glm::vec3 frontNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        glm::vec3 mountStartPos = glm::vec3(0.0f);
        glm::vec3 mountEndPos = glm::vec3(0.0f);
        float mountStartYawRad = 0.0f;
        float mountEndYawRad = 0.0f;
        int fingerGripClipL = -1;
        int fingerGripClipR = -1;
    };

    struct VaultState
    {
        glm::vec3 dir = glm::vec3(0.0f, 0.0f, -1.0f);
        glm::vec3 handWorld = glm::vec3(0.0f);
        glm::vec3 topNormal = glm::vec3(0.0f, 1.0f, 0.0f);
        glm::vec3 landPos = glm::vec3(0.0f);
        float startY = 0.0f;
        float topY = 0.83f;
        float thickness = 0.37f;
        float heightOffsetPeak = 0.0f;
    };

    struct SeatState
    {
        int stage = 0; // 0=ApproachSide, 1=SitEnter, 2=Seated(Reach), 3=SitExit
        float stageElapsedSec = 0.0f;
        glm::vec3 centerWorld = glm::vec3(0.0f);
        glm::vec3 forward = glm::vec3(0.0f, 0.0f, -1.0f);
        glm::vec3 right = glm::vec3(1.0f, 0.0f, 0.0f);
        float yawRad = 0.0f;
        float topY = 0.456f;
        float floorY = 0.0f;
        float pelvisDeltaY = 0.0f;
        glm::vec3 rootPos = glm::vec3(0.0f);
        glm::vec3 sideStandPos = glm::vec3(0.0f);
        glm::vec3 waypoints[2] = {glm::vec3(0.0f), glm::vec3(0.0f)};
        int waypointCount = 0;
        int waypointIdx = 0;
        glm::vec3 slideStartPos = glm::vec3(0.0f);
        float slideStartYawRad = 0.0f;
        bool hasDesk = false;
        float deskTopY = 0.76f;
        float deskFrontDist = 0.44f;
        float deskMaxDist = 1.08f;
        float deskHalfW = 0.68f;
        glm::vec2 reachOffsetXZ = glm::vec2(0.0f);
        float reachActivity = 0.0f;
        float handAlpha = 0.0f;
        float footLockAlpha = 0.0f;
        bool exitWalkStarted = false;
    };

    struct RockClimbState
    {
        int dirMode = 0; // 0=Idle, 1=Up, 2=Down, 3=Left, 4=Right
        glm::vec3 baseAnchor = glm::vec3(0.0f);
        glm::vec3 baseNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        glm::vec3 smoothNormal = glm::vec3(0.0f, 0.0f, 1.0f);
        bool normalInit = false;
        glm::vec3 holdPos[4] = {};        // 0=HandL, 1=HandR, 2=FootL, 3=FootR
        glm::vec3 holdNormal[4] = {};
        glm::vec3 holdAnchorWorld[4] = {};
        float holdWeight[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        bool holdValid[4] = {false, false, false, false};
        bool holdLocked[4] = {false, false, false, false};
        float kneeOutBias[2] = {0.0f, 0.0f};
        float limbBaseLen[4] = {0.56f, 0.56f, 0.78f, 0.78f};
        glm::vec3 smoothComOffset = glm::vec3(0.0f);
        glm::vec3 exitStartPos = glm::vec3(0.0f);
        glm::vec3 exitEndPos = glm::vec3(0.0f);
        float exitElapsedSec = 0.0f;
        float exitDuration = 0.30f;
    };

    using InteractionPayload = std::variant<std::monostate,
                                            CupCarryState,
                                            WallState,
                                            DoorState,
                                            HandrailState,
                                            LadderState,
                                            VaultState,
                                            SeatState,
                                            RockClimbState>;

    struct ActiveInteractionState
    {
        EntityId entityId = kInvalidEntityId;
        StationKind kind = StationKind::None;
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

        glm::vec3 prevCharPos = glm::vec3(0.0f);
        bool hasPrevCharPos = false;
        glm::vec3 anchorWorld = glm::vec3(0.0f);
        glm::vec3 surfaceNormalWorld = glm::vec3(0.0f, 0.0f, 1.0f);
        float targetYawRad = 0.0f;

        MotionWarpingController warp;
        InteractionPayload payload{};

        // Typed payload accessors
        CupCarryState* CupCarry() { return std::get_if<CupCarryState>(&payload); }
        const CupCarryState* CupCarry() const { return std::get_if<CupCarryState>(&payload); }
        WallState* Wall() { return std::get_if<WallState>(&payload); }
        const WallState* Wall() const { return std::get_if<WallState>(&payload); }
        DoorState* Door() { return std::get_if<DoorState>(&payload); }
        const DoorState* Door() const { return std::get_if<DoorState>(&payload); }
        HandrailState* Handrail() { return std::get_if<HandrailState>(&payload); }
        const HandrailState* Handrail() const { return std::get_if<HandrailState>(&payload); }
        LadderState* Ladder() { return std::get_if<LadderState>(&payload); }
        const LadderState* Ladder() const { return std::get_if<LadderState>(&payload); }
        VaultState* Vault() { return std::get_if<VaultState>(&payload); }
        const VaultState* Vault() const { return std::get_if<VaultState>(&payload); }
        SeatState* Seat() { return std::get_if<SeatState>(&payload); }
        const SeatState* Seat() const { return std::get_if<SeatState>(&payload); }
        RockClimbState* RockClimb() { return std::get_if<RockClimbState>(&payload); }
        const RockClimbState* RockClimb() const { return std::get_if<RockClimbState>(&payload); }
    };

    struct IKInteractionSettings
    {
        bool enabled = true;
        bool enableAutoWallHandrail = true;
        bool enableMotionWarping = true;
        bool enableRootMotion = true;
        bool animateGazeTarget = true;
        float gazeTargetSpeed = 0.8f;
        bool showStationsAndProps = false;

        float interactRange = 2.2f;
        float cupInteractRange = 1.35f;
        float autoSlideRange = 1.25f;
        float clavicleFollowWeight = 0.25f;
        float handNormalOffset = 0.032f;
        float maxTranslationWarp = 1.5f;
        float cupMaxTranslationWarp = 0.55f;
        float maxRotationWarpDeg = 120.0f;
    };
} // namespace RAnimation
