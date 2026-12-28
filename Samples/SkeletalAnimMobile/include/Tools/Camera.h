#pragma once
#include <functional>
#include <string>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace RAnimation
{
    // The four fixed camera behaviours. The rig has one instance of each; CameraRig::active selects which
    // one is live. Type is a property of the slot, not a runtime-switchable field.
    enum class CameraType : int
    {
        Free = 0,        // free-fly: WASD + Q/E move, RMB-drag looks
        FirstPerson,     // rides the selected instance's head joint; mouse + Q/E turn the head
        ThirdPerson,     // orbits the selected instance's head; exp-lerp damped follow
        Stationary       // fixed position, smoothly tracks the selected instance's centre
    };

    enum class ProjectionType : int
    {
        Perspective = 0,
        Orthographic
    };

    enum class ThirdPersonControlMode : int
    {
        CameraRelative = 0, // Action game: WASD relative to camera XZ, character smoothly faces movement (Aim strafes)
        CharacterLocal = 1  // Classic: WASD in character local frame, Q/E turns manually
    };

    // Optional occlusion raycast for ThirdPerson Spring Arm: returns true and hit fraction [0..1]
    // along (from -> to) when static world geometry blocks the camera boom.
    using CameraOcclusionFn = std::function<bool(const glm::vec3& from, const glm::vec3& to, float& outFraction)>;

    // Per-frame input for the active camera, gathered from ImGui IO by the caller (Renderer). Kept free
    // of any windowing/ImGui type so the cameras stay testable and platform-agnostic.
    struct CameraInput
    {
        glm::vec2 mouseDelta = glm::vec2(0.0f); // pixels this frame
        bool lookActive = false;                // RMB held (Free/ThirdPerson mouse-look gate)
        float moveForward = 0.0f;               // W(+)/S(-)
        float moveRight = 0.0f;                 // D(+)/A(-)
        float moveUp = 0.0f;                    // E(+)/Q(-) for Free
        float roll = 0.0f;                      // E(+)/Q(-) head roll for FirstPerson
        float scroll = 0.0f;                    // mouse wheel (ThirdPerson distance)
    };

    enum class HeadPoseStatus
    {
        Missing,
        Valid,
        InvalidTransform
    };

    // Head pose is rigid; anatomical offsets use only the explicit instance scale.
    struct CameraTarget
    {
        bool hasTarget = false;
        glm::vec3 targetWorldPos = glm::vec3(0.0f);
        HeadPoseStatus headStatus = HeadPoseStatus::Missing;
        glm::vec3 headPosition = glm::vec3(0.0f);
        glm::quat headRotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        float instanceScale = 1.0f;

        void SetHeadTransform(const glm::mat4& world, float scale);
    };

    // Projection parameters + computed matrices shared by every camera type. MakeProjection builds a
    // reversed-Z RH matrix (z in [1,0]); the scene pipelines clear depth to 0 and compare GREATER_EQUAL.
    struct CameraCommon
    {
        ProjectionType projection = ProjectionType::Perspective;
        float fovDeg = 60.0f;         // vertical FOV (perspective)
        float nearZ = 0.1f;
        float farZ = 500.0f;
        float orthoHalfHeight = 5.0f; // half of the vertical extent (orthographic)

        glm::mat4 viewMatrix = glm::mat4(1.0f);
        glm::mat4 projMatrix = glm::mat4(1.0f);

        glm::mat4 MakeProjection(float aspect) const;
    };

    // Free-fly camera: absolute placement, WASD/Q-E move, RMB-drag look.
    struct FreeCamera
    {
        CameraCommon common;
        glm::vec3 position = glm::vec3(2.0f, 5.0f, 7.0f);
        // Unreal-style naming: yaw about world up (0 = +X, toward +Z), pitch = elevation (positive = up).
        // This is a genuine self-rotating yaw/pitch, not an orbit (contrast ThirdPerson).
        float yawDeg = 330.0f;
        float pitchDeg = -20.0f;
        float moveSpeed = 5.0f; // metres/second
        float mouseSensitivity = 0.15f;

        void Update(float deltaTime, const CameraInput& input, float aspect);
        void Reset() { *this = FreeCamera{}; }
    };

    // First-person camera: rides the target's head joint, mouse + Q/E turn the head, pushed forward out
    // of the head mesh along the look direction.
    struct FirstPersonCamera
    {
        CameraCommon common;
        std::string headBoneName = "Head";
        glm::vec3 eyeOffset = glm::vec3(0.0f, 0.05f, 0.0f); // metres in head axes at instance scale 1
        float forwardPush = 0.3f;                           // metres along the view axis at instance scale 1
        float yawDeg = 0.0f;                                // look offset added to the head orientation
        float pitchDeg = 0.0f;
        float rollDeg = 0.0f;
        float mouseSensitivity = 0.15f;

        HeadPoseStatus headStatus = HeadPoseStatus::Missing; // runtime only

        void Update(float deltaTime, const CameraInput& input, const CameraTarget& target, float aspect);
        void Reset() { *this = FirstPersonCamera{}; }
    };

    // Third-person camera: orbits a stable shoulder-height anchor with damped follow, proportional
    // smooth mouse-wheel zoom, and optional Spring Arm collision pull-in.
    struct ThirdPersonCamera
    {
        CameraCommon common;
        std::string headBoneName = "Head"; // retained for USD level compatibility
        float pivotHeight = 1.50f;         // shoulder/neck anchor height (m) at instance scale 1
        float distance = 4.2f;             // desired orbit radius modified by scroll (clamped 0.8..30 m)
        // ForwardFromAngles(yawDeg, pitchDeg) points from camera toward target (position = target - forward * dist).
        // Therefore negative pitchDeg places the camera ABOVE the target looking slightly downward.
        float pitchDeg = -15.0f;
        float yawDeg = 270.0f; // 270 deg => forward (0, 0, -1), behind a canonical -Z facing character
        float damping = 10.0f; // exp-lerp rate for target follow (larger = snappier)
        float zoomDamping = 14.0f;
        float mouseSensitivity = 0.15f;
        float scrollSpeed = 1.0f;
        ThirdPersonControlMode controlMode = ThirdPersonControlMode::CameraRelative;
        float characterTurnRateDeg = 540.0f; // auto-orient speed for CameraRelative movement & Aim strafe
        bool springArmCollision = true;
        float springArmMargin = 0.20f; // stand-off from hit surface to prevent near-plane clipping

        glm::vec3 smoothedTarget = glm::vec3(0.0f); // runtime only
        float smoothedDistance = 4.2f;              // runtime only (tracks user scroll distance)
        float currentArmDistance = 4.2f;            // runtime only (post-collision effective boom length)
        bool smoothInit = false;

        // Horizontal (XZ) unit vector the camera is looking toward.
        glm::vec3 HorizontalForward() const;
        // Places the camera directly behind a character facing canonical -Z rotated by characterYawDeg.
        void AlignBehindCharacter(float characterYawDeg);

        // Phase 1 (pre-agent / pre-scheduling): consume mouse look & scroll zoom once per frame so
        // CameraRelative WASD and TierScheduler frustum culling see zero-frame-lag angles.
        void ApplyInput(float deltaTime, const CameraInput& input);
        // Phase 2 (post-animation): damp anchor follow, resolve Spring Arm occlusion, and build matrices.
        void UpdateTargetAndView(float deltaTime,
                                 const CameraTarget& target,
                                 float aspect,
                                 const CameraOcclusionFn& occlusion = nullptr);
        // Convenience single-call update (ApplyInput + UpdateTargetAndView).
        void Update(float deltaTime,
                    const CameraInput& input,
                    const CameraTarget& target,
                    float aspect,
                    const CameraOcclusionFn& occlusion = nullptr);
        void Reset() { *this = ThirdPersonCamera{}; }
    };

    // Stationary camera: fixed position, smoothly tracks the target's centre.
    struct StationaryCamera
    {
        CameraCommon common;
        glm::vec3 position = glm::vec3(0.0f, 3.0f, 8.0f);
        float damping = 5.0f;

        glm::vec3 smoothedTarget = glm::vec3(0.0f); // not serialized
        bool smoothInit = false;

        void Update(float deltaTime, const CameraTarget& target, float aspect);
        void Reset() { *this = StationaryCamera{}; }
    };

    // The camera rig: one instance of each type plus the active slot index. Pure value type (no pointers,
    // no polymorphism), so it lives directly in RRenderData, copies for undo/import, and serializes flat.
    struct CameraRig
    {
        FreeCamera free;
        FirstPersonCamera firstPerson;
        ThirdPersonCamera thirdPerson;
        StationaryCamera stationary;
        int active = 0; // CameraType index

        CameraType ActiveType() const { return static_cast<CameraType>(active); }

        // The active slot's shared projection/matrix block (for the matrix upload and projection toggle).
        CameraCommon& ActiveCommon();
        const CameraCommon& ActiveCommon() const;

        // Update the active camera from this frame's input + target (+ optional Spring Arm occlusion callback).
        void Update(float deltaTime,
                    const CameraInput& input,
                    const CameraTarget& target,
                    float aspect,
                    const CameraOcclusionFn& occlusion = nullptr);

        // Reset the active camera to its defaults (type preserved).
        void ResetActive();
    };
} // namespace RAnimation
