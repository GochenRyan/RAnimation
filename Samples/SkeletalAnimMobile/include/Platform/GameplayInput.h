#pragma once

#include <glm/glm.hpp>

namespace RAnimation
{
    // Layer 3 unified gameplay input snapshot merged from Keyboard + SDL3 Gamepad + TouchControlsOverlay.
    // Gameplay, CameraRig, and IKInteractionSystem consume this device-agnostic snapshot.
    struct GameplayInputSnapshot
    {
        glm::vec2 moveVec = glm::vec2(0.0f);       // x: right(+)/left(-), y: forward(+)/back(-), length <= 1
        float manualTurn = 0.0f;                   // Q(-)/E(+) for non-CameraRelative modes
        glm::vec2 cameraOrbitDelta = glm::vec2(0.0f); // pixels-equivalent look delta
        bool cameraOrbitActive = false;
        float cameraZoomDelta = 0.0f;              // positive = zoom in, negative = zoom out

        bool run = false;
        bool sprint = false;
        bool crouch = false;
        bool aim = false;
        float aimPitch = 0.0f;

        bool jumpPressed = false;
        bool interactPressed = false;
        bool punchPressed = false;
        bool hitPressed = false;
        bool weaponPressed = false;
        bool diePressed = false;
        bool cycleCameraPressed = false;

        // Short tap on the right viewport (logical window coordinates) for Pick-ID selection.
        bool pickTapPressed = false;
        glm::vec2 pickTapLogicalPos = glm::vec2(0.0f);
    };
} // namespace RAnimation
