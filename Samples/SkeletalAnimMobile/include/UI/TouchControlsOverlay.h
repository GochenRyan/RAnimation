#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <glm/glm.hpp>

#include <Platform/GameplayInput.h>
#include <Platform/InputState.h>
#include <Platform/Window.h>

namespace RAnimation
{
    class TouchControlsOverlay
    {
    public:
        struct Context
        {
            float windowWidth = 1280.0f;
            float windowHeight = 720.0f;
            float uiScale = 1.0f;
            SafeAreaRect safeArea{};
            float deltaTime = 1.0f / 60.0f;
            bool visible = true;
            bool imguiCapturingMouse = false;
            bool allowMouseSimulation = true; // Lets Windows devs drag virtual stick & tap buttons with mouse
            bool drawerOpen = false;
            float drawerLeftX = 1280.0f;
            std::string nearbyStationLabel;   // Non-empty highlights Interact button
            bool crouchActive = false;
            bool aimActive = false;
            bool weaponArmed = false;
        };

        // Consumes raw SDL touches + optional mouse simulation, draws HUD overlay via ImGui ForegroundDrawList,
        // and merges Keyboard + Gamepad + Touch into a single device-agnostic GameplayInputSnapshot.
        GameplayInputSnapshot UpdateAndDraw(const InputState& rawInput, const Context& ctx);

        // Maps an analog stick vector (x = right, y = forward, length in [0, 1]) into a continuous
        // Walk (0..1.2 m/s) -> Jog (1.2..3.0 m/s) locomotion snapshot matching PC W / Shift+W feel,
        // without discontinuous speed cliffs or accidental auto-Sprint triggers on turns/stairs.
        static void MapAnalogStick(const glm::vec2& stickForwardUp, bool wantSprint, GameplayInputSnapshot& ioOut);

        void ResetTouches();

    private:
        struct VirtualButton
        {
            const char* id = "";
            const char* label = "";
            glm::vec2 center = glm::vec2(0.0f);
            float radius = 34.0f;
            bool isToggle = false;
            bool highlighted = false;
            bool activeState = false;

            int64_t capturedFinger = 0;
            bool held = false;
            bool justPressed = false;
        };

        int64_t mStickFinger = 0;
        bool mStickActive = false;
        glm::vec2 mStickOrigin = glm::vec2(0.0f);
        glm::vec2 mStickCurrent = glm::vec2(0.0f);

        int64_t mLookFingerA = 0;
        int64_t mLookFingerB = 0;
        glm::vec2 mLookPosA = glm::vec2(0.0f);
        glm::vec2 mLookPosB = glm::vec2(0.0f);
        glm::vec2 mTapStartPos = glm::vec2(0.0f);
        float mTapHoldSec = 0.0f;
        float mTapMoveDist = 0.0f;
        float mPrevPinchDist = 0.0f;
        bool mPinchActive = false;

        bool mToggleCrouch = false;
        bool mToggleAim = false;
        bool mToggleSprint = false;
        bool mStickWasMoving = false;
        bool mMouseSimStick = false;
        std::array<int64_t, 7> mButtonFingers{};
    };
} // namespace RAnimation
