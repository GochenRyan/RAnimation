#include <UI/TouchControlsOverlay.h>

#include <algorithm>
#include <array>
#include <cmath>

#include <imgui.h>

namespace RAnimation
{
    namespace
    {
        constexpr int64_t kNoFinger = 0;
        constexpr int64_t kMouseSimFinger = -9999;

        bool PointInCircle(const glm::vec2& p, const glm::vec2& c, float r)
        {
            const glm::vec2 d = p - c;
            return (d.x * d.x + d.y * d.y) <= (r * r);
        }

        ImU32 Col(int r, int g, int b, int a)
        {
            return IM_COL32(r, g, b, a);
        }
    } // namespace

    void TouchControlsOverlay::MapAnalogStick(const glm::vec2& stickForwardUp, bool wantSprint, GameplayInputSnapshot& ioOut)
    {
        const float rawLen = glm::length(stickForwardUp);
        constexpr float kDeadzone = 0.14f;
        if (rawLen <= kDeadzone)
        {
            return;
        }
        const glm::vec2 dir = stickForwardUp / rawLen;
        const float scaled = std::clamp((rawLen - kDeadzone) / (1.0f - kDeadzone), 0.0f, 1.0f);

        if (wantSprint && scaled > 0.35f)
        {
            // Explicit Sprint toggle / gamepad L3: full Sprint speed (5.0 m/s), matches PC Alt+W.
            ioOut.moveVec = dir;
            ioOut.run = true;
            ioOut.sprint = true;
            return;
        }

        // Continuous Walk (0..1.2 m/s) -> Jog (1.2..3.0 m/s) mapping with Walk plateau & outer Jog plateau:
        //   scaled in (0.00, 0.50]: Walk row (1.2 m/s max), ramps 0.45..1.00 by 0.40, plateau 1.00 on [0.40, 0.50]
        //   scaled in (0.50, 1.00]: Jog row  (3.0 m/s max), starts at 0.40 (= 1.2 m/s, C0-continuous!), ramps to 1.00 at 0.85+
        constexpr float kWalkJogSplit = 0.50f;
        if (scaled <= kWalkJogSplit)
        {
            const float walkMag = std::clamp(0.45f + (scaled / 0.40f) * 0.55f, 0.45f, 1.0f);
            ioOut.moveVec = dir * walkMag;
            ioOut.run = false;
            ioOut.sprint = false;
        }
        else
        {
            const float t = std::clamp((scaled - kWalkJogSplit) / 0.35f, 0.0f, 1.0f);
            const float jogMag = 0.40f + t * 0.60f;
            ioOut.moveVec = dir * jogMag;
            ioOut.run = true;
            ioOut.sprint = false;
        }
    }

    void TouchControlsOverlay::ResetTouches()
    {
        mStickFinger = kNoFinger;
        mStickActive = false;
        mStickWasMoving = false;
        mLookFingerA = kNoFinger;
        mLookFingerB = kNoFinger;
        mPinchActive = false;
        mToggleSprint = false;
        mMouseSimStick = false;
        mButtonFingers.fill(kNoFinger);
    }

    GameplayInputSnapshot TouchControlsOverlay::UpdateAndDraw(const InputState& rawInput, const Context& ctx)
    {
        GameplayInputSnapshot out{};
        const ImGuiIO& io = ImGui::GetIO();

        const float winW = std::max(1.0f, ctx.windowWidth);
        const float winH = std::max(1.0f, ctx.windowHeight);
        const float safeL = static_cast<float>(ctx.safeArea.x);
        const float safeT = static_cast<float>(ctx.safeArea.y);
        const float safeR = ctx.safeArea.width > 0 ? static_cast<float>(ctx.safeArea.x + ctx.safeArea.width) : winW;
        const float safeB = ctx.safeArea.height > 0 ? static_cast<float>(ctx.safeArea.y + ctx.safeArea.height) : winH;
        const float safeW = std::max(1.0f, safeR - safeL);
        const float safeH = std::max(1.0f, safeB - safeT);

        // Scale virtual controls in framebuffer pixels using Retina/DPI uiScale (~3.0 on iPhone 18 Pro, ~1.0 on desktop).
        const float uiScale = std::max(0.75f, ctx.uiScale);
        const float stickRadius = 56.0f * uiScale;
        const float stickKnobRadius = 24.0f * uiScale;
        const glm::vec2 defaultStickCenter(safeL + 95.0f * uiScale, safeB - 92.0f * uiScale);

        // Action buttons clustered cleanly at bottom-right inside Safe Area.
        const glm::vec2 anchorR(safeR - 72.0f * uiScale, safeB - 76.0f * uiScale);
        std::array<VirtualButton, 7> buttons = {{
                {"jump", "JUMP", anchorR, 34.0f * uiScale, false, false, false},
                {"use", ctx.nearbyStationLabel.empty() ? "USE" : "USE*",
                 anchorR + glm::vec2(-84.0f * uiScale, -18.0f * uiScale), 31.0f * uiScale, false,
                 !ctx.nearbyStationLabel.empty(), false},
                {"punch", "ACT", anchorR + glm::vec2(-18.0f * uiScale, -84.0f * uiScale), 26.0f * uiScale, false, false, false},
                {"crouch", "CRCH", anchorR + glm::vec2(-90.0f * uiScale, -86.0f * uiScale), 24.0f * uiScale, true, false,
                 mToggleCrouch},
                {"aim", "AIM", anchorR + glm::vec2(-150.0f * uiScale, -48.0f * uiScale), 24.0f * uiScale, true, false,
                 mToggleAim},
                {"weap", ctx.weaponArmed ? "GUN*" : "GUN", anchorR + glm::vec2(-154.0f * uiScale, 16.0f * uiScale),
                 23.0f * uiScale, false, ctx.weaponArmed, false},
                {"sprint", "SPR", anchorR + glm::vec2(-208.0f * uiScale, -16.0f * uiScale),
                 23.0f * uiScale, true, false, mToggleSprint},
        }};

        // Collect active touch points in logical window pixel space.
        struct ScreenTouch
        {
            int64_t id = 0;
            bool active = false;
            bool justPressed = false;
            bool justReleased = false;
            glm::vec2 pos = glm::vec2(0.0f);
            glm::vec2 delta = glm::vec2(0.0f);
        };
        std::vector<ScreenTouch> touches;
        touches.reserve(InputState::MaxTouchPoints + 1);
        for (const TouchPoint& tp : rawInput.Touches())
        {
            if (!tp.active && !tp.justReleased) continue;
            ScreenTouch st{};
            st.id = tp.fingerId;
            st.active = tp.active;
            st.justPressed = tp.justPressed;
            st.justReleased = tp.justReleased;
            st.pos = glm::vec2(tp.x * winW, tp.y * winH);
            st.delta = glm::vec2(tp.dx * winW, tp.dy * winH);
            touches.push_back(st);
        }

        // Optional desktop mouse simulation for testing virtual joystick & buttons on Windows.
        if (ctx.visible && ctx.allowMouseSimulation && touches.empty() && !ctx.imguiCapturingMouse)
        {
            const glm::vec2 mpos(io.MousePos.x, io.MousePos.y);
            const bool lDown = ImGui::IsMouseDown(ImGuiMouseButton_Left);
            const bool lClicked = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
            const bool lReleased = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
            const bool overStick = PointInCircle(mpos, defaultStickCenter, stickRadius * 1.35f);
            bool overBtn = false;
            for (const auto& b : buttons)
            {
                if (PointInCircle(mpos, b.center, b.radius * 1.15f))
                {
                    overBtn = true;
                    break;
                }
            }
            if (lClicked && (overStick || overBtn))
            {
                mMouseSimStick = true;
            }
            if (mMouseSimStick && (lDown || lReleased))
            {
                ScreenTouch st{};
                st.id = kMouseSimFinger;
                st.active = lDown;
                st.justPressed = lClicked;
                st.justReleased = lReleased;
                st.pos = mpos;
                st.delta = glm::vec2(io.MouseDelta.x, io.MouseDelta.y);
                touches.push_back(st);
                if (lReleased) mMouseSimStick = false;
            }
        }

        auto findTouch = [&](int64_t id) -> const ScreenTouch*
        {
            if (id == kNoFinger) return nullptr;
            for (const auto& t : touches)
            {
                if (t.id == id) return &t;
            }
            return nullptr;
        };

        auto isBlockedByDrawer = [&](const glm::vec2& p) -> bool
        {
            if (p.y < safeT + 56.0f * uiScale) return true; // Top HUD bar
            if (ctx.drawerOpen && p.x >= ctx.drawerLeftX) return true;
            return false;
        };

        // 1. Process touches against buttons, left joystick, and right look/pinch viewport.
        if (ctx.visible)
        {
            // Release ended stick/look/button fingers
            if (const ScreenTouch* t = findTouch(mStickFinger); t == nullptr || t->justReleased)
            {
                if (mStickActive)
                {
                    // Auto-clear Sprint toggle only on stick release edge (so pre-toggling SPR while standing works!).
                    mToggleSprint = false;
                }
                mStickFinger = kNoFinger;
                mStickActive = false;
                mStickWasMoving = false;
            }
            for (size_t bi = 0; bi < buttons.size(); ++bi)
            {
                if (mButtonFingers[bi] != kNoFinger)
                {
                    const ScreenTouch* bt = findTouch(mButtonFingers[bi]);
                    if (bt == nullptr || bt->justReleased || !bt->active)
                    {
                        mButtonFingers[bi] = kNoFinger;
                    }
                    else
                    {
                        buttons[bi].capturedFinger = mButtonFingers[bi];
                        buttons[bi].held = true;
                    }
                }
            }
            if (const ScreenTouch* t = findTouch(mLookFingerA); t == nullptr || t->justReleased)
            {
                if (t != nullptr && t->justReleased && !mPinchActive && mTapHoldSec <= 0.22f && mTapMoveDist < 14.0f * uiScale)
                {
                    out.pickTapPressed = true;
                    out.pickTapLogicalPos = t->pos;
                }
                if (mLookFingerB != kNoFinger)
                {
                    // Synchronize promoted finger position and suppress accidental tap after pinch release.
                    mLookFingerA = mLookFingerB;
                    mLookPosA = mLookPosB;
                    mTapMoveDist = 1e6f;
                }
                else
                {
                    mLookFingerA = kNoFinger;
                }
                mLookFingerB = kNoFinger;
                mPinchActive = false;
            }
            if (const ScreenTouch* t = findTouch(mLookFingerB); t == nullptr || t->justReleased)
            {
                mLookFingerB = kNoFinger;
                if (mPinchActive)
                {
                    mTapMoveDist = 1e6f;
                }
                mPinchActive = false;
            }

            // Assign newly pressed touches
            for (const ScreenTouch& t : touches)
            {
                if (!t.justPressed || !t.active) continue;
                if (isBlockedByDrawer(t.pos)) continue;

                // Action buttons have highest priority (skip when drawer covers bottom-right)
                bool claimedByButton = false;
                if (!ctx.drawerOpen)
                {
                    for (size_t bi = 0; bi < buttons.size(); ++bi)
                    {
                        VirtualButton& b = buttons[bi];
                        if (PointInCircle(t.pos, b.center, b.radius * 1.18f))
                        {
                            mButtonFingers[bi] = t.id;
                            b.capturedFinger = t.id;
                            b.held = true;
                            b.justPressed = true;
                            if (b.isToggle)
                            {
                                if (std::string(b.id) == "crouch")
                                {
                                    mToggleCrouch = !mToggleCrouch;
                                    if (mToggleCrouch) mToggleSprint = false;
                                }
                                if (std::string(b.id) == "aim") mToggleAim = !mToggleAim;
                                if (std::string(b.id) == "sprint")
                                {
                                    mToggleSprint = !mToggleSprint;
                                    if (mToggleSprint) mToggleCrouch = false;
                                }
                            }
                            claimedByButton = true;
                            break;
                        }
                    }
                }
                if (claimedByButton) continue;

                // Left 44% of screen -> floating virtual joystick
                if (t.pos.x < safeL + safeW * 0.44f && !mStickActive)
                {
                    mStickFinger = t.id;
                    mStickActive = true;
                    mStickOrigin.x = std::clamp(t.pos.x, safeL + stickRadius, safeL + safeW * 0.42f);
                    mStickOrigin.y = std::clamp(t.pos.y, safeT + stickRadius + 40.0f * uiScale, safeB - stickRadius);
                    mStickCurrent = t.pos;
                    continue;
                }

                // Right side -> camera look (1 finger) / pinch zoom (2 fingers)
                if (mLookFingerA == kNoFinger)
                {
                    mLookFingerA = t.id;
                    mLookPosA = t.pos;
                    mTapStartPos = t.pos;
                    mTapHoldSec = 0.0f;
                    mTapMoveDist = 0.0f;
                }
                else if (mLookFingerB == kNoFinger && t.id != mLookFingerA)
                {
                    mLookFingerB = t.id;
                    mLookPosB = t.pos;
                    mPrevPinchDist = glm::length(mLookPosB - mLookPosA);
                    mPinchActive = true;
                }
            }

            // Update active stick
            if (mStickActive)
            {
                if (const ScreenTouch* t = findTouch(mStickFinger); t != nullptr && t->active)
                {
                    mStickCurrent = t->pos;
                    glm::vec2 d = mStickCurrent - mStickOrigin;
                    const float len = glm::length(d);
                    if (len > stickRadius)
                    {
                        d = (d / len) * stickRadius;
                        mStickCurrent = mStickOrigin + d;
                    }
                    const glm::vec2 rawStick(d.x / stickRadius, -d.y / stickRadius); // Screen +Y is down; game +Y is forward
                    const bool movingNow = (glm::length(rawStick) > 0.14f);
                    if (!movingNow)
                    {
                        if (mStickWasMoving)
                        {
                            mToggleSprint = false;
                        }
                        mStickWasMoving = false;
                    }
                    else
                    {
                        mStickWasMoving = true;
                        MapAnalogStick(rawStick, mToggleSprint && !mToggleCrouch, out);
                    }
                }
            }

            // Update active look / pinch
            if (mLookFingerA != kNoFinger && mLookFingerB != kNoFinger)
            {
                const ScreenTouch* ta = findTouch(mLookFingerA);
                const ScreenTouch* tb = findTouch(mLookFingerB);
                if (ta && tb && ta->active && tb->active)
                {
                    mLookPosA = ta->pos;
                    mLookPosB = tb->pos;
                    const float dist = glm::length(mLookPosB - mLookPosA);
                    const float deltaDist = dist - mPrevPinchDist;
                    mPrevPinchDist = dist;
                    out.cameraZoomDelta += deltaDist * (0.025f / uiScale);
                }
            }
            else if (mLookFingerA != kNoFinger)
            {
                if (const ScreenTouch* ta = findTouch(mLookFingerA); ta != nullptr && ta->active)
                {
                    const glm::vec2 delta = ta->pos - mLookPosA;
                    mLookPosA = ta->pos;
                    mTapHoldSec += ctx.deltaTime;
                    mTapMoveDist += glm::length(delta);
                    if (glm::length(delta) > 0.01f)
                    {
                        out.cameraOrbitActive = true;
                        out.cameraOrbitDelta += delta * (1.45f / uiScale);
                    }
                }
            }

            // Button outputs
            out.jumpPressed |= buttons[0].justPressed;
            out.interactPressed |= buttons[1].justPressed;
            out.punchPressed |= buttons[2].justPressed;
            out.weaponPressed |= buttons[5].justPressed;
            out.crouch |= mToggleCrouch;
            out.aim |= mToggleAim;

            // Render semi-transparent HUD overlay via ImGui foreground draw list.
            ImDrawList* dl = ImGui::GetForegroundDrawList();
            const glm::vec2 stickDrawCenter = mStickActive ? mStickOrigin : defaultStickCenter;
            const glm::vec2 stickKnobCenter = mStickActive ? mStickCurrent : defaultStickCenter;

            // Left virtual joystick (subtle inner guide ring marks the Walk -> Jog threshold)
            dl->AddCircleFilled(ImVec2(stickDrawCenter.x, stickDrawCenter.y),
                                stickRadius,
                                mStickActive ? Col(20, 26, 36, 110) : Col(20, 26, 36, 65),
                                40);
            dl->AddCircle(ImVec2(stickDrawCenter.x, stickDrawCenter.y),
                          stickRadius * 0.57f,
                          Col(200, 215, 230, 55),
                          32,
                          1.2f * uiScale);
            dl->AddCircle(ImVec2(stickDrawCenter.x, stickDrawCenter.y),
                          stickRadius,
                          mStickActive ? Col(120, 210, 255, 190) : Col(200, 215, 230, 110),
                          40,
                          2.0f * uiScale);
            dl->AddCircleFilled(ImVec2(stickKnobCenter.x, stickKnobCenter.y),
                                stickKnobRadius,
                                mStickActive ? Col(110, 205, 255, 200) : Col(210, 220, 235, 130),
                                32);

            // Right action buttons (hidden when drawer covers right side)
            if (!ctx.drawerOpen)
            {
                buttons[3].activeState = mToggleCrouch;
                buttons[4].activeState = mToggleAim;
                buttons[6].activeState = mToggleSprint;
                for (const VirtualButton& b : buttons)
                {
                    const bool lit = b.held || b.activeState || b.highlighted;
                    const ImU32 fill = b.highlighted ? Col(30, 165, 190, 175)
                                     : lit           ? Col(70, 160, 240, 175)
                                                     : Col(22, 28, 38, 125);
                    const ImU32 border = lit ? Col(185, 240, 255, 235) : Col(200, 210, 225, 145);
                    dl->AddCircleFilled(ImVec2(b.center.x, b.center.y), b.radius, fill, 32);
                    dl->AddCircle(ImVec2(b.center.x, b.center.y), b.radius, border, 32, 2.0f * uiScale);
                    const ImVec2 ts = ImGui::CalcTextSize(b.label);
                    dl->AddText(ImVec2(b.center.x - ts.x * 0.5f, b.center.y - ts.y * 0.5f),
                                Col(245, 250, 255, 245),
                                b.label);
                }
                if (!ctx.nearbyStationLabel.empty())
                {
                    // Place station badge cleanly above the entire action cluster so it never overlaps CRCH / AIM / ACT.
                    const ImVec2 ts = ImGui::CalcTextSize(ctx.nearbyStationLabel.c_str());
                    const float padX = 8.0f * uiScale;
                    const float padY = 4.0f * uiScale;
                    const float badgeRight = safeR - 12.0f * uiScale;
                    const float tipX = std::min(anchorR.x - 75.0f * uiScale - ts.x * 0.5f, badgeRight - ts.x - padX);
                    const float tipY = anchorR.y - 134.0f * uiScale - ts.y;
                    dl->AddRectFilled(ImVec2(tipX - padX, tipY - padY),
                                      ImVec2(tipX + ts.x + padX, tipY + ts.y + padY),
                                      Col(12, 24, 34, 210),
                                      6.0f * uiScale);
                    dl->AddRect(ImVec2(tipX - padX, tipY - padY),
                                ImVec2(tipX + ts.x + padX, tipY + ts.y + padY),
                                Col(110, 220, 245, 170),
                                6.0f * uiScale,
                                0,
                                1.5f * uiScale);
                    dl->AddText(ImVec2(tipX, tipY), Col(140, 245, 255, 255), ctx.nearbyStationLabel.c_str());
                }
            }
        }

        // 2. Merge SDL3 Gamepad input (Bluetooth Xbox / PS / MFi controllers).
        const GamepadState& gp = rawInput.Gamepad();
        if (gp.connected)
        {
            const glm::vec2 gpMove(gp.leftX, gp.leftY);
            if (glm::length(gpMove) > glm::length(out.moveVec))
            {
                const bool gpSprint = gp.leftStickPress || gp.rightTrigger > 0.6f;
                MapAnalogStick(gpMove, gpSprint, out);
            }
            if (std::abs(gp.rightX) > 0.01f || std::abs(gp.rightY) > 0.01f)
            {
                out.cameraOrbitActive = true;
                out.cameraOrbitDelta += glm::vec2(gp.rightX, gp.rightY) * (900.0f * ctx.deltaTime);
            }
            out.crouch |= gp.east;
            out.aim |= (gp.leftTrigger > 0.4f || gp.leftShoulder);
            out.jumpPressed |= gp.JumpPressed();
            out.interactPressed |= gp.InteractPressed();
            out.punchPressed |= gp.PunchPressed();
            out.weaponPressed |= gp.WeaponPressed();
            out.cycleCameraPressed |= gp.CameraPressed();
        }

        // 3. Merge Desktop Keyboard + RMB mouse-look when not typing into a text input.
        const bool keysFree = !io.WantCaptureKeyboard && !io.WantTextInput;
        if (keysFree)
        {
            const float ky = (ImGui::IsKeyDown(ImGuiKey_W) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_S) ? 1.0f : 0.0f);
            const float kx = (ImGui::IsKeyDown(ImGuiKey_D) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_A) ? 1.0f : 0.0f);
            if (std::abs(kx) > 0.01f || std::abs(ky) > 0.01f)
            {
                glm::vec2 km(kx, ky);
                const float l = glm::length(km);
                if (l > 1.0f) km /= l;
                out.moveVec = km;
            }
            out.manualTurn = (ImGui::IsKeyDown(ImGuiKey_E) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_Q) ? 1.0f : 0.0f);
            out.run |= ImGui::IsKeyDown(ImGuiKey_LeftShift) || ImGui::IsKeyDown(ImGuiKey_RightShift);
            out.sprint |= ImGui::IsKeyDown(ImGuiKey_LeftAlt) || ImGui::IsKeyDown(ImGuiKey_RightAlt);
            out.crouch |= ImGui::IsKeyDown(ImGuiKey_LeftCtrl) || ImGui::IsKeyDown(ImGuiKey_RightCtrl);
            out.aim |= ImGui::IsKeyDown(ImGuiKey_V);
            out.aimPitch = (ImGui::IsKeyDown(ImGuiKey_UpArrow) ? 1.0f : 0.0f) -
                           (ImGui::IsKeyDown(ImGuiKey_DownArrow) ? 1.0f : 0.0f);

            out.jumpPressed |= ImGui::IsKeyPressed(ImGuiKey_Space, false);
            out.interactPressed |= ImGui::IsKeyPressed(ImGuiKey_U, false);
            out.punchPressed |= ImGui::IsKeyPressed(ImGuiKey_J, false);
            out.hitPressed |= ImGui::IsKeyPressed(ImGuiKey_H, false);
            out.weaponPressed |= ImGui::IsKeyPressed(ImGuiKey_G, false);
            out.diePressed |= ImGui::IsKeyPressed(ImGuiKey_K, false);
        }

        // Note: Desktop RMB camera orbit & MouseWheel zoom are read directly by Renderer from ImGuiIO;
        // do NOT duplicate them into out.cameraOrbitDelta / out.cameraZoomDelta here (avoids 2x sensitivity).

        return out;
    }
} // namespace RAnimation
