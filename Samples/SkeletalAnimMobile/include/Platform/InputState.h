#pragma once

#include <array>
#include <cstdint>
#include <Platform/InputTypes.h>

struct TouchPoint
{
    int64_t fingerId = 0;
    bool active = false;
    bool justPressed = false;
    bool justReleased = false;
    float x = 0.0f;       // normalized [0..1] in window logical coordinates
    float y = 0.0f;
    float dx = 0.0f;      // normalized frame delta
    float dy = 0.0f;
    float pressure = 0.0f;
};

struct GamepadState
{
    bool connected = false;
    float leftX = 0.0f;
    float leftY = 0.0f;   // +1 up/forward, -1 down/back
    float rightX = 0.0f;
    float rightY = 0.0f;
    float leftTrigger = 0.0f;
    float rightTrigger = 0.0f;

    bool south = false;      // Jump (A / Cross)
    bool east = false;       // Crouch / Cancel (B / Circle)
    bool west = false;       // Punch / Action (X / Square)
    bool north = false;      // Interact (Y / Triangle)
    bool leftShoulder = false;  // Aim / Toggle
    bool rightShoulder = false; // Weapon / Sprint
    bool leftStickPress = false;
    bool start = false;      // Toggle drawer / camera

    bool prevSouth = false;
    bool prevEast = false;
    bool prevWest = false;
    bool prevNorth = false;
    bool prevRightShoulder = false;
    bool prevStart = false;

    bool JumpPressed() const { return south && !prevSouth; }
    bool InteractPressed() const { return north && !prevNorth; }
    bool PunchPressed() const { return west && !prevWest; }
    bool WeaponPressed() const { return rightShoulder && !prevRightShoulder; }
    bool CameraPressed() const { return start && !prevStart; }
};

class InputState
{
public:
    static constexpr size_t KeyCount = 128;
    static constexpr size_t MouseButtonCount = 5;
    static constexpr size_t MaxTouchPoints = 10;

    void BeginFrame()
    {
        m_prevKeys = m_keys;
        m_prevMouseButtons = m_mouseButtons;
        m_mouseDeltaX = 0;
        m_mouseDeltaY = 0;
        m_mouseWheelX = 0.0f;
        m_mouseWheelY = 0.0f;

        for (TouchPoint& tp : m_touches)
        {
            if (tp.justReleased)
            {
                tp = TouchPoint{};
            }
            else
            {
                tp.justPressed = false;
                tp.dx = 0.0f;
                tp.dy = 0.0f;
            }
        }

        m_gamepad.prevSouth = m_gamepad.south;
        m_gamepad.prevEast = m_gamepad.east;
        m_gamepad.prevWest = m_gamepad.west;
        m_gamepad.prevNorth = m_gamepad.north;
        m_gamepad.prevRightShoulder = m_gamepad.rightShoulder;
        m_gamepad.prevStart = m_gamepad.start;
    }

    bool IsKeyDown(KeyCode key) const { return m_keys[static_cast<size_t>(key)]; }

    bool IsKeyPressed(KeyCode key) const
    {
        const size_t i = static_cast<size_t>(key);
        return m_keys[i] && !m_prevKeys[i];
    }

    bool IsKeyReleased(KeyCode key) const
    {
        const size_t i = static_cast<size_t>(key);
        return !m_keys[i] && m_prevKeys[i];
    }

    void SetKey(KeyCode key, bool down) { m_keys[static_cast<size_t>(key)] = down; }
    void SetMouseButton(MouseButton button, bool down) { m_mouseButtons[static_cast<size_t>(button)] = down; }
    void SetMousePosition(int x, int y) { m_mouseX = x; m_mouseY = y; }
    void AddMouseDelta(int dx, int dy) { m_mouseDeltaX += dx; m_mouseDeltaY += dy; }
    void AddMouseWheel(float x, float y) { m_mouseWheelX += x; m_mouseWheelY += y; }

    void OnTouchDown(int64_t fingerId, float x, float y, float pressure)
    {
        for (TouchPoint& tp : m_touches)
        {
            if (tp.active && tp.fingerId == fingerId)
            {
                tp.x = x; tp.y = y; tp.pressure = pressure; tp.justPressed = true; tp.justReleased = false;
                return;
            }
        }
        for (TouchPoint& tp : m_touches)
        {
            if (!tp.active && !tp.justReleased)
            {
                tp.fingerId = fingerId;
                tp.active = true;
                tp.justPressed = true;
                tp.justReleased = false;
                tp.x = x; tp.y = y;
                tp.dx = 0.0f; tp.dy = 0.0f;
                tp.pressure = pressure;
                return;
            }
        }
    }

    void OnTouchMotion(int64_t fingerId, float x, float y, float dx, float dy, float pressure)
    {
        for (TouchPoint& tp : m_touches)
        {
            if (tp.active && tp.fingerId == fingerId)
            {
                tp.x = x; tp.y = y;
                tp.dx += dx; tp.dy += dy;
                tp.pressure = pressure;
                return;
            }
        }
    }

    void OnTouchUp(int64_t fingerId, float x, float y)
    {
        for (TouchPoint& tp : m_touches)
        {
            if (tp.active && tp.fingerId == fingerId)
            {
                tp.x = x; tp.y = y;
                tp.active = false;
                tp.justReleased = true;
                return;
            }
        }
    }

    const std::array<TouchPoint, MaxTouchPoints>& Touches() const { return m_touches; }
    GamepadState& Gamepad() { return m_gamepad; }
    const GamepadState& Gamepad() const { return m_gamepad; }

private:
    std::array<bool, KeyCount> m_keys{};
    std::array<bool, KeyCount> m_prevKeys{};

    std::array<bool, MouseButtonCount> m_mouseButtons{};
    std::array<bool, MouseButtonCount> m_prevMouseButtons{};

    int m_mouseX = 0;
    int m_mouseY = 0;
    int m_mouseDeltaX = 0;
    int m_mouseDeltaY = 0;
    float m_mouseWheelX = 0.0f;
    float m_mouseWheelY = 0.0f;

    std::array<TouchPoint, MaxTouchPoints> m_touches{};
    GamepadState m_gamepad{};
};
