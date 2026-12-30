// Platform/SDL/SDLPlatform.h
#pragma once

#include <memory>
#include <Platform/Platform.h>

struct SDL_Gamepad;
union SDL_Event;
class SDLWindow;

class SDLPlatform final : public IPlatform
{
public:
    SDLPlatform() = default;
    ~SDLPlatform() override = default;

    bool Initialize() override;
    void Shutdown() override;

    IWindow* CreateWindow(const WindowDesc& desc) override;
    IWindow* GetMainWindow() const override { return m_mainWindow.get(); }

    void PumpEvents() override;
    void ProcessEvent(const SDL_Event& e);
    void FinishCallbackEvents();
    void SetUiCoordinateScale(float sx, float sy)
    {
        m_uiScaleX = sx > 0.01f ? sx : 1.0f;
        m_uiScaleY = sy > 0.01f ? sy : 1.0f;
    }
    double GetTimeSeconds() const override;

    bool IsBackgrounded() const override { return m_backgrounded; }

    InputState& GetInputState() override { return m_inputState; }
    const InputState& GetInputState() const override { return m_inputState; }

private:
    void pollGamepad();
    void tryOpenFirstGamepad();
    void configureVfsRoots();

    InputState m_inputState{};
    std::unique_ptr<IWindow> m_mainWindow = nullptr;
    SDL_Gamepad* m_gamepad = nullptr;
    bool m_initialized = false;
    bool m_backgrounded = false;
    float m_uiScaleX = 1.0f;
    float m_uiScaleY = 1.0f;
};
