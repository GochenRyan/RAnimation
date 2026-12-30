#include <SDL3/SDL.h>
#include <imgui.h>
#include <imgui_impl_sdl3.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

#include <Platform/AssetVFS.h>
#include <Platform/PlatformConfig.h>
#include <Platform/SDL/SDLInputConverter.h>
#include <Platform/SDL/SDLPlatform.h>
#include <Platform/SDL/SDLWindow.h>

namespace
{
    float ApplyRadialDeadzone(float v, float dz = 0.15f)
    {
        const float a = std::abs(v);
        if (a <= dz) return 0.0f;
        const float scaled = (a - dz) / (1.0f - dz);
        return std::copysign(std::min(1.0f, scaled), v);
    }
} // namespace

void SDLPlatform::configureVfsRoots()
{
    std::string bundleRoot;
    std::string cacheRoot;
    std::string writableRoot;

#if RANIM_PLATFORM_IOS
    if (const char* base = SDL_GetBasePath())
    {
        bundleRoot = (std::filesystem::path(base) / "MobileBundle").generic_string();
    }
    if (char* pref = SDL_GetPrefPath("RAnimation", "SkeletalAnimMobile"))
    {
        cacheRoot = (std::filesystem::path(pref) / "cache").generic_string();
        SDL_free(pref);
    }
    if (const char* docs = SDL_GetUserFolder(SDL_FOLDER_DOCUMENTS))
    {
        writableRoot = docs;
    }
    else if (!cacheRoot.empty())
    {
        writableRoot = (std::filesystem::path(cacheRoot).parent_path() / "Documents").generic_string();
    }
#else
    std::filesystem::path bundle = "_MobileBundle";
#    ifdef RANIM_MOBILE_BUNDLE_DIR
    bundle = std::filesystem::path(RANIM_MOBILE_BUNDLE_DIR);
#    endif
    bundleRoot = bundle.lexically_normal().generic_string();
    cacheRoot = (bundle / "_Cache").lexically_normal().generic_string();
    writableRoot = (bundle / "_UserData").lexically_normal().generic_string();
#endif

    std::string defaultRemoteUrl;
#ifdef RANIM_DEFAULT_FILE_SERVER_URL
    defaultRemoteUrl = RANIM_DEFAULT_FILE_SERVER_URL;
#endif

    RAnimation::AssetVFS::Get().Configure(bundleRoot, cacheRoot, writableRoot, defaultRemoteUrl);
}

bool SDLPlatform::Initialize()
{
    if (m_initialized)
        return true;

    // Configure iOS landscape orientation lock, home-indicator auto-hide, and 60Hz initial callback pacing.
#if RANIM_PLATFORM_IOS
    SDL_SetHint(SDL_HINT_ORIENTATIONS, "LandscapeLeft LandscapeRight");
    SDL_SetHint(SDL_HINT_IOS_HIDE_HOME_INDICATOR, "1");
    SDL_SetHint(SDL_HINT_MAIN_CALLBACK_RATE, "60");
#endif

    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS | SDL_INIT_GAMEPAD))
    {
        SDL_Log("SDL_Init failed: %s", SDL_GetError());
        return false;
    }

    // Keep screen awake during IK/Ghost/Gamepad demonstrations.
    SDL_DisableScreenSaver();

    configureVfsRoots();
    tryOpenFirstGamepad();

    m_initialized = true;
    return true;
}

void SDLPlatform::Shutdown()
{
    if (!m_initialized)
        return;

    if (m_gamepad)
    {
        SDL_CloseGamepad(m_gamepad);
        m_gamepad = nullptr;
    }

    m_mainWindow = nullptr;
    SDL_Quit();
    m_initialized = false;
}

void SDLPlatform::tryOpenFirstGamepad()
{
    if (m_gamepad != nullptr)
        return;

    int count = 0;
    SDL_JoystickID* ids = SDL_GetGamepads(&count);
    if (ids != nullptr)
    {
        if (count > 0)
        {
            m_gamepad = SDL_OpenGamepad(ids[0]);
            if (m_gamepad)
            {
                SDL_Log("Gamepad connected: %s", SDL_GetGamepadName(m_gamepad));
            }
        }
        SDL_free(ids);
    }
}

void SDLPlatform::pollGamepad()
{
    GamepadState& gp = m_inputState.Gamepad();
    if (m_gamepad == nullptr)
    {
        gp.connected = false;
        gp.leftX = gp.leftY = gp.rightX = gp.rightY = 0.0f;
        gp.leftTrigger = gp.rightTrigger = 0.0f;
        gp.south = gp.east = gp.west = gp.north = false;
        gp.leftShoulder = gp.rightShoulder = gp.leftStickPress = gp.start = false;
        return;
    }

    gp.connected = true;
    auto axis = [&](SDL_GamepadAxis a) -> float
    {
        return static_cast<float>(SDL_GetGamepadAxis(m_gamepad, a)) / 32767.0f;
    };
    gp.leftX = ApplyRadialDeadzone(axis(SDL_GAMEPAD_AXIS_LEFTX));
    gp.leftY = ApplyRadialDeadzone(-axis(SDL_GAMEPAD_AXIS_LEFTY)); // SDL +Y is down; game +Y is forward
    gp.rightX = ApplyRadialDeadzone(axis(SDL_GAMEPAD_AXIS_RIGHTX));
    gp.rightY = ApplyRadialDeadzone(axis(SDL_GAMEPAD_AXIS_RIGHTY));
    gp.leftTrigger = std::clamp(axis(SDL_GAMEPAD_AXIS_LEFT_TRIGGER), 0.0f, 1.0f);
    gp.rightTrigger = std::clamp(axis(SDL_GAMEPAD_AXIS_RIGHT_TRIGGER), 0.0f, 1.0f);

    gp.south = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_SOUTH);
    gp.east = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_EAST);
    gp.west = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_WEST);
    gp.north = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_NORTH);
    gp.leftShoulder = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER);
    gp.rightShoulder = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER);
    gp.leftStickPress = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_LEFT_STICK);
    gp.start = SDL_GetGamepadButton(m_gamepad, SDL_GAMEPAD_BUTTON_START);
}

IWindow* SDLPlatform::CreateWindow(const WindowDesc& desc)
{
#ifdef SDL_HINT_IME_SHOW_UI
    SDL_SetHint(SDL_HINT_IME_SHOW_UI, "1");
#endif

    SDL_WindowFlags flags = 0;

    if (desc.resizable)
        flags |= SDL_WINDOW_RESIZABLE;

    if (desc.highDPI)
        flags |= SDL_WINDOW_HIGH_PIXEL_DENSITY;

    if (desc.maximized)
        flags |= SDL_WINDOW_MAXIMIZED;

#if RANIM_PLATFORM_IOS
    flags |= SDL_WINDOW_FULLSCREEN | SDL_WINDOW_METAL;
#endif

    SDL_Window* window = SDL_CreateWindow(
            desc.title.c_str(),
            desc.width,
            desc.height,
            flags);

    if (!window)
    {
        SDL_Log("SDL_CreateWindow failed: %s", SDL_GetError());
        return nullptr;
    }

    m_mainWindow = std::make_unique<SDLWindow>(window);
    return m_mainWindow.get();
}

void SDLPlatform::ProcessEvent(const SDL_Event& e)
{
    if (ImGui::GetCurrentContext() != nullptr)
    {
        // NRI's CmdDrawImgui renders in 1:1 framebuffer pixel coordinates; scale logical SDL pointer coordinates
        // to framebuffer pixels so ImGui hit-testing matches the Retina/scaled swapchain exactly.
        SDL_Event imguiEvent = e;
        if (m_uiScaleX != 1.0f || m_uiScaleY != 1.0f)
        {
            if (imguiEvent.type == SDL_EVENT_MOUSE_MOTION)
            {
                imguiEvent.motion.x *= m_uiScaleX;
                imguiEvent.motion.y *= m_uiScaleY;
                imguiEvent.motion.xrel *= m_uiScaleX;
                imguiEvent.motion.yrel *= m_uiScaleY;
            }
            else if (imguiEvent.type == SDL_EVENT_MOUSE_BUTTON_DOWN || imguiEvent.type == SDL_EVENT_MOUSE_BUTTON_UP)
            {
                imguiEvent.button.x *= m_uiScaleX;
                imguiEvent.button.y *= m_uiScaleY;
            }
        }
        ImGui_ImplSDL3_ProcessEvent(&imguiEvent);
    }

    switch (e.type)
    {
        case SDL_EVENT_QUIT:
        case SDL_EVENT_TERMINATING:
            if (m_mainWindow)
                m_mainWindow->SetShouldClose(true);
            break;

        case SDL_EVENT_WILL_ENTER_BACKGROUND:
        case SDL_EVENT_DID_ENTER_BACKGROUND:
            m_backgrounded = true;
            break;

        case SDL_EVENT_WILL_ENTER_FOREGROUND:
        case SDL_EVENT_DID_ENTER_FOREGROUND:
            m_backgrounded = false;
            break;

        case SDL_EVENT_KEY_DOWN:
        {
            KeyCode key = SDLToKeyCode(e.key.scancode);
            if (key != KeyCode::Unknown)
                m_inputState.SetKey(key, true);
            break;
        }

        case SDL_EVENT_KEY_UP:
        {
            KeyCode key = SDLToKeyCode(e.key.scancode);
            if (key != KeyCode::Unknown)
                m_inputState.SetKey(key, false);
            break;
        }

        case SDL_EVENT_MOUSE_BUTTON_DOWN:
            m_inputState.SetMouseButton(SDLToMouseButton(e.button.button), true);
            break;

        case SDL_EVENT_MOUSE_BUTTON_UP:
            m_inputState.SetMouseButton(SDLToMouseButton(e.button.button), false);
            break;

        case SDL_EVENT_MOUSE_MOTION:
            m_inputState.SetMousePosition(static_cast<int>(e.motion.x), static_cast<int>(e.motion.y));
            m_inputState.AddMouseDelta(static_cast<int>(e.motion.xrel), static_cast<int>(e.motion.yrel));
            break;

        case SDL_EVENT_MOUSE_WHEEL:
            m_inputState.AddMouseWheel(e.wheel.x, e.wheel.y);
            break;

        case SDL_EVENT_FINGER_DOWN:
            m_inputState.OnTouchDown(static_cast<int64_t>(e.tfinger.fingerID), e.tfinger.x, e.tfinger.y, e.tfinger.pressure);
            break;

        case SDL_EVENT_FINGER_MOTION:
            m_inputState.OnTouchMotion(static_cast<int64_t>(e.tfinger.fingerID),
                                       e.tfinger.x,
                                       e.tfinger.y,
                                       e.tfinger.dx,
                                       e.tfinger.dy,
                                       e.tfinger.pressure);
            break;

        case SDL_EVENT_FINGER_UP:
        case SDL_EVENT_FINGER_CANCELED:
            m_inputState.OnTouchUp(static_cast<int64_t>(e.tfinger.fingerID), e.tfinger.x, e.tfinger.y);
            break;

        case SDL_EVENT_GAMEPAD_ADDED:
            tryOpenFirstGamepad();
            break;

        case SDL_EVENT_GAMEPAD_REMOVED:
            if (m_gamepad != nullptr && SDL_GetGamepadID(m_gamepad) == e.gdevice.which)
            {
                SDL_CloseGamepad(m_gamepad);
                m_gamepad = nullptr;
                tryOpenFirstGamepad();
            }
            break;

        case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
            if (m_mainWindow)
                m_mainWindow->SetShouldClose(true);
            break;

        default:
            break;
    }
}

void SDLPlatform::FinishCallbackEvents()
{
    pollGamepad();
}

void SDLPlatform::PumpEvents()
{
    m_inputState.BeginFrame();

    SDL_Event e;
    while (SDL_PollEvent(&e))
    {
        ProcessEvent(e);
    }

    pollGamepad();
}

double SDLPlatform::GetTimeSeconds() const
{
    static const double freq = static_cast<double>(SDL_GetPerformanceFrequency());
    const Uint64 counter = SDL_GetPerformanceCounter();
    return static_cast<double>(counter) / freq;
}
