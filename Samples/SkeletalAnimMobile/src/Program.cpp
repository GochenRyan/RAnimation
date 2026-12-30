#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include <fmt/base.h>

#include <Platform/PlatformConfig.h>

#if RANIM_PLATFORM_IOS
#    define SDL_MAIN_USE_CALLBACKS 1
#    include <SDL3/SDL.h>
#    include <SDL3/SDL_main.h>
#endif

#include <Application/Application.h>
#include <Behavior/BehaviorSelfTest.h>
#include <Collision/CollisionSelfTest.h>
#include <IK/IKSelfTest.h>
#include <Platform/AssetVFS.h>
#include <StateMachine/StateMachineSelfTest.h>
#include <Tools/CameraSelfTest.h>
#include <Tools/GhostReplaySelfTest.h>

using namespace RAnimation;

#if RANIM_PLATFORM_IOS

struct MobileAppHolder
{
    std::unique_ptr<Application> app;
};

SDL_AppResult SDL_AppInit(void** appstate, int argc, char* argv[])
{
    (void)argc;
    (void)argv;
    auto holder = std::make_unique<MobileAppHolder>();
    holder->app = std::make_unique<Application>();
    if (!holder->app->init(844, 390, "SkeletalAnimMobile"))
    {
        return SDL_APP_FAILURE;
    }
    std::string status;
    const std::string defaultLevel = AssetVFS::Get().GetActiveManifest().defaultLevel.empty()
                                             ? std::string("level/contact_lab.level.json")
                                             : AssetVFS::Get().GetActiveManifest().defaultLevel;
    holder->app->LoadLevelByLogicalPath(defaultLevel, status);
    *appstate = holder.release();
    return SDL_APP_CONTINUE;
}

SDL_AppResult SDL_AppEvent(void* appstate, SDL_Event* event)
{
    auto* holder = static_cast<MobileAppHolder*>(appstate);
    if (event != nullptr)
    {
        if (holder && holder->app)
        {
            holder->app->HandleCallbackEvent(*event);
        }
        if (event->type == SDL_EVENT_QUIT || event->type == SDL_EVENT_TERMINATING)
        {
            return SDL_APP_SUCCESS;
        }
    }
    return SDL_APP_CONTINUE;
}

SDL_AppResult SDL_AppIterate(void* appstate)
{
    auto* holder = static_cast<MobileAppHolder*>(appstate);
    if (!holder || !holder->app)
    {
        return SDL_APP_FAILURE;
    }
    const bool keepRunning = holder->app->StepFrame(/*pollEvents=*/false);
    holder->app->BeginCallbackFrame();
    return keepRunning ? SDL_APP_CONTINUE : SDL_APP_SUCCESS;
}

void SDL_AppQuit(void* appstate, SDL_AppResult result)
{
    (void)result;
    auto* holder = static_cast<MobileAppHolder*>(appstate);
    if (holder)
    {
        if (holder->app)
        {
            holder->app->Cleanup();
        }
        delete holder;
    }
}

#else

int main(int argc, char* argv[])
{
    SmokeTestOptions smoke;
    std::string fileServerUrl;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--selftest")
        {
            AssetVFS::Get().EnsureInitialized();
            return RunStateMachineSelfTests() + RunCollisionSelfTests() + RunBehaviorSelfTests() +
                   RunCameraSelfTests() + RunIKSelfTests() + RunGhostReplaySelfTests();
        }
        else if (arg == "--replay-selftest")
        {
            AssetVFS::Get().EnsureInitialized();
            return RunGhostReplaySelfTests();
        }
        else if (arg == "--ik-selftest")
        {
            AssetVFS::Get().EnsureInitialized();
            return RunIKSelfTests();
        }
        else if (arg == "--camera-selftest")
        {
            return RunCameraSelfTests();
        }
        else if (arg == "--file-server" && hasValue)
        {
            fileServerUrl = argv[++i];
        }
        else if (arg == "--scene" && hasValue)
        {
            smoke.scenePath = argv[++i];
        }
        else if (arg == "--eval" && hasValue)
        {
            smoke.evalMode = argv[++i];
        }
        else if (arg == "--crowd" && hasValue)
        {
            smoke.crowd = std::atoi(argv[++i]);
        }
        else if (arg == "--frames" && hasValue)
        {
            smoke.frames = std::atoi(argv[++i]);
        }
        else if (arg == "--verify")
        {
            smoke.verify = true;
        }
        else if (arg == "--fixed-dt" && hasValue)
        {
            smoke.fixedDeltaTime = static_cast<float>(std::atof(argv[++i]));
        }
        else if (arg == "--view")
        {
            smoke.viewMode = true;
        }
        else if (arg == "--mobile-ui")
        {
            smoke.mobileUi = true;
        }
        else if (arg == "--no-collision")
        {
            smoke.noCollision = true;
        }
        else if (arg == "--collision-debug-draw")
        {
            smoke.collisionDebugDraw = true;
        }
        else
        {
            fmt::print(stderr, "unknown argument '{}'\n", arg);
            return 2;
        }
    }

    if (!fileServerUrl.empty())
    {
        AssetVFS::Get().SetRemoteServer(fileServerUrl, true);
    }

    Application app;
    if (!app.init(1280, 720, "SkeletalAnimMobile (USD-Free Runtime)"))
    {
        return -1;
    }

    if (!app.ApplySmokeTestOptions(smoke))
    {
        app.Cleanup();
        return 1;
    }

    app.MainLoop();
    const bool verifyFailed = app.VerificationFailed();
    app.Cleanup();

    return verifyFailed ? 1 : 0;
}

#endif
