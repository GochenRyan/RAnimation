#include <SDL3/SDL.h>
#include <Platform/PlatformConfig.h>
#include <Platform/SDL/SDLPlatform.h>
#include <Platform/SDL/SDLWindow.h>
#include <Application/Application.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <thread>

#include <fmt/base.h>
#include <fmt/color.h>
#include <fmt/format.h>
#include <imgui.h>

#include <AnimGraph/AnimGraphAsset.h>
#include <Model/UsdSceneExporter.h>
#include <Platform/AssetVFS.h>

using namespace RAnimation;

bool Application::init(unsigned int width, unsigned int height, std::string title)
{
    mPlatform = std::make_unique<SDLPlatform>();
    if (!mPlatform->Initialize())
    {
        return false;
    }

    // Attempt quick non-blocking manifest probe against PC File Server (silently falls back to offline bundle).
    std::string syncMsg;
    AssetVFS::Get().SyncRemoteManifest(500, &syncMsg);
    fmt::print("AssetVFS startup: {}\n", syncMsg);

    mBaseTitle = title;

    WindowDesc windowDesc{};
    windowDesc.width = width;
    windowDesc.height = height;
    windowDesc.title = title;
    windowDesc.resizable = true;
    windowDesc.highDPI = true;
    windowDesc.maximized = false;

    IWindow* window = mPlatform->CreateWindow(windowDesc);
    if (!window)
    {
        return false;
    }

    NativeWindowHandle nativeWindowHandle = window->GetNativeHandle();
    SDL_Window* sdlWindow = nullptr;
    if (auto* sdlPlatformWindow = dynamic_cast<SDLWindow*>(window))
    {
        sdlWindow = sdlPlatformWindow->GetSDLHandle();
    }

    const unsigned int initPxW = static_cast<unsigned int>(std::max(1, window->GetPixelWidth()));
    const unsigned int initPxH = static_cast<unsigned int>(std::max(1, window->GetPixelHeight()));

    mRenderer = std::make_unique<Renderer>(&nativeWindowHandle, sdlWindow);
    if (!mRenderer->Init(initPxW, initPxH))
    {
        return false;
    }

    const float initScaleX = window->GetWidth() > 0
                                     ? static_cast<float>(initPxW) / static_cast<float>(window->GetWidth())
                                     : 1.0f;
    const float initScaleY = window->GetHeight() > 0
                                     ? static_cast<float>(initPxH) / static_cast<float>(window->GetHeight())
                                     : 1.0f;
    mPlatform->SetUiCoordinateScale(initScaleX, initScaleY);
    mRenderer->SetUiCoordinateScale(initScaleX, initScaleY);

    if (!mUserInterface.Init(mRenderer->GetRenderData()))
    {
        return false;
    }

    Renderer* renderer = mRenderer.get();
    mSceneEditor.SetGpuHooks(
            [renderer](const std::string& fileName) { return renderer->LoadModel(fileName); },
            [renderer](const std::shared_ptr<Model>& model) { renderer->ReleaseModel(model); },
            [renderer](const glm::vec3& point) { renderer->FocusCameraOnPoint(point); });

    mRenderer->SetCameraOcclusionQuery([this](const glm::vec3& from, const glm::vec3& to, float& outFraction) -> bool
    {
        if (!mCollisionSystem.IsInitialized() || !mCollisionSystem.GetSettings().enabled)
        {
            return false;
        }
        TerrainRayHit hit;
        if (mCollisionSystem.RayCastTerrain(from, to, hit, false))
        {
            outFraction = hit.fraction;
            return true;
        }
        return false;
    });

    std::string colErr;
    if (!mCollisionSystem.Init(1024, CollisionThreadingPolicy{}, colErr))
    {
        fmt::print(stderr, fg(fmt::color::yellow), "CollisionSystem disabled: {}\n", colErr);
    }

    std::string controllerError;
    if (!mCharacterSystem.Init("", controllerError))
    {
        fmt::print(stderr, fg(fmt::color::yellow), "CharacterSystem disabled: {}\n", controllerError);
    }
    mUserInterface.SetCharacterSystem(&mCharacterSystem);
    mUserInterface.SetCollisionSystem(&mCollisionSystem);
    mUserInterface.SetIKSystem(&mIKSystem);
    mUserInterface.SetIKInteractionSystem(&mIKInteractionSystem);

    {
        GhostReplayHooks ghostHooks{};
        ghostHooks.startRecording = [this](const std::string& name, std::string& status)
        {
            return startGhostRecording(name, status);
        };
        ghostHooks.stopRecording = [this](std::string& status)
        {
            stopGhostRecording(status);
        };
        ghostHooks.startReplay = [this](std::string& status)
        {
            return startGhostReplay(status);
        };
        ghostHooks.stopReplay = [this](bool enterFrozen, std::string& status)
        {
            stopGhostReplay(enterFrozen, status);
        };
        ghostHooks.capturePng = [this](const std::string& pngPath)
        {
            if (mRenderer)
            {
                mRenderer->RequestFrameCapture(pngPath, false);
            }
        };
        ghostHooks.exportVideo = [this](const std::string& mp4Path, std::string& status)
        {
#if RANIM_PLATFORM_IOS
            (void)mp4Path;
            status = "MP4 export is desktop-only; use Upload Replay to PC";
            return false;
#else
            return startUiVideoExport(mp4Path, status);
#endif
        };
        ghostHooks.isExportingVideo = [this]() { return mUiVideoExport.active; };
        ghostHooks.uploadLatestReplayToPc = [this](std::string& status)
        {
            return UploadLatestReplayToPc(status);
        };
        mUserInterface.SetGhostReplaySystem(&mGhostReplay, std::move(ghostHooks));
    }

    {
        MobileUiHooks mobileHooks{};
        mobileHooks.loadLevel = [this](const std::string& levelPath, std::string& status)
        {
            return LoadLevelByLogicalPath(levelPath, status);
        };
        mobileHooks.syncAndReloadRemote = [this](std::string& status)
        {
            return SyncRemoteAndReload(status);
        };
        mobileHooks.setResolutionScale = [this](float scale)
        {
            mResolutionScale = std::clamp(scale, 0.5f, 1.0f);
        };
        mobileHooks.setTargetFps = [this](int fps)
        {
            mTargetFps = (fps >= 100) ? 120 : 60;
#if RANIM_PLATFORM_IOS
            SDL_SetHint(SDL_HINT_MAIN_CALLBACK_RATE, mTargetFps >= 100 ? "120" : "60");
#endif
        };
        mobileHooks.spawnCrowd = [this](int count)
        {
            SpawnCrowdNpcs(count);
        };
        mobileHooks.getCurrentLevelName = [this]() -> std::string
        {
            if (mCurrentScenePath.empty()) return "Empty";
            std::string name = std::filesystem::path(mCurrentScenePath).stem().generic_string();
            if (name.size() > 6 && name.compare(name.size() - 6, 6, ".level") == 0)
            {
                name.erase(name.size() - 6);
            }
            return name;
        };
        mUserInterface.SetMobileHooks(std::move(mobileHooks));
    }

    initBehavior();
#if RANIM_PLATFORM_IOS
    mDevBridge.Start();
#else
    if (const char* enableBridge = std::getenv("RANIM_ENABLE_DEV_BRIDGE");
        enableBridge != nullptr && enableBridge[0] != '\0' && std::string(enableBridge) != "0")
    {
        mDevBridge.Start();
    }
#endif
    return true;
}

bool Application::LoadLevelByLogicalPath(const std::string& levelLogicalPath, std::string& outStatus)
{
    ImportedScene imported{};
    if (!ImportSceneFromUsd(levelLogicalPath, imported))
    {
        outStatus = fmt::format("Failed to load '{}'", levelLogicalPath);
        return false;
    }

    if (mRenderer) mRenderer->WaitIdle();
    mGhostReplay.Reset();
    mIKSystem.ResetRuntimeState();
    mIKInteractionSystem.Reset(&mSceneEditor.ModelData());
    mCharacterSystem.Clear();
    mSceneEditor.ClearForLoad();

    const SceneEditor::ImportResult importRes = mSceneEditor.ImportScene(imported);
    if (importRes.instances == 0 && importRes.staticLayers == 0)
    {
        outStatus = fmt::format("SceneEditor::ImportScene loaded nothing for '{}'", levelLogicalPath);
        return false;
    }

    mCurrentScenePath = levelLogicalPath;
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    scene.miResetTierScheduler = true;
    mSceneEditor.SetMode(Editor::Mode::View); // Mobile runtime always starts in View mode (Decision 1A)

    mCharacterSystem.SyncFromScene(scene);
    mIKInteractionSystem.SyncStationsFromScene(scene);

    // Ensure a character is possessed and followed in ThirdPerson camera.
    EntityId possessed = mCharacterSystem.Possessed();
    int followIdx = -1;
    if (possessed == kInvalidEntityId)
    {
        for (size_t i = 0; i < scene.miModelInstances.size(); ++i)
        {
            if (scene.IsCharacterInstance(scene.miModelInstances[i].get()))
            {
                possessed = scene.miModelInstances[i]->GetEntityId();
                mCharacterSystem.Possess(possessed);
                followIdx = static_cast<int>(i);
                break;
            }
        }
    }
    else
    {
        for (size_t i = 0; i < scene.miModelInstances.size(); ++i)
        {
            if (scene.miModelInstances[i] && scene.miModelInstances[i]->GetEntityId() == possessed)
            {
                followIdx = static_cast<int>(i);
                break;
            }
        }
    }

    CameraRig& rig = mRenderer->GetRenderData().rdCameraRig;
    rig = imported.camera;
    if (followIdx >= 0)
    {
        scene.miSelectedInstance = followIdx;
        scene.miFollowInstance = followIdx;
        rig.active = static_cast<int>(CameraType::ThirdPerson);
        rig.thirdPerson.controlMode = ThirdPersonControlMode::CameraRelative;
        rig.thirdPerson.distance = std::clamp(rig.thirdPerson.distance, 2.5f, 6.0f);
        if (Agent* ag = mCharacterSystem.Find(possessed); ag && ag->controller)
        {
            rig.thirdPerson.AlignBehindCharacter(ag->controller->Motion().yawDeg);
        }
    }

    outStatus = fmt::format("Loaded '{}' ({} inst)", levelLogicalPath, scene.miModelInstances.size());
    fmt::print("SkeletalAnimMobile: {}\n", outStatus);
    return true;
}

bool Application::SyncRemoteAndReload(std::string& outStatus)
{
    std::string syncMsg;
    const bool ok = AssetVFS::Get().SyncRemoteManifest(800, &syncMsg);
    if (!ok)
    {
        outStatus = syncMsg;
        return false;
    }
    const std::string targetLevel =
            mCurrentScenePath.empty() ? AssetVFS::Get().GetActiveManifest().defaultLevel : mCurrentScenePath;
    std::string loadMsg;
    if (!LoadLevelByLogicalPath(targetLevel, loadMsg))
    {
        outStatus = syncMsg + " | " + loadMsg;
        return false;
    }
    outStatus = syncMsg + " | Reloaded!";
    return true;
}

bool Application::UploadLatestReplayToPc(std::string& outStatus)
{
    const std::string baseName =
            mGhostReplay.ActiveClip().name.empty() ? "mobile_replay" : mGhostReplay.ActiveClip().name;
    const std::string jsonRel = "Replays/" + baseName + ".replay.json";
    const std::string posesRel = "Replays/" + baseName + ".poses.bin";
    const std::string jsonLocal = AssetVFS::Get().ResolveWritablePath(jsonRel);
    const std::string posesLocal = AssetVFS::Get().ResolveWritablePath(posesRel);

    std::string err;
    bool savedAny = false;
    if (mGhostReplay.HasActiveClip())
    {
        if (!GhostReplaySystem::SaveReplayJson(jsonLocal, mGhostReplay.ActiveClip(), err))
        {
            outStatus = "Save replay failed: " + err;
            return false;
        }
        savedAny = true;
    }
    if (!mGhostReplay.ActivePoses().Empty())
    {
        if (!GhostReplaySystem::SavePosesBin(posesLocal, mGhostReplay.ActivePoses(), err))
        {
            outStatus = "Save poses failed: " + err;
            return false;
        }
        savedAny = true;
    }
    if (!savedAny)
    {
        outStatus = "No recorded replay or frozen track to upload.";
        return false;
    }

    std::string uploadMsg;
    if (mGhostReplay.HasActiveClip())
    {
        if (!AssetVFS::Get().UploadFileToServer(jsonLocal, baseName + ".replay.json", uploadMsg))
        {
            outStatus = "Saved locally (" + jsonLocal + ") | " + uploadMsg;
            return false;
        }
    }
    if (!mGhostReplay.ActivePoses().Empty())
    {
        std::string posesMsg;
        if (!AssetVFS::Get().UploadFileToServer(posesLocal, baseName + ".poses.bin", posesMsg))
        {
            outStatus = uploadMsg + " | poses failed: " + posesMsg;
            return false;
        }
        uploadMsg = posesMsg;
    }
    outStatus = "Uploaded " + baseName + " (.replay.json + .poses.bin) -> PC!";
    return true;
}

void Application::SpawnCrowdNpcs(int count)
{
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    std::shared_ptr<Model> charModel;
    for (const auto& inst : scene.miModelInstances)
    {
        if (inst && scene.IsCharacterInstance(inst.get()))
        {
            charModel = inst->GetModel();
            break;
        }
    }
    if (!charModel || count <= 0) return;

    const int cols = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
    const float spacing = 1.6f;
    const size_t clipCount = std::max<size_t>(1, charModel->GetAnimClips().size());
    std::vector<InstanceSettings> crowdSettings;
    crowdSettings.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i)
    {
        InstanceSettings s{};
        const int r = i / cols;
        const int c = i % cols;
        s.mWorldPosition = glm::vec3((c - cols * 0.5f) * spacing, 0.0f, -6.0f - r * spacing);
        s.mAnimClipNr = static_cast<unsigned int>((i * 7) % clipCount);
        s.mAnimPhase = static_cast<float>((i * 37) % 100) / 100.0f;
        crowdSettings.push_back(s);
    }
    mSceneEditor.AddInstances(charModel, crowdSettings, "Spawn Crowd");
}

void Application::updateRootCollision(float deltaTime)
{
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    if (!mCollisionSystem.IsInitialized() || !mCollisionSystem.GetSettings().enabled)
    {
        return;
    }
    mCollisionSystem.SyncStatics(scene);
    mCollisionSystem.Sync(scene);
    mCollisionSystem.UpdateRootBodies(scene);
    mCollisionSystem.Step(deltaTime);
    const std::span<const CollisionPush> pushes = mCollisionSystem.Resolve();
    if (mCollisionSystem.GetSettings().pushApart)
    {
        for (const CollisionPush& push : pushes)
        {
            ModelInstance* instance = mCollisionSystem.InstanceForSlot(push.slot);
            if (instance == nullptr || mIKInteractionSystem.IsControllingRoot(*instance))
            {
                continue;
            }
            if (Agent* agent = mCharacterSystem.FindByInstance(instance))
            {
                mCharacterSystem.ApplyPush(*agent, push.delta);
            }
            else
            {
                InstanceSettings s = instance->GetInstanceSettings();
                s.mWorldPosition += push.delta;
                instance->SetInstanceSettings(s);
            }
            mCollisionSystem.SyncPushedInstance(instance, push.delta);
        }
    }
}

void Application::updatePerBoneCollision()
{
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    if (mCollisionSystem.IsInitialized() && mCollisionSystem.GetSettings().enabled)
    {
        mCollisionSystem.UpdatePerBoneBodies(scene);
        mCollisionSystem.BuildDebugLines(scene.miDebugLines);
    }
    else
    {
        scene.miDebugLines.Clear();
    }

    if (scene.miShowLevelStatics)
    {
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            AppendLevelStaticsLines(layer.statics, scene.miDebugLines);
        }
    }
}

void Application::updateCharacterInput(float deltaTime)
{
    PlayerInputBuffer& player = mCharacterSystem.PlayerInput();
    player.input = CharacterInput{};
    mRawPlayerMoveInput = glm::vec2(0.0f);
    mPlayerFastMod = false;
    mJumpPressedThisFrame = false;
    mStationInteractPressedThisFrame = false;
    if (mGhostReplay.Mode() == ReplayMode::Replaying)
    {
        player.commands.clear();
        return;
    }
    if (mCharacterSystem.Possessed() == kInvalidEntityId)
    {
        player.commands.clear();
        return;
    }

    const auto command = [&player](CommandType type, const char* montage = "")
    {
        IntentCommand c;
        c.type = type;
        c.montage = montage;
        player.commands.push_back(c);
    };

    const GameplayInputSnapshot& gi = mRemoteInput.active ? mRemoteInput.snapshot : mUserInterface.LastGameplayInput();
    const CameraRig& camRig = mRenderer->GetRenderData().rdCameraRig;
    const bool characterControlActive = camRig.ActiveType() != CameraType::Free;

    if (characterControlActive)
    {
        CharacterInput& input = player.input;
        const float rawX = gi.moveVec.x;
        const float rawY = gi.moveVec.y;
        mRawPlayerMoveInput = glm::vec2(rawX, rawY);

        input.run = gi.run;
        input.sprint = gi.sprint;
        mPlayerFastMod = input.run || input.sprint;
        input.crouch = gi.crouch;
        input.aim = gi.aim;
        input.aimPitch = gi.aimPitch;

        const bool useCameraRelative =
                camRig.ActiveType() == CameraType::ThirdPerson &&
                camRig.thirdPerson.controlMode == ThirdPersonControlMode::CameraRelative;
        Agent* possessedAgent = useCameraRelative ? mCharacterSystem.Find(mCharacterSystem.Possessed()) : nullptr;
        const bool rootControlledByStation =
                possessedAgent != nullptr && possessedAgent->instance &&
                mIKInteractionSystem.IsControllingRoot(*possessedAgent->instance);

        if (useCameraRelative && possessedAgent != nullptr && possessedAgent->controller != nullptr && !rootControlledByStation)
        {
            input.turn = 0.0f;

            const glm::vec3 camFwd = camRig.thirdPerson.HorizontalForward();
            const glm::vec3 camRight = glm::normalize(glm::cross(camFwd, glm::vec3(0.0f, 1.0f, 0.0f)));
            const glm::vec3 wishRaw = camFwd * rawY + camRight * rawX;
            const float wishLen = glm::length(wishRaw);

            const float curYaw = possessedAgent->controller->Motion().yawDeg;
            float projectedYaw = curYaw;
            const float turnRate = std::max(60.0f, camRig.thirdPerson.characterTurnRateDeg);

            if (input.aim)
            {
                input.hasTargetYaw = true;
                input.targetYawDeg = YawFromDirection(camFwd);
                input.targetYawRateDeg = turnRate;
            }
            else if (wishLen > 1e-4f)
            {
                input.hasTargetYaw = true;
                input.targetYawDeg = YawFromDirection(wishRaw / wishLen);
                input.targetYawRateDeg = turnRate;
            }

            if (input.hasTargetYaw)
            {
                const float errDeg = WrapDeltaDeg(input.targetYawDeg, curYaw);
                const float maxStep = turnRate * std::max(0.0f, deltaTime);
                projectedYaw = curYaw + std::clamp(errDeg, -maxStep, maxStep);
            }

            if (wishLen > 1e-4f)
            {
                const glm::vec3 wishDir = wishRaw / wishLen;
                const glm::vec3 charFwd = ForwardFromYaw(projectedYaw);
                const glm::vec3 charRight = RightFromYaw(projectedYaw);
                const float clampedMag = std::min(1.0f, wishLen);
                input.moveY = glm::dot(wishDir, charFwd) * clampedMag;
                input.moveX = glm::dot(wishDir, charRight) * clampedMag;
            }
        }
        else
        {
            input.moveY = rawY;
            input.moveX = rawX;
            input.turn = gi.manualTurn;
        }

        if (gi.jumpPressed)
        {
            mJumpPressedThisFrame = true;
            command(CommandType::Jump);
        }
        if (gi.punchPressed) command(CommandType::Action, "punch");
        if (gi.hitPressed) command(CommandType::Action, "hit");
        if (gi.weaponPressed) command(CommandType::ToggleWeapon);
        if (gi.diePressed) command(CommandType::Die);
        if (gi.interactPressed)
        {
            bool handledByStation = false;
            if (!mSceneEditor.IsEditMode())
            {
                if (std::shared_ptr<ModelInstance> inst = mSceneEditor.FindEntity(mCharacterSystem.Possessed()))
                {
                    handledByStation = mIKInteractionSystem.TriggerNearestStation(*inst, -1.0f, &mCollisionSystem);
                }
            }
            if (handledByStation)
            {
                mStationInteractPressedThisFrame = true;
            }
            else
            {
                command(CommandType::Interact);
            }
        }
    }

    if (mGhostReplay.Mode() == ReplayMode::Recording)
    {
        mGhostReplay.RecordInputFrame(player.input,
                                      mRawPlayerMoveInput,
                                      player.commands,
                                      mStationInteractPressedThisFrame);
    }
}

void Application::HandleCallbackEvent(const SDL_Event& e)
{
    if (mPlatform)
    {
        mPlatform->ProcessEvent(e);
    }
    if (e.type == SDL_EVENT_WILL_ENTER_BACKGROUND)
    {
        // Drain in-flight Metal/Vulkan command buffers before iOS suspends GPU execution.
        if (mRenderer)
        {
            mRenderer->WaitIdle();
        }
        mDevBridge.SetPaused(true);
    }
    else if (e.type == SDL_EVENT_DID_ENTER_FOREGROUND)
    {
        mDevBridge.SetPaused(false);
    }
}

void Application::BeginCallbackFrame()
{
    if (mPlatform)
    {
        mPlatform->GetInputState().BeginFrame();
    }
}

bool Application::StepFrame(bool pollEvents)
{
    if (!mPlatform || !mPlatform->GetMainWindow() || mPlatform->GetMainWindow()->ShouldClose())
    {
        return false;
    }

    // Sync UI coordinate scale BEFORE PumpEvents so frame-0 and resolutionScale changes have zero 1-frame mouse lag.
    if (IWindow* preWin = mPlatform->GetMainWindow())
    {
        const unsigned int prePxW =
                static_cast<unsigned int>(std::max(1.0f, std::round(preWin->GetPixelWidth() * mResolutionScale)));
        const unsigned int prePxH =
                static_cast<unsigned int>(std::max(1.0f, std::round(preWin->GetPixelHeight() * mResolutionScale)));
        const float preScaleX =
                preWin->GetWidth() > 0 ? static_cast<float>(prePxW) / static_cast<float>(preWin->GetWidth()) : 1.0f;
        const float preScaleY =
                preWin->GetHeight() > 0 ? static_cast<float>(prePxH) / static_cast<float>(preWin->GetHeight()) : 1.0f;
        mPlatform->SetUiCoordinateScale(preScaleX, preScaleY);
    }

    if (pollEvents)
    {
        mPlatform->PumpEvents();
    }
    else
    {
        mPlatform->FinishCallbackEvents();
    }
    if (mPlatform->GetMainWindow()->ShouldClose())
    {
        return false;
    }

    // iOS background safety: never submit GPU/Metal commands while suspended in background.
    // On iOS, return immediately without sleeping the UIKit main thread.
    if (mPlatform->IsBackgrounded())
    {
#if !RANIM_PLATFORM_IOS
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
#endif
        return true;
    }

    const double nowSec = mPlatform->GetTimeSeconds();
    float deltaTime = 1.0f / 60.0f;
    if (mFrameClockInitialized)
    {
        deltaTime = static_cast<float>(std::clamp(nowSec - mLastFrameTimeSec, 0.0005, 0.1));
    }
    mLastFrameTimeSec = nowSec;
    mFrameClockInitialized = true;

    if (mFrameLimit >= 0)
    {
        if (mFramesRendered > 0 && mFramesRendered % 30 == 0)
        {
            printFrameStats("frame");
        }
        if (mFramesRendered >= mFrameLimit)
        {
            printFrameStats("final");
            if (mVerifyAtEnd) runVerification();
            if (mControllerScript) verifyControllerLog();
            if (mBehaviorSmoke) verifyBehaviorSmoke();
            return false;
        }
    }
    if (mFixedDeltaTime > 0.0f)
    {
        deltaTime = mFixedDeltaTime;
    }

    bool frozenForGhost = false;
    tickGhostReplayPreSimulation(deltaTime, frozenForGhost);

    IWindow* win = mPlatform->GetMainWindow();
    const unsigned int pxW = static_cast<unsigned int>(std::max(1.0f, std::round(win->GetPixelWidth() * mResolutionScale)));
    const unsigned int pxH = static_cast<unsigned int>(std::max(1.0f, std::round(win->GetPixelHeight() * mResolutionScale)));
    const float uiScaleX = win->GetWidth() > 0 ? static_cast<float>(pxW) / static_cast<float>(win->GetWidth()) : 1.0f;
    const float uiScaleY = win->GetHeight() > 0 ? static_cast<float>(pxH) / static_cast<float>(win->GetHeight()) : 1.0f;
    mPlatform->SetUiCoordinateScale(uiScaleX, uiScaleY);
    mRenderer->SetUiCoordinateScale(uiScaleX, uiScaleY);
    mRenderer->SetSize(pxW, pxH);
    mUserInterface.SetWindowMetrics(win);

    // Build mobile HUD + drawer + touch controls and collect Layer-3 GameplayInputSnapshot.
    tickDevBridgePreFrame();
    mUserInterface.CreateFrame(mRenderer->GetRenderData(), mSceneEditor, mPlatform->GetInputState(), deltaTime);
    mUserInterface.Render(mRenderer->GetRenderData());

    // Push unified touch/gamepad (or remote test override) camera & pick inputs into Renderer.
    const GameplayInputSnapshot& gi = mRemoteInput.active ? mRemoteInput.snapshot : mUserInterface.LastGameplayInput();
    {
        CameraInput extCam{};
        extCam.mouseDelta = gi.cameraOrbitDelta;
        extCam.lookActive = gi.cameraOrbitActive;
        extCam.scroll = gi.cameraZoomDelta;
        if (mRenderer->GetRenderData().rdCameraRig.ActiveType() == CameraType::Free)
        {
            extCam.moveForward = gi.moveVec.y;
            extCam.moveRight = gi.moveVec.x;
        }
        mRenderer->SetExternalCameraInput(extCam);
        if (gi.pickTapPressed)
        {
            // TouchControlsOverlay already operates in 1:1 framebuffer pixel coordinates.
            const uint32_t pickX = static_cast<uint32_t>(std::clamp(gi.pickTapLogicalPos.x, 0.0f, static_cast<float>(pxW - 1)));
            const uint32_t pickY = static_cast<uint32_t>(std::clamp(gi.pickTapLogicalPos.y, 0.0f, static_cast<float>(pxH - 1)));
            mRenderer->RequestPickPixel(pickX, pickY);
        }
    }

    mRenderer->PrepareCameraForScheduling(deltaTime, mSceneEditor.ModelData());

    if (!frozenForGhost)
    {
        {
            if (mSceneEditor.ModelData().miResetTierScheduler)
            {
                mIKSystem.ResetRuntimeState();
                mIKInteractionSystem.Reset(&mSceneEditor.ModelData());
            }
            const RRenderData& rd = mRenderer->GetRenderData();
            const float aspect = rd.rdOutputResolution.y > 0
                                         ? static_cast<float>(rd.rdOutputResolution.x) /
                                                   static_cast<float>(rd.rdOutputResolution.y)
                                         : 16.0f / 9.0f;
            mTierScheduler.Update(deltaTime,
                                  mSceneEditor.ModelData(),
                                  rd.rdCameraRig,
                                  aspect,
                                  &mCharacterSystem,
                                  mCollisionSystem.GetSettings().mode);
        }

        if (mControllerScript) checkControllerFrame(mFramesRendered);
        updateAgents(deltaTime);
        tickGhostReplayPostAgents();
        if (mBehaviorSmoke) observeBehaviorFrame(mFramesRendered);

        mIKInteractionSystem.UpdatePreAnimation(deltaTime,
                                                mSceneEditor.ModelData(),
                                                mCollisionSystem,
                                                mSceneEditor.IsEditMode(),
                                                &mCharacterSystem,
                                                mRawPlayerMoveInput,
                                                mPlayerFastMod,
                                                mJumpPressedThisFrame);

        updateRootCollision(deltaTime);

        mIKSystem.PrepareTargets(deltaTime,
                                 mSceneEditor.ModelData(),
                                 mCollisionSystem,
                                 mRenderer->GetRenderData().rdCameraRig);
        mIKInteractionSystem.ApplyTargetsPreEval(mSceneEditor.ModelData());

        mAnimationSystem.Update(deltaTime, mSceneEditor.ModelData());
        mIKInteractionSystem.UpdateAttachedProps(mSceneEditor.ModelData());
        tickGhostReplayPostAnimation(deltaTime);
        updatePerBoneCollision();
    }
    else
    {
        mSceneEditor.ModelData().miDebugLines.Clear();
        if (mSceneEditor.ModelData().miShowLevelStatics)
        {
            for (const StaticLayer& layer : mSceneEditor.ModelData().miStaticLayers)
            {
                AppendLevelStaticsLines(layer.statics, mSceneEditor.ModelData().miDebugLines);
            }
        }
    }

    mRenderer->UpdateActiveCamera(deltaTime, mSceneEditor.ModelData());

    {
        ModelAndInstanceData& scene = mSceneEditor.ModelData();
        scene.miXRayDebugLines.Clear();
        mTierScheduler.AppendDebugLines(scene, mRenderer->GetRenderData().rdCameraRig, scene.miDebugLines);
        mIKSystem.BuildDebugLines(scene.miDebugLines, scene.miXRayDebugLines, scene);
        mIKInteractionSystem.BuildDebugLines(scene.miDebugLines, scene);
    }

    tickGhostReplayPreDraw();

    if (!mRenderer->Draw(deltaTime, mSceneEditor.ModelData()))
    {
        return false;
    }
    if (tickGhostReplayPostDraw())
    {
        return false;
    }
    updateBehaviorFrameEnd();
    tickDevBridgePostFrame();
    ++mFramesRendered;

    // Gentle frame pacing on desktop when VSync is off; on iOS CADisplayLink paces SDL_AppIterate natively.
#if !RANIM_PLATFORM_IOS
    if (mFixedDeltaTime <= 0.0f && mTargetFps > 0 && mFrameLimit < 0)
    {
        const double targetSec = 1.0 / static_cast<double>(mTargetFps);
        const double elapsedSec = mPlatform->GetTimeSeconds() - nowSec;
        if (elapsedSec + 0.001 < targetSec)
        {
            std::this_thread::sleep_for(std::chrono::duration<double>(targetSec - elapsedSec - 0.0005));
        }
    }
#endif

    return true;
}

void Application::MainLoop()
{
    if (mCollisionBench)
    {
        runCollisionBench();
        return;
    }

    // Auto-load default level (Contact Lab) when launched interactively without --scene (Decision 1A).
    if (mCurrentScenePath.empty() && mSceneEditor.ModelData().miModelInstances.empty())
    {
        std::string status;
        const std::string defaultLevel = AssetVFS::Get().GetActiveManifest().defaultLevel.empty()
                                                 ? std::string("level/contact_lab.level.json")
                                                 : AssetVFS::Get().GetActiveManifest().defaultLevel;
        LoadLevelByLogicalPath(defaultLevel, status);
    }

    while (StepFrame())
    {
    }
}

void Application::Cleanup()
{
    mDevBridge.Stop();
    if (mRenderer)
    {
        mRenderer->FlushFrameCaptures();
        mRenderer->WaitIdle();
        mCollisionSystem.Shutdown();
        mCharacterSystem.Clear();
        mUserInterface.Cleanup(mRenderer->GetRenderData());
        mSceneEditor.ReleaseAllGpuResources();
        mRenderer->Cleanup();
        mRenderer.reset();
    }

    if (mPlatform)
    {
        mPlatform->Shutdown();
        mPlatform.reset();
    }
}
