#include <Platform/SDL/SDLPlatform.h>
#include <Platform/SDL/SDLWindow.h>
#include <Application/Application.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>

#include <fmt/base.h>
#include <fmt/color.h>
#include <imgui.h>

#include <AnimGraph/AnimGraphAsset.h>
#include <Model/UsdSceneExporter.h>

using namespace RAnimation;

bool Application::init(unsigned int width, unsigned int height, std::string title)
{
    mPlatform = std::make_unique<SDLPlatform>();
    if (!mPlatform->Initialize())
    {
        return false;
    }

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

    mRenderer = std::make_unique<Renderer>(&nativeWindowHandle, sdlWindow);
    if (!mRenderer->Init(width, height))
    {
        return false;
    }

    if (!mUserInterface.Init(mRenderer->GetRenderData()))
    {
        return false;
    }

    // The SceneEditor performs structural edits but owns no GPU code; route its GPU needs to the
    // Renderer's services. This is the only seam where the editor and renderer meet.
    Renderer* renderer = mRenderer.get();
    mSceneEditor.SetGpuHooks(
            [renderer](const std::string& fileName) { return renderer->LoadModel(fileName); },
            [renderer](const std::shared_ptr<Model>& model) { renderer->ReleaseModel(model); },
            [renderer](const glm::vec3& point) { renderer->FocusCameraOnPoint(point); });

    // Wire Jolt static-geometry raycast into Renderer for ThirdPerson Spring Arm collision pull-in.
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

    // The character state machine is optional: a missing definition / graph only disables the agents.
    // This sample's definition (with CancelAction) lives under Assets/SkeletalAnimIK/statemachine.
    std::string controllerError;
    if (!mCharacterSystem.Init(ASSETS_SRC_DIR "/SkeletalAnimIK", controllerError))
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
            return startUiVideoExport(mp4Path, status);
        };
        ghostHooks.isExportingVideo = [this]()
        {
            return mUiVideoExport.active;
        };
        mUserInterface.SetGhostReplaySystem(&mGhostReplay, std::move(ghostHooks));
    }
    initBehavior();

    return true;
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
            // Keep Jolt body position and cached RootCapsule wireframe synced with the post-push position.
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

    // Level statics (colliders, zones, markers) on top of collision lines.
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
    // Free camera owns WASD; every other camera follows the selected instance, so the keys drive the
    // character. Text fields / hovered panels keep the keyboard (same guard as the cameras).
    const ImGuiIO& io = ImGui::GetIO();
    const bool keysFree = !io.WantCaptureKeyboard && !io.WantTextInput;
    const CameraRig& camRig = mRenderer->GetRenderData().rdCameraRig;
    const bool characterKeys = keysFree && camRig.ActiveType() != CameraType::Free;
    if (characterKeys)
    {
        // W/S forward, A/D strafe, Q/E turn (suppressed in ThirdPerson CameraRelative), Shift jog, Alt sprint,
        // Ctrl crouch, V aim (+ Up/Down pitch), Space jump, J punch (F is Follow), H hit, G weapon, K die, U interact.
        CharacterInput& input = player.input;
        const float rawY = (ImGui::IsKeyDown(ImGuiKey_W) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_S) ? 1.0f : 0.0f);
        const float rawX = (ImGui::IsKeyDown(ImGuiKey_D) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_A) ? 1.0f : 0.0f);
        const float rawTurn = (ImGui::IsKeyDown(ImGuiKey_E) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_Q) ? 1.0f : 0.0f);
        mRawPlayerMoveInput = glm::vec2(rawX, rawY);

        input.run = ImGui::IsKeyDown(ImGuiKey_LeftShift) || ImGui::IsKeyDown(ImGuiKey_RightShift);
        input.sprint = ImGui::IsKeyDown(ImGuiKey_LeftAlt) || ImGui::IsKeyDown(ImGuiKey_RightAlt);
        mPlayerFastMod = input.run || input.sprint;
        input.crouch = ImGui::IsKeyDown(ImGuiKey_LeftCtrl) || ImGui::IsKeyDown(ImGuiKey_RightCtrl);
        input.aim = ImGui::IsKeyDown(ImGuiKey_V);
        input.aimPitch = (ImGui::IsKeyDown(ImGuiKey_UpArrow) ? 1.0f : 0.0f) - (ImGui::IsKeyDown(ImGuiKey_DownArrow) ? 1.0f : 0.0f);

        const bool useCameraRelative =
                camRig.ActiveType() == CameraType::ThirdPerson &&
                camRig.thirdPerson.controlMode == ThirdPersonControlMode::CameraRelative;
        Agent* possessedAgent = useCameraRelative ? mCharacterSystem.Find(mCharacterSystem.Possessed()) : nullptr;
        const bool rootControlledByStation =
                possessedAgent != nullptr && possessedAgent->instance &&
                mIKInteractionSystem.IsControllingRoot(*possessedAgent->instance);

        if (useCameraRelative && possessedAgent != nullptr && possessedAgent->controller != nullptr && !rootControlledByStation)
        {
            // Decision 3A: suppress Q/E character turn in CameraRelative ThirdPerson mode.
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
                // Aiming (V): Strafe-lock toward camera forward while WASD moves relative to camera.
                input.hasTargetYaw = true;
                input.targetYawDeg = YawFromDirection(camFwd);
                input.targetYawRateDeg = turnRate;
            }
            else if (wishLen > 1e-4f)
            {
                // Standard action movement: smoothly orient character toward world wish direction.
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
                // Project wish direction onto the character's post-turn local basis so 8-way BlendSpace
                // matches world velocity with zero foot sliding during turns.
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
            input.turn = rawTurn;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            mJumpPressedThisFrame = true;
            command(CommandType::Jump);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_J, false))
            command(CommandType::Action, "punch");
        if (ImGui::IsKeyPressed(ImGuiKey_H, false))
            command(CommandType::Action, "hit");
        if (ImGui::IsKeyPressed(ImGuiKey_G, false))
            command(CommandType::ToggleWeapon);
        if (ImGui::IsKeyPressed(ImGuiKey_K, false))
            command(CommandType::Die);
        if (ImGui::IsKeyPressed(ImGuiKey_U, false))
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

void Application::MainLoop()
{
    if (mCollisionBench)
    {
        runCollisionBench();
        return;
    }
    std::chrono::time_point<std::chrono::steady_clock> loopStartTime = std::chrono::steady_clock::now();
    std::chrono::time_point<std::chrono::steady_clock> loopEndTime = std::chrono::steady_clock::now();
    float deltaTime = 0.0f;

    // Reflect the editor mode in the window title. Start in View (no suffix); update only on change.
    bool lastEditMode = mSceneEditor.IsEditMode();
    mPlatform->GetMainWindow()->SetTitle((mBaseTitle + (lastEditMode ? "  [edit]" : "")).c_str());

    while (!mPlatform->GetMainWindow()->ShouldClose())
    {
        if (mFrameLimit >= 0)
        {
            if (mFramesRendered > 0 && mFramesRendered % 30 == 0)
            {
                printFrameStats("frame");
            }
            if (mFramesRendered >= mFrameLimit)
            {
                printFrameStats("final");
                if (mVerifyAtEnd)
                {
                    runVerification();
                }
                if (mControllerScript)
                {
                    verifyControllerLog();
                }
                if (mBehaviorSmoke)
                {
                    verifyBehaviorSmoke();
                }
                break;
            }
        }
        if (mFixedDeltaTime > 0.0f)
        {
            deltaTime = mFixedDeltaTime;
        }

        bool frozenForGhost = false;
        tickGhostReplayPreSimulation(deltaTime, frozenForGhost);

        mRenderer->SetSize(mPlatform->GetMainWindow()->GetWidth(), mPlatform->GetMainWindow()->GetHeight());

        // Build the UI for this frame (reads renderer telemetry, reads/edits the SceneEditor) before
        // rendering, so this frame's ImguiPass draws this frame's UI. ImGui draw data is global state.
        mUserInterface.CreateFrame(mRenderer->GetRenderData(), mSceneEditor);
        mUserInterface.Render(mRenderer->GetRenderData());

        // Refresh the active camera's viewMatrix BEFORE TierScheduler::Update so frame 0 and camera
        // switch frames never classify the crowd against an identity or 1-frame-stale viewMatrix.
        mRenderer->PrepareCameraForScheduling(deltaTime, mSceneEditor.ModelData());

        if (!frozenForGhost)
        {
            // Tier scheduler runs BEFORE agents so CharacterController::ResolveNodes, AnimationSystem,
            // CollisionSystem and HybridEvalComputePass all read the same per-instance tier for this frame.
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

            // Agents: perception -> decisions -> steering -> state machines decide graph inputs & movement.
            if (mControllerScript)
            {
                checkControllerFrame(mFramesRendered);
            }
            updateAgents(deltaTime);
            tickGhostReplayPostAgents();
            if (mBehaviorSmoke)
            {
                observeBehaviorFrame(mFramesRendered);
            }

            // Iter 2/3: Contact_Lab interactions (A-tier RM, Motion Warping, local-layer slots, wall/handrail, 4-way RockFace climb & GazeTarget).
            // Pass raw unprojected WASD so 4-way RockFace climbing stays W=Up, S=Down, A=Left, D=Right regardless of camera orbit angle.
            mIKInteractionSystem.UpdatePreAnimation(deltaTime,
                                                    mSceneEditor.ModelData(),
                                                    mCollisionSystem,
                                                    mSceneEditor.IsEditMode(),
                                                    &mCharacterSystem,
                                                    mRawPlayerMoveInput,
                                                    mPlayerFastMod,
                                                    mJumpPressedThisFrame);

            // Phase 1 Collision (decision 1A): sync + root pushback BEFORE animation/IK so every character's
            // world position is final before animation and IK probes evaluate.
            updateRootCollision(deltaTime);

            // Layer 2 & 3 IK target preparation: terrain probes (A-tier every frame, B-tier every N frames),
            // pelvis offset smoothing, Look-At target blackboard fill. Zero work on C-tier.
            mIKSystem.PrepareTargets(deltaTime,
                                     mSceneEditor.ModelData(),
                                     mCollisionSystem,
                                     mRenderer->GetRenderData().rdCameraRig);
            mIKInteractionSystem.ApplyTargetsPreEval(mSceneEditor.ModelData());

            // Single-pass animation evaluation: CPU-authoritative A-tier populates mCpuPose once; GPU B/C stay on GPU.
            mAnimationSystem.Update(deltaTime, mSceneEditor.ModelData());

            // Iter 2: Update hand-attached dynamic props (Cup / Case) from this frame's clean A-tier CPU pose.
            mIKInteractionSystem.UpdateAttachedProps(mSceneEditor.ModelData());

            // Capture clean A-tier CPU pose into Ghost & Replay rolling buffer / active track.
            tickGhostReplayPostAnimation(deltaTime);

            // Phase 2 Collision: update A-tier PerBone compound shapes from the clean mCpuPose (zero re-eval)
            // and rebuild collision + level static debug lines.
            updatePerBoneCollision();
        }
        else
        {
            // Keep debug lines clean while frozen so ghost trails stay crisp.
            mSceneEditor.ModelData().miDebugLines.Clear();
            if (mSceneEditor.ModelData().miShowLevelStatics)
            {
                for (const StaticLayer& layer : mSceneEditor.ModelData().miStaticLayers)
                {
                    AppendLevelStaticsLines(layer.statics, mSceneEditor.ModelData().miDebugLines);
                }
            }
        }

        // Finalize the active camera from this frame's ImGui input + post-animation follow target (head bone).
        mRenderer->UpdateActiveCamera(deltaTime, mSceneEditor.ModelData());

        // Draw tier visuals, distance rings & IK debug overlays AFTER UpdateActiveCamera.
        {
            ModelAndInstanceData& scene = mSceneEditor.ModelData();
            scene.miXRayDebugLines.Clear();
            mTierScheduler.AppendDebugLines(scene, mRenderer->GetRenderData().rdCameraRig, scene.miDebugLines);
            mIKSystem.BuildDebugLines(scene.miDebugLines, scene.miXRayDebugLines, scene);
            mIKInteractionSystem.BuildDebugLines(scene.miDebugLines, scene);
        }

        // Build multi-frame ghost mesh list, key-bone trails, and queue any PNG/video frame capture.
        tickGhostReplayPreDraw();

        if (!mRenderer->Draw(deltaTime, mSceneEditor.ModelData()))
        {
            break;
        }
        if (tickGhostReplayPostDraw())
        {
            break;
        }
        // Checkpoint save / load requests run here, when every system is in a consistent state (§8.4).
        updateBehaviorFrameEnd();
        ++mFramesRendered;

        const bool editMode = mSceneEditor.IsEditMode();
        if (editMode != lastEditMode)
        {
            mPlatform->GetMainWindow()->SetTitle((mBaseTitle + (editMode ? "  [edit]" : "")).c_str());
            lastEditMode = editMode;
        }

        mPlatform->PumpEvents();

        /* calculate the time we needed for the current frame, feed it to the next draw() call */
        loopEndTime = std::chrono::steady_clock::now();

        /* delta time in seconds */
        deltaTime = std::chrono::duration_cast<std::chrono::microseconds>(loopEndTime - loopStartTime).count() /
                    1'000'000.0f;

        loopStartTime = loopEndTime;
    }
}

void Application::Cleanup()
{
    if (mRenderer)
    {
        // Order matters: the device must stay alive while the UI and the scene's models release their
        // GPU resources. The Renderer tears down its own device last.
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
