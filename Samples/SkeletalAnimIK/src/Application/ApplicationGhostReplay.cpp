// Application: Ghosting (Onion-Skinning), Instant Replay, Deterministic Input Replay,
// A/B Baseline Comparison, PNG/MP4 Capture, and Agent CLI Runner.

#include <Application/Application.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <fmt/base.h>
#include <fmt/color.h>
#include <fmt/format.h>

#include <Agent/CharacterSystem.h>
#include <Agent/PlayerBrain.h>
#include <Controls/CharacterController.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>

using namespace RAnimation;

namespace
{
    std::string ResolveScenePath(const std::string& rawPath)
    {
        if (rawPath.empty())
        {
            return {};
        }
        if (std::filesystem::exists(rawPath))
        {
            return rawPath;
        }
        const std::filesystem::path assetsCandidate = std::filesystem::path(ASSETS_SRC_DIR) / rawPath;
        if (std::filesystem::exists(assetsCandidate))
        {
            return assetsCandidate.string();
        }
        const std::filesystem::path repoCandidate = std::filesystem::path(ASSETS_SRC_DIR).parent_path() / rawPath;
        if (std::filesystem::exists(repoCandidate))
        {
            return repoCandidate.string();
        }
        return rawPath;
    }

    GhostStyle ParseGhostStyle(const std::string& s)
    {
        if (s == "wireframe" || s == "wire") return GhostStyle::Wireframe;
        if (s == "both" || s == "rim+wireframe" || s == "rim_wireframe") return GhostStyle::RimAndWireframe;
        return GhostStyle::Rim;
    }

    ReplayCameraPreset MakeLookAtPreset(const std::string& name,
                                        const glm::vec3& eye,
                                        const glm::vec3& target,
                                        float fov = 50.0f)
    {
        ReplayCameraPreset p{};
        p.name = name;
        p.position = eye;
        p.fov = fov;
        p.frame = -1;
        const glm::vec3 dir = glm::normalize(target - eye);
        p.pitchDeg = glm::degrees(std::asin(std::clamp(dir.y, -1.0f, 1.0f)));
        p.yawDeg = glm::degrees(std::atan2(dir.z, dir.x));
        if (p.yawDeg < 0.0f)
        {
            p.yawDeg += 360.0f;
        }
        return p;
    }
} // namespace

ModelInstance* Application::findGhostTargetInstance(CharacterController** outController)
{
    if (outController != nullptr)
    {
        *outController = nullptr;
    }
    ModelAndInstanceData& scene = mSceneEditor.ModelData();

    auto resolve = [&](ModelInstance* inst) -> ModelInstance*
    {
        if (inst == nullptr || !scene.IsCharacterInstance(inst))
        {
            return nullptr;
        }
        if (outController != nullptr)
        {
            if (Agent* ag = mCharacterSystem.FindByInstance(inst))
            {
                *outController = ag->controller.get();
            }
        }
        return inst;
    };

    if (mGhostReplay.TargetEntity() != kInvalidEntityId)
    {
        if (std::shared_ptr<ModelInstance> inst = mSceneEditor.FindEntity(mGhostReplay.TargetEntity()))
        {
            if (ModelInstance* ok = resolve(inst.get()))
            {
                return ok;
            }
        }
    }
    if (mCharacterSystem.Possessed() != kInvalidEntityId)
    {
        if (Agent* ag = mCharacterSystem.Find(mCharacterSystem.Possessed()))
        {
            if (ModelInstance* ok = resolve(ag->instance.get()))
            {
                return ok;
            }
        }
    }
    if (scene.miSelectedInstance >= 0 &&
        scene.miSelectedInstance < static_cast<int>(scene.miModelInstances.size()))
    {
        if (ModelInstance* ok = resolve(scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)].get()))
        {
            return ok;
        }
    }
    for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
    {
        if (ModelInstance* ok = resolve(inst.get()))
        {
            return ok;
        }
    }
    return nullptr;
}

bool Application::startGhostRecording(const std::string& name, std::string& outStatus)
{
    CharacterController* ctrl = nullptr;
    ModelInstance* inst = findGhostTargetInstance(&ctrl);
    if (inst == nullptr)
    {
        outStatus = "No character instance found to record.";
        return false;
    }

    mCharacterSystem.SyncFromScene(mSceneEditor.ModelData());
    Agent* agent = mCharacterSystem.FindByInstance(inst);
    if (agent == nullptr)
    {
        std::string err;
        std::shared_ptr<ModelInstance> sharedInst = mSceneEditor.FindEntity(inst->GetEntityId());
        if (sharedInst)
        {
            agent = mCharacterSystem.AddAgent(sharedInst, nullptr, err);
        }
    }
    if (agent != nullptr && mCharacterSystem.Possessed() != agent->entity)
    {
        mCharacterSystem.Possess(agent->entity);
    }
    if (agent != nullptr)
    {
        ctrl = agent->controller.get();
    }

    inst->SetTierOverride(TierOverride::PinA);

    ReplayStartState ss{};
    ss.hasStartState = true;
    ss.position = inst->GetWorldPosition();
    ss.yawDeg = ctrl != nullptr ? ctrl->Motion().yawDeg : inst->GetRotation().y;
    ss.grounded = ctrl != nullptr ? ctrl->Motion().grounded : true;
    ss.speed = ctrl != nullptr ? ctrl->Motion().speed : 0.0f;
    ss.verticalVelocity = ctrl != nullptr ? ctrl->Motion().verticalVelocity : 0.0f;
    ss.weaponArmed = ctrl != nullptr ? ctrl->Armed() : false;

    mSceneEditor.SetMode(Editor::Mode::View);
    mGhostReplay.StartRecording(name, mCurrentScenePath, inst->GetEntityId(), ss);
    outStatus = fmt::format("Recording '{}' (entity #{}, fixed dt {:.4f}s)",
                            mGhostReplay.ActiveClip().name,
                            inst->GetEntityId(),
                            mGhostReplay.ActiveClip().fixedDt);
    return true;
}

void Application::stopGhostRecording(std::string& outStatus)
{
    if (mGhostReplay.Mode() != ReplayMode::Recording)
    {
        outStatus = "Not currently recording.";
        return;
    }
    mGhostReplay.StopRecording();
    outStatus = fmt::format("Recorded {} frames ({:.2f}s). Frozen for ghost inspection.",
                            mGhostReplay.ActiveClip().totalFrames,
                            mGhostReplay.ActiveClip().totalFrames * mGhostReplay.ActiveClip().fixedDt);
}

bool Application::startGhostReplay(std::string& outStatus)
{
    if (!mGhostReplay.HasActiveClip())
    {
        outStatus = "No active replay clip loaded or recorded.";
        return false;
    }

    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    mCharacterSystem.SyncFromScene(scene);

    const ReplayClip& clip = mGhostReplay.ActiveClip();
    mGhostReplay.SetTargetEntity(clip.entityId);

    CharacterController* ctrl = nullptr;
    ModelInstance* inst = findGhostTargetInstance(&ctrl);
    if (inst == nullptr)
    {
        outStatus = "No character instance available for replay.";
        return false;
    }

    std::shared_ptr<ModelInstance> sharedInst = mSceneEditor.FindEntity(inst->GetEntityId());
    Agent* agent = mCharacterSystem.FindByInstance(inst);
    if (agent == nullptr && sharedInst)
    {
        std::string err;
        agent = mCharacterSystem.AddAgent(sharedInst, nullptr, err);
    }
    if (agent == nullptr)
    {
        outStatus = "Target character has no CharacterController / Agent.";
        return false;
    }

    // Force A-tier for the replay hero so clean CPU poses are guaranteed every frame without touching B/C.
    inst->SetTierOverride(TierOverride::PinA);

    // Deterministically reset character transform, IK smoothing, interactions, and Jolt root body.
    mIKSystem.ResetRuntimeState();
    mIKInteractionSystem.Reset(&scene);
    scene.miResetTierScheduler = true;

    if (clip.startState.hasStartState)
    {
        inst->ClearRuntimeTransform();
        InstanceSettings s = inst->GetInstanceSettings();
        s.mWorldPosition = clip.startState.position;
        s.mWorldRotation = glm::vec3(0.0f, clip.startState.yawDeg, 0.0f);
        inst->SetInstanceSettings(s);
    }
    if (agent->controller != nullptr)
    {
        agent->controller->SetCarryLocomotionMode(false);
        agent->controller->SetExternalRootControl(false);
        agent->controller->SyncMotionFromInstance(true);
        if (clip.startState.hasStartState && agent->controller->Armed() != clip.startState.weaponArmed)
        {
            agent->controller->ToggleWeapon();
        }
    }
    if (mCollisionSystem.IsInitialized() && mCollisionSystem.GetSettings().enabled)
    {
        mCollisionSystem.SyncStatics(scene);
        mCollisionSystem.Sync(scene);
        mCollisionSystem.UpdateRootBodies(scene);
    }

    auto brain = std::make_unique<ReplayBrain>(&mGhostReplay.ActiveClip());
    mActiveReplayBrain = brain.get();
    mCharacterSystem.Possess(agent->entity, std::move(brain));

    // Select the target character in the scene so inspector / follow / visualizers match.
    for (size_t i = 0; i < scene.miModelInstances.size(); ++i)
    {
        if (scene.miModelInstances[i].get() == inst)
        {
            scene.miSelectedInstance = static_cast<int>(i);
            break;
        }
    }

    mSceneEditor.SetMode(Editor::Mode::View);
    mGhostReplay.StartReplay();
    outStatus = fmt::format("Replaying '{}' ({} frames @ {:.1f} fps)",
                            clip.name,
                            clip.totalFrames,
                            1.0f / std::max(1e-4f, clip.fixedDt));
    return true;
}

void Application::stopGhostReplay(bool enterFrozen, std::string& outStatus)
{
    const EntityId target = mGhostReplay.TargetEntity();
    mActiveReplayBrain = nullptr;
    if (mCharacterSystem.Possessed() != kInvalidEntityId)
    {
        // Restore standard PlayerBrain possession on the character.
        mCharacterSystem.Possess(target);
    }
    mGhostReplay.StopReplay(enterFrozen);
    const ReplayAnalysisReport& rep = mGhostReplay.LastReport();
    outStatus = fmt::format("Replay finished ({} frames, maxRotJump {:.1f} deg on {}, maxPosJump {:.1f} cm)",
                            rep.framesSimulated,
                            rep.maxBoneRotJumpDeg,
                            rep.maxBoneRotJumpBone,
                            rep.maxBonePosJumpCm);
}

bool Application::startUiVideoExport(const std::string& mp4Path, std::string& outStatus)
{
    if (mUiVideoExport.active)
    {
        outStatus = "Video export already in progress.";
        return false;
    }
    if (mp4Path.empty())
    {
        outStatus = "Output MP4 path is empty.";
        return false;
    }

    // If not already frozen with pose frames, try freezing instant replay first.
    if (mGhostReplay.Mode() != ReplayMode::Frozen)
    {
        if (!mGhostReplay.FreezeInstantReplay())
        {
            outStatus = "No captured frames available to export (record or enable Instant Replay first).";
            return false;
        }
    }
    if (mGhostReplay.ActivePoses().Empty())
    {
        outStatus = "No pose frames in active track.";
        return false;
    }

    const int s = mGhostReplay.RangeStart();
    const int e = mGhostReplay.RangeEnd();
    if (e <= s)
    {
        outStatus = "Selected frame range must contain at least 2 frames.";
        return false;
    }

    std::filesystem::path outP(mp4Path);
    std::filesystem::path tmpDir = outP.parent_path() / (outP.stem().string() + "_frames_tmp");
    try
    {
        std::filesystem::remove_all(tmpDir);
        std::filesystem::create_directories(tmpDir);
    }
    catch (const std::exception& ex)
    {
        outStatus = fmt::format("Cannot create temp frame dir: {}", ex.what());
        return false;
    }

    mUiVideoExport = UiVideoExportState{};
    mUiVideoExport.active = true;
    mUiVideoExport.outMp4Path = mp4Path;
    mUiVideoExport.tmpDir = tmpDir.string();
    mUiVideoExport.startFrame = s;
    mUiVideoExport.endFrame = e;
    mUiVideoExport.cursorFrame = s;
    mUiVideoExport.fps = std::clamp(static_cast<int>(std::round(1.0f / std::max(1e-4f, mGhostReplay.ActivePoses().fixedDt))), 15, 120);
    mUiVideoExport.frameCounter = 0;
    mUiVideoExport.savedDisplayMode = mGhostReplay.Settings().displayMode;

    mGhostReplay.SetFrozenPlaying(false);
    mGhostReplay.SetScrubFrame(s);
    outStatus = fmt::format("Exporting {} frames to '{}'...", e - s + 1, mp4Path);
    return true;
}

void Application::applyReplayCamera(const ReplayCameraPreset& cam)
{
    CameraRig& rig = mRenderer->GetRenderData().rdCameraRig;
    rig.active = static_cast<int>(CameraType::Free);
    rig.free.position = cam.position;
    rig.free.yawDeg = cam.yawDeg;
    rig.free.pitchDeg = cam.pitchDeg;
    rig.free.common.fovDeg = cam.fov;
    mSceneEditor.ModelData().miFollowInstance = -1;
}

std::vector<ReplayCameraPreset> Application::buildPostCaptureCameras() const
{
    std::vector<ReplayCameraPreset> cams;
    for (const ReplayCameraPreset& c : mGhostReplay.ActiveClip().cameras)
    {
        if (c.frame < 0)
        {
            cams.push_back(c);
        }
    }
    if (!cams.empty())
    {
        return cams;
    }

    // Auto-frame 2 clean cameras (3/4 overview + side profile) around the replay bounding box.
    const PoseTrack& track = mGhostReplay.ActivePoses();
    glm::vec3 bMin(1e9f);
    glm::vec3 bMax(-1e9f);
    for (const PoseFrameSnapshot& f : track.frames)
    {
        bMin = glm::min(bMin, f.rootPosition);
        bMax = glm::max(bMax, f.rootPosition + glm::vec3(0.0f, 1.8f, 0.0f));
    }
    if (bMin.x > bMax.x)
    {
        bMin = glm::vec3(-1.0f, 0.0f, -1.0f);
        bMax = glm::vec3(1.0f, 1.8f, 1.0f);
    }
    const glm::vec3 center = 0.5f * (bMin + bMax);
    const glm::vec3 ext = bMax - bMin;
    const float span = std::max({2.6f, ext.x, ext.z, ext.y});
    const float dist = span * 1.45f;

    cams.push_back(MakeLookAtPreset("auto_34_overview",
                                    center + glm::vec3(dist * 0.72f, std::max(1.4f, dist * 0.42f), dist * 0.72f),
                                    center));
    cams.push_back(MakeLookAtPreset("auto_side_profile",
                                    center + glm::vec3(dist * 1.05f, 0.35f, 0.0f),
                                    center));
    return cams;
}

bool Application::setupCliReplay(const SmokeTestOptions& options)
{
    if (options.replayPath.empty())
    {
        return true;
    }

    ReplayClip clip{};
    std::string err;
    if (!GhostReplaySystem::LoadReplayJson(options.replayPath, clip, err))
    {
        fmt::print(stderr, fg(fmt::color::red), "replay: failed to load '{}': {}\n", options.replayPath, err);
        return false;
    }

    // Auto-import scene from the replay file if --scene was not passed explicitly.
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    if (scene.miModelInstances.empty() && !clip.scenePath.empty())
    {
        const std::string resolved = ResolveScenePath(clip.scenePath);
        ImportedScene imported;
        if (!ImportSceneFromUsd(resolved, imported))
        {
            fmt::print(stderr, fg(fmt::color::red), "replay: could not import scene '{}'\n", resolved);
            return false;
        }
        mRenderer->GetRenderData().rdCameraRig = imported.camera;
        mSceneEditor.ImportScene(imported);
        mCurrentScenePath = resolved;
        if (!options.noCollision && !mCollisionSystem.IsInitialized())
        {
            CollisionThreadingPolicy threading;
            const uint32_t maxBodies = static_cast<uint32_t>(
                    std::clamp<uint64_t>(mRenderer->GetRenderData().rdResourceBudget.maxWorldMatrices, 64, 4096));
            if (!mCollisionSystem.Init(maxBodies, threading, err))
            {
                fmt::print(stderr, fg(fmt::color::red), "replay: collision init failed: {}\n", err);
                return false;
            }
        }
    }

    if (!options.replayAbPath.empty())
    {
        PoseTrack baseline{};
        if (!GhostReplaySystem::LoadPosesBin(options.replayAbPath, baseline, err))
        {
            fmt::print(stderr, fg(fmt::color::red), "replay: failed to load baseline '{}': {}\n", options.replayAbPath, err);
            return false;
        }
        mGhostReplay.SetBaselinePoses(std::move(baseline));
    }

    if (!options.replayGhostStyle.empty())
    {
        mGhostReplay.Settings().style = ParseGhostStyle(options.replayGhostStyle);
    }
    if (options.replayGhostCount > 0)
    {
        mGhostReplay.Settings().ghostCount = std::clamp(options.replayGhostCount, 1, static_cast<int>(GhostRenderList::kMaxGhosts));
    }

    mGhostReplay.SetActiveClip(std::move(clip));

    std::string status;
    if (!startGhostReplay(status))
    {
        fmt::print(stderr, fg(fmt::color::red), "replay: {}\n", status);
        return false;
    }

    mCliReplay = CliReplayRunner{};
    mCliReplay.active = true;
    mCliReplay.captureDir = options.replayCaptureDir;
    mCliReplay.videoPath = options.replayVideoPath;
    mCliReplay.reportPath = options.replayReportPath;
    mCliReplay.savePosesPath = options.replaySavePosesPath;

    if (!mCliReplay.videoPath.empty())
    {
        std::filesystem::path vp(mCliReplay.videoPath);
        std::filesystem::path tmp = vp.parent_path() / (vp.stem().string() + "_frames_tmp");
        try
        {
            std::filesystem::remove_all(tmp);
            std::filesystem::create_directories(tmp);
            mCliReplay.videoTmpDir = tmp.string();
        }
        catch (const std::exception& ex)
        {
            fmt::print(stderr, fg(fmt::color::red), "replay: failed to create video temp dir: {}\n", ex.what());
            return false;
        }
    }

    // Set initial camera to first preset if defined, otherwise ThirdPerson following the target character.
    const auto& cams = mGhostReplay.ActiveClip().cameras;
    if (!cams.empty())
    {
        applyReplayCamera(cams.front());
    }
    else if (scene.miSelectedInstance >= 0)
    {
        scene.miFollowInstance = scene.miSelectedInstance;
        CameraRig& rig = mRenderer->GetRenderData().rdCameraRig;
        rig.active = static_cast<int>(CameraType::ThirdPerson);
        if (ModelInstance* inst = findGhostTargetInstance())
        {
            rig.thirdPerson.AlignBehindCharacter(inst->GetRotation().y);
        }
    }

    // Disable mFrameLimit from premature exit while CLI replay controls completion.
    mFrameLimit = -1;
    mFixedDeltaTime = mGhostReplay.ActiveClip().fixedDt;
    fmt::print("replay: {}\n", status);
    return true;
}

void Application::tickGhostReplayPreSimulation(float& ioDeltaTime, bool& outPausedForFrozen)
{
    outPausedForFrozen = false;
    const ReplayMode mode = mGhostReplay.Mode();
    if (mode == ReplayMode::Recording || mode == ReplayMode::Replaying)
    {
        ioDeltaTime = std::max(1.0f / 240.0f, mGhostReplay.ActiveClip().fixedDt);
    }
    else if (mode == ReplayMode::Frozen)
    {
        outPausedForFrozen = true;
        if (!mUiVideoExport.active && !mCliReplay.inPostCapturePhase)
        {
            mGhostReplay.TickFrozenPlayback(ioDeltaTime);
        }
    }
}

void Application::tickGhostReplayPostAgents()
{
    if (mGhostReplay.Mode() != ReplayMode::Replaying || mActiveReplayBrain == nullptr)
    {
        return;
    }
    mRawPlayerMoveInput = mActiveReplayBrain->CurrentRawMove();
    mPlayerFastMod = mActiveReplayBrain->CurrentFastMod();
    mJumpPressedThisFrame = mActiveReplayBrain->ConsumeJump();
    if (mActiveReplayBrain->ConsumeStationInteract())
    {
        if (ModelInstance* inst = findGhostTargetInstance())
        {
            mIKInteractionSystem.TriggerNearestStation(*inst, -1.0f, &mCollisionSystem);
        }
    }
}

void Application::tickGhostReplayPostAnimation(float deltaTime)
{
    if (mGhostReplay.Mode() == ReplayMode::Frozen)
    {
        return;
    }
    CharacterController* ctrl = nullptr;
    ModelInstance* inst = findGhostTargetInstance(&ctrl);
    if (inst != nullptr)
    {
        mGhostReplay.CaptureFramePose(*inst, ctrl, deltaTime);
    }
}

void Application::tickGhostReplayPreDraw()
{
    ModelAndInstanceData& scene = mSceneEditor.ModelData();
    ModelInstance* inst = findGhostTargetInstance();
    const Model* targetModel = inst != nullptr ? inst->GetModel().get() : nullptr;

    mGhostReplay.BuildGhostRenderList(targetModel, scene.miGhostRenderList, &scene.miDebugLines);

    // Handle CLI Replay mid-run video frames and keyframe camera snapshots.
    if (mCliReplay.active)
    {
        if (mGhostReplay.Mode() == ReplayMode::Replaying)
        {
            const int f = mGhostReplay.ReplayFrameIndex();
            // Apply any camera preset bound to this frame.
            for (const ReplayCameraPreset& cam : mGhostReplay.ActiveClip().cameras)
            {
                if (cam.frame == f)
                {
                    applyReplayCamera(cam);
                    mRenderer->UpdateActiveCamera(0.0f, scene);
                    if (!mCliReplay.captureDir.empty())
                    {
                        const std::filesystem::path p =
                                std::filesystem::path(mCliReplay.captureDir) / fmt::format("{}_f{:04d}.png", cam.name, f);
                        mRenderer->RequestFrameCapture(p.string(), false);
                    }
                    break;
                }
            }
            if (!mCliReplay.videoTmpDir.empty())
            {
                const std::filesystem::path p =
                        std::filesystem::path(mCliReplay.videoTmpDir) /
                        fmt::format("frame_{:05d}.png", mCliReplay.videoFrameCounter++);
                mRenderer->RequestFrameCapture(p.string(), false);
            }
        }
        else if (mCliReplay.inPostCapturePhase &&
                 mCliReplay.postCaptureIndex < mCliReplay.postCaptureQueue.size())
        {
            const ReplayCameraPreset& cam = mCliReplay.postCaptureQueue[mCliReplay.postCaptureIndex];
            applyReplayCamera(cam);
            mRenderer->UpdateActiveCamera(0.0f, scene);
            const std::filesystem::path p =
                    std::filesystem::path(mCliReplay.captureDir) / fmt::format("{}.png", cam.name);
            mRenderer->RequestFrameCapture(p.string(), false);
        }
    }

    // Handle UI-triggered MP4 video export sweep over the frozen frame range.
    if (mUiVideoExport.active)
    {
        mGhostReplay.SetScrubFrame(mUiVideoExport.cursorFrame);
        mGhostReplay.BuildGhostRenderList(targetModel, scene.miGhostRenderList, &scene.miDebugLines);
        const std::filesystem::path p =
                std::filesystem::path(mUiVideoExport.tmpDir) /
                fmt::format("frame_{:05d}.png", mUiVideoExport.frameCounter++);
        mRenderer->RequestFrameCapture(p.string(), false);
    }
}

bool Application::tickGhostReplayPostDraw()
{
    if (mGhostReplay.Mode() == ReplayMode::Replaying)
    {
        mGhostReplay.AdvanceReplayFrame();
        if (mGhostReplay.IsReplayFinished())
        {
            std::string status;
            stopGhostReplay(true, status);
            fmt::print("replay: {}\n", status);

            if (mCliReplay.active)
            {
                const ReplayAnalysisReport& rep = mGhostReplay.LastReport();
                std::string err;
                if (!mCliReplay.savePosesPath.empty())
                {
                    if (GhostReplaySystem::SavePosesBin(mCliReplay.savePosesPath, mGhostReplay.ActivePoses(), err))
                    {
                        fmt::print("replay: saved poses baseline '{}'\n", mCliReplay.savePosesPath);
                    }
                    else
                    {
                        fmt::print(stderr, fg(fmt::color::red), "replay: save poses failed: {}\n", err);
                        mVerifyFailed = true;
                    }
                }
                if (!mCliReplay.reportPath.empty())
                {
                    if (GhostReplaySystem::SaveReportJson(mCliReplay.reportPath, rep, err))
                    {
                        fmt::print("replay: saved report '{}'\n", mCliReplay.reportPath);
                    }
                    else
                    {
                        fmt::print(stderr, fg(fmt::color::red), "replay: save report failed: {}\n", err);
                        mVerifyFailed = true;
                    }
                }
                if (!rep.assertionsPassed)
                {
                    mVerifyFailed = true;
                    for (const std::string& f : rep.failedAssertions)
                    {
                        fmt::print(stderr, fg(fmt::color::red), "replay ASSERTION FAILED: {}\n", f);
                    }
                }

                if (!mCliReplay.videoPath.empty() && !mCliReplay.videoTmpDir.empty())
                {
                    mRenderer->FlushFrameCaptures();
                    const int fps = std::clamp(
                            static_cast<int>(std::round(1.0f / std::max(1e-4f, mGhostReplay.ActiveClip().fixedDt))),
                            15,
                            120);
                    std::string msg;
                    if (GhostReplaySystem::EncodePngSequenceToMp4(mCliReplay.videoTmpDir, fps, mCliReplay.videoPath, msg))
                    {
                        fmt::print("replay: {}\n", msg);
                        try
                        {
                            std::filesystem::remove_all(mCliReplay.videoTmpDir);
                        }
                        catch (...)
                        {
                        }
                    }
                    else
                    {
                        fmt::print(stderr, fg(fmt::color::yellow), "replay: {}\n", msg);
                    }
                    mCliReplay.videoTmpDir.clear();
                }

                if (!mCliReplay.captureDir.empty())
                {
                    mCliReplay.postCaptureQueue = buildPostCaptureCameras();
                    mCliReplay.postCaptureIndex = 0;
                    mCliReplay.inPostCapturePhase = !mCliReplay.postCaptureQueue.empty();
                    mGhostReplay.Settings().displayMode =
                            mGhostReplay.HasBaseline() ? GhostDisplayMode::ABCompare : GhostDisplayMode::RangeSpread;
                    if (!mCliReplay.inPostCapturePhase)
                    {
                        mRenderer->FlushFrameCaptures();
                        mCliReplay.finishedAndExit = true;
                    }
                }
                else
                {
                    mRenderer->FlushFrameCaptures();
                    mCliReplay.finishedAndExit = true;
                }
            }
        }
    }
    else if (mCliReplay.active && mCliReplay.inPostCapturePhase)
    {
        ++mCliReplay.postCaptureIndex;
        if (mCliReplay.postCaptureIndex >= mCliReplay.postCaptureQueue.size())
        {
            mRenderer->FlushFrameCaptures();
            fmt::print("replay: captured {} ghost PNG(s) to '{}'\n",
                       mCliReplay.postCaptureQueue.size(),
                       mCliReplay.captureDir);
            mCliReplay.inPostCapturePhase = false;
            mCliReplay.finishedAndExit = true;
        }
    }

    if (mUiVideoExport.active)
    {
        ++mUiVideoExport.cursorFrame;
        if (mUiVideoExport.cursorFrame > mUiVideoExport.endFrame)
        {
            mRenderer->FlushFrameCaptures();
            std::string msg;
            if (GhostReplaySystem::EncodePngSequenceToMp4(
                        mUiVideoExport.tmpDir, mUiVideoExport.fps, mUiVideoExport.outMp4Path, msg))
            {
                fmt::print("ghost video: {}\n", msg);
                try
                {
                    std::filesystem::remove_all(mUiVideoExport.tmpDir);
                }
                catch (...)
                {
                }
            }
            else
            {
                fmt::print(stderr, fg(fmt::color::yellow), "ghost video: {}\n", msg);
            }
            mGhostReplay.Settings().displayMode = mUiVideoExport.savedDisplayMode;
            mUiVideoExport.active = false;
        }
    }

    return mCliReplay.active && mCliReplay.finishedAndExit;
}
