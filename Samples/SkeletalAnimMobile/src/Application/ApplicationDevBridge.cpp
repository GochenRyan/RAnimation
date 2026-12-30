#include <Application/Application.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

#include <nlohmann/json.hpp>

#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Platform/AssetVFS.h>

using namespace RAnimation;
using Json = nlohmann::json;

namespace
{
    Json Vec3Json(const glm::vec3& v)
    {
        return Json::array({v.x, v.y, v.z});
    }
} // namespace

std::string Application::buildDevTelemetryJson(bool ok, const std::string& message) const
{
    Json j = Json::object();
    j["ok"] = ok;
    if (!message.empty())
    {
        j["message"] = message;
    }

    const RRenderData& rd = mRenderer->GetRenderData();
    const ModelAndInstanceData& scene = mSceneEditor.ModelData();

    j["frame"] = mFramesRendered;
    j["frameMs"] = rd.rdFrameTime;
    j["fps"] = rd.rdFrameTime > 0.0001f ? (1000.0f / rd.rdFrameTime) : 0.0f;
    j["resolution"] = Json::array({rd.rdOutputResolution.x, rd.rdOutputResolution.y});
    j["resolutionScale"] = mResolutionScale;
    j["level"] = mCurrentScenePath;
    j["drawerOpen"] = mUserInterface.IsDrawerOpen();
    j["tierStats"] = Json{
            {"A", scene.miTierStats.tierACount},
            {"B", scene.miTierStats.tierBCount},
            {"C", scene.miTierStats.tierCCount},
            {"illegalCpuPose", scene.miTierStats.illegalCpuPoseCalls},
    };
    j["camera"] = Json{
            {"active", rd.rdCameraRig.active},
            {"yawDeg", rd.rdCameraRig.thirdPerson.yawDeg},
            {"pitchDeg", rd.rdCameraRig.thirdPerson.pitchDeg},
            {"distance", rd.rdCameraRig.thirdPerson.distance},
    };

    const EntityId possessed = mCharacterSystem.Possessed();
    if (possessed != kInvalidEntityId)
    {
        if (const Agent* ag = mCharacterSystem.Find(possessed); ag != nullptr && ag->instance != nullptr)
        {
            const std::shared_ptr<ModelInstance>& inst = ag->instance;
            const InstanceSettings s = inst->GetInstanceSettings();
            Json cj = Json::object();
            cj["entityId"] = static_cast<uint64_t>(possessed);
            cj["worldPos"] = Vec3Json(s.mWorldPosition);
            cj["worldRot"] = Vec3Json(s.mWorldRotation);
            cj["scale"] = s.mScale;
            cj["evalMode"] = static_cast<int>(inst->GetEffectiveEvalMode());

            if (ag->controller != nullptr)
            {
                const MotionState& m = ag->controller->Motion();
                cj["motionPos"] = Vec3Json(m.position);
                cj["yawDeg"] = m.yawDeg;
                cj["speed"] = m.speed;
                cj["grounded"] = m.grounded;
                cj["airborne"] = m.airborne;
                cj["activeStates"] = ag->controller->ActiveStatesText();
                cj["locoSelect"] = ag->controller->Anim().locoSelect;
                cj["desiredMoveSpeed"] = ag->controller->Anim().moveSpeed;
            }

            if (AnimGraphInstance* graph = inst->GetGraph())
            {
                if (auto* stand = dynamic_cast<BlendSpace2D*>(graph->FindNode("Stand")))
                {
                    cj["standInputX_deg"] = stand->InputX;
                    cj["standInputY_spd"] = stand->InputY;
                }
                const IKTargetContext& ikCtx = graph->IKTargets();
                cj["ikPelvisDy"] = ikCtx.pelvisOffsetY;
                cj["ikAppliedPelvisDy"] = ikCtx.appliedPelvisDy;
                if (const IKTarget* fl = ikCtx.FindTarget("FootL"))
                {
                    cj["footL"] = Json{
                            {"weight", fl->weight},
                            {"additive", fl->additiveTerrainDelta},
                            {"deltaY", fl->terrainDeltaY},
                            {"pos", Vec3Json(fl->position)},
                    };
                }
                if (const IKTarget* fr = ikCtx.FindTarget("FootR"))
                {
                    cj["footR"] = Json{
                            {"weight", fr->weight},
                            {"additive", fr->additiveTerrainDelta},
                            {"deltaY", fr->terrainDeltaY},
                            {"pos", Vec3Json(fr->position)},
                    };
                }
            }

            // Measure live CPU pose leg segment lengths & foot positions (immediately exposes any leg stretch/splay!)
            if (auto model = inst->GetModel(); model && inst->HasCleanCpuPose())
            {
                const Pose pose = inst->GetCpuPose(true);
                std::vector<glm::mat4> globals;
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), pose, globals);
                auto posOf = [&](const char* name) -> std::pair<bool, glm::vec3>
                {
                    const int32_t idx = model->FindNodeIndex(name);
                    if (idx < 0 || static_cast<size_t>(idx) >= globals.size()) return {false, glm::vec3(0.0f)};
                    return {true, glm::vec3(globals[static_cast<size_t>(idx)][3])};
                };
                auto [hTL, pTL] = posOf("thigh_l");
                auto [hCL, pCL] = posOf("calf_l");
                auto [hFL, pFL] = posOf("foot_l");
                auto [hTR, pTR] = posOf("thigh_r");
                auto [hCR, pCR] = posOf("calf_r");
                auto [hFR, pFR] = posOf("foot_r");
                auto [hPel, pPel] = posOf("pelvis");
                if (hTL && hCL && hFL && hTR && hCR && hFR && hPel)
                {
                    cj["legMetricsModelSpace"] = Json{
                            {"pelvis", Vec3Json(pPel)},
                            {"thighL", Vec3Json(pTL)},
                            {"calfL", Vec3Json(pCL)},
                            {"footL", Vec3Json(pFL)},
                            {"lenThighL", glm::length(pCL - pTL)},
                            {"lenCalfL", glm::length(pFL - pCL)},
                            {"spanLegL", glm::length(pFL - pTL)},
                            {"thighR", Vec3Json(pTR)},
                            {"calfR", Vec3Json(pCR)},
                            {"footR", Vec3Json(pFR)},
                            {"lenThighR", glm::length(pCR - pTR)},
                            {"lenCalfR", glm::length(pFR - pCR)},
                            {"spanLegR", glm::length(pFR - pTR)},
                    };
                }
            }

            if (const ActiveInteractionState* act = mIKInteractionSystem.GetInteraction(*inst))
            {
                cj["activeInteraction"] = Json{
                        {"station", act->stationName},
                        {"phase", static_cast<int>(act->phase)},
                        {"elapsedSec", act->elapsedSec},
                };
            }
            j["character"] = std::move(cj);
        }
    }

    return j.dump();
}

namespace
{
    std::string sanitizeCaptureFilename(const std::string& raw, const std::string& fallback)
    {
        if (raw.empty())
        {
            return fallback;
        }
        // Reject explicit traversal or nested directory paths so remote names stay flat inside captures/.
        if (raw.find('/') != std::string::npos || raw.find('\\') != std::string::npos ||
            raw.find(':') != std::string::npos || raw.find('\0') != std::string::npos ||
            raw == "." || raw == ".." || raw.find("..") != std::string::npos)
        {
            return fallback;
        }
        std::string clean;
        clean.reserve(raw.size());
        for (unsigned char c : raw)
        {
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                c == '_' || c == '-' || c == '.')
            {
                clean.push_back(static_cast<char>(c));
            }
        }
        if (clean.empty() || clean == "." || clean == "..")
        {
            return fallback;
        }
        return clean;
    }
} // namespace

void Application::tickDevBridgePreFrame()
{
    // 1. Pop & dispatch next command first so an `input` command with captureAtFrame == 0
    // triggers its mid-motion screenshot on frame 0 (before Draw()), even when frames == 1.
    if (!mRemoteInput.active && !mRemoteShot.active)
    {
        RemoteDevCommand cmd{};
        if (mDevBridge.PopCommand(cmd))
        {
            try
            {
                Json args = Json::parse(cmd.rawJson);
                if (!args.is_object())
                {
                    args = Json::object();
                }

                if (cmd.cmd == "state")
                {
                    mDevBridge.SubmitReport(cmd.id, buildDevTelemetryJson(true));
                }
                else if (cmd.cmd == "load_level")
                {
                    const std::string path = args.value("path", std::string("level/contact_lab.level.json"));
                    std::string status;
                    const bool ok = LoadLevelByLogicalPath(path, status);
                    mDevBridge.SubmitReport(cmd.id, buildDevTelemetryJson(ok, status));
                }
                else if (cmd.cmd == "teleport_station")
                {
                    const int idx = args.value("index", 0);
                    const int count = static_cast<int>(mIKInteractionSystem.Stations().size());
                    bool ok = false;
                    std::string msg = "no possessed character";
                    if (idx < 0 || idx >= count)
                    {
                        msg = "station index out of range (" + std::to_string(idx) + " / " + std::to_string(count) + ")";
                    }
                    else if (auto inst = mSceneEditor.FindEntity(mCharacterSystem.Possessed()))
                    {
                        mIKInteractionSystem.TeleportToStation(*inst, idx, &mCollisionSystem);
                        if (Agent* ag = mCharacterSystem.FindByInstance(inst.get()); ag && ag->controller)
                        {
                            ag->controller->SyncMotionFromInstance(true);
                        }
                        ok = true;
                        msg = "teleported to station " + std::to_string(idx);
                    }
                    mDevBridge.SubmitReport(cmd.id, buildDevTelemetryJson(ok, msg));
                }
                else if (cmd.cmd == "ui")
                {
                    const int drawer = args.value("drawer", -1);
                    if (drawer >= 0) mUserInterface.SetDrawerOpen(drawer != 0);
                    const int tab = args.value("tab", -1);
                    if (tab >= 0) mUserInterface.SetActiveTab(tab);
                    const float rs = args.value("resScale", -1.0f);
                    if (rs > 0.2f) mResolutionScale = std::clamp(rs, 0.5f, 1.0f);
                    const int ikOn = args.value("ik", -1);
                    if (ikOn >= 0) mIKSystem.GetSettings().enabled = (ikOn != 0);
                    const int footIk = args.value("footIk", -1);
                    if (footIk >= 0) mIKSystem.GetSettings().enableFootIK = (footIk != 0);
                    const int limits = args.value("limits", -1);
                    if (limits >= 0) mIKSystem.GetSettings().showLimits = (limits != 0);
                    const int limitsFocused = args.value("limitsFocused", -1);
                    if (limitsFocused >= 0) mIKSystem.GetSettings().showLimitsFocusedOnly = (limitsFocused != 0);
                    const int skel = args.value("skeleton", -1);
                    if (skel >= 0) mIKSystem.GetSettings().showSkeleton3D = (skel != 0);
                    const int wire = args.value("wireframe", -1);
                    if (wire >= 0 && wire <= 2)
                    {
                        mSceneEditor.ModelData().miWireframeMode = static_cast<ModelAndInstanceData::WireframeMode>(wire);
                    }
                    const int ramps = args.value("stairRamps", -1);
                    if (ramps >= 0) mCollisionSystem.GetSettings().showStairRamps = (ramps != 0);
                    const int tierMode = args.value("tierMode", -1);
                    if (tierMode >= 0 && tierMode <= 3)
                    {
                        mSceneEditor.ModelData().miTierSettings.mode = static_cast<TierScheduleMode>(tierMode);
                    }
                    mDevBridge.SubmitReport(cmd.id, buildDevTelemetryJson(true, "ui updated"));
                }
                else if (cmd.cmd == "input")
                {
                    std::string staleErr;
                    (void)mDevBridge.ConsumeBackgroundUploadFailure(staleErr);
                    mRemoteInput = PendingRemoteInput{};
                    mRemoteInput.active = true;
                    mRemoteInput.commandId = cmd.id;
                    mRemoteInput.totalFrames = std::max(1, args.value("frames", 45));
                    mRemoteInput.remainingFrames = mRemoteInput.totalFrames;
                    const int rawCaptureAt = args.value("captureAtFrame", -1);
                    mRemoteInput.captureAtFrame =
                            (rawCaptureAt >= 0) ? std::clamp(rawCaptureAt, 0, mRemoteInput.totalFrames - 1) : -1;
                    const std::string rawCaptureName = args.value("captureName", std::string());
                    mRemoteInput.captureName = rawCaptureName.empty()
                                                       ? std::string()
                                                       : sanitizeCaptureFilename(rawCaptureName, "mid_capture.png");
                    mRemoteInput.captureTriggered = false;
                    GameplayInputSnapshot& s = mRemoteInput.snapshot;
                    if (args.contains("stickX") || args.contains("stickY"))
                    {
                        const glm::vec2 rawStick(args.value("stickX", 0.0f), args.value("stickY", 0.0f));
                        TouchControlsOverlay::MapAnalogStick(rawStick, args.value("sprint", false), s);
                    }
                    else
                    {
                        s.moveVec = glm::vec2(args.value("moveX", 0.0f), args.value("moveY", 0.0f));
                        s.run = args.value("run", false);
                        s.sprint = args.value("sprint", false);
                    }
                    s.crouch = args.value("crouch", false);
                    s.aim = args.value("aim", false);
                    s.jumpPressed = args.value("jump", false);
                    s.interactPressed = args.value("interact", false);
                    const float odx = args.value("orbitDx", 0.0f);
                    const float ody = args.value("orbitDy", 0.0f);
                    if (std::abs(odx) > 0.001f || std::abs(ody) > 0.001f)
                    {
                        s.cameraOrbitActive = true;
                        s.cameraOrbitDelta = glm::vec2(odx, ody);
                    }
                    s.cameraZoomDelta = args.value("zoom", 0.0f);
                }
                else if (cmd.cmd == "screenshot")
                {
                    const std::string name =
                            sanitizeCaptureFilename(args.value("name", std::string("device_shot.png")), "device_shot.png");
                    const bool includeUi = args.value("includeUi", true);
                    const std::string localPath = AssetVFS::Get().ResolveWritablePath("TmpCaptures/" + name);
                    std::error_code ec;
                    std::filesystem::create_directories(std::filesystem::path(localPath).parent_path(), ec);
                    std::filesystem::remove(localPath, ec);
                    mRenderer->RequestFrameCapture(localPath, includeUi);
                    mRemoteShot = PendingRemoteShot{};
                    mRemoteShot.active = true;
                    mRemoteShot.commandId = cmd.id;
                    mRemoteShot.waitFrames = 0;
                    mRemoteShot.localPath = localPath;
                    mRemoteShot.uploadRelPath = "captures/" + name;
                }
                else
                {
                    mDevBridge.SubmitReport(cmd.id, buildDevTelemetryJson(false, "unknown cmd: " + cmd.cmd));
                }
            }
            catch (const std::exception& e)
            {
                mDevBridge.SubmitReport(
                        cmd.id, buildDevTelemetryJson(false, std::string("invalid command payload: ") + e.what()));
            }
        }
    }

    // 2. Trigger mid-motion screenshot BEFORE Draw() so captureAtFrame == k captures frame k (not k + 1).
    if (mRemoteInput.active && !mRemoteInput.captureTriggered && mRemoteInput.captureAtFrame >= 0 &&
        !mRemoteInput.captureName.empty())
    {
        const int elapsed = mRemoteInput.totalFrames - mRemoteInput.remainingFrames;
        if (elapsed >= mRemoteInput.captureAtFrame)
        {
            mRemoteInput.captureTriggered = true;
            const std::string localPath = AssetVFS::Get().ResolveWritablePath("TmpCaptures/" + mRemoteInput.captureName);
            std::error_code ec;
            std::filesystem::create_directories(std::filesystem::path(localPath).parent_path(), ec);
            std::filesystem::remove(localPath, ec);
            mRenderer->RequestFrameCapture(localPath, true);
            mRemoteShot = PendingRemoteShot{};
            mRemoteShot.active = true;
            mRemoteShot.commandId = -1; // upload-only (report sent when input finishes)
            mRemoteShot.waitFrames = 0;
            mRemoteShot.localPath = localPath;
            mRemoteShot.uploadRelPath = "captures/" + mRemoteInput.captureName;
        }
    }
}

void Application::tickDevBridgePostFrame()
{
    if (mRemoteInput.active)
    {
        --mRemoteInput.remainingFrames;
        // One-shot buttons fire only on the first injected frame
        mRemoteInput.snapshot.jumpPressed = false;
        mRemoteInput.snapshot.interactPressed = false;
        if (mRemoteInput.remainingFrames <= 0)
        {
            const int doneId = mRemoteInput.commandId;
            const bool capFailed = mRemoteInput.captureFailed;
            std::string bgUploadErr;
            const bool bgUploadFailed = mDevBridge.ConsumeBackgroundUploadFailure(bgUploadErr);
            mRemoteInput = PendingRemoteInput{};
            if (mRemoteShot.active && mRemoteShot.commandId < 0)
            {
                // Hand ownership of completion report to pending upload so caller waits until PNG is uploaded.
                mRemoteShot.commandId = doneId;
            }
            else if (capFailed)
            {
                mDevBridge.SubmitReport(doneId, buildDevTelemetryJson(false, "input complete, but mid-motion screenshot timed out"));
            }
            else if (bgUploadFailed)
            {
                mDevBridge.SubmitReport(
                        doneId,
                        buildDevTelemetryJson(false, "input complete, but mid-motion screenshot upload failed: " + bgUploadErr));
            }
            else
            {
                mDevBridge.SubmitReport(doneId, buildDevTelemetryJson(true, "input complete"));
            }
        }
    }

    if (mRemoteShot.active)
    {
        ++mRemoteShot.waitFrames;
        std::error_code ec;
        const bool ready = std::filesystem::is_regular_file(mRemoteShot.localPath, ec) &&
                           std::filesystem::file_size(mRemoteShot.localPath, ec) > 64;
        if (ready)
        {
            const int cid = mRemoteShot.commandId;
            const std::string lp = mRemoteShot.localPath;
            const std::string up = mRemoteShot.uploadRelPath;
            mRemoteShot = PendingRemoteShot{};
            if (cid >= 0)
            {
                mDevBridge.UploadFileAndReport(cid, lp, up, buildDevTelemetryJson(true, "screenshot captured"));
            }
            else
            {
                mDevBridge.UploadFileAndReport(0, lp, up, "");
            }
        }
        else if (mRemoteShot.waitFrames > 30)
        {
            const int cid = mRemoteShot.commandId;
            mRemoteShot = PendingRemoteShot{};
            if (cid >= 0)
            {
                mDevBridge.SubmitReport(cid, buildDevTelemetryJson(false, "screenshot capture timed out"));
            }
            else if (mRemoteInput.active)
            {
                mRemoteInput.captureFailed = true;
            }
        }
    }
}
