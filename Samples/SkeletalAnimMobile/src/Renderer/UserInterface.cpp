#include <Renderer/UserInterface.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <fmt/format.h>
#include <imgui.h>
#include <imgui_impl_sdl3.h>

#include <Agent/CharacterSystem.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKRigAsset.h>
#include <IK/IKSystem.h>
#include <Platform/AssetVFS.h>
#include <RHIWrap/Helper.h>
#include <Tools/GhostReplaySystem.h>

using namespace RAnimation;

bool UserInterface::Init(RRenderData& renderData)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; // Avoid writing imgui.ini inside iOS read-only bundle
    io.ConfigFlags |= ImGuiConfigFlags_IsTouchScreen;
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    io.BackendRendererName = "NRI";

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 10.0f;
    style.FrameRounding = 7.0f;
    style.GrabRounding = 6.0f;
    style.TabRounding = 6.0f;
    style.ScrollbarRounding = 8.0f;
    style.FramePadding = ImVec2(10.0f, 7.0f);
    style.ItemSpacing = ImVec2(8.0f, 8.0f);
    style.GrabMinSize = 22.0f;
    style.ScrollbarSize = 18.0f;
    style.Colors[ImGuiCol_WindowBg] = ImVec4(0.07f, 0.09f, 0.12f, 0.90f);
    style.Colors[ImGuiCol_Button] = ImVec4(0.16f, 0.24f, 0.34f, 0.95f);
    style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.22f, 0.36f, 0.52f, 1.0f);
    style.Colors[ImGuiCol_ButtonActive] = ImVec4(0.28f, 0.48f, 0.70f, 1.0f);

    if (renderData.rdSDLWindow != nullptr)
    {
        if (!ImGui_ImplSDL3_InitForOther(renderData.rdSDLWindow))
        {
            return false;
        }
    }

    if (!renderData.NRI.HasImgui())
    {
        return false;
    }

    nri::ImguiDesc imguiDesc = {};
    imguiDesc.descriptorPoolSize = 4096;
    NRI_ABORT_ON_FAILURE(renderData.NRI.CreateImgui(*renderData.rdDevice, imguiDesc, renderData.rdImgui));

    const RemoteSyncStatus& rs = AssetVFS::Get().GetRemoteStatus();
    std::snprintf(mRemoteUrlBuf, sizeof(mRemoteUrlBuf), "%s", rs.serverUrl.c_str());
    mRemoteEnabled = rs.enabled;
    return true;
}

void UserInterface::HideMouse(bool)
{
}

void UserInterface::SetWindowMetrics(const IWindow* window)
{
    if (!window) return;
    mWinWidth = static_cast<float>(std::max(1, window->GetWidth()));
    mWinHeight = static_cast<float>(std::max(1, window->GetHeight()));
    mDisplayScale = std::max(1.0f, window->GetDisplayScale());
    mSafeArea = window->GetSafeArea();
}

void UserInterface::cycleCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData)
{
    int next = renderData.rdCameraRig.active;
    if (next == static_cast<int>(CameraType::ThirdPerson))
        next = static_cast<int>(CameraType::FirstPerson);
    else if (next == static_cast<int>(CameraType::FirstPerson))
        next = static_cast<int>(CameraType::Free);
    else
        next = static_cast<int>(CameraType::ThirdPerson);
    renderData.rdCameraRig.active = next;

    if (next == static_cast<int>(CameraType::ThirdPerson) && mCharacterSystem != nullptr)
    {
        if (Agent* a = mCharacterSystem->Find(mCharacterSystem->Possessed()); a && a->controller)
        {
            renderData.rdCameraRig.thirdPerson.AlignBehindCharacter(a->controller->Motion().yawDeg);
        }
    }
    (void)modInstData;
}

std::string UserInterface::findNearbyStationHint(const ModelAndInstanceData& scene) const
{
    if (mIKInteractionSystem == nullptr || mCharacterSystem == nullptr) return {};
    const EntityId possessed = mCharacterSystem->Possessed();
    if (possessed == kInvalidEntityId) return {};
    const Agent* agent = mCharacterSystem->Find(possessed);
    if (!agent || !agent->instance) return {};

    if (const ActiveInteractionState* active = mIKInteractionSystem->GetInteraction(*agent->instance);
        active != nullptr && active->phase != InteractionPhase::None)
    {
        return "Active: " + active->stationName;
    }

    const glm::vec3 pos = agent->instance->GetInstanceSettings().mWorldPosition;
    float bestDist = 2.6f;
    std::string bestName;
    for (const StaticIKStation& st : mIKInteractionSystem->Stations())
    {
        const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
        if (d < bestDist)
        {
            bestDist = d;
            bestName = st.name;
        }
    }
    (void)scene;
    return bestName;
}

void UserInterface::CreateFrame(RRenderData& renderData,
                                SceneEditor& sceneEditor,
                                const InputState& rawInput,
                                float deltaTime)
{
    if (renderData.rdSDLWindow != nullptr)
    {
        ImGui_ImplSDL3_NewFrame();
    }
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(mWinWidth, mWinHeight);
    io.DisplayFramebufferScale = ImVec2(
            mWinWidth > 0 ? static_cast<float>(renderData.rdOutputResolution.x) / mWinWidth : 1.0f,
            mWinHeight > 0 ? static_cast<float>(renderData.rdOutputResolution.y) / mWinHeight : 1.0f);

    // Readable touch-friendly font scale across iPhone (3x points ~844x390) & desktop preview.
    const float fontScale = std::clamp(mWinHeight < 500.0f ? 1.15f : 1.25f, 1.0f, 1.5f);
    io.FontGlobalScale = fontScale;

    if (inputInjector)
    {
        inputInjector(io);
    }

    ImGui::NewFrame();

    const float instantFps = renderData.rdFrameTime > 0.0001f ? (1000.0f / renderData.rdFrameTime) : 60.0f;
    mFramesPerSecond = 0.92f * mFramesPerSecond + 0.08f * instantFps;

    const float drawerWidth = std::clamp(mWinWidth * 0.40f, 300.0f, 430.0f);
    const float safeR = mSafeArea.width > 0 ? static_cast<float>(mSafeArea.x + mSafeArea.width) : mWinWidth;
    const float drawerLeftX = safeR - drawerWidth - 8.0f;

    drawTopHudBar(renderData, sceneEditor);
    if (mDrawerOpen)
    {
        drawDrawer(renderData, sceneEditor);
    }

    TouchControlsOverlay::Context tctx{};
    tctx.windowWidth = mWinWidth;
    tctx.windowHeight = mWinHeight;
    tctx.safeArea = mSafeArea;
    tctx.deltaTime = std::max(1.0f / 240.0f, deltaTime);
    tctx.visible = mTouchHudEnabled;
    tctx.imguiCapturingMouse = io.WantCaptureMouse;
#if defined(__APPLE__) && TARGET_OS_IOS
    tctx.allowMouseSimulation = false;
#else
    tctx.allowMouseSimulation = true;
#endif
    tctx.drawerOpen = mDrawerOpen;
    tctx.drawerLeftX = drawerLeftX;
    tctx.nearbyStationLabel = findNearbyStationHint(sceneEditor.ModelData());
    if (mCharacterSystem != nullptr)
    {
        if (Agent* a = mCharacterSystem->Find(mCharacterSystem->Possessed()); a && a->controller)
        {
            tctx.weaponArmed = a->controller->Armed();
        }
    }

    mLastInput = mTouchOverlay.UpdateAndDraw(rawInput, tctx);
    if (mLastInput.cycleCameraPressed)
    {
        cycleCamera(renderData, sceneEditor.ModelData());
    }
}

void UserInterface::drawTopHudBar(RRenderData& renderData, SceneEditor& sceneEditor)
{
    const float safeL = static_cast<float>(mSafeArea.x);
    const float safeT = static_cast<float>(mSafeArea.y);
    const float safeR = mSafeArea.width > 0 ? static_cast<float>(mSafeArea.x + mSafeArea.width) : mWinWidth;

    const ImGuiWindowFlags hudFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                      ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                                      ImGuiWindowFlags_NoNav;

    // Top-left mini performance & camera badge
    ImGui::SetNextWindowPos(ImVec2(safeL + 10.0f, safeT + 8.0f), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.68f);
    if (ImGui::Begin("##MobilePerfBadge", nullptr, hudFlags))
    {
        const char* camNames[] = {"Free", "1P", "3P", "Fix"};
        const int camIdx = std::clamp(renderData.rdCameraRig.active, 0, 3);
        const std::string levelName = mMobileHooks.getCurrentLevelName ? mMobileHooks.getCurrentLevelName() : "Scene";
        const auto& ts = sceneEditor.ModelData().miTierStats;
        ImGui::Text("%.0f FPS (%.1fms) | %s | A:%d B:%d C:%d",
                    mFramesPerSecond,
                    renderData.rdFrameTime,
                    levelName.c_str(),
                    ts.tierACount,
                    ts.tierBCount,
                    ts.tierCCount);
        ImGui::SameLine();
        if (ImGui::SmallButton(fmt::format("Cam:{}", camNames[camIdx]).c_str()))
        {
            cycleCamera(renderData, sceneEditor.ModelData());
        }
        ImGui::SameLine();
        if (ImGui::SmallButton(mTouchHudEnabled ? "HUD:On" : "HUD:Off"))
        {
            mTouchHudEnabled = !mTouchHudEnabled;
        }
    }
    ImGui::End();

    // Top-right single collapse/expand drawer button
    ImGui::SetNextWindowPos(ImVec2(safeR - 10.0f, safeT + 8.0f), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
    ImGui::SetNextWindowBgAlpha(0.78f);
    if (ImGui::Begin("##MobileDrawerToggle", nullptr, hudFlags))
    {
        if (ImGui::Button(mDrawerOpen ? "Close Menu" : "Menu", ImVec2(110.0f, 34.0f)))
        {
            mDrawerOpen = !mDrawerOpen;
        }
    }
    ImGui::End();
}

void UserInterface::drawDrawer(RRenderData& renderData, SceneEditor& sceneEditor)
{
    const float safeT = static_cast<float>(mSafeArea.y);
    const float safeR = mSafeArea.width > 0 ? static_cast<float>(mSafeArea.x + mSafeArea.width) : mWinWidth;
    const float safeB = mSafeArea.height > 0 ? static_cast<float>(mSafeArea.y + mSafeArea.height) : mWinHeight;
    const float drawerW = std::clamp(mWinWidth * 0.40f, 300.0f, 430.0f);
    const float topY = safeT + 54.0f;
    const float drawerH = std::max(180.0f, safeB - topY - 10.0f);

    ImGui::SetNextWindowPos(ImVec2(safeR - drawerW - 8.0f, topY), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(drawerW, drawerH), ImGuiCond_Always);

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                   ImGuiWindowFlags_NoSavedSettings;

    if (ImGui::Begin("##MobileDrawer", nullptr, flags))
    {
        // 4 touch-friendly tabs
        const char* tabLabels[4] = {"Scene", "IK/Dbg", "Perf", "Ghost"};
        const float btnW = (ImGui::GetContentRegionAvail().x - 24.0f) * 0.25f;
        for (int i = 0; i < 4; ++i)
        {
            if (i > 0) ImGui::SameLine();
            const bool active = (mActiveTab == i);
            if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.52f, 0.78f, 1.0f));
            if (ImGui::Button(tabLabels[i], ImVec2(btnW, 34.0f)))
            {
                mActiveTab = i;
            }
            if (active) ImGui::PopStyleColor();
        }
        ImGui::Separator();

        if (ImGui::BeginChild("##DrawerScroll", ImVec2(0, 0), false))
        {
            switch (mActiveTab)
            {
                case 0: drawSceneTab(renderData, sceneEditor); break;
                case 1: drawIKDebugTab(renderData, sceneEditor); break;
                case 2: drawPerfTierTab(renderData, sceneEditor); break;
                case 3: drawGhostReplayTab(renderData, sceneEditor); break;
                default: break;
            }
        }
        ImGui::EndChild();
    }
    ImGui::End();
}

void UserInterface::drawSceneTab(RRenderData&, SceneEditor& sceneEditor)
{
    ImGui::TextUnformatted("Levels");
    const std::pair<const char*, const char*> levels[] = {
            {"Contact Lab", "level/contact_lab.level.json"},
            {"Tier Arena", "level/tier_arena.level.json"},
            {"Tideworks", "level/tideworks.level.json"},
    };
    const float w3 = (ImGui::GetContentRegionAvail().x - 16.0f) / 3.0f;
    for (int i = 0; i < 3; ++i)
    {
        if (i > 0) ImGui::SameLine();
        if (ImGui::Button(levels[i].first, ImVec2(w3, 34.0f)))
        {
            if (mMobileHooks.loadLevel)
            {
                mMobileHooks.loadLevel(levels[i].second, mSceneStatus);
            }
        }
    }

    if (mIKInteractionSystem != nullptr && !mIKInteractionSystem->Stations().empty())
    {
        ImGui::Separator();
        ImGui::Text("Contact_Lab Stations (%zu)", mIKInteractionSystem->Stations().size());
        if (ImGui::Button("Reset Props", ImVec2(120.0f, 30.0f)))
        {
            mIKInteractionSystem->ResetProps(&sceneEditor.ModelData());
            mSceneStatus = "Props reset";
        }
        ImGui::SameLine();
        if (ImGui::Button("Stop Interact", ImVec2(120.0f, 30.0f)))
        {
            if (mCharacterSystem != nullptr)
            {
                if (auto inst = sceneEditor.FindEntity(mCharacterSystem->Possessed()))
                {
                    mIKInteractionSystem->StopInteraction(*inst, mCollisionSystem);
                }
            }
        }

        const auto& stations = mIKInteractionSystem->Stations();
        const float colW = (ImGui::GetContentRegionAvail().x - 8.0f) * 0.5f;
        for (size_t i = 0; i < stations.size(); ++i)
        {
            if (i % 2 == 1) ImGui::SameLine();
            std::string label = stations[i].name;
            if (label.size() > 18) label = label.substr(0, 18);
            if (ImGui::Button(fmt::format("{}##st{}", label, i).c_str(), ImVec2(colW, 30.0f)))
            {
                if (mCharacterSystem != nullptr)
                {
                    if (auto inst = sceneEditor.FindEntity(mCharacterSystem->Possessed()))
                    {
                        mIKInteractionSystem->TeleportToStation(*inst, static_cast<int>(i), mCollisionSystem);
                        mSceneStatus = "Teleported to " + stations[i].name;
                    }
                }
            }
        }
    }

    ImGui::Separator();
    ImGui::TextUnformatted("PC File Server (Hot-Reload & Upload)");
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputText("##RemoteUrl", mRemoteUrlBuf, sizeof(mRemoteUrlBuf));
    if (ImGui::Checkbox("Enable Remote File Server", &mRemoteEnabled))
    {
        AssetVFS::Get().SetRemoteServer(mRemoteUrlBuf, mRemoteEnabled);
    }
    if (ImGui::Button("Sync & Reload Assets", ImVec2(-1.0f, 34.0f)))
    {
        AssetVFS::Get().SetRemoteServer(mRemoteUrlBuf, true);
        mRemoteEnabled = true;
        if (mMobileHooks.syncAndReloadRemote)
        {
            mMobileHooks.syncAndReloadRemote(mSceneStatus);
        }
        else
        {
            AssetVFS::Get().SyncRemoteManifest(800, &mSceneStatus);
        }
    }
    const RemoteSyncStatus& rs = AssetVFS::Get().GetRemoteStatus();
    ImGui::TextWrapped("VFS: %s (dl=%u)", rs.lastMessage.c_str(), rs.downloadedCount);
    if (!mSceneStatus.empty())
    {
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 1.0f, 1.0f), "%s", mSceneStatus.c_str());
    }
}

void UserInterface::drawIKDebugTab(RRenderData&, SceneEditor& sceneEditor)
{
    ModelAndInstanceData& scene = sceneEditor.ModelData();
    if (mIKSystem != nullptr)
    {
        IKRuntimeSettings& ik = mIKSystem->GetSettings();
        ImGui::Checkbox("Enable IK System", &ik.enabled);
        ImGui::Checkbox("Foot IK", &ik.enableFootIK);
        ImGui::SameLine();
        ImGui::Checkbox("Look-At", &ik.enableLookAt);
        ImGui::Checkbox("IK Targets", &ik.showTargets);
        ImGui::SameLine();
        ImGui::Checkbox("Probes", &ik.showProbes);
        ImGui::SameLine();
        ImGui::Checkbox("Skeleton 3D", &ik.showSkeleton3D);
        ImGui::SliderFloat("Pelvis HalfLife", &ik.pelvisHalfLifeSec, 0.02f, 0.25f, "%.3f s");
        ImGui::SliderFloat("Foot Ray Down", &ik.footProbeRayDown, 0.3f, 1.5f, "%.2f m");

        // Hot-swap solver on loaded character IK rigs
        ImGui::Separator();
        ImGui::TextUnformatted("Solver Override (Limb Chains)");
        const IKSolverType solvers[] = {
                IKSolverType::TwoBone,
                IKSolverType::CCD,
                IKSolverType::FABRIK,
                IKSolverType::Spline,
                IKSolverType::PBIK,
                IKSolverType::JacobianDLS,
        };
        const float w3 = (ImGui::GetContentRegionAvail().x - 16.0f) / 3.0f;
        for (int i = 0; i < 6; ++i)
        {
            if (i % 3 != 0) ImGui::SameLine();
            if (ImGui::Button(IKSolverTypeName(solvers[i]), ImVec2(w3, 30.0f)))
            {
                for (const auto& m : scene.miModelList)
                {
                    if (m && m->HasIKRig())
                    {
                        for (IKChainDesc& ch : m->MutableIKRig().Chains())
                        {
                            if (ch.name != "LookAt")
                            {
                                ch.solver = solvers[i];
                            }
                        }
                    }
                }
            }
        }
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Debug Overlays");
    if (mCollisionSystem != nullptr)
    {
        CollisionSystem::Settings& cs = mCollisionSystem->GetSettings();
        ImGui::Checkbox("Collision Enabled", &cs.enabled);
        ImGui::Checkbox("Collision Shapes", &cs.showShapes);
        ImGui::SameLine();
        ImGui::Checkbox("Collision AABB", &cs.showAABB);
    }
    ImGui::Checkbox("Level Statics", &scene.miShowLevelStatics);
    ImGui::SameLine();
    ImGui::Checkbox("Tier Rings", &scene.miTierSettings.showTierDistanceRings);
}

void UserInterface::drawPerfTierTab(RRenderData& renderData, SceneEditor& sceneEditor)
{
    ModelAndInstanceData& scene = sceneEditor.ModelData();

    ImGui::Text("FPS: %.1f (%.2f ms)", mFramesPerSecond, renderData.rdFrameTime);
    ImGui::Text("Resolution: %ux%u (scale %.2fx)",
                renderData.rdOutputResolution.x,
                renderData.rdOutputResolution.y,
                mResolutionScale);

    ImGui::Separator();
    ImGui::TextUnformatted("Render Resolution Scale");
    const float scales[] = {0.65f, 0.75f, 0.85f, 1.0f};
    const float w4 = (ImGui::GetContentRegionAvail().x - 24.0f) * 0.25f;
    for (int i = 0; i < 4; ++i)
    {
        if (i > 0) ImGui::SameLine();
        const bool sel = std::abs(mResolutionScale - scales[i]) < 0.02f;
        if (sel) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.55f, 0.40f, 1.0f));
        if (ImGui::Button(fmt::format("{:.0f}%", scales[i] * 100.0f).c_str(), ImVec2(w4, 32.0f)))
        {
            mResolutionScale = scales[i];
            if (mMobileHooks.setResolutionScale) mMobileHooks.setResolutionScale(mResolutionScale);
        }
        if (sel) ImGui::PopStyleColor();
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Target Frame Rate (ProMotion)");
    if (ImGui::RadioButton("60 FPS (Cool)", mTargetFps == 60))
    {
        mTargetFps = 60;
        if (mMobileHooks.setTargetFps) mMobileHooks.setTargetFps(60);
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("120 FPS (ProMotion)", mTargetFps == 120))
    {
        mTargetFps = 120;
        if (mMobileHooks.setTargetFps) mMobileHooks.setTargetFps(120);
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Animation Eval Tier");
    const char* schedNames[] = {"Auto (Budgeted)", "Force A (CPU)", "Force B (GPU)", "Force C (Crowd)"};
    int curSched = static_cast<int>(scene.miTierSettings.mode);
    if (ImGui::Combo("Tier Policy", &curSched, schedNames, 4))
    {
        scene.miTierSettings.mode = static_cast<TierScheduleMode>(curSched);
    }
    ImGui::Checkbox("Show Tier Visuals", &scene.miTierSettings.showTierVisuals);

    ImGui::Separator();
    ImGui::TextUnformatted("Crowd Stress Spawn");
    const int counts[] = {16, 64, 128};
    const float w3 = (ImGui::GetContentRegionAvail().x - 16.0f) / 3.0f;
    for (int i = 0; i < 3; ++i)
    {
        if (i > 0) ImGui::SameLine();
        if (ImGui::Button(fmt::format("+{} NPC", counts[i]).c_str(), ImVec2(w3, 32.0f)))
        {
            if (mMobileHooks.spawnCrowd) mMobileHooks.spawnCrowd(counts[i]);
        }
    }
}

void UserInterface::drawGhostReplayTab(RRenderData&, SceneEditor&)
{
    if (mGhostReplay == nullptr)
    {
        ImGui::TextUnformatted("GhostReplaySystem unavailable.");
        return;
    }

    const ReplayMode mode = mGhostReplay->Mode();
    ImGui::Text("Mode: %s | Frames: %d",
                mode == ReplayMode::Recording ? "Recording"
                : mode == ReplayMode::Replaying ? "Replaying"
                : mode == ReplayMode::Frozen    ? "Frozen"
                                                : "Idle",
                mGhostReplay->ActivePoses().FrameCount());

    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputText("##ReplayName", mReplayNameBuf, sizeof(mReplayNameBuf));

    const float w2 = (ImGui::GetContentRegionAvail().x - 8.0f) * 0.5f;
    if (mode != ReplayMode::Recording)
    {
        if (ImGui::Button("Start Record", ImVec2(w2, 34.0f)) && mGhostReplayHooks.startRecording)
        {
            mGhostReplayHooks.startRecording(mReplayNameBuf, mGhostStatus);
        }
    }
    else
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.20f, 0.20f, 1.0f));
        if (ImGui::Button("Stop Record", ImVec2(w2, 34.0f)) && mGhostReplayHooks.stopRecording)
        {
            mGhostReplayHooks.stopRecording(mGhostStatus);
        }
        ImGui::PopStyleColor();
    }
    ImGui::SameLine();
    if (ImGui::Button("Instant Replay", ImVec2(w2, 34.0f)))
    {
        if (mGhostReplay->FreezeInstantReplay())
        {
            mGhostStatus = "Frozen rolling buffer";
        }
    }

    if (mode == ReplayMode::Frozen)
    {
        const int maxFrame = std::max(0, mGhostReplay->ActivePoses().FrameCount() - 1);
        int scrub = mGhostReplay->ScrubFrame();
        ImGui::SetNextItemWidth(-1.0f);
        if (ImGui::SliderInt("##Scrub", &scrub, 0, maxFrame, "Frame %d"))
        {
            mGhostReplay->SetScrubFrame(scrub);
        }
        if (ImGui::Button("< -1", ImVec2(64.0f, 30.0f))) mGhostReplay->StepScrub(-1);
        ImGui::SameLine();
        if (ImGui::Button(mGhostReplay->FrozenPlaying() ? "Pause" : "Play", ImVec2(80.0f, 30.0f)))
        {
            mGhostReplay->SetFrozenPlaying(!mGhostReplay->FrozenPlaying());
        }
        ImGui::SameLine();
        if (ImGui::Button("+1 >", ImVec2(64.0f, 30.0f))) mGhostReplay->StepScrub(1);
        ImGui::SameLine();
        if (ImGui::Button("Exit", ImVec2(64.0f, 30.0f))) mGhostReplay->ExitFrozen();
    }

    ImGui::Separator();
    GhostVisualSettings& gs = mGhostReplay->Settings();
    const char* dispModes[] = {"Off", "Live Trail", "Range Spread", "A/B Compare"};
    int dm = static_cast<int>(gs.displayMode);
    if (ImGui::Combo("Ghost Mode", &dm, dispModes, 4))
    {
        gs.displayMode = static_cast<GhostDisplayMode>(dm);
    }
    const char* styleNames[] = {"Rim Solid", "Wireframe", "Both"};
    int st = static_cast<int>(gs.style);
    if (ImGui::Combo("Ghost Style", &st, styleNames, 3))
    {
        gs.style = static_cast<GhostStyle>(st);
    }
    ImGui::SliderInt("Ghost Count", &gs.ghostCount, 1, 16);

    ImGui::Separator();
    if (ImGui::Button("Upload Replay to PC", ImVec2(-1.0f, 36.0f)) && mGhostReplayHooks.uploadLatestReplayToPc)
    {
        mGhostReplayHooks.uploadLatestReplayToPc(mGhostStatus);
    }
    if (!mGhostStatus.empty())
    {
        ImGui::TextWrapped("%s", mGhostStatus.c_str());
    }
}

void UserInterface::Render(RRenderData&)
{
    ImGui::Render();
}

void UserInterface::Cleanup(RRenderData& renderData)
{
    if (renderData.rdImgui != nullptr)
    {
        renderData.NRI.DestroyImgui(renderData.rdImgui);
        renderData.rdImgui = nullptr;
    }

    if (ImGui::GetCurrentContext() != nullptr)
    {
        if (renderData.rdSDLWindow != nullptr)
        {
            ImGui_ImplSDL3_Shutdown();
        }
        ImGui::DestroyContext();
    }
}
