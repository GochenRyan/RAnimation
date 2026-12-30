#include <Renderer/UserInterface.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <fmt/format.h>
#include <glm/gtc/type_ptr.hpp>
#include <imgui.h>
#include <imgui_impl_sdl3.h>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKRigAsset.h>
#include <IK/IKSystem.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>
#include <Platform/AssetVFS.h>
#include <RHIWrap/Helper.h>
#include <Tools/GhostReplaySystem.h>
#include <UI/JointLimitGauge.h>

using namespace RAnimation;

bool UserInterface::Init(RRenderData& renderData)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
#if RANIM_PLATFORM_IOS
    io.IniFilename = nullptr; // Avoid writing imgui.ini inside iOS read-only bundle
    io.ConfigFlags |= ImGuiConfigFlags_IsTouchScreen;
#endif
#if RANIM_ENABLE_DESKTOP_UI
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
#endif
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    io.BackendRendererName = "NRI";

    // Rasterize crisp 2x integer font (26px) so 3x Retina iPhone UI text stays sharp without bitmap blur.
    ImFontConfig fontCfg{};
    fontCfg.SizePixels = 26.0f;
    io.Fonts->AddFontDefault(&fontCfg);

    // Classic compact desktop style (matches SkeletalAnimIK)
    ImGui::StyleColorsDark();
    mDesktopBaseStyle = ImGui::GetStyle();

    // Touch-friendly mobile drawer style
    mMobileBaseStyle = mDesktopBaseStyle;
    mMobileBaseStyle.WindowRounding = 10.0f;
    mMobileBaseStyle.FrameRounding = 7.0f;
    mMobileBaseStyle.GrabRounding = 6.0f;
    mMobileBaseStyle.TabRounding = 6.0f;
    mMobileBaseStyle.ScrollbarRounding = 8.0f;
    mMobileBaseStyle.FramePadding = ImVec2(10.0f, 7.0f);
    mMobileBaseStyle.ItemSpacing = ImVec2(8.0f, 8.0f);
    mMobileBaseStyle.GrabMinSize = 22.0f;
    mMobileBaseStyle.ScrollbarSize = 18.0f;
    mMobileBaseStyle.Colors[ImGuiCol_WindowBg] = ImVec4(0.07f, 0.09f, 0.12f, 0.90f);
    mMobileBaseStyle.Colors[ImGuiCol_Button] = ImVec4(0.16f, 0.24f, 0.34f, 0.95f);
    mMobileBaseStyle.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.22f, 0.36f, 0.52f, 1.0f);
    mMobileBaseStyle.Colors[ImGuiCol_ButtonActive] = ImVec4(0.28f, 0.48f, 0.70f, 1.0f);

    mAppliedStyleScale = -1.0f;
    mAppliedStyleMode = mPresentationMode;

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
    imguiDesc.descriptorPoolSize = 16384;
    NRI_ABORT_ON_FAILURE(renderData.NRI.CreateImgui(*renderData.rdDevice, imguiDesc, renderData.rdImgui));

    const RemoteSyncStatus rs = AssetVFS::Get().GetRemoteStatus();
    std::snprintf(mRemoteUrlBuf, sizeof(mRemoteUrlBuf), "%s", rs.serverUrl.c_str());
    mRemoteEnabled = rs.enabled;
    return true;
}

void UserInterface::SetPresentationMode(UiPresentationMode mode)
{
#if RANIM_ENABLE_DESKTOP_UI
    mPresentationMode = mode;
#else
    (void)mode;
    mPresentationMode = UiPresentationMode::Mobile;
#endif
    if (mPresentationMode == UiPresentationMode::Desktop)
    {
        mTouchOverlay.ResetTouches();
    }
}

void UserInterface::HideMouse(bool hide)
{
    ImGuiIO& io = ImGui::GetIO();
    if (hide)
    {
        io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
    }
    else
    {
        io.ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
    }
}

void UserInterface::SetWindowMetrics(const IWindow* window)
{
    if (!window) return;
    mWinWidth = static_cast<float>(std::max(1, window->GetWidth()));
    mWinHeight = static_cast<float>(std::max(1, window->GetHeight()));
    mDisplayScale = std::max(1.0f, window->GetDisplayScale());
    mSafeArea = window->GetSafeArea();
}

std::shared_ptr<ModelInstance> UserInterface::resolveActiveCharacter(const ModelAndInstanceData& scene) const
{
    auto isSkinned = [&](const std::shared_ptr<ModelInstance>& cand) -> bool
    {
        return cand && cand->GetModel() && !scene.IsStaticLayerModel(cand->GetModel().get()) &&
               !cand->GetModel()->GetNodeList().empty() && !cand->GetModel()->GetBindPose().empty();
    };
    if (mCharacterSystem != nullptr)
    {
        if (const Agent* a = mCharacterSystem->Find(mCharacterSystem->Possessed()); a && isSkinned(a->instance))
        {
            return a->instance;
        }
    }
    if (scene.miSelectedInstance >= 0 && scene.miSelectedInstance < static_cast<int>(scene.miModelInstances.size()))
    {
        const auto& c = scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)];
        if (isSkinned(c)) return c;
    }
    if (scene.miFollowInstance >= 0 && scene.miFollowInstance < static_cast<int>(scene.miModelInstances.size()))
    {
        const auto& c = scene.miModelInstances[static_cast<size_t>(scene.miFollowInstance)];
        if (isSkinned(c)) return c;
    }
    for (const auto& c : scene.miModelInstances)
    {
        if (isSkinned(c) && c->GetModel()->HasIKRig()) return c;
    }
    for (const auto& c : scene.miModelInstances)
    {
        if (isSkinned(c)) return c;
    }
    return nullptr;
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

void UserInterface::resetActiveCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData)
{
    CameraRig& rig = renderData.rdCameraRig;
    const CameraType active = rig.ActiveType();
    if (active == CameraType::Free)
    {
        rig.free.Reset();
        return;
    }
    if (active == CameraType::FirstPerson)
    {
        rig.firstPerson.Reset();
        return;
    }
    if (active == CameraType::ThirdPerson)
    {
        rig.thirdPerson.Reset();
        if (modInstData.miFollowInstance >= 0 &&
            modInstData.miFollowInstance < static_cast<int>(modInstData.miModelInstances.size()))
        {
            if (const auto& inst = modInstData.miModelInstances[static_cast<size_t>(modInstData.miFollowInstance)])
            {
                rig.thirdPerson.AlignBehindCharacter(inst->GetInstanceSettings().mWorldRotation.y);
            }
        }
        return;
    }
    rig.stationary.Reset();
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

    // NRI CmdDrawImgui renders in 1:1 framebuffer pixel coordinates (it does not apply DisplayFramebufferScale).
    // Drive ImGui directly in framebuffer pixels and scale all layout/font/style sizes by mUiScale so UI stays
    // full-screen and physically consistent across 3x Retina iPhone, Resolution Scale changes, and desktop DPI.
    mFbWidth = static_cast<float>(std::max(1u, renderData.rdOutputResolution.x));
    mFbHeight = static_cast<float>(std::max(1u, renderData.rdOutputResolution.y));
    const float scaleX = mWinWidth > 0.0f ? (mFbWidth / mWinWidth) : 1.0f;
    const float scaleY = mWinHeight > 0.0f ? (mFbHeight / mWinHeight) : 1.0f;
    mUiScale = std::clamp(scaleY, 0.75f, 4.0f);

    mSafeAreaPx.x = static_cast<int>(std::round(static_cast<float>(mSafeArea.x) * scaleX));
    mSafeAreaPx.y = static_cast<int>(std::round(static_cast<float>(mSafeArea.y) * scaleY));
    mSafeAreaPx.width = static_cast<int>(std::round(static_cast<float>(mSafeArea.width) * scaleX));
    mSafeAreaPx.height = static_cast<int>(std::round(static_cast<float>(mSafeArea.height) * scaleY));
    if (mSafeAreaPx.width <= 0 || mSafeAreaPx.height <= 0)
    {
        mSafeAreaPx = SafeAreaRect{0, 0, static_cast<int>(mFbWidth), static_cast<int>(mFbHeight)};
    }

    if (mAppliedStyleMode != mPresentationMode || std::abs(mUiScale - mAppliedStyleScale) > 0.01f)
    {
        ImGuiStyle& style = ImGui::GetStyle();
        style = (mPresentationMode == UiPresentationMode::Desktop) ? mDesktopBaseStyle : mMobileBaseStyle;
        style.ScaleAllSizes(mUiScale);
        mAppliedStyleScale = mUiScale;
        mAppliedStyleMode = mPresentationMode;
    }

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(mFbWidth, mFbHeight);
    io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);

    // Base font is rasterized at 26px: target 13.5 pt in Desktop mode (classic crisp density), 14.5 pt in Mobile mode.
    const float targetPt = (mPresentationMode == UiPresentationMode::Desktop) ? 13.5f : 14.5f;
    io.FontGlobalScale = std::clamp((targetPt * mUiScale) / 26.0f, 0.45f, 2.5f);

    if (inputInjector)
    {
        inputInjector(io);
    }

    ImGui::NewFrame();

    const float drawerWidth = std::clamp(mFbWidth * 0.42f, 320.0f * mUiScale, 460.0f * mUiScale);
    const float safeR = mSafeAreaPx.width > 0 ? static_cast<float>(mSafeAreaPx.x + mSafeAreaPx.width) : mFbWidth;
    const float drawerLeftX = safeR - drawerWidth - 8.0f * mUiScale;

    bool showTouchHud = mTouchHudEnabled;
#if RANIM_ENABLE_DESKTOP_UI
    if (mPresentationMode == UiPresentationMode::Desktop)
    {
        drawDesktopUi(renderData, sceneEditor);
        showTouchHud = false;
    }
    else
#endif
    {
        const float instantFps = renderData.rdFrameTime > 0.0001f ? (1000.0f / renderData.rdFrameTime) : 60.0f;
        mFramesPerSecond = 0.92f * mFramesPerSecond + 0.08f * instantFps;
        drawTopHudBar(renderData, sceneEditor);
        if (mDrawerOpen)
        {
            drawDrawer(renderData, sceneEditor);
        }
    }

    TouchControlsOverlay::Context tctx{};
    tctx.windowWidth = mFbWidth;
    tctx.windowHeight = mFbHeight;
    tctx.uiScale = mUiScale;
    tctx.safeArea = mSafeAreaPx;
    tctx.deltaTime = std::max(1.0f / 240.0f, deltaTime);
    tctx.visible = showTouchHud;
    tctx.imguiCapturingMouse = io.WantCaptureMouse;
#if RANIM_PLATFORM_IOS
    tctx.allowMouseSimulation = false;
#else
    tctx.allowMouseSimulation = (mPresentationMode == UiPresentationMode::Mobile);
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
    const float s = mUiScale;
    const float safeL = static_cast<float>(mSafeAreaPx.x);
    const float safeT = static_cast<float>(mSafeAreaPx.y);
    const float safeR = mSafeAreaPx.width > 0 ? static_cast<float>(mSafeAreaPx.x + mSafeAreaPx.width) : mFbWidth;

    const ImGuiWindowFlags hudFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                      ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                                      ImGuiWindowFlags_NoNav;

    // Top-left mini performance & camera badge
    ImGui::SetNextWindowPos(ImVec2(safeL + 10.0f * s, safeT + 8.0f * s), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.72f);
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
#if RANIM_ENABLE_DESKTOP_UI
        ImGui::SameLine();
        if (ImGui::SmallButton("Desktop UI"))
        {
            SetPresentationMode(UiPresentationMode::Desktop);
        }
#endif
    }
    ImGui::End();

    // Top-right single collapse/expand drawer button
    ImGui::SetNextWindowPos(ImVec2(safeR - 10.0f * s, safeT + 8.0f * s), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
    ImGui::SetNextWindowBgAlpha(0.80f);
    if (ImGui::Begin("##MobileDrawerToggle", nullptr, hudFlags))
    {
        if (ImGui::Button(mDrawerOpen ? "Close Menu" : "Menu", ImVec2(110.0f * s, 34.0f * s)))
        {
            mDrawerOpen = !mDrawerOpen;
        }
    }
    ImGui::End();
}

void UserInterface::drawDrawer(RRenderData& renderData, SceneEditor& sceneEditor)
{
    const float s = mUiScale;
    const float safeT = static_cast<float>(mSafeAreaPx.y);
    const float safeR = mSafeAreaPx.width > 0 ? static_cast<float>(mSafeAreaPx.x + mSafeAreaPx.width) : mFbWidth;
    const float safeB = mSafeAreaPx.height > 0 ? static_cast<float>(mSafeAreaPx.y + mSafeAreaPx.height) : mFbHeight;
    const float drawerW = std::clamp(mFbWidth * 0.42f, 320.0f * s, 460.0f * s);
    const float topY = safeT + 56.0f * s;
    const float drawerH = std::max(180.0f * s, safeB - topY - 10.0f * s);

    ImGui::SetNextWindowPos(ImVec2(safeR - drawerW - 8.0f * s, topY), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(drawerW, drawerH), ImGuiCond_Always);

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                   ImGuiWindowFlags_NoSavedSettings;

    if (ImGui::Begin("##MobileDrawer", nullptr, flags))
    {
        const char* tabLabels[4] = {"Scene", "IK/Dbg", "Perf", "Ghost"};
        const float spacing = ImGui::GetStyle().ItemSpacing.x;
        const float btnW = (ImGui::GetContentRegionAvail().x - spacing * 3.0f) * 0.25f;
        for (int i = 0; i < 4; ++i)
        {
            if (i > 0) ImGui::SameLine();
            const bool active = (mActiveTab == i);
            if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.52f, 0.78f, 1.0f));
            if (ImGui::Button(tabLabels[i], ImVec2(btnW, 34.0f * s)))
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

void UserInterface::drawSceneTab(RRenderData& renderData, SceneEditor& sceneEditor)
{
    const float s = mUiScale;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    ImGui::TextUnformatted("Levels");
    const std::pair<const char*, const char*> levels[] = {
            {"Contact Lab", "level/contact_lab.level.json"},
            {"Tier Arena", "level/tier_arena.level.json"},
            {"Tideworks", "level/tideworks.level.json"},
    };
    const float w3 = (ImGui::GetContentRegionAvail().x - spacing * 2.0f) / 3.0f;
    for (int i = 0; i < 3; ++i)
    {
        if (i > 0) ImGui::SameLine();
        if (ImGui::Button(levels[i].first, ImVec2(w3, 34.0f * s)))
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
        if (ImGui::CollapsingHeader(fmt::format("Contact_Lab Stations ({})", mIKInteractionSystem->Stations().size()).c_str(),
                                    ImGuiTreeNodeFlags_DefaultOpen))
        {
            const float colW = (ImGui::GetContentRegionAvail().x - spacing) * 0.5f;
            if (ImGui::Button("Reset Props", ImVec2(colW, 32.0f * s)))
            {
                mIKInteractionSystem->ResetProps(&sceneEditor.ModelData());
                mSceneStatus = "Props reset";
            }
            ImGui::SameLine();
            if (ImGui::Button("Stop Interact", ImVec2(colW, 32.0f * s)))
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
            for (size_t i = 0; i < stations.size(); ++i)
            {
                if (i % 2 == 1) ImGui::SameLine();
                std::string label = stations[i].name;
                if (label.size() > 18) label = label.substr(0, 18);
                if (ImGui::Button(fmt::format("{}##st{}", label, i).c_str(), ImVec2(colW, 32.0f * s)))
                {
                    if (mCharacterSystem != nullptr)
                    {
                        if (auto inst = sceneEditor.FindEntity(mCharacterSystem->Possessed()))
                        {
                            mIKInteractionSystem->TeleportToStation(*inst, static_cast<int>(i), mCollisionSystem);
                            if (Agent* ag = mCharacterSystem->FindByInstance(inst.get()); ag && ag->controller)
                            {
                                ag->controller->SyncMotionFromInstance(true);
                            }
                            mSceneStatus = "Teleported to " + stations[i].name;
                        }
                    }
                }
            }
        }
    }

    // Camera Controls (Spring Arm Collision, Distance/Pitch/Turn Rate, Align/Reset)
    if (ImGui::CollapsingHeader("Camera Controls"))
    {
        const char* camNames[] = {"Free", "First Person", "Third Person", "Stationary"};
        ImGui::Combo("Active Camera", &renderData.rdCameraRig.active, camNames, 4);
        ThirdPersonCamera& tp = renderData.rdCameraRig.thirdPerson;
        ImGui::Checkbox("Spring Arm Collision", &tp.springArmCollision);
        if (tp.springArmCollision)
        {
            ImGui::SliderFloat("Probe Margin", &tp.springArmMargin, 0.05f, 0.60f, "%.2f m");
        }
        ImGui::SliderFloat("3P Distance", &tp.distance, 1.5f, 12.0f, "%.2f m");
        ImGui::SliderFloat("3P Pitch", &tp.pitchDeg, -65.0f, 45.0f, "%.1f deg");
        ImGui::SliderFloat("3P Turn Rate", &tp.characterTurnRateDeg, 120.0f, 1080.0f, "%.0f deg/s");
        const float w2 = (ImGui::GetContentRegionAvail().x - spacing) * 0.5f;
        if (ImGui::Button("Align Behind", ImVec2(w2, 32.0f * s)) && mCharacterSystem != nullptr)
        {
            if (Agent* a = mCharacterSystem->Find(mCharacterSystem->Possessed()); a && a->controller)
            {
                tp.AlignBehindCharacter(a->controller->Motion().yawDeg);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset Camera", ImVec2(w2, 32.0f * s)))
        {
            resetActiveCamera(renderData, sceneEditor.ModelData());
        }
    }

    if (ImGui::CollapsingHeader("PC File Server (Hot-Reload & Upload)"))
    {
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputText("##RemoteUrl", mRemoteUrlBuf, sizeof(mRemoteUrlBuf));
        if (ImGui::Checkbox("Enable Remote File Server", &mRemoteEnabled))
        {
            AssetVFS::Get().SetRemoteServer(mRemoteUrlBuf, mRemoteEnabled);
        }
        if (ImGui::Button("Sync & Reload Assets", ImVec2(-1.0f, 36.0f * s)))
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
        const RemoteSyncStatus rs = AssetVFS::Get().GetRemoteStatus();
        ImGui::TextWrapped("VFS: %s (dl=%u)", rs.lastMessage.c_str(), rs.downloadedCount);
    }

    if (!mSceneStatus.empty())
    {
        ImGui::TextColored(ImVec4(0.55f, 0.90f, 1.0f, 1.0f), "%s", mSceneStatus.c_str());
    }
}

void UserInterface::drawIKDebugTab(RRenderData&, SceneEditor& sceneEditor)
{
    const float s = mUiScale;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    ModelAndInstanceData& scene = sceneEditor.ModelData();
    const std::shared_ptr<ModelInstance> activeChar = resolveActiveCharacter(scene);

    // ---- 1. Top Quick Visualization & Master Switches (always visible at top) -----------------------
    {
        static const char* kWireModes[] = {"Solid", "Wireframe", "Solid + Wireframe"};
        int wm = std::clamp(static_cast<int>(scene.miWireframeMode), 0, 2);
        if (ImGui::Combo("Wireframe", &wm, kWireModes, 3))
        {
            scene.miWireframeMode = static_cast<ModelAndInstanceData::WireframeMode>(wm);
        }
    }

    if (mIKSystem != nullptr)
    {
        IKRuntimeSettings& ik = mIKSystem->GetSettings();
        const IKFrameStats& st = mIKSystem->LastStats();
        ImGui::TextDisabled("IK A:%u B(GPU):%u C:%u | rays:%u | %.0f us",
                            st.aTierActive, st.bTierGpuActive, st.cTierSkipped, st.rayCastsThisFrame, st.prepareUs);

        ImGui::Checkbox("Enable IK", &ik.enabled);
        ImGui::SameLine();
        ImGui::Checkbox("B-Tier GPU IK", &ik.enableBTierGpuIK);

        ImGui::Checkbox("Foot IK", &ik.enableFootIK);
        ImGui::SameLine();
        ImGui::Checkbox("Look-At", &ik.enableLookAt);
        ImGui::SameLine();
        ImGui::Checkbox("Twist", &ik.enableTwist);

        ImGui::SeparatorText("3D Skeleton & Limit Visualization");
        ImGui::Checkbox("3D Skeleton", &ik.showSkeleton3D);
        ImGui::SameLine();
        ImGui::Checkbox("X-Ray", &ik.skeletonXRay);
        ImGui::SameLine();
        ImGui::Checkbox("Poles", &ik.showPoles);

        ImGui::Checkbox("Limits (SwingTwist)", &ik.showLimits);
        ImGui::SameLine();
        ImGui::Checkbox("Focused Only", &ik.showLimitsFocusedOnly);

        ImGui::Checkbox("Targets", &ik.showTargets);
        ImGui::SameLine();
        ImGui::Checkbox("Probes", &ik.showProbes);

        // ---- 2. Joint Limits (Swing-Twist / Hinge) + Compact Live 2D Gauge --------------------------
        if (activeChar && activeChar->GetModel() && activeChar->GetModel()->HasIKRig() &&
            ImGui::CollapsingHeader("Joint Limits & Swing-Twist (2D Gauge)"))
        {
            Model& model = *activeChar->GetModel();
            IKRigAsset& rig = model.MutableIKRig();
            auto& limits = rig.JointLimits();
            if (!limits.empty())
            {
                mMobileSelectedLimitIdx = std::clamp(mMobileSelectedLimitIdx, 0, static_cast<int>(limits.size()) - 1);
                IKJointLimit& lim = limits[static_cast<size_t>(mMobileSelectedLimitIdx)];
                const std::string preview = fmt::format("{} ({})",
                                                        lim.bone,
                                                        lim.type == IKLimitType::Hinge ? "Hinge" : "SwingTwist");
                if (ImGui::BeginCombo("Joint", preview.c_str()))
                {
                    for (int i = 0; i < static_cast<int>(limits.size()); ++i)
                    {
                        const IKJointLimit& cand = limits[static_cast<size_t>(i)];
                        const std::string item = fmt::format("{} [{}]##mlim{}",
                                                             cand.bone,
                                                             cand.type == IKLimitType::Hinge ? "Hinge" : "SwingTwist",
                                                             i);
                        const bool isSel = (i == mMobileSelectedLimitIdx);
                        if (ImGui::Selectable(item.c_str(), isSel))
                        {
                            mMobileSelectedLimitIdx = i;
                            ik.selectedBoneIndex = cand.nodeIndex;
                        }
                        if (isSel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }

                // Keep 3D Focused-Only cone synced to selected joint
                if (ik.selectedBoneIndex < 0 && lim.nodeIndex >= 0)
                {
                    ik.selectedBoneIndex = lim.nodeIndex;
                }

                // Live 2D Swing-Twist / Hinge gauge from A-tier CPU pose (falls back to bind pose on B/C)
                const auto& bindPose = model.GetBindPose();
                const bool hasCpu = EvalModeIsCpuAuthoritative(activeChar->GetEffectiveEvalMode()) &&
                                    activeChar->HasCleanCpuPose();
                const std::vector<Transform>& livePose = hasCpu ? activeChar->EnsureCpuPose() : bindPose;
                glm::quat qDelta(1.0f, 0.0f, 0.0f, 0.0f);
                if (lim.nodeIndex >= 0 && static_cast<size_t>(lim.nodeIndex) < livePose.size() &&
                    static_cast<size_t>(lim.nodeIndex) < bindPose.size())
                {
                    const size_t ni = static_cast<size_t>(lim.nodeIndex);
                    qDelta = glm::normalize(glm::inverse(bindPose[ni].R) * livePose[ni].R);
                    if (qDelta.w < 0.0f) qDelta = -qDelta;
                }
                DrawJointLimitGauge2D(lim, qDelta, s, "mob");

                ImGui::PushID(mMobileSelectedLimitIdx);
                if (lim.type == IKLimitType::Hinge)
                {
                    if (ImGui::SliderFloat("Min Deg", &lim.minAngleDeg, -180.0f, 180.0f, "%.1f"))
                        lim.maxAngleDeg = std::max(lim.maxAngleDeg, lim.minAngleDeg);
                    if (ImGui::SliderFloat("Max Deg", &lim.maxAngleDeg, -180.0f, 180.0f, "%.1f"))
                        lim.minAngleDeg = std::min(lim.minAngleDeg, lim.maxAngleDeg);
                }
                else
                {
                    ImGui::SliderFloat("Swing +X", &lim.swingPosXDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing -X", &lim.swingNegXDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing +Z", &lim.swingPosZDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing -Z", &lim.swingNegZDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Twist Min", &lim.twistMinDeg, -160.0f, 0.0f, "%.1f");
                    ImGui::SliderFloat("Twist Max", &lim.twistMaxDeg, 0.0f, 160.0f, "%.1f");
                }
                ImGui::SliderFloat("Softness", &lim.softness, 0.0f, kMaxJointLimitSoftness, "%.2f");
                ImGui::SliderFloat("Stiffness", &lim.stiffness, 0.0f, 1.0f, "%.2f");
                ImGui::PopID();
            }

            if (!rig.TwistDrivers().empty() && ImGui::TreeNode("Twist Drivers"))
            {
                for (size_t ti = 0; ti < rig.TwistDrivers().size(); ++ti)
                {
                    IKTwistDriver& td = rig.TwistDrivers()[ti];
                    ImGui::PushID(static_cast<int>(ti));
                    ImGui::SliderFloat(td.drivenBone.c_str(), &td.ratio, -1.0f, 1.0f, "%.2f");
                    ImGui::PopID();
                }
                ImGui::TreePop();
            }
        }

        // ---- 3. Foot IK Parameters ------------------------------------------------------------------
        if (ImGui::CollapsingHeader("Foot IK Parameters"))
        {
            int probeModeIdx = static_cast<int>(ik.footProbeMode);
            const char* probeItems[] = {
                    FootProbeModeName(FootProbeMode::SingleRay),
                    FootProbeModeName(FootProbeMode::MidFootSphereCast),
                    FootProbeModeName(FootProbeMode::TwoPointHeelToe),
                    FootProbeModeName(FootProbeMode::ThreePointTriangle),
            };
            if (ImGui::Combo("Probe Mode", &probeModeIdx, probeItems, 4))
            {
                ik.footProbeMode = static_cast<FootProbeMode>(std::clamp(probeModeIdx, 0, 3));
            }
            if (ik.footProbeMode == FootProbeMode::MidFootSphereCast)
            {
                ImGui::SliderFloat("Sphere Radius", &ik.footProbeSphereRadius, 0.02f, 0.16f, "%.3f m");
            }
            ImGui::Checkbox("Foot Lock", &ik.enableFootLock);
            ImGui::SameLine();
            ImGui::Checkbox("Toe Roll", &ik.enableToeRoll);
            ImGui::Checkbox("XZ Pull-back", &ik.enableFootPullBackXZ);
            ImGui::SameLine();
            ImGui::Checkbox("Idle Mirror", &ik.enableIdleStanceMirror);
            if (ik.enableFootPullBackXZ)
            {
                ImGui::SliderFloat("Max Pull-back", &ik.maxFootPullBackXZ, 0.0f, 0.12f, "%.3f m");
            }
            ImGui::SliderFloat("Foot Weight", &ik.footWeight, 0.0f, 1.0f, "%.2f");
            ImGui::SliderFloat("Foot Offset", &ik.footHeightOffset, 0.0f, 0.25f, "%.4f m");
            ImGui::SliderFloat("Lift Thresh", &ik.footLiftThreshold, 0.02f, 0.35f, "%.3f m");
            ImGui::SliderFloat("Max Step Up", &ik.maxStepUp, 0.05f, 0.90f, "%.2f m");
            ImGui::SliderFloat("Max Step Down", &ik.maxStepDown, 0.05f, 0.90f, "%.2f m");
            ImGui::SliderFloat("Pelvis Weight", &ik.pelvisOffsetWeight, 0.0f, 1.0f, "%.2f");
            ImGui::SliderFloat("Max Pelvis Drop", &ik.maxPelvisDrop, 0.05f, 0.50f, "%.2f m");
            ImGui::SliderFloat("Max Pitch", &ik.maxFootPitchDeg, 0.0f, 60.0f, "%.1f deg");
            ImGui::SliderFloat("Max Roll", &ik.maxFootRollDeg, 0.0f, 45.0f, "%.1f deg");
            ImGui::SliderFloat("Soft Extension", &ik.softExtensionStart, 0.80f, 0.999f, "%.3f");
            ImGui::SliderFloat("Foot HalfLife", &ik.footHalfLifeSec, 0.0f, 0.25f, "%.3f s");
            ImGui::SliderFloat("Pelvis HalfLife", &ik.pelvisHalfLifeSec, 0.0f, 0.30f, "%.3f s");
            ImGui::SliderFloat("Ray Up", &ik.footProbeRayUp, 0.1f, 1.2f, "%.2f m");
            ImGui::SliderFloat("Ray Down", &ik.footProbeRayDown, 0.1f, 1.5f, "%.2f m");
            ImGui::SliderInt("B-Tier Interval", &ik.bTierProbeInterval, 1, 8);
        }

        // ---- 4. Look-At / Gaze Parameters -----------------------------------------------------------
        if (ImGui::CollapsingHeader("Look-At / Gaze"))
        {
            ImGui::SliderFloat("Look-At Weight", &ik.lookAtWeight, 0.0f, 1.0f, "%.2f");
            ImGui::Checkbox("Orbit Target", &ik.gazeUseOrbitTarget);
            ImGui::SameLine();
            ImGui::Checkbox("Follow Camera", &ik.gazeFollowCamera);
            if (ik.gazeUseOrbitTarget && !ik.gazeFollowCamera)
            {
                ImGui::SliderFloat("Orbit Speed", &ik.gazeOrbitSpeed, 0.0f, 3.0f, "%.2f");
                ImGui::SliderFloat("Orbit Radius", &ik.gazeOrbitRadius, 0.5f, 5.0f, "%.2f m");
            }
            if (!ik.gazeUseOrbitTarget && !ik.gazeFollowCamera)
            {
                ImGui::DragFloat3("Manual Target", &ik.gazeManualTarget.x, 0.05f);
            }
            ImGui::SliderFloat("Max Head Deg", &ik.maxHeadAngleDeg, 10.0f, 95.0f, "%.1f");
            ImGui::SliderFloat("Dead Zone Deg", &ik.deadZoneDeg, 0.0f, 20.0f, "%.1f");
            ImGui::SliderFloat("Fade Out Deg", &ik.fadeOutAngleDeg, 60.0f, 175.0f, "%.1f");
            ImGui::SliderFloat("Head HalfLife", &ik.headHalfLifeSec, 0.0f, 0.40f, "%.3f s");
        }

        // ---- 5. Full-Body IK (A-Tier Multi-Effector) ------------------------------------------------
        if (ImGui::CollapsingHeader("Full-Body IK (PBIK / JacobianDLS)"))
        {
            ImGui::Checkbox("Enable Full-Body IK", &ik.enableFullBodyIK);
            static const char* kFbSolvers[] = {"PBIK", "JacobianDLS"};
            int fbIdx = (ik.fullBodySolver == IKSolverType::JacobianDLS) ? 1 : 0;
            if (ImGui::Combo("FB Solver", &fbIdx, kFbSolvers, 2))
            {
                ik.fullBodySolver = (fbIdx == 1) ? IKSolverType::JacobianDLS : IKSolverType::PBIK;
            }
            ImGui::Checkbox("Lock Root (Pelvis)", &ik.fullBodyLockRoot);
            ImGui::SliderInt("FB Max Iter", &ik.fullBodyMaxIterations, 2, 32);
            ImGui::SliderFloat("Pelvis Stiffness", &ik.fullBodyPelvisStiffness, 0.05f, 0.98f, "%.2f");
            ImGui::SliderFloat("CoM Pull", &ik.fullBodyComPullWeight, 0.0f, 1.0f, "%.2f");
            if (ik.fullBodySolver == IKSolverType::JacobianDLS)
            {
                ImGui::SliderFloat("DLS Lambda", &ik.fullBodyDampingLambda, 0.02f, 1.0f, "%.2f");
                ImGui::SliderFloat("Null-Space Wt", &ik.fullBodyNullSpaceWeight, 0.0f, 0.5f, "%.2f");
            }
        }

        // ---- 6. Contact_Lab Interactions & Props ----------------------------------------------------
        if (mIKInteractionSystem != nullptr && ImGui::CollapsingHeader("Contact_Lab Interactions"))
        {
            IKInteractionSettings& is = mIKInteractionSystem->Settings();
            ImGui::Checkbox("Enable Interactions", &is.enabled);
            ImGui::SameLine();
            ImGui::Checkbox("Show Props/Stations", &is.showStationsAndProps);
            ImGui::Checkbox("Auto Wall/Rail", &is.enableAutoWallHandrail);
            ImGui::SameLine();
            ImGui::Checkbox("Motion Warping", &is.enableMotionWarping);
            ImGui::Checkbox("Root Motion (A)", &is.enableRootMotion);
            ImGui::SameLine();
            ImGui::Checkbox("Anim Gaze (14)", &is.animateGazeTarget);
            if (is.animateGazeTarget)
            {
                ImGui::SliderFloat("Gaze Speed", &is.gazeTargetSpeed, 0.0f, 2.5f, "%.2f");
            }
            ImGui::SliderFloat("Clavicle Follow", &is.clavicleFollowWeight, 0.0f, 0.45f, "%.2f");
            ImGui::SliderFloat("Hand Offset", &is.handNormalOffset, 0.0f, 0.12f, "%.3f m");
        }

        // ---- 7. Solvers, Live Telemetry & Manual Target Sandbox -------------------------------------
        if (ImGui::CollapsingHeader("Solvers, Telemetry & Manual Target"))
        {
            const IKSolverType solvers[] = {
                    IKSolverType::TwoBone,
                    IKSolverType::CCD,
                    IKSolverType::FABRIK,
                    IKSolverType::Spline,
                    IKSolverType::PBIK,
                    IKSolverType::JacobianDLS,
            };
            const float w3 = (ImGui::GetContentRegionAvail().x - spacing * 2.0f) / 3.0f;
            for (int i = 0; i < 6; ++i)
            {
                if (i % 3 != 0) ImGui::SameLine();
                if (ImGui::Button(IKSolverTypeName(solvers[i]), ImVec2(w3, 32.0f * s)))
                {
                    for (const auto& m : scene.miModelList)
                    {
                        if (m && m->HasIKRig())
                        {
                            for (IKChainDesc& ch : m->MutableIKRig().Chains())
                            {
                                if (ch.name != "LookAt") ch.solver = solvers[i];
                            }
                        }
                    }
                }
            }

            if (activeChar && activeChar->GetGraph())
            {
                IKTargetContext& ctx = activeChar->GetGraph()->IKTargets();
                if (!ctx.telemetry.empty())
                {
                    if (ImGui::BeginTable("##MobIKTel", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg))
                    {
                        ImGui::TableSetupColumn("Chain");
                        ImGui::TableSetupColumn("Err(mm)");
                        ImGui::TableSetupColumn("us");
                        ImGui::TableSetupColumn("Lim");
                        ImGui::TableHeadersRow();
                        for (const IKSolverTelemetry& t : ctx.telemetry)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::TextUnformatted(t.chainName.c_str());
                            ImGui::TableSetColumnIndex(1);
                            ImGui::Text("%.1f", t.positionErrorMm);
                            ImGui::TableSetColumnIndex(2);
                            ImGui::Text("%.0f", t.solveTimeUs);
                            ImGui::TableSetColumnIndex(3);
                            ImGui::TextUnformatted(t.hitLimit ? "HIT" : "-");
                        }
                        ImGui::EndTable();
                    }
                }

                // Manual Target Override sandbox
                ImGui::Separator();
                static const char* kTargetNames[] = {"FootL", "FootR", "HandL", "HandR", "LookAt"};
                mMobileManualTargetIdx = std::clamp(mMobileManualTargetIdx, 0, 4);
                ImGui::Combo("Manual Target", &mMobileManualTargetIdx, kTargetNames, 5);
                const std::string tName = kTargetNames[mMobileManualTargetIdx];
                IKTarget& ov = ctx.manualOverrides[tName];
                if (ImGui::Checkbox("Override Active", &ov.active))
                {
                    if (ov.active && glm::length(ov.position) < 1e-4f)
                    {
                        const glm::vec3 rootW = activeChar->GetWorldPosition();
                        ov.position = rootW + glm::vec3(0.0f, 1.0f, -0.45f);
                        ov.weight = 1.0f;
                    }
                }
                if (ov.active)
                {
                    ImGui::DragFloat3("Target XYZ", &ov.position.x, 0.02f);
                    ImGui::SliderFloat("Target Weight", &ov.weight, 0.0f, 1.0f, "%.2f");
                }
            }
        }
    }

    // ---- 8. Collision (Jolt) & Terrain Visualization ------------------------------------------------
    if (ImGui::CollapsingHeader("Collision (Jolt) & Terrain Viz"))
    {
        if (mCollisionSystem != nullptr && mCollisionSystem->IsInitialized())
        {
            CollisionSystem::Settings& cs = mCollisionSystem->GetSettings();
            ImGui::Checkbox("Collision Enabled", &cs.enabled);
            ImGui::SameLine();
            ImGui::Checkbox("Push Apart", &cs.pushApart);

            int colMode = static_cast<int>(cs.mode);
            const char* colModeNames[] = {
                    CollisionModeName(CollisionMode::Auto),
                    CollisionModeName(CollisionMode::ForcePerBone),
                    CollisionModeName(CollisionMode::ForceRootCapsule),
                    CollisionModeName(CollisionMode::ForceNone),
            };
            if (ImGui::Combo("Collision Mode", &colMode, colModeNames, 4))
            {
                cs.mode = static_cast<CollisionMode>(colMode);
            }

            ImGui::Checkbox("Shapes", &cs.showShapes);
            ImGui::SameLine();
            ImGui::Checkbox("AABB", &cs.showAABB);
            ImGui::SameLine();
            ImGui::Checkbox("Root Capsules", &cs.showRootCapsules);

            ImGui::Checkbox("Terrain Triangles", &cs.showTerrainTriangles);
            ImGui::SameLine();
            ImGui::Checkbox("Stair Ramps", &cs.showStairRamps);

            const std::vector<std::string>& lods = mCollisionSystem->AvailableTerrainLods();
            if (!lods.empty())
            {
                cs.terrainLodIndex = std::clamp(cs.terrainLodIndex, 0, static_cast<int>(lods.size()) - 1);
                if (ImGui::BeginCombo("Terrain LOD", lods[static_cast<size_t>(cs.terrainLodIndex)].c_str()))
                {
                    for (int i = 0; i < static_cast<int>(lods.size()); ++i)
                    {
                        const bool isSel = (i == cs.terrainLodIndex);
                        if (ImGui::Selectable(lods[static_cast<size_t>(i)].c_str(), isSel))
                        {
                            cs.terrainLodIndex = i;
                        }
                        if (isSel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
                ImGui::TextDisabled("tris: %u | hit: %u | %.1f ms",
                                    mCollisionSystem->StaticTriangleCount(),
                                    mCollisionSystem->DebugTerrainTriangleCount(),
                                    mCollisionSystem->LastStaticBuildMs());
            }

            ImGui::SliderFloat("Max Step Height", &cs.maxStepHeight, 0.0f, 0.80f, "%.2f m");
            ImGui::SliderFloat("Max Slope Angle", &cs.maxSlopeAngleDeg, 5.0f, 80.0f, "%.1f deg");

            CollisionThreadingPolicy& threading = mCollisionSystem->World().Threading();
            int tMode = static_cast<int>(threading.mode);
            const char* tNames[] = {"auto", "single-threaded", "thread pool"};
            if (ImGui::Combo("Jolt Threading", &tMode, tNames, 3))
            {
                threading.mode = static_cast<CollisionThreadingPolicy::Mode>(tMode);
            }
        }
        ImGui::Checkbox("Level Statics", &scene.miShowLevelStatics);
        ImGui::SameLine();
        ImGui::Checkbox("Tier Distance Rings", &scene.miTierSettings.showTierDistanceRings);
    }
}

void UserInterface::drawPerfTierTab(RRenderData& renderData, SceneEditor& sceneEditor)
{
    const float s = mUiScale;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    ModelAndInstanceData& scene = sceneEditor.ModelData();

    ImGui::Text("FPS: %.1f (%.2f ms)", mFramesPerSecond, renderData.rdFrameTime);
    ImGui::Text("Resolution: %ux%u (scale %.2fx)",
                renderData.rdOutputResolution.x,
                renderData.rdOutputResolution.y,
                mResolutionScale);
    ImGui::TextDisabled("A:%d  B:%d  C:%d | IllegalCpuPose:%llu",
                        scene.miTierStats.tierACount,
                        scene.miTierStats.tierBCount,
                        scene.miTierStats.tierCCount,
                        static_cast<unsigned long long>(scene.miTierStats.illegalCpuPoseCalls));

    ImGui::Separator();
    ImGui::TextUnformatted("Render Resolution Scale");
    const float scales[] = {0.65f, 0.75f, 0.85f, 1.0f};
    const float w4 = (ImGui::GetContentRegionAvail().x - spacing * 3.0f) * 0.25f;
    for (int i = 0; i < 4; ++i)
    {
        if (i > 0) ImGui::SameLine();
        const bool sel = std::abs(mResolutionScale - scales[i]) < 0.02f;
        if (sel) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.55f, 0.40f, 1.0f));
        if (ImGui::Button(fmt::format("{:.0f}%", scales[i] * 100.0f).c_str(), ImVec2(w4, 34.0f * s)))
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
    if (ImGui::CollapsingHeader("Tier Scheduler Controls", ImGuiTreeNodeFlags_DefaultOpen))
    {
        TierSchedulerSettings& tc = scene.miTierSettings;
        const char* schedNames[] = {"Auto (Budgeted)", "Force A (CPU)", "Force B (GPU)", "Force C (Crowd)"};
        int curSched = static_cast<int>(tc.mode);
        if (ImGui::Combo("Tier Policy", &curSched, schedNames, 4))
        {
            tc.mode = static_cast<TierScheduleMode>(curSched);
        }
        ImGui::Checkbox("Freeze Scheduling", &tc.freezeScheduling);
        ImGui::SameLine();
        ImGui::Checkbox("Demote Off-Screen", &tc.demoteOffScreen);
        ImGui::Checkbox("Show Tier Visuals", &tc.showTierVisuals);
        ImGui::SameLine();
        ImGui::Checkbox("Distance Rings", &tc.showTierDistanceRings);

        if (ImGui::TreeNode("Budget & Distance Thresholds"))
        {
            ImGui::SliderInt("A-tier Cap", &tc.aTierCap, 0, 64);
            ImGui::SliderInt("B-tier Cap", &tc.bTierCap, 0, 256);
            if (ImGui::SliderFloat("A Promote Dist", &tc.aPromoteDist, 1.0f, 80.0f, "%.1f m"))
                tc.aDemoteDist = std::max(tc.aDemoteDist, tc.aPromoteDist);
            if (ImGui::SliderFloat("A Demote Dist", &tc.aDemoteDist, tc.aPromoteDist, 100.0f, "%.1f m"))
                tc.bPromoteDist = std::max(tc.bPromoteDist, tc.aDemoteDist);
            if (ImGui::SliderFloat("B Promote Dist", &tc.bPromoteDist, tc.aDemoteDist, 150.0f, "%.1f m"))
                tc.bDemoteDist = std::max(tc.bDemoteDist, tc.bPromoteDist);
            ImGui::SliderFloat("B Demote Dist", &tc.bDemoteDist, tc.bPromoteDist, 200.0f, "%.1f m");
            ImGui::SliderFloat("B->C Screen Ratio", &tc.cMaxScreenRatio, 0.005f, 0.50f, "%.3f");
            ImGui::TreePop();
        }
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Crowd Stress Spawn");
    const int counts[] = {16, 64, 128};
    const float w3 = (ImGui::GetContentRegionAvail().x - spacing * 2.0f) / 3.0f;
    for (int i = 0; i < 3; ++i)
    {
        if (i > 0) ImGui::SameLine();
        if (ImGui::Button(fmt::format("+{} NPC", counts[i]).c_str(), ImVec2(w3, 34.0f * s)))
        {
            if (mMobileHooks.spawnCrowd) mMobileHooks.spawnCrowd(counts[i]);
        }
    }
}

void UserInterface::drawGhostReplayTab(RRenderData&, SceneEditor&)
{
    const float s = mUiScale;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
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

    const float w2 = (ImGui::GetContentRegionAvail().x - spacing) * 0.5f;
    if (mode != ReplayMode::Recording)
    {
        if (ImGui::Button("Start Record", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.startRecording)
        {
            mGhostReplayHooks.startRecording(mReplayNameBuf, mGhostStatus);
        }
    }
    else
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.20f, 0.20f, 1.0f));
        if (ImGui::Button("Stop Record", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.stopRecording)
        {
            mGhostReplayHooks.stopRecording(mGhostStatus);
        }
        ImGui::PopStyleColor();
    }
    ImGui::SameLine();
    if (mode != ReplayMode::Replaying)
    {
        if (ImGui::Button("Replay", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.startReplay)
        {
            mGhostReplayHooks.startReplay(mGhostStatus);
        }
    }
    else
    {
        if (ImGui::Button("Stop Replay", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.stopReplay)
        {
            mGhostReplayHooks.stopReplay(true, mGhostStatus);
        }
    }

    if (ImGui::Button("Freeze Instant Replay", ImVec2(-1.0f, 34.0f * s)))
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
        const float w5 = (ImGui::GetContentRegionAvail().x - spacing * 4.0f) * 0.20f;
        if (ImGui::Button("|<", ImVec2(w5, 32.0f * s))) mGhostReplay->SetScrubFrame(mGhostReplay->RangeStart());
        ImGui::SameLine();
        if (ImGui::Button("-1", ImVec2(w5, 32.0f * s))) mGhostReplay->StepScrub(-1);
        ImGui::SameLine();
        if (ImGui::Button(mGhostReplay->FrozenPlaying() ? "||" : ">", ImVec2(w5, 32.0f * s)))
        {
            mGhostReplay->SetFrozenPlaying(!mGhostReplay->FrozenPlaying());
        }
        ImGui::SameLine();
        if (ImGui::Button("+1", ImVec2(w5, 32.0f * s))) mGhostReplay->StepScrub(1);
        ImGui::SameLine();
        if (ImGui::Button(">|", ImVec2(w5, 32.0f * s))) mGhostReplay->SetScrubFrame(mGhostReplay->RangeEnd());

        int rStart = mGhostReplay->RangeStart();
        int rEnd = mGhostReplay->RangeEnd();
        bool rChanged = false;
        rChanged |= ImGui::SliderInt("Range Start", &rStart, 0, maxFrame);
        rChanged |= ImGui::SliderInt("Range End", &rEnd, 0, maxFrame);
        if (rChanged)
        {
            mGhostReplay->SetRange(rStart, rEnd);
        }
        if (ImGui::Button("Exit Frozen", ImVec2(-1.0f, 30.0f * s)))
        {
            mGhostReplay->ExitFrozen();
        }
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
    ImGui::SliderInt("Ghost Count", &gs.ghostCount, 1, static_cast<int>(GhostRenderList::kMaxGhosts));
    ImGui::Checkbox("Overlay Key-Bone Trails", &gs.showBoneTrails);

    if (ImGui::CollapsingHeader("Quantitative Diagnostics"))
    {
        if (ImGui::Button("Recompute Metrics", ImVec2(-1.0f, 30.0f * s)))
        {
            mGhostReplay->RecomputeAnalysis();
        }
        const ReplayAnalysisReport& rep = mGhostReplay->LastReport();
        ImGui::Text("Frames: %d | Bones: %d | Travel: %.2f m",
                    rep.framesSimulated, rep.boneCount, rep.rootTravelMeters);
        const ImVec4 posCol = rep.maxBonePosJumpCm > 15.0f ? ImVec4(1.0f, 0.35f, 0.25f, 1.0f)
                                                           : ImVec4(0.35f, 0.95f, 0.55f, 1.0f);
        const ImVec4 rotCol = rep.maxBoneRotJumpDeg > 25.0f ? ImVec4(1.0f, 0.35f, 0.25f, 1.0f)
                                                            : ImVec4(0.35f, 0.95f, 0.55f, 1.0f);
        ImGui::TextColored(posCol, "Pos Jump: %.2f cm (%s @ f%d)",
                           rep.maxBonePosJumpCm, rep.maxBonePosJumpBone.c_str(), rep.maxBonePosJumpFrame);
        ImGui::TextColored(rotCol, "Rot Jump: %.2f deg (%s @ f%d)",
                           rep.maxBoneRotJumpDeg, rep.maxBoneRotJumpBone.c_str(), rep.maxBoneRotJumpFrame);
    }

    ImGui::Separator();
    if (ImGui::Button("Capture Clean PNG", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.capturePng)
    {
        const std::string pngPath = AssetVFS::Get().ResolveWritablePath(std::string("Captures/") + mReplayNameBuf + ".png");
        mGhostReplayHooks.capturePng(pngPath);
        mGhostStatus = "Captured clean PNG -> " + pngPath;
    }
    ImGui::SameLine();
    if (ImGui::Button("Upload Replay to PC", ImVec2(w2, 34.0f * s)) && mGhostReplayHooks.uploadLatestReplayToPc)
    {
        mGhostReplayHooks.uploadLatestReplayToPc(mGhostStatus);
    }
    if (!mGhostStatus.empty())
    {
        ImGui::TextWrapped("%s", mGhostStatus.c_str());
    }
}

void UserInterface::Render(RRenderData& renderData)
{
#if RANIM_ENABLE_DESKTOP_UI
    mUIDrawTimer.Start();
#endif
    ImGui::Render();
#if RANIM_ENABLE_DESKTOP_UI
    renderData.rdUIDrawTime = mUIDrawTimer.Stop();
#else
    (void)renderData;
#endif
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
