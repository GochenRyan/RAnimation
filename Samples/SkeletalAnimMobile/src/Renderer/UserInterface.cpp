#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtx/string_cast.hpp>

#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <ImGuiFileDialog.h>

#include <Model/InstanceSettings.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>
#include <Model/UsdSceneExporter.h>
#include <AnimGraph/AnimGraphAsset.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <Editor/Command.h>
#include <Editor/SceneEditor.h>
#include <Renderer/UserInterface.h>
#include <Agent/CharacterSystem.h>
#include <fmt/format.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKMath.h>
#include <IK/IKSolvers.h>
#include <IK/IKSystem.h>
#include <Tools/GhostReplaySystem.h>

using namespace RAnimation;

namespace
{
    const char* GetRenderResourceTierName(RenderResourceTier tier)
    {
        switch (tier)
        {
            case RenderResourceTier::Unsupported:
                return "Unsupported";
            case RenderResourceTier::Low:
                return "Low";
            case RenderResourceTier::Medium:
                return "Medium";
            case RenderResourceTier::High:
                return "High";
            default:
                return "Unknown";
        }
    }

    std::string FormatBytes(uint64_t bytes)
    {
        const char* unit = "B";
        double value = static_cast<double>(bytes);
        if (value >= 1024.0 * 1024.0)
        {
            value /= 1024.0 * 1024.0;
            unit = "MB";
        }
        else if (value >= 1024.0)
        {
            value /= 1024.0;
            unit = "KB";
        }

        char buffer[64] = {};
        std::snprintf(buffer, sizeof(buffer), "%.2f %s", value, unit);
        return buffer;
    }

    float GetUsageRatio(uint64_t used, uint64_t limit)
    {
        if (limit == 0)
        {
            return 0.0f;
        }

        return std::clamp(static_cast<float>(static_cast<double>(used) / static_cast<double>(limit)), 0.0f, 1.0f);
    }

    void DrawBudgetRow(const char* label, uint64_t used, uint64_t limit)
    {
        ImGui::Text("%-20s %8llu / %-8llu", label, static_cast<unsigned long long>(used), static_cast<unsigned long long>(limit));
        ImGui::ProgressBar(GetUsageRatio(used, limit), ImVec2(-1.0f, 0.0f));
    }

    void PushRollingValue(std::vector<float>& values, int& offset, int maxNum, float value)
    {
        if (values.empty())
        {
            values.resize(maxNum, 0.0f);
        }

        values[offset] = value;
        offset = (offset + 1) % maxNum;
    }

    ImVec4 TierColor(EvalMode mode)
    {
        if (EvalModeIsCpuAuthoritative(mode))
        {
            return ImVec4(0.30f, 0.92f, 0.45f, 1.0f);
        }
        if (mode == EvalMode::PerNpc)
        {
            return ImVec4(1.0f, 0.85f, 0.25f, 1.0f);
        }
        return ImVec4(0.70f, 0.72f, 0.78f, 1.0f);
    }

    const char* ShortTierTag(EvalMode mode)
    {
        if (EvalModeIsCpuAuthoritative(mode))
        {
            return "A";
        }
        return mode == EvalMode::PerNpc ? "B" : "C";
    }
} // namespace

bool UserInterface::Init(RRenderData& renderData)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    mAnimGraphPanel.PresetDir = ASSETS_SRC_DIR "/SkeletalAnimIK/animgraph";
    mAnimGraphPanel.ExtraPresetDirs = {ASSETS_SRC_DIR "/SkeletalAnimControls/animgraph"};
    mAnimGraphPanel.Initialize();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    // Deliberately omit ImGuiConfigFlags_NavEnableKeyboard so ImGui never swallows Space / Arrow keys.
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    io.BackendRendererName = "NRI";

    ImGui::StyleColorsDark();

    if (renderData.rdSDLWindow == nullptr)
    {
        return false;
    }

    if (!ImGui_ImplSDL3_InitForOther(renderData.rdSDLWindow))
    {
        return false;
    }

    if (!renderData.NRI.HasImgui())
    {
        return false;
    }

    nri::ImguiDesc imguiDesc = {};
    imguiDesc.descriptorPoolSize = 16384;
    NRI_ABORT_ON_FAILURE(renderData.NRI.CreateImgui(*renderData.rdDevice, imguiDesc, renderData.rdImgui));

    mFPSValues.resize(mNumFPSValues, 0.0f);
    mFrameTimeValues.resize(mNumFrameTimeValues, 0.0f);
    mModelUploadValues.resize(mNumModelUploadValues, 0.0f);
    mMatrixGenerationValues.resize(mNumMatrixGenerationValues, 0.0f);
    mMatrixUploadValues.resize(mNumMatrixUploadValues, 0.0f);
    mUiGenValues.resize(mNumUiGenValues, 0.0f);
    mUiDrawValues.resize(mNumUiDrawValues, 0.0f);

    return true;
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

void UserInterface::exitFollow(RRenderData& renderData, ModelAndInstanceData& modInstData)
{
    modInstData.miFollowInstance = -1;
    renderData.rdCameraRig.active = static_cast<int>(CameraType::Free);
    renderData.rdCameraRig.firstPerson.headStatus = HeadPoseStatus::Missing;
    // Decision R3A: exiting follow returns AI control by releasing any possessed Agent.
    if (mCharacterSystem != nullptr && mCharacterSystem->Possessed() != kInvalidEntityId)
    {
        mCharacterSystem->Possess(kInvalidEntityId);
    }
}

void UserInterface::resetActiveCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData)
{
    CameraRig& rig = renderData.rdCameraRig;
    rig.ResetActive();
    if (rig.ActiveType() == CameraType::ThirdPerson &&
        modInstData.miFollowInstance >= 0 &&
        modInstData.miFollowInstance < static_cast<int>(modInstData.miModelInstances.size()))
    {
        const auto& follow = modInstData.miModelInstances[static_cast<size_t>(modInstData.miFollowInstance)];
        if (follow)
        {
            rig.thirdPerson.AlignBehindCharacter(follow->GetRotation().y);
        }
    }
}

bool UserInterface::followTarget(RRenderData& renderData,
                                 ModelAndInstanceData& modInstData,
                                 int targetIndex,
                                 CameraType camType)
{
    if (targetIndex < 0 || targetIndex >= static_cast<int>(modInstData.miModelInstances.size()))
    {
        return false;
    }
    const std::shared_ptr<ModelInstance>& inst = modInstData.miModelInstances[static_cast<size_t>(targetIndex)];
    if (!modInstData.IsCharacterInstance(inst.get()))
    {
        return false;
    }

    CameraRig& rig = renderData.rdCameraRig;
    const bool targetChanged = (modInstData.miFollowInstance != targetIndex);
    const bool enteringFirstPerson = (camType == CameraType::FirstPerson && rig.ActiveType() != CameraType::FirstPerson);
    const bool enteringThirdPerson = (camType == CameraType::ThirdPerson && (targetChanged || rig.ActiveType() != CameraType::ThirdPerson));
    modInstData.miFollowInstance = targetIndex;
    rig.active = static_cast<int>(camType);
    if (enteringThirdPerson)
    {
        // Decision 2A: auto-align ThirdPerson camera behind character's canonical -Z back at -15 deg pitch.
        rig.thirdPerson.AlignBehindCharacter(inst->GetRotation().y);
    }
    if (targetChanged)
    {
        rig.thirdPerson.smoothInit = false;
        rig.stationary.smoothInit = false;
        rig.firstPerson.headStatus = HeadPoseStatus::Missing;
    }
    else if (enteringFirstPerson)
    {
        rig.firstPerson.headStatus = HeadPoseStatus::Missing;
    }

    // Decision R3A: following an Agent automatically possesses it; following a non-Agent releases
    // any previously possessed Agent so WASD never drives a distant character.
    if (mCharacterSystem != nullptr)
    {
        if (Agent* agent = mCharacterSystem->FindByInstance(inst.get()))
        {
            if (mCharacterSystem->Possessed() != agent->entity)
            {
                mCharacterSystem->Possess(agent->entity);
            }
        }
        else if (mCharacterSystem->Possessed() != kInvalidEntityId)
        {
            mCharacterSystem->Possess(kInvalidEntityId);
        }
    }
    return true;
}

void UserInterface::toggleFollowSelected(RRenderData& renderData, ModelAndInstanceData& modInstData)
{
    CameraRig& rig = renderData.rdCameraRig;
    const bool currentlyFollowing =
            modInstData.miFollowInstance >= 0 && rig.ActiveType() != CameraType::Free;

    // Decision 2A: pressing F while following exits follow back to Free camera (keeping Selected).
    if (currentlyFollowing &&
        (modInstData.miSelectedInstance < 0 || modInstData.miFollowInstance == modInstData.miSelectedInstance))
    {
        exitFollow(renderData, modInstData);
        return;
    }

    followTarget(renderData, modInstData, modInstData.miSelectedInstance, CameraType::ThirdPerson);
}

void UserInterface::drawMenuBarAndHotkeys(RRenderData& renderData, SceneEditor& sceneEditor)
{
    ImGuiIO& io = ImGui::GetIO();
    const bool editMode = sceneEditor.IsEditMode();

    // Editor hotkeys. Ignore while a text field has focus so typing never steals Ctrl+Z/Y/E.
    if (!io.WantTextInput)
    {
        if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_E))
        {
            requestModeToggle(sceneEditor);
        }
        if (editMode)
        {
            if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Z))
            {
                sceneEditor.Undo();
            }
            if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Y) ||
                ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Z))
            {
                sceneEditor.Redo();
            }
        }
    }

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("File"))
        {
            if (ImGui::MenuItem("Open Level (Replace)..."))
            {
                IGFD::FileDialogConfig config;
                config.path = ASSETS_SRC_DIR;
                config.countSelectionMax = 1;
                config.flags = ImGuiFileDialogFlags_Modal;
                ImGuiFileDialog::Instance()->OpenDialog(
                        "OpenLevelReplace", "Open Level (Replace)", "USD Scene{.usda,.usd,.usdc}", config);
            }

            if (ImGui::MenuItem("Import Scene from USD...", nullptr, false, editMode))
            {
                IGFD::FileDialogConfig config;
                config.path = ASSETS_SRC_DIR;
                config.countSelectionMax = 1;
                config.flags = ImGuiFileDialogFlags_Modal;
                ImGuiFileDialog::Instance()->OpenDialog(
                        "ImportSceneFromUSD", "Import Scene from USD", "USD Scene{.usda,.usd,.usdc}", config);
            }

            if (ImGui::MenuItem("Export Scene to USD..."))
            {
                IGFD::FileDialogConfig config;
                config.path = ASSETS_SRC_DIR;
                config.fileName = "untitled.level.usda";
                config.countSelectionMax = 1;
                config.flags = ImGuiFileDialogFlags_Modal | ImGuiFileDialogFlags_ConfirmOverwrite;
                ImGuiFileDialog::Instance()->OpenDialog(
                        "ExportSceneToUSD", "Export Scene to USD", "USD Scene{.usda}", config);
            }

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Edit"))
        {
            const std::string undoLabel = std::string("Undo ") + sceneEditor.UndoName();
            if (ImGui::MenuItem(undoLabel.c_str(), "Ctrl+Z", false, editMode && sceneEditor.CanUndo()))
            {
                sceneEditor.Undo();
            }

            const std::string redoLabel = std::string("Redo ") + sceneEditor.RedoName();
            if (ImGui::MenuItem(redoLabel.c_str(), "Ctrl+Y", false, editMode && sceneEditor.CanRedo()))
            {
                sceneEditor.Redo();
            }

            ImGui::Separator();

            bool editFlag = editMode;
            if (ImGui::MenuItem("Edit Mode", "Ctrl+E", &editFlag))
            {
                requestModeToggle(sceneEditor);
            }

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Window"))
        {
            ImGui::MenuItem("Control", nullptr, &mShowControlWindow);
            ImGui::MenuItem("Character Inspector", nullptr, &mShowInspectorWindow);
            ImGui::MenuItem("Skeleton Visualizer (T-Pose)", nullptr, &mShowSkeletonWindow);
            ImGui::MenuItem("Ghost & Replay Analyzer", nullptr, &mShowGhostReplayWindow);
            ImGui::Separator();
            ImGui::MenuItem("AnimGraph Editor", nullptr, &mAnimGraphPanel.bVisible);
            ImGui::MenuItem("Behavior Tree Editor", nullptr, &mBehaviorTreePanel.bVisible);
            ImGui::EndMenu();
        }

        const char* modeText = editMode ? "[ EDIT ]" : "[ VIEW ]";
        ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::CalcTextSize(modeText).x - 20.0f);
        ImGui::TextUnformatted(modeText);

        ImGui::EndMainMenuBar();
    }

    if (ImGuiFileDialog::Instance()->Display("ExportSceneToUSD"))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            const std::string outPath = ImGuiFileDialog::Instance()->GetFilePathName();
            ExportSceneToUsd(sceneEditor.ModelData(), renderData.rdCameraRig, outPath);
        }
        ImGuiFileDialog::Instance()->Close();
    }

    auto pickDefaultCharacterModel = [](const ModelAndInstanceData& data) -> int
    {
        for (int i = 0; i < static_cast<int>(data.miModelList.size()); ++i)
        {
            const std::shared_ptr<Model>& m = data.miModelList[static_cast<size_t>(i)];
            if (m && !data.IsStaticLayerModel(m.get()) && m->HasAnimations() && !m->GetBoneList().empty())
            {
                return i;
            }
        }
        return data.miModelList.empty() ? 0 : static_cast<int>(data.miModelList.size()) - 1;
    };

    if (ImGuiFileDialog::Instance()->Display("OpenLevelReplace"))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            ModelAndInstanceData& modInstData = sceneEditor.ModelData();
            const std::string scenePath = ImGuiFileDialog::Instance()->GetFilePathName();

            ImportedScene imported;
            if (ImportSceneFromUsd(scenePath, imported))
            {
                mPendingSettingsInstance = nullptr;
                mPendingAgentInstance = nullptr;
                exitFollow(renderData, modInstData);
                if (mCharacterSystem != nullptr)
                {
                    mCharacterSystem->Clear();
                }
                sceneEditor.ClearForLoad();
                renderData.rdCameraRig = imported.camera;
                if (renderData.rdCameraRig.ActiveType() != CameraType::Free)
                {
                    // No follow target is locked on level load; fall back to Free so frame 0 never sees identity viewMatrix.
                    renderData.rdCameraRig.active = static_cast<int>(CameraType::Free);
                }
                sceneEditor.ImportScene(imported);
                // Clear the import command from undo history so Ctrl+Z cannot wipe the opened level.
                sceneEditor.ClearHistory();
                if (mCharacterSystem != nullptr)
                {
                    mCharacterSystem->SyncFromScene(modInstData);
                }
                modInstData.miSelectedModel = pickDefaultCharacterModel(modInstData);
                modInstData.miSelectedInstance = -1;
                modInstData.miFollowInstance = -1;
            }
        }
        ImGuiFileDialog::Instance()->Close();
    }

    if (ImGuiFileDialog::Instance()->Display("ImportSceneFromUSD"))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            ModelAndInstanceData& modInstData = sceneEditor.ModelData();
            const std::string scenePath = ImGuiFileDialog::Instance()->GetFilePathName();

            ImportedScene imported;
            if (ImportSceneFromUsd(scenePath, imported))
            {
                mPendingSettingsInstance = nullptr;
                mPendingAgentInstance = nullptr;
                exitFollow(renderData, modInstData);
                renderData.rdCameraRig = imported.camera;
                renderData.rdCameraRig.firstPerson.headStatus = HeadPoseStatus::Missing;
                if (renderData.rdCameraRig.ActiveType() != CameraType::Free)
                {
                    renderData.rdCameraRig.active = static_cast<int>(CameraType::Free);
                }
                sceneEditor.ImportScene(imported);
                modInstData.miSelectedModel = pickDefaultCharacterModel(modInstData);
                modInstData.miSelectedInstance = -1;
                modInstData.miFollowInstance = -1;
            }
        }
        ImGuiFileDialog::Instance()->Close();
    }
}

void UserInterface::handleCameraAndFollowHotkeys(RRenderData& renderData, SceneEditor& sceneEditor)
{
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput || io.WantCaptureKeyboard)
    {
        return;
    }

    ModelAndInstanceData& modInstData = sceneEditor.ModelData();
    CameraRig& rig = renderData.rdCameraRig;

    auto switchFollowCamera = [&](CameraType camType)
    {
        const int target = modInstData.miFollowInstance >= 0 ? modInstData.miFollowInstance
                                                             : modInstData.miSelectedInstance;
        followTarget(renderData, modInstData, target, camType);
    };

    // Decision 4A / R3A: 1..4 / F1..F4 switch camera slot; 2..4 require a valid character target
    // and unify Follow + Possess with F. Esc and F work even while holding Ctrl (crouch) or Alt (sprint).
    const bool noMods = !io.KeyCtrl && !io.KeyAlt;
    if (noMods)
    {
        if (ImGui::IsKeyPressed(ImGuiKey_1, false) || ImGui::IsKeyPressed(ImGuiKey_F1, false))
        {
            exitFollow(renderData, modInstData);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_2, false) || ImGui::IsKeyPressed(ImGuiKey_F2, false))
        {
            switchFollowCamera(CameraType::FirstPerson);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_3, false) || ImGui::IsKeyPressed(ImGuiKey_F3, false))
        {
            switchFollowCamera(CameraType::ThirdPerson);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_4, false) || ImGui::IsKeyPressed(ImGuiKey_F4, false))
        {
            switchFollowCamera(CameraType::Stationary);
        }
        rig.active = std::clamp(rig.active, 0, 3);

        if (ImGui::IsKeyPressed(ImGuiKey_R, false) || ImGui::IsKeyPressed(ImGuiKey_F5, false))
        {
            resetActiveCamera(renderData, modInstData);
        }
        // F6 cycles Wireframe mode: Solid -> Wireframe -> Solid + Wireframe Overlay
        // (works in every camera mode, including Free camera with no possessed character).
        if (ImGui::IsKeyPressed(ImGuiKey_F6, false))
        {
            auto& mode = modInstData.miWireframeMode;
            const uint8_t next = static_cast<uint8_t>((static_cast<uint8_t>(mode) + 1u) % 3u);
            mode = static_cast<ModelAndInstanceData::WireframeMode>(next);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_P, false))
        {
            CameraCommon& c = rig.ActiveCommon();
            c.projection = (c.projection == ProjectionType::Perspective) ? ProjectionType::Orthographic
                                                                         : ProjectionType::Perspective;
        }
    }

    // Decision 1A / 2A / 3A: F toggles Follow; Esc exits Follow back to Free (keeping Selected).
    // Deliberately not blocked by Ctrl/Alt so crouching/sprinting never eats F or Esc.
    if (!io.KeySuper)
    {
        if (ImGui::IsKeyPressed(ImGuiKey_F, false))
        {
            toggleFollowSelected(renderData, modInstData);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            if (modInstData.miFollowInstance >= 0 || rig.ActiveType() != CameraType::Free)
            {
                exitFollow(renderData, modInstData);
            }
        }
    }
}

void UserInterface::trackSettingsEdit(SceneEditor& sceneEditor,
                                      const std::shared_ptr<ModelInstance>& instance,
                                      const InstanceSettings& edited,
                                      const char* editName)
{
    if (ImGui::IsItemActivated())
    {
        mPendingSettingsInstance = instance;
        mPendingSettingsBefore = instance->GetInstanceSettings();
    }

    if (ImGui::IsItemDeactivatedAfterEdit() && mPendingSettingsInstance == instance)
    {
        sceneEditor.RecordInstanceEdit(instance, mPendingSettingsBefore, edited, editName);
        mPendingSettingsInstance = nullptr;
    }
}

void UserInterface::CreateFrame(RRenderData& renderData, SceneEditor& sceneEditor)
{
    mUIGenerateTimer.Start();

    ModelAndInstanceData& modInstData = sceneEditor.ModelData();

    HideMouse(false);

    ImGui_ImplSDL3_NewFrame();
    if (inputInjector)
    {
        inputInjector(ImGui::GetIO());
    }
    ImGui::NewFrame();
    ImGui::DockSpaceOverViewport(0, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);

    drawMenuBarAndHotkeys(renderData, sceneEditor);
    handleCameraAndFollowHotkeys(renderData, sceneEditor);

    const bool editMode = sceneEditor.IsEditMode();

    // Validate selection & follow indices: allow -1 ("none"), and never point at non-character static models.
    auto sanitizeCharIndex = [&](int& idx)
    {
        if (idx < 0)
        {
            idx = -1;
            return;
        }
        if (idx >= static_cast<int>(modInstData.miModelInstances.size()) ||
            !modInstData.IsCharacterInstance(modInstData.miModelInstances[static_cast<size_t>(idx)].get()))
        {
            idx = -1;
        }
    };
    sanitizeCharIndex(modInstData.miSelectedInstance);
    sanitizeCharIndex(modInstData.miFollowInstance);
    if (modInstData.miFollowInstance < 0 && renderData.rdCameraRig.ActiveType() != CameraType::Free)
    {
        exitFollow(renderData, modInstData);
    }
    modInstData.miSelectedModel = std::clamp(modInstData.miSelectedModel,
                                             0,
                                             std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1));

    // Viewport left-click pick: trigger on release with drag distance < 4 px to avoid accidental drag picks.
    {
        ImGuiIO& io = ImGui::GetIO();
        if (io.MouseClicked[0])
        {
            if (!io.WantCaptureMouse)
            {
                mLeftPressedOnViewport = true;
                mLeftPressPos = glm::vec2(io.MousePos.x, io.MousePos.y);
            }
            else
            {
                mLeftPressedOnViewport = false;
            }
        }
        if (io.MouseReleased[0])
        {
            if (mLeftPressedOnViewport && !io.WantCaptureMouse &&
                renderData.rdOutputResolution.x > 0 && renderData.rdOutputResolution.y > 0)
            {
                const glm::vec2 releasePos(io.MousePos.x, io.MousePos.y);
                if (glm::length(releasePos - mLeftPressPos) < 4.0f)
                {
                    const int pixelX = static_cast<int>(io.MousePos.x * io.DisplayFramebufferScale.x);
                    const int pixelY = static_cast<int>(io.MousePos.y * io.DisplayFramebufferScale.y);
                    renderData.rdPendingPick.x =
                            std::clamp(pixelX, 0, static_cast<int>(renderData.rdOutputResolution.x) - 1);
                    renderData.rdPendingPick.y =
                            std::clamp(pixelY, 0, static_cast<int>(renderData.rdOutputResolution.y) - 1);
                    renderData.rdPendingPick.requested = true;
                }
            }
            mLeftPressedOnViewport = false;
        }
    }

    if (renderData.rdFrameTime > 0.0f)
    {
        mNewFps = 1000.0f / renderData.rdFrameTime;
    }
    mFramesPerSecond = mAveragingAlpha * mFramesPerSecond + (1.0f - mAveragingAlpha) * mNewFps;

    if (mUpdateTime < 0.000001)
    {
        mUpdateTime = ImGui::GetTime();
    }

    while (mUpdateTime < ImGui::GetTime())
    {
        PushRollingValue(mFPSValues, mFpsOffset, mNumFPSValues, mFramesPerSecond);
        PushRollingValue(mFrameTimeValues, mFrameTimeOffset, mNumFrameTimeValues, renderData.rdFrameTime);
        PushRollingValue(mModelUploadValues, mModelUploadOffset, mNumModelUploadValues, renderData.rdUploadToVBOTime);
        PushRollingValue(
                mMatrixGenerationValues, mMatrixGenOffset, mNumMatrixGenerationValues, renderData.rdMatrixGenerateTime);
        PushRollingValue(
                mMatrixUploadValues, mMatrixUploadOffset, mNumMatrixUploadValues, renderData.rdUploadToUBOTime);
        PushRollingValue(mUiGenValues, mUiGenOffset, mNumUiGenValues, renderData.rdUIGenerateTime);
        PushRollingValue(mUiDrawValues, mUiDrawOffset, mNumUiDrawValues, renderData.rdUIDrawTime);
        mUpdateTime += 1.0 / 30.0;
    }

    ImGuiSliderFlags sliderFlags = ImGuiSliderFlags_AlwaysClamp;

    // Independent dockable windows.
    // Stage this frame's hovered bone into mNextHoveredBone and commit at the end of CreateFrame so
    // panels drawn earlier (2D T-Pose canvas & gauge) can still reflect hovers from BoneListScroll / drawIKPanel.
    mNextHoveredBone = -1;
    auto finishFrame = [&]()
    {
        if (mIKSystem != nullptr)
        {
            mIKSystem->GetSettings().hoveredBoneIndex = mNextHoveredBone;
        }
        renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
    };
    mAnimGraphPanel.Draw(sceneEditor);
    mBehaviorTreePanel.Draw(sceneEditor);
    if (mShowInspectorWindow)
    {
        drawCharacterInspector(renderData, sceneEditor);
    }
    if (mShowSkeletonWindow)
    {
        drawSkeletonVisualizerWindow(modInstData);
    }
    if (mShowGhostReplayWindow)
    {
        drawGhostReplayWindow(modInstData);
    }

    if (!mShowControlWindow)
    {
        finishFrame();
        return;
    }

    if (!ImGui::Begin("Control", &mShowControlWindow))
    {
        ImGui::End();
        finishFrame();
        return;
    }

    ImGui::Text("FPS: %10.4f", mFramesPerSecond);

    if (ImGui::IsItemHovered())
    {
        ImGui::BeginTooltip();
        float averageFPS = 0.0f;
        for (const auto value : mFPSValues)
        {
            averageFPS += value;
        }
        averageFPS /= static_cast<float>(mNumFPSValues);
        std::string fpsOverlay = "now:     " + std::to_string(mFramesPerSecond) + "\n30s avg: " + std::to_string(averageFPS);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("FPS");
        ImGui::SameLine();
        ImGui::PlotLines("##FrameTimes", mFPSValues.data(), static_cast<int>(mFPSValues.size()), mFpsOffset, fpsOverlay.c_str(), 0.0f,
                         std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
    }

    if (!mModeStatus.empty())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", mModeStatus.c_str());
    }

    // ---- Low-frequency telemetry headers (collapsed by default) ------------------------------------
    if (ImGui::CollapsingHeader("Info"))
    {
        ImGui::Text("Triangles:              %10i", renderData.rdTriangleCount);
        ImGui::Text("Instance Matrix Size:  %10s", FormatBytes(renderData.rdMatricesSize).c_str());
        ImGui::Text("Window Dimensions:     %ux%u", renderData.rdOutputResolution.x, renderData.rdOutputResolution.y);
    }

    if (ImGui::CollapsingHeader("Budget"))
    {
        const RenderResourceBudget& budget = renderData.rdResourceBudget;
        const RenderResourceBudgetUsage& usage = renderData.rdResourceBudgetUsage;

        ImGui::Text("Tier:                  %10s", GetRenderResourceTierName(budget.tier));
        ImGui::Text("Animation Budget:      %10s", FormatBytes(budget.animationMemoryBudget).c_str());
        ImGui::Text("Estimated Max Total:   %10s", FormatBytes(budget.estimatedAnimationBufferBytesTotal).c_str());
        ImGui::Text("Current Upload:        %10s", FormatBytes(usage.uploadBytes).c_str());
        ImGui::Separator();

        DrawBudgetRow("Static World", usage.staticWorldMatrices, budget.maxWorldMatrices);
        DrawBudgetRow("Animated Instances", usage.animatedInstances, budget.maxWorldMatrices);
        DrawBudgetRow("Bone Matrices", usage.boneMatrices, budget.GetMaxBoneMatrices());
        DrawBudgetRow("Node Transforms", usage.nodeTransforms, budget.GetMaxNodeTransforms());
    }

    if (ImGui::CollapsingHeader("Timers"))
    {
        auto drawTimerRow = [&](const char* label, const char* plotId, float currentMs, const std::vector<float>& vals, int offset, int count)
        {
            ImGui::Text("%-24s %10.4f ms", label, currentMs);
            if (ImGui::IsItemHovered() && !vals.empty())
            {
                ImGui::BeginTooltip();
                float avg = 0.0f;
                for (float v : vals)
                {
                    avg += v;
                }
                avg /= static_cast<float>(std::max(1, count));
                const std::string overlay = fmt::format("now: {:.3f} ms\navg: {:.3f} ms", currentMs, avg);
                ImGui::PlotLines(plotId, vals.data(), static_cast<int>(vals.size()), offset, overlay.c_str(), 0.0f,
                                 std::numeric_limits<float>::max(), ImVec2(220, 70));
                ImGui::EndTooltip();
            }
        };
        drawTimerRow("Frame Time:", "##FrameTime", renderData.rdFrameTime, mFrameTimeValues, mFrameTimeOffset, mNumFrameTimeValues);
        drawTimerRow("Model Upload Time:", "##ModelUpload", renderData.rdUploadToVBOTime, mModelUploadValues, mModelUploadOffset, mNumModelUploadValues);
        drawTimerRow("Matrix Gen Time:", "##MatrixGen", renderData.rdMatrixGenerateTime, mMatrixGenerationValues, mMatrixGenOffset, mNumMatrixGenerationValues);
        drawTimerRow("Matrix Upload Time:", "##MatrixUpload", renderData.rdUploadToUBOTime, mMatrixUploadValues, mMatrixUploadOffset, mNumMatrixUploadValues);
        drawTimerRow("UI Gen Time:", "##UIGen", renderData.rdUIGenerateTime, mUiGenValues, mUiGenOffset, mNumUiGenValues);
        drawTimerRow("UI Draw Time:", "##UIDraw", renderData.rdUIDrawTime, mUiDrawValues, mUiDrawOffset, mNumUiDrawValues);
    }

    // ---- Camera -------------------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Camera", ImGuiTreeNodeFlags_DefaultOpen))
    {
        CameraRig& rig = renderData.rdCameraRig;
        rig.active = std::clamp(rig.active, 0, 3);

        static const char* kCameraNames[] = {"1: Free", "2: FirstPerson", "3: ThirdPerson", "4: Stationary"};
        const int candidateFollowTarget = modInstData.miFollowInstance >= 0 ? modInstData.miFollowInstance
                                                                            : modInstData.miSelectedInstance;
        const bool hasFollowTarget =
                candidateFollowTarget >= 0 &&
                candidateFollowTarget < static_cast<int>(modInstData.miModelInstances.size()) &&
                modInstData.IsCharacterInstance(modInstData.miModelInstances[static_cast<size_t>(candidateFollowTarget)].get());
        if (ImGui::BeginCombo("Active Camera", kCameraNames[rig.active]))
        {
            for (int i = 0; i < 4; ++i)
            {
                const bool selected = (rig.active == i);
                const bool disabled = (i != static_cast<int>(CameraType::Free)) && !hasFollowTarget;
                ImGui::BeginDisabled(disabled);
                if (ImGui::Selectable(kCameraNames[i], selected))
                {
                    if (i == static_cast<int>(CameraType::Free))
                    {
                        exitFollow(renderData, modInstData);
                    }
                    else
                    {
                        followTarget(renderData, modInstData, candidateFollowTarget, static_cast<CameraType>(i));
                    }
                }
                ImGui::EndDisabled();
                if (selected)
                {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }

        if (modInstData.miFollowInstance >= 0 &&
            modInstData.miFollowInstance < static_cast<int>(modInstData.miModelInstances.size()))
        {
            const auto& followInst = modInstData.miModelInstances[static_cast<size_t>(modInstData.miFollowInstance)];
            ImGui::Text("Following: Entity #%llu", static_cast<unsigned long long>(followInst->GetEntityId()));
            ImGui::SameLine();
            if (ImGui::SmallButton("Unfollow (Esc)"))
            {
                exitFollow(renderData, modInstData);
            }
        }
        else
        {
            ImGui::TextDisabled("Follow target: none (click a character, then press F)");
        }

        CameraCommon& c = rig.ActiveCommon();
        static const char* kProjNames[] = {"Perspective", "Orthographic"};
        int proj = static_cast<int>(c.projection);
        if (ImGui::Combo("Projection", &proj, kProjNames, IM_ARRAYSIZE(kProjNames)))
        {
            c.projection = static_cast<ProjectionType>(proj);
        }

        if (ImGui::Button("Reset Camera (R)"))
        {
            resetActiveCamera(renderData, modInstData);
        }

        ImGui::Separator();

        if (c.projection == ProjectionType::Perspective)
        {
            ImGui::SliderFloat("Field of View", &c.fovDeg, 40.0f, 150.0f, "%.1f", sliderFlags);
        }
        else
        {
            ImGui::SliderFloat("Ortho Half-Height", &c.orthoHalfHeight, 0.5f, 50.0f, "%.2f", sliderFlags);
        }

        switch (rig.ActiveType())
        {
            case CameraType::Free:
            {
                FreeCamera& cam = rig.free;
                ImGui::DragFloat3("Position", glm::value_ptr(cam.position), 0.1f, 0.0f, 0.0f, "%.2f");
                ImGui::SliderFloat("Yaw", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch", &cam.pitchDeg, -89.0f, 89.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Move Speed", &cam.moveSpeed, 0.5f, 50.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Mouse Sensitivity", &cam.mouseSensitivity, 0.01f, 1.0f, "%.3f", sliderFlags);
                break;
            }
            case CameraType::FirstPerson:
            {
                FirstPersonCamera& cam = rig.firstPerson;
                char headBuf[128];
                std::snprintf(headBuf, sizeof(headBuf), "%s", cam.headBoneName.c_str());
                if (ImGui::InputText("Head Bone", headBuf, sizeof(headBuf)))
                {
                    cam.headBoneName = headBuf;
                }
                ImGui::SliderFloat3("Eye Offset (m)##Eye Offset", glm::value_ptr(cam.eyeOffset), -1.0f, 1.0f, "%.3f", sliderFlags);
                ImGui::SliderFloat("Forward Push (m)##Forward Push", &cam.forwardPush, 0.0f, 2.0f, "%.3f", sliderFlags);
                ImGui::SliderFloat("Yaw Offset", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch Offset", &cam.pitchDeg, -89.0f, 89.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Mouse Sensitivity", &cam.mouseSensitivity, 0.01f, 1.0f, "%.3f", sliderFlags);
                break;
            }
            case CameraType::ThirdPerson:
            {
                ThirdPersonCamera& cam = rig.thirdPerson;
                static const char* kTpModes[] = {"Camera-Relative (Action)", "Character-Local (Classic)"};
                int cm = std::clamp(static_cast<int>(cam.controlMode), 0, 1);
                if (ImGui::Combo("Control Mode", &cm, kTpModes, IM_ARRAYSIZE(kTpModes)))
                {
                    cam.controlMode = static_cast<ThirdPersonControlMode>(cm);
                }
                if (cam.controlMode == ThirdPersonControlMode::CameraRelative)
                {
                    ImGui::SliderFloat("Turn Rate (deg/s)", &cam.characterTurnRateDeg, 120.0f, 1080.0f, "%.0f", sliderFlags);
                }
                ImGui::SliderFloat("Distance (m)", &cam.distance, 0.8f, 30.0f, "%.2f", sliderFlags);
                ImGui::SliderFloat("Zoom Speed", &cam.scrollSpeed, 0.2f, 3.0f, "%.2f", sliderFlags);
                ImGui::SliderFloat("Pivot Height (m)", &cam.pivotHeight, 0.5f, 2.5f, "%.2f", sliderFlags);
                ImGui::SliderFloat("Yaw (azimuth)", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch (elevation)", &cam.pitchDeg, -85.0f, 75.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Damping", &cam.damping, 0.5f, 30.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Mouse Sensitivity", &cam.mouseSensitivity, 0.01f, 1.0f, "%.3f", sliderFlags);
                ImGui::Checkbox("Spring Arm Collision", &cam.springArmCollision);
                if (cam.springArmCollision)
                {
                    ImGui::SliderFloat("Probe Margin (m)", &cam.springArmMargin, 0.05f, 0.60f, "%.2f", sliderFlags);
                }
                break;
            }
            case CameraType::Stationary:
            {
                StationaryCamera& cam = rig.stationary;
                ImGui::DragFloat3("Position", glm::value_ptr(cam.position), 0.1f, 0.0f, 0.0f, "%.2f");
                ImGui::SliderFloat("Damping", &cam.damping, 0.5f, 30.0f, "%.1f", sliderFlags);
                break;
            }
        }

        ImGui::Separator();
        ImGui::TextDisabled("1..4 / F1..F4 camera | F follow | Esc exit | P proj | R reset | RMB look | Wheel zoom");
    }

    // ---- Tier Scheduler & GPU Eval ------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Tier / GPU Eval", ImGuiTreeNodeFlags_DefaultOpen))
    {
        TierSchedulerSettings& tierCfg = modInstData.miTierSettings;
        const TierSchedulerStats& ts = modInstData.miTierStats;

        int schedMode = static_cast<int>(tierCfg.mode);
        const char* schedNames[] = {
                TierScheduleModeName(TierScheduleMode::Auto),
                TierScheduleModeName(TierScheduleMode::ForceA),
                TierScheduleModeName(TierScheduleMode::ForceB),
                TierScheduleModeName(TierScheduleMode::ForceC),
        };
        if (ImGui::Combo("Tier Mode", &schedMode, schedNames, 4))
        {
            tierCfg.mode = static_cast<TierScheduleMode>(schedMode);
        }

        const bool isAuto = tierCfg.mode == TierScheduleMode::Auto;
        ImGui::BeginDisabled(!isAuto);
        ImGui::SliderInt("A-tier Cap (Hero)", &tierCfg.aTierCap, 0, 64, "%d", sliderFlags);
        ImGui::SliderInt("B-tier Cap (Mid NPC)", &tierCfg.bTierCap, 0, 512, "%d", sliderFlags);
        if (ImGui::SliderFloat("A Promote Dist (m)", &tierCfg.aPromoteDist, 1.0f, 80.0f, "%.1f", sliderFlags))
        {
            tierCfg.aDemoteDist = std::max(tierCfg.aDemoteDist, tierCfg.aPromoteDist);
            tierCfg.bPromoteDist = std::max(tierCfg.bPromoteDist, tierCfg.aDemoteDist);
            tierCfg.bDemoteDist = std::max(tierCfg.bDemoteDist, tierCfg.bPromoteDist);
        }
        if (ImGui::SliderFloat("A Demote Dist (m)", &tierCfg.aDemoteDist, tierCfg.aPromoteDist, 100.0f, "%.1f", sliderFlags))
        {
            tierCfg.bPromoteDist = std::max(tierCfg.bPromoteDist, tierCfg.aDemoteDist);
            tierCfg.bDemoteDist = std::max(tierCfg.bDemoteDist, tierCfg.bPromoteDist);
        }
        if (ImGui::SliderFloat("B Promote Dist (m)", &tierCfg.bPromoteDist, tierCfg.aDemoteDist, 150.0f, "%.1f", sliderFlags))
        {
            tierCfg.bDemoteDist = std::max(tierCfg.bDemoteDist, tierCfg.bPromoteDist);
        }
        ImGui::SliderFloat("B Demote Dist (m)", &tierCfg.bDemoteDist, tierCfg.bPromoteDist, 200.0f, "%.1f", sliderFlags);
        ImGui::SliderFloat("B->C Max Screen Ratio", &tierCfg.cMaxScreenRatio, 0.005f, 0.50f, "%.3f", sliderFlags);
        ImGui::Checkbox("Demote Off-Screen", &tierCfg.demoteOffScreen);
        ImGui::SliderInt("C-tier Min Count", &tierCfg.cMinCount, 0, 64, "%d", sliderFlags);
        ImGui::EndDisabled();

        ImGui::Checkbox("Freeze Tier Scheduling", &tierCfg.freezeScheduling);
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("Lock current A/B/C assignments so Free camera can fly close to inspect B/C characters.");
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Reset Defaults"))
        {
            const bool keepVisuals = tierCfg.showTierVisuals;
            const bool keepRings = tierCfg.showTierDistanceRings;
            tierCfg = TierSchedulerSettings{};
            tierCfg.showTierVisuals = keepVisuals;
            tierCfg.showTierDistanceRings = keepRings;
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(tierCfg.freezeScheduling);
        if (ImGui::SmallButton("Clear Overrides"))
        {
            for (const std::shared_ptr<ModelInstance>& inst : modInstData.miModelInstances)
            {
                if (inst)
                {
                    inst->SetTierOverride(TierOverride::Auto);
                    inst->SetCollisionOverride(CollisionOverride::Auto);
                }
            }
        }
        ImGui::EndDisabled();

        ImGui::Separator();
        ImGui::SliderInt("Track phases (C)", &modInstData.miTrackPhases, 1, 16, "%d", sliderFlags);
        ImGui::Checkbox("Interpolate texture rows", &modInstData.miTrsInterpolate);
        ImGui::Checkbox("Show Tier Visuals", &tierCfg.showTierVisuals);
        ImGui::SameLine();
        ImGui::Checkbox("Show Tier Distance Rings", &tierCfg.showTierDistanceRings);

        ImGui::Separator();
        ImGui::Text("Tiers: A %d/%d | B %d/%d | C %d (active tracks %u/%u)%s",
                    ts.tierACount,
                    tierCfg.aTierCap,
                    ts.tierBCount,
                    tierCfg.bTierCap,
                    ts.tierCCount,
                    ts.activeTracks,
                    ts.totalPossibleTracks,
                    tierCfg.freezeScheduling ? " [FROZEN]" : "");
        {
            auto rc = [&](TierReason r) -> int { return ts.reasonCounts[static_cast<size_t>(r)]; };
            const int heroCount = rc(TierReason::Possessed) + rc(TierReason::Followed);
            ImGui::TextDisabled("Reasons: Dist %d | Hero %d | Cap %d | OffScr %d | Agent %d | Scr %d | Pin %d | Col %d",
                                rc(TierReason::Distance),
                                heroCount,
                                rc(TierReason::BudgetCap),
                                rc(TierReason::OffScreen),
                                rc(TierReason::AgentFloor),
                                rc(TierReason::ScreenRatio),
                                rc(TierReason::ManualPin),
                                rc(TierReason::CollisionPromote));
        }
        ImGui::Text("Switches: %d/frame | %d/sec", ts.switchesThisFrame, ts.switchesLastSec);

        const uint64_t illegalCalls = ModelInstance::GetIllegalCpuPoseCalls();
        if (illegalCalls > 0)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.25f, 1.0f),
                               "Illegal CPU Pose Calls (B/C): %llu",
                               static_cast<unsigned long long>(illegalCalls));
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset##IllegalCpuPose"))
            {
                ModelInstance::ResetIllegalCpuPoseCalls();
            }
        }
        else
        {
            ImGui::TextColored(ImVec4(0.35f, 0.90f, 0.45f, 1.0f), "Illegal CPU Pose Calls (B/C): 0");
        }

        const HybridEvalStats& hs = renderData.rdHybridStats;
        const ModelAndInstanceData::AnimStats& as = modInstData.miAnimStats;
        ImGui::Text("GPU: %u dispatch(es), %u group(s), %u work(s), %u term(s)", hs.dispatches, hs.threadGroups, hs.works, hs.terms);
        ImGui::Text("slots: %u (%.1f KB) | upload %.1f KB/f | TRS tex %.1f KB",
                    hs.slotTransforms, hs.slotBytes / 1024.0, hs.uploadBytes / 1024.0, hs.trsTextureBytes / 1024.0);
        ImGui::Text("CPU graphs: %.3f ms | ticked %d | tracked %d | failed %d",
                    as.cpuMs, as.instancesTicked, as.instancesTracked, as.instancesFailed);

        // Pick a skinned non-static character model for crowd spawning (never spawn static level meshes).
        std::shared_ptr<Model> crowdModel = nullptr;
        auto isCharacterModel = [&](const std::shared_ptr<Model>& m) -> bool
        {
            return m && !modInstData.IsStaticLayerModel(m.get()) && m->HasAnimations() && !m->GetBoneList().empty();
        };
        if (!modInstData.miModelList.empty() &&
            modInstData.miSelectedModel >= 0 &&
            modInstData.miSelectedModel < static_cast<int>(modInstData.miModelList.size()) &&
            isCharacterModel(modInstData.miModelList[static_cast<size_t>(modInstData.miSelectedModel)]))
        {
            crowdModel = modInstData.miModelList[static_cast<size_t>(modInstData.miSelectedModel)];
        }
        else
        {
            for (const std::shared_ptr<Model>& m : modInstData.miModelList)
            {
                if (isCharacterModel(m))
                {
                    crowdModel = m;
                    break;
                }
            }
        }

        ImGui::SeparatorText("Crowd Spawner (Edit Mode)");
        ImGui::BeginDisabled(!editMode || crowdModel == nullptr);
        ImGui::SliderInt("Crowd cols", &mCrowdCols, 1, 100, "%d", sliderFlags);
        ImGui::SliderInt("Crowd rows", &mCrowdRows, 1, 100, "%d", sliderFlags);
        ImGui::SliderFloat("Crowd spacing", &mCrowdSpacing, 0.5f, 5.0f, "%.2f", sliderFlags);
        float agentPercent = mCrowdAgentRatio * 100.0f;
        if (ImGui::SliderFloat("Agent Ratio (%)", &agentPercent, 0.0f, 100.0f, "%.0f%%", sliderFlags))
        {
            mCrowdAgentRatio = agentPercent * 0.01f;
        }
        const int maxInstances = static_cast<int>(renderData.rdResourceBudget.maxWorldMatrices);
        if (ImGui::Button("Spawn crowd") && crowdModel != nullptr)
        {
            const int clipCount = static_cast<int>(crowdModel->GetAnimClips().size());
            const int available = std::max(0, maxInstances - static_cast<int>(modInstData.miModelInstances.size()));
            const int wanted = std::min(mCrowdCols * mCrowdRows, available);
            std::vector<InstanceSettings> settings;
            settings.reserve(static_cast<size_t>(wanted));
            for (int i = 0; i < wanted; ++i)
            {
                const int col = i % mCrowdCols;
                const int row = i / mCrowdCols;
                InstanceSettings s;
                s.mWorldPosition = glm::vec3((col - mCrowdCols / 2) * mCrowdSpacing, 0.0f, (row - mCrowdRows / 2) * mCrowdSpacing);
                s.mWorldRotation = glm::vec3(0.0f, static_cast<float>(std::rand() % 360 - 180), 0.0f);
                s.mAnimClipNr = clipCount > 0 ? static_cast<unsigned int>(std::rand() % clipCount) : 0u;
                s.mAnimPhase = static_cast<float>(std::rand() % 1000) / 1000.0f;
                settings.push_back(s);
            }
            const size_t beforeCount = modInstData.miModelInstances.size();
            sceneEditor.AddInstances(crowdModel, settings, "Spawn Crowd");
            if (mCrowdAgentRatio > 0.0f)
            {
                const size_t afterCount = modInstData.miModelInstances.size();
                const size_t spawned = afterCount > beforeCount ? afterCount - beforeCount : 0;
                const size_t agentCount = static_cast<size_t>(std::lround(static_cast<double>(spawned) * mCrowdAgentRatio));
                // Distribute Agents uniformly across the spawned grid (near/mid/far) via Bresenham stride.
                for (size_t k = 0; k < spawned && agentCount > 0; ++k)
                {
                    if (((k + 1) * agentCount) / spawned > (k * agentCount) / spawned)
                    {
                        AgentConfig cfg;
                        cfg.possessed = false;
                        modInstData.miModelInstances[beforeCount + k]->SetAgentConfig(cfg);
                    }
                }
            }
        }
        ImGui::SameLine();
        ImGui::TextDisabled("budget: %d", maxInstances);
        ImGui::EndDisabled();
    }

    // ---- Collision (Jolt) ---------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Collision (Jolt)", ImGuiTreeNodeFlags_DefaultOpen))
    {
        drawCollisionPanel(modInstData);
    }

    // ---- IK System ----------------------------------------------------------------------------------
    if (mIKSystem != nullptr && ImGui::CollapsingHeader("IK System", ImGuiTreeNodeFlags_DefaultOpen))
    {
        drawIKPanel(modInstData);
    }

    // ---- Models (collapsed by default) --------------------------------------------------------------
    if (ImGui::CollapsingHeader("Models"))
    {
        ImGui::BeginDisabled(!editMode);
        if (ImGui::Button("Import Model"))
        {
            IGFD::FileDialogConfig config;
            config.path = ASSETS_SRC_DIR;
            config.countSelectionMax = 1;
            config.flags = ImGuiFileDialogFlags_Modal;
            ImGuiFileDialog::Instance()->OpenDialog("ChooseModelFile",
                                                    "Choose USD Asset",
                                                    "USD Assets{.usd,.usda,.usdc,.usdz}",
                                                    config);
        }

        if (ImGuiFileDialog::Instance()->Display("ChooseModelFile"))
        {
            if (ImGuiFileDialog::Instance()->IsOk())
            {
                std::string filePathName = ImGuiFileDialog::Instance()->GetFilePathName();
                std::filesystem::path currentPath = std::filesystem::current_path();
                std::string relativePath = std::filesystem::relative(filePathName, currentPath).generic_string();
                if (!relativePath.empty())
                {
                    filePathName = relativePath;
                }
                std::replace(filePathName.begin(), filePathName.end(), '\\', '/');

                sceneEditor.AddModel(filePathName);
                modInstData.miSelectedModel = std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1);
            }
            ImGuiFileDialog::Instance()->Close();
        }
        ImGui::EndDisabled();

        if (!modInstData.miModelList.empty())
        {
            const std::string selectedModelName = modInstData.miModelList[modInstData.miSelectedModel]->GetModelFileName();
            if (ImGui::BeginCombo("Model", selectedModelName.c_str()))
            {
                for (int i = 0; i < static_cast<int>(modInstData.miModelList.size()); ++i)
                {
                    const bool isSelected = modInstData.miSelectedModel == i;
                    // Fix: display each model's own name with unique ImGui ID.
                    const std::string label = fmt::format("{}##model{}", modInstData.miModelList[static_cast<size_t>(i)]->GetModelFileName(), i);
                    if (ImGui::Selectable(label.c_str(), isSelected))
                    {
                        modInstData.miSelectedModel = i;
                    }
                    if (isSelected)
                    {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }

            ImGui::BeginDisabled(!editMode);
            if (ImGui::Button("Delete Model"))
            {
                sceneEditor.DeleteModel(modInstData.miModelList[modInstData.miSelectedModel]->GetModelFileNamePath());
                modInstData.miSelectedModel =
                        std::clamp(modInstData.miSelectedModel - 1,
                                   0,
                                   std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1));
                sanitizeCharIndex(modInstData.miSelectedInstance);
                sanitizeCharIndex(modInstData.miFollowInstance);
                if (modInstData.miFollowInstance < 0 && renderData.rdCameraRig.ActiveType() != CameraType::Free)
                {
                    exitFollow(renderData, modInstData);
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Add Instances"))
            {
                std::shared_ptr<Model> currentModel = modInstData.miModelList[modInstData.miSelectedModel];
                sceneEditor.AddInstances(currentModel, mManyInstanceCreateNum);
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(80.0f);
            ImGui::SliderInt("##MassInstanceCreation", &mManyInstanceCreateNum, 1, 100, "%d", sliderFlags);
            ImGui::EndDisabled();

            for (const auto& model : modInstData.miModelList)
            {
                const bool ready = model->IsTrsTexReady() && model->TrsTexGpu().IsReady();
                ImGui::TextColored(ready ? ImVec4(0.4f, 0.9f, 0.4f, 1.0f) : ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                                   "%s: %s", model->GetModelFileName().c_str(), model->GetTrsTexStatus().c_str());
            }
        }
    }

    // ---- Level (static layers, collapsed by default) ------------------------------------------------
    if (ImGui::CollapsingHeader("Level (static layers)"))
    {
        ImGui::Checkbox("Show colliders / zones / markers", &modInstData.miShowLevelStatics);
        if (modInstData.miStaticLayers.empty())
        {
            ImGui::TextDisabled("no static layer");
        }
        for (const StaticLayer& layer : modInstData.miStaticLayers)
        {
            const std::string file = std::filesystem::path(layer.path).filename().generic_string();
            if (ImGui::TreeNode(layer.path.c_str(), "%s", file.c_str()))
            {
                ImGui::Text("display model: %s", layer.model ? "yes" : "none");
                ImGui::Text("%zu collider(s), %zu zone(s), %zu marker(s)",
                            layer.statics.colliders.size(), layer.statics.zones.size(), layer.statics.markers.size());
                ImGui::TreePop();
            }
        }
    }

    // ---- Global Agents & Checkpoints (collapsed by default; zero logs) ------------------------------
    if (ImGui::CollapsingHeader("Agents & Checkpoints"))
    {
        drawGlobalAgentPanel();
    }

    ImGui::End();

    finishFrame();
}

void UserInterface::drawCharacterInspector(RRenderData& renderData, SceneEditor& sceneEditor)
{
    if (!ImGui::Begin("Character Inspector", &mShowInspectorWindow))
    {
        ImGui::End();
        return;
    }

    ModelAndInstanceData& modInstData = sceneEditor.ModelData();
    const bool editMode = sceneEditor.IsEditMode();
    ImGuiSliderFlags sliderFlags = ImGuiSliderFlags_AlwaysClamp;

    // Compact filter bar for navigating large crowds (90+ characters) by tier/role/override.
    static const char* kFilterNames[] = {"All", "A", "B", "C", "Agent", "Pinned"};
    ImGui::SetNextItemWidth(110.0f);
    ImGui::Combo("Filter##InspectorFilter", &mInspectorFilter, kFilterNames, IM_ARRAYSIZE(kFilterNames));
    auto matchesFilter = [&](const std::shared_ptr<ModelInstance>& inst) -> bool
    {
        switch (mInspectorFilter)
        {
            case 1:
                return EvalModeIsCpuAuthoritative(inst->GetEffectiveEvalMode());
            case 2:
                return inst->GetEffectiveEvalMode() == EvalMode::PerNpc;
            case 3:
                return inst->GetEffectiveEvalMode() == EvalMode::Tracks;
            case 4:
                return (mCharacterSystem != nullptr && mCharacterSystem->FindByInstance(inst.get()) != nullptr) ||
                       inst->GetAgentConfig().has_value();
            case 5:
                return inst->GetTierOverride() != TierOverride::Auto ||
                       inst->GetCollisionOverride() != CollisionOverride::Auto;
            default:
                return true;
        }
    };

    // Character-only selector combo (filters out static layer display models).
    std::string previewLabel = "(none)";
    if (modInstData.miSelectedInstance >= 0 &&
        modInstData.miSelectedInstance < static_cast<int>(modInstData.miModelInstances.size()))
    {
        const auto& sel = modInstData.miModelInstances[static_cast<size_t>(modInstData.miSelectedInstance)];
        previewLabel = fmt::format("Entity #{} [{}] - {}",
                                   static_cast<unsigned long long>(sel->GetEntityId()),
                                   ShortTierTag(sel->GetEffectiveEvalMode()),
                                   sel->GetModel()->GetModelFileName());
    }
    if (ImGui::BeginCombo("Character", previewLabel.c_str()))
    {
        if (ImGui::Selectable("(none)", modInstData.miSelectedInstance < 0))
        {
            modInstData.miSelectedInstance = -1;
        }
        for (int i = 0; i < static_cast<int>(modInstData.miModelInstances.size()); ++i)
        {
            const auto& inst = modInstData.miModelInstances[static_cast<size_t>(i)];
            if (!modInstData.IsCharacterInstance(inst.get()) || !matchesFilter(inst))
            {
                continue;
            }
            const bool isSelected = (modInstData.miSelectedInstance == i);
            const std::string item = fmt::format("Entity #{} [{}] ({}) - {}##char{}",
                                                 static_cast<unsigned long long>(inst->GetEntityId()),
                                                 ShortTierTag(inst->GetEffectiveEvalMode()),
                                                 TierReasonName(inst->GetTierReason()),
                                                 inst->GetModel()->GetModelFileName(),
                                                 i);
            if (ImGui::Selectable(item.c_str(), isSelected))
            {
                modInstData.miSelectedInstance = i;
            }
            if (isSelected)
            {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }

    if (modInstData.miSelectedInstance < 0 ||
        modInstData.miSelectedInstance >= static_cast<int>(modInstData.miModelInstances.size()))
    {
        ImGui::Spacing();
        ImGui::TextDisabled("Click a character in the viewport to inspect its properties.");
        ImGui::TextDisabled("Press F to follow the selected character; Esc to exit follow.");
        ImGui::End();
        return;
    }

    std::shared_ptr<ModelInstance> instance = modInstData.miModelInstances[static_cast<size_t>(modInstData.miSelectedInstance)];
    Agent* agent = mCharacterSystem != nullptr ? mCharacterSystem->FindByInstance(instance.get()) : nullptr;
    const bool isFollowed = (modInstData.miFollowInstance == modInstData.miSelectedInstance) &&
                            (renderData.rdCameraRig.ActiveType() != CameraType::Free);
    const bool isPossessed = agent != nullptr && mCharacterSystem->Possessed() == agent->entity;

    // ---- Top Action Bar (Locate, Follow, Possess, Open AnimGraph / BehaviorTree) -------------------
    if (ImGui::Button("Locate"))
    {
        // Move Free camera near the selected character without locking Follow or Possess (pairs with Freeze Tiers).
        exitFollow(renderData, modInstData);
        const glm::vec3 focus = instance->GetWorldPosition() + glm::vec3(0.0f, 1.0f * instance->GetScale(), 0.0f);
        FreeCamera& freeCam = renderData.rdCameraRig.free;
        freeCam.position = focus + glm::vec3(0.0f, 1.4f, 4.2f) * std::max(1.0f, instance->GetScale());
        const glm::vec3 dir = glm::normalize(focus - freeCam.position);
        freeCam.pitchDeg = glm::degrees(std::asin(glm::clamp(dir.y, -1.0f, 1.0f)));
        freeCam.yawDeg = glm::degrees(std::atan2(dir.z, dir.x));
        if (freeCam.yawDeg < 0.0f)
        {
            freeCam.yawDeg += 360.0f;
        }
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("Move Free camera next to this character without following or possessing.");
    }
    ImGui::SameLine();
    if (ImGui::Button(isFollowed ? "Unfollow (F / Esc)" : "Follow (F)"))
    {
        toggleFollowSelected(renderData, modInstData);
    }
    if (agent != nullptr)
    {
        ImGui::SameLine();
        if (ImGui::Button(isPossessed ? "Release" : "Possess"))
        {
            mCharacterSystem->Possess(isPossessed ? kInvalidEntityId : agent->entity);
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("AnimGraph"))
    {
        mAnimGraphPanel.bVisible = true;
        mAnimGraphPanel.BringToFront();
        const std::shared_ptr<AnimGraphAsset> graphAsset = instance->GetGraphAsset();
        if (graphAsset && !graphAsset->bImplicit)
        {
            mAnimGraphPanel.ShowAsset(graphAsset);
        }
        else if (graphAsset && !graphAsset->Path.empty())
        {
            std::shared_ptr<AnimGraphAsset> opened = mAnimGraphPanel.LoadGraphFile(graphAsset->Path);
            if (opened)
            {
                mGraphAssetCache[graphAsset->Path] = opened;
                instance->SetGraphAsset(opened);
            }
        }
    }
    if (agent != nullptr || instance->GetAgentConfig().has_value())
    {
        ImGui::SameLine();
        if (ImGui::Button("BehaviorTree"))
        {
            const std::optional<AgentConfig>& cfg = instance->GetAgentConfig();
            if (cfg && !cfg->tree.empty())
            {
                mBehaviorTreePanel.LoadTree(cfg->tree);
            }
            mBehaviorTreePanel.bVisible = true;
            mBehaviorTreePanel.BringToFront();
        }
    }

    ImGui::BeginDisabled(!editMode);
    if (ImGui::Button("Clone"))
    {
        sceneEditor.CloneInstance(instance);
        modInstData.miSelectedInstance = std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1);
    }
    ImGui::SameLine();
    const std::string modelName = instance->GetModel()->GetModelFileName();
    const size_t perModelCount = modInstData.miModelInstancesPerModel[modelName].size();
    ImGui::BeginDisabled(perModelCount < 2);
    if (ImGui::Button("Delete"))
    {
        if (modInstData.miFollowInstance == modInstData.miSelectedInstance)
        {
            exitFollow(renderData, modInstData);
        }
        sceneEditor.DeleteInstance(instance);
        modInstData.miSelectedInstance = -1;
        ImGui::EndDisabled();
        ImGui::EndDisabled();
        ImGui::End();
        return;
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();

    // ---- Tier & Collision Policy Status + Runtime Overrides ----------------------------------------
    ImGui::SeparatorText("Tier & Collision Policy");
    const EvalMode effMode = instance->GetEffectiveEvalMode();
    ImGui::Text("Effective Tier:");
    ImGui::SameLine();
    ImGui::TextColored(TierColor(effMode), "%s  (%s)", EvalModeName(effMode), TierReasonName(instance->GetTierReason()));
    if (agent != nullptr && effMode == EvalMode::Tracks)
    {
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.25f, 1.0f),
                           "Agent state machine paused in Tier C (switch to Auto/B/A to resume)");
    }
    ImGui::Text("Collision: %s  |  IK (reserved): %s",
                CollisionLevelName(instance->GetCollisionLevel()),
                IkLevelName(instance->GetIkLevel()));
    ImGui::TextDisabled("Camera Dist: %.1f m  |  Screen: %.1f%%  |  Frustum: %s",
                        instance->GetLastCameraDistance(),
                        instance->GetLastScreenRatio() * 100.0f,
                        instance->GetLastInFrustum() ? "Yes" : "No");

    const bool tiersFrozen = modInstData.miTierSettings.freezeScheduling;
    ImGui::BeginDisabled(tiersFrozen);
    int tierOv = static_cast<int>(instance->GetTierOverride());
    const char* tierOvNames[] = {
            TierOverrideName(TierOverride::Auto),
            TierOverrideName(TierOverride::PinA),
            TierOverrideName(TierOverride::PinB),
            TierOverrideName(TierOverride::PinC),
    };
    if (ImGui::Combo("Tier Override", &tierOv, tierOvNames, 4))
    {
        instance->SetTierOverride(static_cast<TierOverride>(tierOv));
    }

    int colOv = static_cast<int>(instance->GetCollisionOverride());
    const char* colOvNames[] = {
            CollisionOverrideName(CollisionOverride::Auto),
            CollisionOverrideName(CollisionOverride::None),
            CollisionOverrideName(CollisionOverride::RootCapsule),
            CollisionOverrideName(CollisionOverride::PerBone),
    };
    if (ImGui::Combo("Collision Override", &colOv, colOvNames, 4))
    {
        instance->SetCollisionOverride(static_cast<CollisionOverride>(colOv));
    }
    ImGui::EndDisabled();
    if (tiersFrozen)
    {
        ImGui::TextDisabled("Unfreeze Tier Scheduling to apply override changes.");
    }

    // ---- Transform (Edit mode; write back ONLY when a slider actually edits!) ----------------------
    ImGui::SeparatorText("Transform");
    {
        InstanceSettings settings = instance->GetInstanceSettings();
        bool edited = false;
        ImGui::BeginDisabled(!editMode);
        if (ImGui::DragFloat3("World Position", glm::value_ptr(settings.mWorldPosition), 0.1f, 0.0f, 0.0f, "%.2f"))
        {
            edited = true;
        }
        trackSettingsEdit(sceneEditor, instance, settings, "Move Instance");
        if (ImGui::SliderFloat3("World Rotation", glm::value_ptr(settings.mWorldRotation), -180.0f, 180.0f, "%.1f", sliderFlags))
        {
            edited = true;
        }
        trackSettingsEdit(sceneEditor, instance, settings, "Rotate Instance");
        if (ImGui::SliderFloat("Scale", &settings.mScale, 0.01f, 10.0f, "%.3f", sliderFlags))
        {
            edited = true;
        }
        trackSettingsEdit(sceneEditor, instance, settings, "Scale Instance");
        ImGui::EndDisabled();

        if (edited)
        {
            instance->SetInstanceSettings(settings);
        }
    }

    // ---- Animation & AnimGraph ---------------------------------------------------------------------
    ImGui::SeparatorText("Animation");
    {
        std::shared_ptr<AnimGraphAsset> current = instance->GetGraphAsset();
        AnimGraphInstance* graph = instance->GetGraph();
        ImGui::Text("Graph: %s  |  Evaluator: %s",
                    current ? current->Name.c_str() : "(single clip)",
                    graph != nullptr ? std::string(graph->EvaluatorName()).c_str() : "-");
        if (graph != nullptr)
        {
            ImGui::TextDisabled("%s | tick %.3f ms", graph->Plan().Summary.c_str(), graph->LastTickMs);
        }
        if (!instance->GetGraphError().empty())
        {
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "graph error: %s", instance->GetGraphError().c_str());
        }

        const auto& clips = instance->GetModel()->GetAnimClips();
        if (!clips.empty())
        {
            InstanceSettings settings = instance->GetInstanceSettings();
            if (settings.mAnimClipNr >= clips.size())
            {
                settings.mAnimClipNr = 0;
                settings.mAnimPlayTimePos = 0.0f;
            }
            bool animEdited = false;

            ImGui::BeginDisabled(!editMode);
            const unsigned int clipBefore = settings.mAnimClipNr;
            if (ImGui::BeginCombo("Clip", clips[settings.mAnimClipNr]->GetClipName().c_str()))
            {
                for (int i = 0; i < static_cast<int>(clips.size()); ++i)
                {
                    const bool isSelected = settings.mAnimClipNr == static_cast<unsigned int>(i);
                    if (ImGui::Selectable(clips[static_cast<size_t>(i)]->GetClipName().c_str(), isSelected))
                    {
                        settings.mAnimClipNr = static_cast<unsigned int>(i);
                        animEdited = true;
                    }
                    if (isSelected)
                    {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
            if (settings.mAnimClipNr != clipBefore)
            {
                InstanceSettings before = settings;
                before.mAnimClipNr = clipBefore;
                sceneEditor.RecordInstanceEdit(instance, before, settings, "Change Clip");
            }

            if (ImGui::SliderFloat("Speed", &settings.mAnimSpeedFactor, 0.0f, 2.0f, "%.2f", sliderFlags))
            {
                animEdited = true;
            }
            trackSettingsEdit(sceneEditor, instance, settings, "Change Speed");

            if (animEdited)
            {
                instance->SetInstanceSettings(settings);
            }

            auto assign = [&](std::shared_ptr<AnimGraphAsset> asset)
            {
                std::shared_ptr<AnimGraphAsset> previous = instance->GetGraphAsset();
                std::shared_ptr<ModelInstance> target = instance;
                sceneEditor.ExecuteCommand(std::make_unique<FunctionalCommand>(
                        "Assign Graph",
                        [target, asset]() { target->SetGraphAsset(asset); },
                        [target, previous]() { target->SetGraphAsset(previous); }));
            };
            const std::string label = current ? current->Name : std::string("(single clip)");
            if (ImGui::BeginCombo("Graph Asset", label.c_str()))
            {
                if (ImGui::Selectable("(single clip)", !current))
                {
                    assign(nullptr);
                }
                const std::string family = instance->GetModel()->GetAssetFamily();
                for (const std::string& path : mAnimGraphPanel.PresetFiles(family))
                {
                    const std::string name = std::filesystem::path(path).filename().generic_string();
                    const bool isSelected = current && current->Path == path;
                    if (ImGui::Selectable(name.c_str(), isSelected))
                    {
                        std::shared_ptr<AnimGraphAsset>& cached = mGraphAssetCache[path];
                        if (!cached)
                        {
                            std::string error;
                            cached = AnimGraphAsset::LoadFromFile(path, error);
                        }
                        if (cached)
                        {
                            assign(cached);
                        }
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
        }
    }

    // ---- Agent & State Machine (current state only; zero logs / request history) -------------------
    ImGui::SeparatorText("Agent & State Machine");
    ImGui::PushID("InspectorAgentConfig");
    drawAgentConfig(sceneEditor, instance);
    ImGui::PopID();

    if (mCharacterSystem != nullptr && mCharacterSystem->IsInitialized())
    {
        if (agent == nullptr)
        {
            if (ImGui::Button("Make Agent (idle)"))
            {
                std::string error;
                if (mCharacterSystem->AddAgent(instance, nullptr, error) == nullptr)
                    mCharacterStatus = error;
                else
                    mCharacterStatus.clear();
            }
            if (!mCharacterStatus.empty())
            {
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", mCharacterStatus.c_str());
            }
        }
        else
        {
            CharacterController* controller = agent->controller.get();
            ImGui::Text("Brain: %s%s",
                        agent->brain->Describe().c_str(),
                        agent->parkedBrain ? fmt::format(" (parked: {})", agent->parkedBrain->Describe()).c_str() : "");
            if (!agent->fromConfig && ImGui::Button("Remove Agent"))
            {
                mCharacterSystem->RemoveAgent(agent->entity);
                ImGui::End();
                return;
            }
            const AgentSchedule& s = agent->schedule;
            ImGui::TextDisabled("schedule: %s, ticks %llu (woken %llu)",
                                s.intervalSec > 0.0f ? fmt::format("{:.1f} Hz", 1.0f / s.intervalSec).c_str() : "every frame",
                                static_cast<unsigned long long>(s.ticks),
                                static_cast<unsigned long long>(s.wakeTicks));
            ImGui::Text("Active States: %s", controller->ActiveStatesText().c_str());
            const MotionState& m = controller->Motion();
            ImGui::TextDisabled("motion: %s | speed %.2f m/s | yaw %.0f | pos (%.2f, %.2f, %.2f)%s",
                                m.airborne ? "airborne" : "grounded",
                                m.speed,
                                m.yawDeg,
                                m.position.x,
                                m.position.y,
                                m.position.z,
                                m.movementLocked ? " [locked]" : "");
            const ExecutionFeedback& fb = agent->feedback;
            ImGui::TextDisabled("feedback: %s%s target %.2f m, facing %.0f deg%s%s",
                                fb.armed ? "armed, " : "",
                                fb.dead ? "dead, " : "",
                                fb.distanceToTarget,
                                fb.facingErrorDeg,
                                fb.arrived ? ", arrived" : "",
                                fb.blocked ? ", BLOCKED" : "");
            if (isPossessed)
            {
                ImGui::TextDisabled("Controls (when following): WASD move, Q/E turn, Shift jog, Alt sprint, Ctrl crouch,");
                ImGui::TextDisabled("V aim (Up/Down pitch), Space jump, J punch, H hit, G weapon, K die, U interact");
            }
        }
    }

    ImGui::End();
}

void UserInterface::drawCollisionPanel(ModelAndInstanceData& modInstData)
{
    CollisionSystem* collision = mCollisionSystem;
    if (collision == nullptr || !collision->IsInitialized())
    {
        ImGui::TextDisabled("collision world not initialised (--no-collision)");
        return;
    }
    CollisionSystem::Settings& settings = collision->GetSettings();
    ImGui::Checkbox("Enabled", &settings.enabled);
    ImGui::SameLine();
    ImGui::Checkbox("Push apart", &settings.pushApart);

    int colMode = static_cast<int>(settings.mode);
    const char* colModeNames[] = {
            CollisionModeName(CollisionMode::Auto),
            CollisionModeName(CollisionMode::ForcePerBone),
            CollisionModeName(CollisionMode::ForceRootCapsule),
            CollisionModeName(CollisionMode::ForceNone),
    };
    if (ImGui::Combo("Collision Mode", &colMode, colModeNames, 4))
    {
        settings.mode = static_cast<CollisionMode>(colMode);
    }

    ImGui::Checkbox("Show AABB", &settings.showAABB);
    ImGui::SameLine();
    ImGui::Checkbox("Show shapes", &settings.showShapes);
    ImGui::SameLine();
    ImGui::Checkbox("Show Root Capsules", &settings.showRootCapsules);
    ImGui::Checkbox("Show terrain triangles (Blue=Ground, Red=Wall)", &settings.showTerrainTriangles);
    ImGui::Checkbox("Show Stair Ramps (MoveOnly, Cyan-Green)", &settings.showStairRamps);
    if (collision->StaticRampCount() > 0)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("(%u ramp(s))", collision->StaticRampCount());
    }

    ImGui::SeparatorText("Terrain Spatial Partition (Jolt)");
    const std::vector<std::string>& lods = collision->AvailableTerrainLods();
    if (!lods.empty())
    {
        settings.terrainLodIndex = std::clamp(settings.terrainLodIndex, 0, static_cast<int>(lods.size()) - 1);
        const char* preview = lods[static_cast<size_t>(settings.terrainLodIndex)].c_str();
        ImGui::SetNextItemWidth(140.0f);
        if (ImGui::BeginCombo("Terrain LOD", preview))
        {
            for (int i = 0; i < static_cast<int>(lods.size()); ++i)
            {
                const bool selected = (i == settings.terrainLodIndex);
                if (ImGui::Selectable(lods[static_cast<size_t>(i)].c_str(), selected))
                {
                    settings.terrainLodIndex = i;
                }
                if (selected)
                {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }
        ImGui::Text("terrain meshes %u | tris %u | build %.2f ms | hit tris %u",
                    collision->StaticMeshCount(),
                    collision->StaticTriangleCount(),
                    collision->LastStaticBuildMs(),
                    collision->DebugTerrainTriangleCount());
    }
    else
    {
        ImGui::TextDisabled("no terrain mesh in scene");
    }
    ImGui::SetNextItemWidth(180.0f);
    ImGui::SliderFloat("Max Step Height", &settings.maxStepHeight, 0.0f, 0.80f, "%.2f m");
    ImGui::SetNextItemWidth(180.0f);
    ImGui::SliderFloat("Max Slope Angle", &settings.maxSlopeAngleDeg, 5.0f, 80.0f, "%.1f deg");

    ImGui::SeparatorText("Jolt Solver");
    CollisionThreadingPolicy& threading = collision->World().Threading();
    int mode = static_cast<int>(threading.mode);
    const char* modeNames[] = {"auto (by body count)", "single-threaded", "thread pool"};
    if (ImGui::Combo("Jolt job system", &mode, modeNames, 3))
    {
        threading.mode = static_cast<CollisionThreadingPolicy::Mode>(mode);
    }
    ImGui::BeginDisabled(threading.mode != CollisionThreadingPolicy::Mode::Auto);
    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputInt("pool threshold (bodies)", &threading.joltThreshold);
    threading.joltThreshold = std::max(1, threading.joltThreshold);
    ImGui::EndDisabled();

    const CollisionFrameTiming& t = collision->LastTiming();
    ImGui::Text("PerBone %u | RootCapsule %u | None %u | manifolds %u | pushes %u",
                t.perBoneBodies,
                t.rootCapsuleBodies,
                t.noCollisionCount,
                t.manifolds,
                t.pushes);
    ImGui::Text("rootWrite %.0f us | perBonePose %.0f us | write %.0f us | update %.0f us | resolve %.0f us",
                t.rootWriteUs,
                t.poseUs,
                t.writeUs,
                t.updateUs,
                t.resolveUs);
    ImGui::TextDisabled("jobs: %s (%d threads) | debug lines: %zu%s",
                        t.usedThreadPool ? "thread pool" : "single-threaded",
                        collision->World().ThreadPoolSize(),
                        modInstData.miDebugLines.LineCount(),
                        collision->LinesDropped() ? " (capped)" : "");
}

void UserInterface::requestModeToggle(SceneEditor& sceneEditor)
{
    if (sceneEditor.IsEditMode())
    {
        std::string reason;
        if (mBehaviorSystem != nullptr && !mBehaviorTreePanel.CanLeaveEdit(reason))
        {
            mModeStatus = "stay in Edit: " + reason;
            mBehaviorTreePanel.bVisible = true;
            return;
        }
        sceneEditor.SetMode(Editor::Mode::View);
        mBehaviorTreePanel.OnEnteredView();
        mModeStatus.clear();
        return;
    }
    sceneEditor.SetMode(Editor::Mode::Edit);
}

void UserInterface::drawAgentConfig(SceneEditor& sceneEditor, const std::shared_ptr<ModelInstance>& instance)
{
    const bool editMode = sceneEditor.IsEditMode();
    std::optional<AgentConfig> config = instance->GetAgentConfig();
    const std::optional<AgentConfig> before = config;
    auto record = [&sceneEditor, &instance](const std::optional<AgentConfig>& from, const std::optional<AgentConfig>& to, const char* name)
    {
        std::shared_ptr<ModelInstance> target = instance;
        sceneEditor.ExecuteCommand(std::make_unique<FunctionalCommand>(
                name, [target, to]() { target->SetAgentConfig(to); }, [target, from]() { target->SetAgentConfig(from); }));
    };

    ImGui::BeginDisabled(!editMode);
    bool isAgent = config.has_value();
    if (ImGui::Checkbox("Agent", &isAgent))
    {
        std::optional<AgentConfig> after = isAgent ? std::optional<AgentConfig>(AgentConfig{}) : std::nullopt;
        record(before, after, isAgent ? "Make agent" : "Remove agent");
        config = after;
    }
    ImGui::EndDisabled();
    if (!config)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("(crowd instance)");
        return;
    }
    ImGui::BeginDisabled(!editMode);
    if (ImGui::BeginCombo("Behavior Tree", config->tree.empty() ? "(none: idle)" : config->tree.c_str()))
    {
        if (ImGui::Selectable("(none: idle)", config->tree.empty()))
        {
            AgentConfig after = *config;
            after.tree.clear();
            record(before, after, "Agent tree");
        }
        for (const std::string& file : mBehaviorTreePanel.TreeFiles())
        {
            if (ImGui::Selectable(file.c_str(), file == config->tree))
            {
                AgentConfig after = *config;
                after.tree = file;
                record(before, after, "Agent tree");
            }
        }
        ImGui::EndCombo();
    }
    AgentConfig edited = *config;
    auto slider = [&](const char* label, float* value, float lo, float hi, const char* format, const char* commandName)
    {
        ImGui::SliderFloat(label, value, lo, hi, format, ImGuiSliderFlags_AlwaysClamp);
        if (ImGui::IsItemActivated())
        {
            mPendingAgentBefore = before;
            mPendingAgentInstance = instance;
        }
        if (ImGui::IsItemActive() || ImGui::IsItemDeactivated())
        {
            instance->SetAgentConfig(edited);
        }
        if (ImGui::IsItemDeactivatedAfterEdit() && mPendingAgentInstance == instance)
        {
            record(mPendingAgentBefore, edited, commandName);
            mPendingAgentInstance = nullptr;
        }
    };
    slider("tick Hz (0 = tree default)", &edited.tickHz, 0.0f, 60.0f, "%.1f", "Agent tick rate");
    slider("proximity m", &edited.proximityRadius, 0.5f, 30.0f, "%.1f", "Agent proximity radius");
    slider("fov half deg", &edited.fovHalfDeg, 5.0f, 180.0f, "%.0f", "Agent field of view");
    slider("sight m", &edited.sightRange, 1.0f, 60.0f, "%.1f", "Agent sight range");
    bool possessed = edited.possessed;
    if (ImGui::Checkbox("possessed at level start", &possessed))
    {
        AgentConfig after = edited;
        after.possessed = possessed;
        record(before, after, "Agent possession");
    }
    ImGui::EndDisabled();
}

void UserInterface::drawGlobalAgentPanel()
{
    CharacterSystem* characters = mCharacterSystem;
    if (characters == nullptr || !characters->IsInitialized())
    {
        ImGui::TextDisabled("agents unavailable (state machine definition missing)");
        return;
    }
    ImGui::SetNextItemWidth(260.0f);
    ImGui::InputText("##slot", mCheckpointSlot, sizeof(mCheckpointSlot));
    ImGui::SameLine();
    if (ImGui::Button("Save") && mSaveCheckpoint)
    {
        mSaveCheckpoint(mCheckpointSlot);
    }
    ImGui::SameLine();
    if (ImGui::Button("Load") && mLoadCheckpoint)
    {
        mLoadCheckpoint(mCheckpointSlot);
    }

    const CharacterSystem::Stats& st = characters->LastStats();
    ImGui::TextDisabled("%d agent(s) | world %.2f s | ticked %d (woken %d) | rays %d",
                        st.agents, characters->WorldTime(), st.ticked, st.woken, st.rays);
    ImGui::TextDisabled("perception %.0f us | decisions %.0f us | execution %.0f us",
                        st.perceptionUs, st.decisionUs, st.executionUs);
}

void UserInterface::drawIKPanel(ModelAndInstanceData& modInstData)
{
    if (mIKSystem == nullptr)
    {
        return;
    }
    IKRuntimeSettings& s = mIKSystem->GetSettings();
    const IKFrameStats& st = mIKSystem->LastStats();

    ImGui::Checkbox("Enable IK", &s.enabled);
    ImGui::SameLine();
    ImGui::Checkbox("B-Tier GPU IK", &s.enableBTierGpuIK);
    ImGui::TextDisabled("A: %u  B(GPU): %u  C(skip): %u | rays: %u | prep: %.0f us",
                        st.aTierActive, st.bTierGpuActive, st.cTierSkipped, st.rayCastsThisFrame, st.prepareUs);

    // Viewport display & skeleton inspection controls (always active, even when IK is toggled off)
    {
        static const char* kWireModes[] = {"Solid", "Wireframe", "Solid + Wireframe (F6)"};
        int wm = std::clamp(static_cast<int>(modInstData.miWireframeMode), 0, 2);
        ImGui::SetNextItemWidth(190.0f);
        if (ImGui::Combo("Wireframe Mode", &wm, kWireModes, IM_ARRAYSIZE(kWireModes)))
        {
            modInstData.miWireframeMode = static_cast<ModelAndInstanceData::WireframeMode>(wm);
        }
        ImGui::Checkbox("3D Skeleton", &s.showSkeleton3D);
        ImGui::SameLine();
        ImGui::Checkbox("X-Ray", &s.skeletonXRay);
        ImGui::SameLine();
        if (ImGui::SmallButton(mShowSkeletonWindow ? "Hide T-Pose Panel" : "T-Pose Skeleton Panel"))
        {
            mShowSkeletonWindow = !mShowSkeletonWindow;
        }
    }

    ImGui::BeginDisabled(!s.enabled);
    ImGui::Checkbox("Foot IK", &s.enableFootIK);
    ImGui::SameLine();
    ImGui::Checkbox("Look-At", &s.enableLookAt);
    ImGui::SameLine();
    ImGui::Checkbox("Twist", &s.enableTwist);

    // Debug visualization toggles
    ImGui::Checkbox("Targets", &s.showTargets);
    ImGui::SameLine();
    ImGui::Checkbox("Probes", &s.showProbes);
    ImGui::SameLine();
    ImGui::Checkbox("Poles", &s.showPoles);
    ImGui::SameLine();
    ImGui::Checkbox("Limits", &s.showLimits);
    if (s.showLimits)
    {
        ImGui::SameLine();
        ImGui::Checkbox("Focused Only", &s.showLimitsFocusedOnly);
    }

    if (ImGui::TreeNode("Foot IK Parameters"))
    {
        // Swappable FootProbe strategy selector (Decision 3B)
        int probeModeIdx = static_cast<int>(s.footProbeMode);
        const char* probeItems[] = {
                FootProbeModeName(FootProbeMode::SingleRay),
                FootProbeModeName(FootProbeMode::MidFootSphereCast),
                FootProbeModeName(FootProbeMode::TwoPointHeelToe),
                FootProbeModeName(FootProbeMode::ThreePointTriangle),
        };
        if (ImGui::Combo("Foot Probe Mode", &probeModeIdx, probeItems, IM_ARRAYSIZE(probeItems)))
        {
            s.footProbeMode = static_cast<FootProbeMode>(std::clamp(probeModeIdx, 0, static_cast<int>(FootProbeMode::Count) - 1));
        }
        if (s.footProbeMode == FootProbeMode::MidFootSphereCast)
        {
            ImGui::SliderFloat("Probe Sphere Radius (m)", &s.footProbeSphereRadius, 0.02f, 0.16f, "%.3f");
        }
        ImGui::Checkbox("Enable Foot Lock (Hysteresis)", &s.enableFootLock);
        ImGui::SameLine();
        ImGui::Checkbox("Enable Toe Roll (ball)", &s.enableToeRoll);
        ImGui::Checkbox("Enable XZ Pull-back", &s.enableFootPullBackXZ);
        if (s.enableFootPullBackXZ)
        {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(130.0f);
            ImGui::SliderFloat("Max Pull-back (m)", &s.maxFootPullBackXZ, 0.0f, 0.12f, "%.3f");
        }
        ImGui::Checkbox("Enable Idle Stance Mirror (A-tier)", &s.enableIdleStanceMirror);
        ImGui::Separator();
        ImGui::SliderFloat("Foot Weight", &s.footWeight, 0.0f, 1.0f, "%.2f");
        ImGui::SliderFloat("Foot Height Offset (m)", &s.footHeightOffset, 0.0f, 0.25f, "%.4f");
        ImGui::SliderFloat("Foot Lift Threshold (m)", &s.footLiftThreshold, 0.02f, 0.35f, "%.3f");
        ImGui::SliderFloat("Max Step Up (m)", &s.maxStepUp, 0.05f, 0.90f, "%.2f");
        ImGui::SliderFloat("Max Step Down (m)", &s.maxStepDown, 0.05f, 0.90f, "%.2f");
        ImGui::SliderFloat("Pelvis Drop Weight", &s.pelvisOffsetWeight, 0.0f, 1.0f, "%.2f");
        ImGui::SliderFloat("Max Pelvis Drop (m)", &s.maxPelvisDrop, 0.05f, 0.50f, "%.2f");
        ImGui::SliderFloat("Max Foot Pitch (deg)", &s.maxFootPitchDeg, 0.0f, 60.0f, "%.1f");
        ImGui::SliderFloat("Max Foot Roll (deg)", &s.maxFootRollDeg, 0.0f, 45.0f, "%.1f");
        ImGui::SliderFloat("Soft Extension Start", &s.softExtensionStart, 0.80f, 0.999f, "%.3f");
        ImGui::SliderFloat("Foot Half-Life (s)", &s.footHalfLifeSec, 0.0f, 0.25f, "%.3f");
        ImGui::SliderFloat("Pelvis Half-Life (s)", &s.pelvisHalfLifeSec, 0.0f, 0.30f, "%.3f");
        ImGui::SliderFloat("Probe Ray Up (m)", &s.footProbeRayUp, 0.1f, 1.2f, "%.2f");
        ImGui::SliderFloat("Probe Ray Down (m)", &s.footProbeRayDown, 0.1f, 1.5f, "%.2f");
        ImGui::SliderInt("B-Tier Probe Interval (frames)", &s.bTierProbeInterval, 1, 8);
        ImGui::TreePop();
    }

    if (ImGui::TreeNode("Look-At / Gaze Parameters"))
    {
        ImGui::SliderFloat("Look-At Weight", &s.lookAtWeight, 0.0f, 1.0f, "%.2f");
        ImGui::SliderFloat("Dead Zone (deg)", &s.deadZoneDeg, 0.0f, 20.0f, "%.1f");
        ImGui::SliderFloat("Max Head Angle (deg)", &s.maxHeadAngleDeg, 10.0f, 95.0f, "%.1f");
        ImGui::SliderFloat("Fade Out Angle (deg)", &s.fadeOutAngleDeg, 60.0f, 175.0f, "%.1f");
        ImGui::SliderFloat("Head Half-Life (s)", &s.headHalfLifeSec, 0.0f, 0.40f, "%.3f");
        ImGui::Checkbox("Orbit Gaze Target", &s.gazeUseOrbitTarget);
        ImGui::SameLine();
        ImGui::Checkbox("Follow Camera", &s.gazeFollowCamera);
        if (s.gazeUseOrbitTarget && !s.gazeFollowCamera)
        {
            ImGui::SliderFloat("Orbit Speed (rad/s)", &s.gazeOrbitSpeed, 0.0f, 3.0f, "%.2f");
            ImGui::SliderFloat("Orbit Radius (m)", &s.gazeOrbitRadius, 0.5f, 5.0f, "%.2f");
        }
        if (!s.gazeUseOrbitTarget && !s.gazeFollowCamera)
        {
            ImGui::DragFloat3("Manual Gaze Target", &s.gazeManualTarget.x, 0.05f);
        }
        ImGui::TreePop();
    }

    // Iter 3: Full-Body Multi-Effector IK (A-Tier PBIK / Jacobian DLS, Decision 1A)
    if (ImGui::TreeNode("Full-Body IK (A-Tier Multi-Effector)"))
    {
        ImGui::Checkbox("Enable Full-Body IK (PBIK / JacobianDLS)", &s.enableFullBodyIK);
        static const char* kFbSolvers[] = {"PBIK", "JacobianDLS"};
        int fbIdx = (s.fullBodySolver == IKSolverType::JacobianDLS) ? 1 : 0;
        if (ImGui::Combo("Full-Body Solver", &fbIdx, kFbSolvers, IM_ARRAYSIZE(kFbSolvers)))
        {
            s.fullBodySolver = (fbIdx == 1) ? IKSolverType::JacobianDLS : IKSolverType::PBIK;
        }
        ImGui::Checkbox("Lock Root (Pelvis)", &s.fullBodyLockRoot);
        ImGui::SliderInt("Full-Body Max Iter", &s.fullBodyMaxIterations, 2, 32);
        ImGui::SliderFloat("Pelvis Stiffness", &s.fullBodyPelvisStiffness, 0.05f, 0.98f, "%.2f");
        ImGui::SliderFloat("CoM Pull Weight", &s.fullBodyComPullWeight, 0.0f, 1.0f, "%.2f");
        if (s.fullBodySolver == IKSolverType::JacobianDLS)
        {
            ImGui::SliderFloat("DLS Damping Lambda", &s.fullBodyDampingLambda, 0.02f, 1.0f, "%.2f");
            ImGui::SliderFloat("Null-Space Posture Weight", &s.fullBodyNullSpaceWeight, 0.0f, 0.5f, "%.2f");
        }
        ImGui::TextDisabled("Active automatically during 13_RockFace climb; B-tier crowd stays 100%% GPU (0 slots).");
        ImGui::TreePop();
    }

    // Iter 2: Contact_Lab Interactions, Motion Warping, Root Motion & Dynamic Props (Decisions 1A/2A/3A)
    if (mIKInteractionSystem != nullptr && ImGui::TreeNode("Contact_Lab Interactions & Props"))
    {
        IKInteractionSettings& is = mIKInteractionSystem->Settings();
        ImGui::Checkbox("Enable Interactions", &is.enabled);
        ImGui::SameLine();
        ImGui::Checkbox("Auto Wall/Rail Slide", &is.enableAutoWallHandrail);
        ImGui::Checkbox("Motion Warping", &is.enableMotionWarping);
        ImGui::SameLine();
        ImGui::Checkbox("Root Motion (A-tier)", &is.enableRootMotion);
        ImGui::SameLine();
        ImGui::Checkbox("Show Props/Stations", &is.showStationsAndProps);
        ImGui::Checkbox("Animate Gaze Target (14_Gaze)", &is.animateGazeTarget);
        if (is.animateGazeTarget)
        {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(100.0f);
            ImGui::SliderFloat("Speed##gaze", &is.gazeTargetSpeed, 0.0f, 2.5f, "%.2f");
        }

        ImGui::SliderFloat("Clavicle Follow", &is.clavicleFollowWeight, 0.0f, 0.45f, "%.2f");
        ImGui::SliderFloat("Hand Normal Offset (m)", &is.handNormalOffset, 0.0f, 0.12f, "%.3f");
        ImGui::SliderFloat("Cup Trigger Range (m)", &is.cupInteractRange, 0.75f, 2.5f, "%.2f");
        ImGui::SliderFloat("Cup Max Warp Dist (m)", &is.cupMaxTranslationWarp, 0.2f, 1.5f, "%.2f");
        ImGui::SliderFloat("Max Warp Dist (m)", &is.maxTranslationWarp, 0.2f, 3.0f, "%.2f");
        ImGui::SliderFloat("Max Warp Yaw (deg)", &is.maxRotationWarpDeg, 15.0f, 180.0f, "%.0f");

        // Resolve target character (selected if it has an IKRig, otherwise first A-tier character; #5)
        std::shared_ptr<ModelInstance> targetChar;
        if (modInstData.miSelectedInstance >= 0 &&
            modInstData.miSelectedInstance < static_cast<int>(modInstData.miModelInstances.size()))
        {
            const auto& cand = modInstData.miModelInstances[static_cast<size_t>(modInstData.miSelectedInstance)];
            if (cand && cand->GetModel() && cand->GetModel()->HasIKRig())
            {
                targetChar = cand;
            }
        }
        if (!targetChar)
        {
            for (const auto& inst : modInstData.miModelInstances)
            {
                if (inst && inst->GetModel() && inst->GetModel()->HasIKRig())
                {
                    targetChar = inst;
                    break;
                }
            }
        }

        if (targetChar)
        {
            if (const ActiveInteractionState* act = mIKInteractionSystem->GetInteraction(*targetChar))
            {
                static const char* kPhaseNames[] = {"None", "Enter", "Hold", "Exit"};
                const int pi = std::clamp(static_cast<int>(act->phase), 0, 3);
                ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.45f, 1.0f),
                                   "Active: %s [%s] handW=%.2f %s%s",
                                   act->stationName.c_str(),
                                   kPhaseNames[pi],
                                   act->handWeight,
                                   act->usingRootMotion ? "RM " : "",
                                   act->warp.IsActive() ? "WARP" : "");
                ImGui::SameLine();
                if (ImGui::SmallButton("Stop"))
                {
                    mIKInteractionSystem->StopInteraction(*targetChar);
                }
            }
            else
            {
                ImGui::TextDisabled("Active: None (walk near station & press U, or click below)");
            }
        }

        const auto& stations = mIKInteractionSystem->Stations();
        if (!stations.empty() && ImGui::TreeNode("Stations (Teleport & Trigger)"))
        {
            for (size_t si = 0; si < stations.size(); ++si)
            {
                const StaticIKStation& st = stations[si];
                ImGui::PushID(static_cast<int>(si));
                if (targetChar)
                {
                    if (ImGui::SmallButton("TP"))
                    {
                        mIKInteractionSystem->TeleportToStation(*targetChar, static_cast<int>(si), mCollisionSystem);
                        if (mCharacterSystem != nullptr)
                        {
                            if (Agent* ag = mCharacterSystem->FindByInstance(targetChar.get()); ag != nullptr && ag->controller)
                            {
                                ag->controller->SyncMotionFromInstance(true);
                            }
                        }
                    }
                    ImGui::SameLine();
                }
                const bool isInteractive = (st.stationType.rfind("HandIK_", 0) == 0 ||
                                            st.stationType.rfind("TwoHandIK_", 0) == 0 ||
                                            st.stationType == "ClimbIK_Ladder" ||
                                            st.stationType == "ClimbIK_RockFace" ||
                                            st.stationType == "FullBodyIK_Seat");
                if (isInteractive && targetChar)
                {
                    if (ImGui::SmallButton("Interact"))
                    {
                        mIKInteractionSystem->StartStation(*targetChar, static_cast<int>(si), false);
                    }
                    ImGui::SameLine();
                }
                ImGui::Text("%s (%s)", st.name.c_str(), st.stationType.c_str());
                ImGui::PopID();
            }
            ImGui::TreePop();
        }

        auto& props = mIKInteractionSystem->Props();
        if (!props.empty() && ImGui::TreeNode("Dynamic Props"))
        {
            bool edited = false;
            for (size_t pi = 0; pi < props.size(); ++pi)
            {
                InteractiveProp& p = props[pi];
                ImGui::PushID(static_cast<int>(pi));
                const char* archTag = "";
                if (p.kind == InteractivePropKind::Cup)
                {
                    if (p.graspArchetype == GraspArchetype::CylinderWrap) archTag = " [CylinderWrap]";
                    else if (p.graspArchetype == GraspArchetype::TopPinch) archTag = " [TopPinch]";
                    else archTag = " [HandleGrip]";
                }
                ImGui::Text("%s%s%s%s",
                            p.name.c_str(),
                            archTag,
                            p.propEntityId != kInvalidEntityId ? " [Mesh]" : " [Proxy]",
                            p.attached ? " [Attached]" : "");
                const bool posLocked = p.attached ||
                                       (p.kind == InteractivePropKind::DoorHandle && p.pairedDoorLeafIndex >= 0) ||
                                       (p.kind == InteractivePropKind::GazeTarget && is.animateGazeTarget);
                ImGui::BeginDisabled(posLocked);
                if (ImGui::DragFloat3("Pos", &p.position.x, 0.02f))
                {
                    edited = true;
                }
                ImGui::EndDisabled();
                if (p.kind == InteractivePropKind::DoorLeaf)
                {
                    if (ImGui::SliderFloat("Door Open (deg)", &p.doorOpenAngleDeg, 0.0f, 95.0f, "%.1f"))
                    {
                        edited = true;
                    }
                }
                else if (p.kind == InteractivePropKind::DoorHandle)
                {
                    if (ImGui::SliderFloat("Lever Angle (deg)", &p.leverAngleDeg, 0.0f, 45.0f, "%.1f"))
                    {
                        edited = true;
                    }
                }
                ImGui::PopID();
            }
            if (edited)
            {
                mIKInteractionSystem->ApplyManualPropEdits(modInstData);
            }
            if (ImGui::Button("Reset Props"))
            {
                mIKInteractionSystem->ResetProps(&modInstData);
            }
            ImGui::TreePop();
        }

        ImGui::TreePop();
    }

    // Selected character rig editor, solver hot-swap, manual target sandbox & live telemetry
    std::shared_ptr<ModelInstance> selectedInst;
    if (modInstData.miSelectedInstance >= 0 &&
        modInstData.miSelectedInstance < static_cast<int>(modInstData.miModelInstances.size()))
    {
        const auto& cand = modInstData.miModelInstances[static_cast<size_t>(modInstData.miSelectedInstance)];
        if (cand && cand->GetModel() && cand->GetModel()->HasIKRig())
        {
            selectedInst = cand;
        }
    }
    if (!selectedInst && !modInstData.miModelInstances.empty())
    {
        for (const auto& inst : modInstData.miModelInstances)
        {
            if (inst && inst->GetModel() && inst->GetModel()->HasIKRig())
            {
                selectedInst = inst;
                break;
            }
        }
    }

    if (selectedInst && selectedInst->GetModel() && selectedInst->GetModel()->HasIKRig())
    {
        Model& model = *selectedInst->GetModel();
        IKRigAsset& rig = model.MutableIKRig();
        AnimGraphInstance* graph = selectedInst->GetGraph();

        // Live Telemetry table
        if (graph != nullptr && !graph->IKTargets().telemetry.empty())
        {
            if (ImGui::TreeNodeEx("Live Telemetry (Selected)", ImGuiTreeNodeFlags_DefaultOpen))
            {
                if (ImGui::BeginTable("IKTelemetry", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
                {
                    ImGui::TableSetupColumn("Chain");
                    ImGui::TableSetupColumn("Solver");
                    ImGui::TableSetupColumn("Exec");
                    ImGui::TableSetupColumn("Iter");
                    ImGui::TableSetupColumn("Err(mm)");
                    ImGui::TableSetupColumn("Time(us)");
                    ImGui::TableHeadersRow();
                    for (const IKSolverTelemetry& tel : graph->IKTargets().telemetry)
                    {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(tel.chainName.c_str());
                        ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(IKSolverTypeName(tel.solver));
                        ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(tel.ranOnGpu ? "GPU" : "CPU");
                        ImGui::TableSetColumnIndex(3); ImGui::Text("%d%s", tel.iterations, tel.hitLimit ? "*" : "");
                        ImGui::TableSetColumnIndex(4); ImGui::Text("%.2f", tel.positionErrorMm);
                        ImGui::TableSetColumnIndex(5); ImGui::Text("%.1f", tel.solveTimeUs);
                    }
                    ImGui::EndTable();
                }
                ImGui::TreePop();
            }
        }

        // Chains & Solver Hot-Swap + Manual Target Sandbox
        if (ImGui::TreeNodeEx("Chains & Solver Hot-Swap", ImGuiTreeNodeFlags_DefaultOpen))
        {
            static const char* kSolverNames[] = {"TwoBone", "Aim", "CCD", "FABRIK", "Spline", "PBIK", "JacobianDLS"};
            int deleteIdx = -1;
            for (size_t ci = 0; ci < rig.Chains().size(); ++ci)
            {
                IKChainDesc& ch = rig.Chains()[ci];
                ImGui::PushID(static_cast<int>(ci));
                const bool open = ImGui::TreeNode(ch.name.c_str(), "%s [%s]%s",
                                                  ch.name.c_str(), IKSolverTypeName(ch.solver), ch.enabled ? "" : " (off)");
                if (open)
                {
                    ImGui::Checkbox("Enabled", &ch.enabled);
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Delete Chain"))
                    {
                        deleteIdx = static_cast<int>(ci);
                    }

                    int solverIdx = static_cast<int>(ch.solver);
                    if (ImGui::Combo("Solver", &solverIdx, kSolverNames, IM_ARRAYSIZE(kSolverNames)))
                    {
                        ch.solver = static_cast<IKSolverType>(solverIdx);
                    }
                    ImGui::SliderFloat("Weight", &ch.weight, 0.0f, 1.0f, "%.2f");
                    if (ch.solver == IKSolverType::TwoBone)
                    {
                        ImGui::SliderFloat("Soft Ext Start", &ch.softExtensionStart, 0.80f, 0.999f, "%.3f");
                        ImGui::Checkbox("Allow Stretch", &ch.allowStretch);
                        if (ch.allowStretch)
                        {
                            ImGui::SliderFloat("Max Stretch", &ch.maxStretchRatio, 1.0f, 1.25f, "%.3f");
                        }
                        ImGui::DragFloat3("Pole Dir (Local)", &ch.defaultPoleLocal.x, 0.05f);
                    }
                    else if (ch.solver == IKSolverType::Aim)
                    {
                        if (ImGui::DragFloat3("Aim Axis", &ch.aimAxis.x, 0.02f))
                        {
                            if (glm::length(ch.aimAxis) < 1e-4f)
                            {
                                ch.aimAxis = rig.Metrics().headAimAxis;
                            }
                        }
                        ImGui::SliderFloat("Clamp Angle", &ch.clampAngleDeg, 5.0f, 120.0f, "%.1f");
                        ImGui::SliderFloat("Dead Zone", &ch.deadZoneDeg, 0.0f, 25.0f, "%.1f");
                        ImGui::SliderFloat("Fade Out", &ch.fadeOutAngleDeg, 45.0f, 175.0f, "%.1f");
                    }
                    else if (ch.solver == IKSolverType::Spline)
                    {
                        ImGui::SliderFloat("Spline Tangent Scale", &ch.splineTangentScale, 0.05f, 1.5f, "%.2f");
                        ImGui::SliderFloat("Twist Distribution", &ch.splineTwistDistribution, 0.0f, 1.0f, "%.2f");
                        ImGui::Checkbox("Preserve Bone Length", &ch.splinePreserveLength);
                        ImGui::Checkbox("Allow Stretch", &ch.allowStretch);
                        if (ch.allowStretch)
                        {
                            ImGui::SliderFloat("Max Stretch", &ch.maxStretchRatio, 1.0f, 1.35f, "%.2f");
                        }
                    }
                    else if (ch.solver == IKSolverType::JacobianDLS)
                    {
                        ImGui::SliderInt("Max Iterations", &ch.maxIterations, 1, 40);
                        ImGui::SliderFloat("Tolerance (m)", &ch.tolerance, 0.0005f, 0.02f, "%.4f");
                        ImGui::SliderFloat("Damping Lambda", &ch.dampingLambda, 0.01f, 1.0f, "%.2f");
                        ImGui::SliderFloat("Null-Space Weight", &ch.jacobianNullSpaceWeight, 0.0f, 0.5f, "%.2f");
                        ImGui::SliderFloat("Step Scale", &ch.jacobianStepScale, 0.1f, 1.0f, "%.2f");
                    }
                    else if (ch.solver == IKSolverType::PBIK)
                    {
                        ImGui::SliderInt("Max Iterations", &ch.maxIterations, 1, 40);
                        ImGui::SliderFloat("Tolerance (m)", &ch.tolerance, 0.0005f, 0.02f, "%.4f");
                    }
                    else
                    {
                        ImGui::SliderInt("Max Iterations", &ch.maxIterations, 1, 40);
                        ImGui::SliderFloat("Tolerance (m)", &ch.tolerance, 0.0005f, 0.02f, "%.4f");
                        ImGui::SliderFloat("Damping Lambda", &ch.dampingLambda, 0.01f, 1.0f, "%.2f");
                    }

                    // Editable Target Key
                    {
                        char tgtBuf[64] = {};
                        std::snprintf(tgtBuf, sizeof(tgtBuf), "%s", ch.targetName.c_str());
                        if (ImGui::InputText("Target Key", tgtBuf, sizeof(tgtBuf)))
                        {
                            ch.targetName = tgtBuf;
                        }
                    }

                    // Manual Target Sandbox Override (Decision 5A)
                    if (graph != nullptr && !ch.targetName.empty())
                    {
                        IKTargetContext& ctx = graph->IKTargets();
                        IKTarget& ov = ctx.manualOverrides[ch.targetName];
                        bool wasActive = ov.active;
                        if (ImGui::Checkbox("Manual Target Override", &ov.active))
                        {
                            if (ov.active && !wasActive)
                            {
                                // Seed from current live target or character root + offset
                                if (auto it = ctx.targets.find(ch.targetName); it != ctx.targets.end() && it->second.active)
                                {
                                    ov.position = it->second.position;
                                }
                                else
                                {
                                    ov.position = selectedInst->GetWorldPosition() + glm::vec3(0.0f, 1.0f, -0.4f);
                                }
                                ov.additiveTerrainDelta = false;
                                ov.weight = 1.0f;
                            }
                        }
                        if (ov.active)
                        {
                            ImGui::DragFloat3("Target Pos (World)", &ov.position.x, 0.02f);
                            ImGui::SliderFloat("Target Weight", &ov.weight, 0.0f, 1.0f, "%.2f");
                        }
                    }

                    // Iter 3: Visual Bone List Editor (reorder, remove, append from skeleton dropdown)
                    if (ImGui::TreeNode("Edit Bones"))
                    {
                        bool bonesChanged = false;
                        for (size_t bi = 0; bi < ch.bones.size(); ++bi)
                        {
                            ImGui::PushID(static_cast<int>(bi));
                            ImGui::Text("%zu. %s", bi, ch.bones[bi].c_str());
                            ImGui::SameLine();
                            if (bi > 0 && ImGui::SmallButton("^"))
                            {
                                std::swap(ch.bones[bi], ch.bones[bi - 1]);
                                if (bi < ch.boneWeights.size()) std::swap(ch.boneWeights[bi], ch.boneWeights[bi - 1]);
                                bonesChanged = true;
                            }
                            ImGui::SameLine();
                            if (bi + 1 < ch.bones.size() && ImGui::SmallButton("v"))
                            {
                                std::swap(ch.bones[bi], ch.bones[bi + 1]);
                                if (bi + 1 < ch.boneWeights.size()) std::swap(ch.boneWeights[bi], ch.boneWeights[bi + 1]);
                                bonesChanged = true;
                            }
                            ImGui::SameLine();
                            if (ch.bones.size() > 2 && ImGui::SmallButton("X"))
                            {
                                ch.bones.erase(ch.bones.begin() + static_cast<ptrdiff_t>(bi));
                                if (bi < ch.boneWeights.size())
                                {
                                    ch.boneWeights.erase(ch.boneWeights.begin() + static_cast<ptrdiff_t>(bi));
                                }
                                bonesChanged = true;
                                ImGui::PopID();
                                break;
                            }
                            if (ch.solver == IKSolverType::Aim && bi < ch.boneWeights.size())
                            {
                                ImGui::SameLine();
                                ImGui::SetNextItemWidth(70.0f);
                                ImGui::SliderFloat("##bw", &ch.boneWeights[bi], 0.0f, 1.0f, "%.2f");
                            }
                            ImGui::PopID();
                        }
                        const auto& nodes = model.GetNodeList();
                        if (!nodes.empty())
                        {
                            static int pickBoneIdx = 0;
                            pickBoneIdx = std::clamp(pickBoneIdx, 0, static_cast<int>(nodes.size()) - 1);
                            const char* preview = nodes[static_cast<size_t>(pickBoneIdx)]
                                                          ? nodes[static_cast<size_t>(pickBoneIdx)]->GetNodeName().c_str()
                                                          : "";
                            ImGui::SetNextItemWidth(160.0f);
                            if (ImGui::BeginCombo("##appendBone", preview))
                            {
                                for (size_t ni = 0; ni < nodes.size(); ++ni)
                                {
                                    if (!nodes[ni]) continue;
                                    const bool sel = (static_cast<int>(ni) == pickBoneIdx);
                                    if (ImGui::Selectable(nodes[ni]->GetNodeName().c_str(), sel))
                                    {
                                        pickBoneIdx = static_cast<int>(ni);
                                    }
                                }
                                ImGui::EndCombo();
                            }
                            ImGui::SameLine();
                            if (ImGui::SmallButton("Append Bone") && nodes[static_cast<size_t>(pickBoneIdx)])
                            {
                                ch.bones.push_back(nodes[static_cast<size_t>(pickBoneIdx)]->GetNodeName());
                                if (!ch.boneWeights.empty()) ch.boneWeights.push_back(0.5f);
                                bonesChanged = true;
                            }
                        }
                        if (bonesChanged)
                        {
                            rig.Resolve(model);
                            mIKStatus = "Updated chain bones & re-resolved rig.";
                        }
                        ImGui::TreePop();
                    }
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            if (deleteIdx >= 0)
            {
                rig.Chains().erase(rig.Chains().begin() + deleteIdx);
            }

            // Iter 3 (Decision 4A): One-Click Multi-Solver Comparison Benchmark on the exact same pre-IK pose
            if (graph != nullptr)
            {
                const bool benchOpen = ImGui::TreeNode("One-Click Solver Benchmark");
                graph->IKTargets().capturePreIKPose = benchOpen;
                if (benchOpen)
                {
                    static int benchChainIdx = 0;
                    static std::string lastBenchName;
                    static std::string lastBenchKey;
                    static bool benchWasFullBody = false;
                    static std::vector<IKSolverTelemetry> benchRows;
                    const int totalOpts = static_cast<int>(rig.Chains().size()) + 1; // +1 for "FullBody"
                    benchChainIdx = std::clamp(benchChainIdx, 0, std::max(0, totalOpts - 1));
                    const bool isFullBodyBench = (benchChainIdx == static_cast<int>(rig.Chains().size()));
                    const char* curLabel = isFullBodyBench ? "FullBody (Multi-Effector)"
                                                           : rig.Chains()[static_cast<size_t>(benchChainIdx)].name.c_str();
                    const std::string curKey = isFullBodyBench
                                                       ? std::string("__FullBody__")
                                                       : (std::to_string(benchChainIdx) + ":" + curLabel);
                    if (!benchRows.empty() && curKey != lastBenchKey)
                    {
                        benchRows.clear();
                    }
                    if (ImGui::BeginCombo("Benchmark Target", curLabel))
                    {
                        for (size_t ci = 0; ci < rig.Chains().size(); ++ci)
                        {
                            ImGui::PushID(static_cast<int>(ci));
                            if (ImGui::Selectable(rig.Chains()[ci].name.c_str(), static_cast<int>(ci) == benchChainIdx))
                            {
                                benchChainIdx = static_cast<int>(ci);
                            }
                            ImGui::PopID();
                        }
                        ImGui::PushID(-1);
                        if (ImGui::Selectable("FullBody (Multi-Effector)", isFullBodyBench))
                        {
                            benchChainIdx = static_cast<int>(rig.Chains().size());
                        }
                        ImGui::PopID();
                        ImGui::EndCombo();
                    }
                    if (ImGui::Button("Run Solver Comparison"))
                    {
                        benchRows.clear();
                        lastBenchName = curLabel;
                        lastBenchKey = curKey;
                        benchWasFullBody = isFullBodyBench;
                        const IKTargetContext& ctx = graph->IKTargets();
                        const std::vector<Transform>& basePoseVec =
                                (ctx.preIKPoseSnapshot.size() == model.GetBindPose().size())
                                        ? ctx.preIKPoseSnapshot
                                        : model.GetBindPose();

                        if (isFullBodyBench)
                        {
                            for (IKSolverType st : {IKSolverType::PBIK, IKSolverType::JacobianDLS})
                            {
                                std::vector<Transform> tmp = basePoseVec;
                                Pose pView{tmp.data(), static_cast<uint32_t>(tmp.size())};
                                benchRows.push_back(SolveFullBodyIK(model, rig, ctx, pView, st, 1.0f));
                            }
                        }
                        else
                        {
                            const IKChainDesc& ch = rig.Chains()[static_cast<size_t>(benchChainIdx)];
                            IKTarget benchTarget;
                            if (const IKTarget* live = ctx.FindTarget(ch.targetName); live != nullptr && live->active)
                            {
                                benchTarget = *live;
                                if (benchTarget.additiveTerrainDelta && !ch.nodeIndices.empty())
                                {
                                    std::vector<Transform> tmpBase = basePoseVec;
                                    Pose baseView{tmpBase.data(), static_cast<uint32_t>(tmpBase.size())};
                                    std::vector<glm::mat4> globals;
                                    ComputeModelSpaceGlobals(model.GetNodeParentIndices(), model.GetBindPose(), baseView, globals);
                                    const int32_t endNode = ch.nodeIndices.back();
                                    if (endNode >= 0 && static_cast<size_t>(endNode) < globals.size())
                                    {
                                        const glm::vec3 pEndAnim = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
                                        const float invScale = ctx.instanceScale > 1e-4f ? (1.0f / ctx.instanceScale) : 1.0f;
                                        const glm::vec3 targetModel = pEndAnim + glm::vec3(0.0f, benchTarget.terrainDeltaY * invScale, 0.0f);
                                        benchTarget.position = glm::vec3(ctx.instanceWorld * glm::vec4(targetModel, 1.0f));
                                    }
                                    benchTarget.additiveTerrainDelta = false;
                                }
                            }
                            else
                            {
                                // Synthetic reachable sandbox target in front of character if chain has no active target
                                benchTarget.active = true;
                                benchTarget.weight = 1.0f;
                                benchTarget.position = selectedInst->GetWorldPosition() + glm::vec3(0.25f, 1.15f, -0.42f);
                            }
                            std::vector<IKSolverType> candidates = {
                                    IKSolverType::CCD,
                                    IKSolverType::FABRIK,
                                    IKSolverType::Spline,
                                    IKSolverType::PBIK,
                                    IKSolverType::JacobianDLS,
                            };
                            if (ch.nodeIndices.size() == 3)
                            {
                                candidates.insert(candidates.begin(), IKSolverType::TwoBone);
                            }
                            if (ch.solver == IKSolverType::Aim || ch.name == "LookAt")
                            {
                                candidates.insert(candidates.begin(), IKSolverType::Aim);
                            }
                            for (IKSolverType st : candidates)
                            {
                                std::vector<Transform> tmp = basePoseVec;
                                Pose pView{tmp.data(), static_cast<uint32_t>(tmp.size())};
                                IKChainDesc copy = ch;
                                copy.enabled = true;
                                copy.solver = st;
                                benchRows.push_back(SolveChainIK(model, rig, copy, benchTarget, ctx.instanceWorldInv, pView));
                            }
                        }
                    }
                    if (!benchRows.empty())
                    {
                        ImGui::TextDisabled("Comparison: %s (same pre-IK pose & target)", lastBenchName.c_str());
                        if (ImGui::BeginTable("IKBenchTable", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
                        {
                            ImGui::TableSetupColumn("Solver");
                            ImGui::TableSetupColumn("Iter");
                            ImGui::TableSetupColumn("Err");
                            ImGui::TableSetupColumn("Time(us)");
                            ImGui::TableSetupColumn("Lim");
                            ImGui::TableSetupColumn("Action");
                            ImGui::TableHeadersRow();
                            for (size_t ri = 0; ri < benchRows.size(); ++ri)
                            {
                                const IKSolverTelemetry& r = benchRows[ri];
                                ImGui::TableNextRow();
                                ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(IKSolverTypeName(r.solver));
                                ImGui::TableSetColumnIndex(1); ImGui::Text("%d", r.iterations);
                                ImGui::TableSetColumnIndex(2);
                                if (r.solver == IKSolverType::Aim)
                                {
                                    ImGui::Text("%.2f deg", r.angleErrorDeg);
                                }
                                else
                                {
                                    ImGui::Text("%.2f mm", r.positionErrorMm);
                                }
                                ImGui::TableSetColumnIndex(3); ImGui::Text("%.1f", r.solveTimeUs);
                                ImGui::TableSetColumnIndex(4); ImGui::TextUnformatted(r.hitLimit ? "Yes" : "No");
                                ImGui::TableSetColumnIndex(5);
                                ImGui::PushID(static_cast<int>(ri));
                                if (ImGui::SmallButton("Apply"))
                                {
                                    if (benchWasFullBody)
                                    {
                                        if (r.solver == IKSolverType::PBIK || r.solver == IKSolverType::JacobianDLS)
                                        {
                                            s.enableFullBodyIK = true;
                                            s.fullBodySolver = r.solver;
                                        }
                                    }
                                    else if (benchChainIdx < static_cast<int>(rig.Chains().size()))
                                    {
                                        rig.Chains()[static_cast<size_t>(benchChainIdx)].solver = r.solver;
                                    }
                                }
                                ImGui::PopID();
                            }
                            ImGui::EndTable();
                        }
                    }
                    ImGui::TreePop();
                }
            }

            // Add Chain form
            if (ImGui::TreeNode("Add Custom Chain"))
            {
                static char newChainName[64] = "CustomChain";
                static char newTargetName[64] = "CustomTarget";
                static char newBonesCsv[256] = "upperarm_r,lowerarm_r,hand_r";
                static int newSolver = 2; // CCD
                ImGui::InputText("Name", newChainName, sizeof(newChainName));
                ImGui::InputText("Target Key", newTargetName, sizeof(newTargetName));
                ImGui::Combo("Solver##new", &newSolver, kSolverNames, IM_ARRAYSIZE(kSolverNames));
                ImGui::InputText("Bones (CSV)", newBonesCsv, sizeof(newBonesCsv));
                if (ImGui::Button("Add Chain"))
                {
                    IKChainDesc nc;
                    nc.name = newChainName;
                    nc.targetName = newTargetName;
                    nc.solver = static_cast<IKSolverType>(newSolver);
                    std::string csv(newBonesCsv);
                    size_t start = 0;
                    while (start < csv.size())
                    {
                        size_t comma = csv.find(',', start);
                        std::string tok = csv.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
                        while (!tok.empty() && tok.front() == ' ') tok.erase(tok.begin());
                        while (!tok.empty() && tok.back() == ' ') tok.pop_back();
                        if (!tok.empty()) nc.bones.push_back(tok);
                        if (comma == std::string::npos) break;
                        start = comma + 1;
                    }
                    if (!nc.name.empty() && !nc.bones.empty())
                    {
                        rig.Chains().push_back(std::move(nc));
                        rig.Resolve(model);
                        mIKStatus = "Added chain & resolved bones.";
                    }
                }
                ImGui::TreePop();
            }
            ImGui::TreePop();
        }

        // Joint Limits & Twist Drivers
        if (ImGui::TreeNode("Joint Limits & Twist Drivers"))
        {
            if (ImGui::TreeNode("Joint Limits"))
            {
                for (size_t li = 0; li < rig.JointLimits().size(); ++li)
                {
                    IKJointLimit& lim = rig.JointLimits()[li];
                    ImGui::PushID(static_cast<int>(li));
                    const bool limOpen = ImGui::TreeNode(lim.bone.c_str(), "%s (%s)", lim.bone.c_str(),
                                                         lim.type == IKLimitType::Hinge ? "Hinge" : "SwingTwist");
                    if (ImGui::IsItemHovered() && lim.nodeIndex >= 0)
                    {
                        mNextHoveredBone = lim.nodeIndex;
                    }
                    if (limOpen)
                    {
                        if (lim.type == IKLimitType::Hinge)
                        {
                            if (ImGui::SliderFloat("Min Deg", &lim.minAngleDeg, -180.0f, 180.0f, "%.1f"))
                            {
                                lim.maxAngleDeg = std::max(lim.maxAngleDeg, lim.minAngleDeg);
                            }
                            if (ImGui::SliderFloat("Max Deg", &lim.maxAngleDeg, -180.0f, 180.0f, "%.1f"))
                            {
                                lim.minAngleDeg = std::min(lim.minAngleDeg, lim.maxAngleDeg);
                            }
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
                        ImGui::SliderFloat("Stiffness", &lim.stiffness, 0.0f, 1.0f, "%.2f");
                        ImGui::SliderFloat("Softness", &lim.softness, 0.0f, kMaxJointLimitSoftness, "%.2f");
                        ImGui::TreePop();
                    }
                    ImGui::PopID();
                }
                ImGui::TreePop();
            }
            if (ImGui::TreeNode("Twist Drivers"))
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
            ImGui::TreePop();
        }

        // Explicit .ik.json persistence buttons
        if (ImGui::Button("Save .ik.json"))
        {
            std::string err;
            mIKStatus = model.SaveIKRig(err) ? "Saved .ik.json" : ("Save failed: " + err);
        }
        ImGui::SameLine();
        if (ImGui::Button("Reload .ik.json"))
        {
            std::string err;
            if (model.ReloadIKRig(err))
            {
                mIKSystem->ResetRuntimeState();
                s.footHeightOffset = model.GetIKRig().Metrics().footHeightOffset;
                mIKStatus = "Reloaded .ik.json";
            }
            else
            {
                mIKStatus = "Reload failed: " + err;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset Chains"))
        {
            rig.RebuildDefaultChainsFromSemantics();
            rig.Resolve(model);
            mIKStatus = "Reset chains to defaults.";
        }
        if (!mIKStatus.empty())
        {
            ImGui::TextDisabled("%s", mIKStatus.c_str());
        }
    }
    else
    {
        ImGui::TextDisabled("No character with .ik.json selected.");
    }
    ImGui::EndDisabled();
}

void UserInterface::drawSkeletonVisualizerWindow(ModelAndInstanceData& modInstData)
{
    ImGui::SetNextWindowSize(ImVec2(980.0f, 680.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Skeleton Visualizer (T-Pose)", &mShowSkeletonWindow))
    {
        ImGui::End();
        return;
    }

    // Resolve target character: selected > followed > first skinned character with IKRig > first skinned character.
    std::shared_ptr<ModelInstance> activeInst;
    auto isSkinnedChar = [&](const std::shared_ptr<ModelInstance>& cand) -> bool
    {
        return cand && cand->GetModel() && !modInstData.IsStaticLayerModel(cand->GetModel().get()) &&
               !cand->GetModel()->GetNodeList().empty() && !cand->GetModel()->GetBindPose().empty();
    };
    if (modInstData.miSelectedInstance >= 0 &&
        modInstData.miSelectedInstance < static_cast<int>(modInstData.miModelInstances.size()))
    {
        const auto& cand = modInstData.miModelInstances[static_cast<size_t>(modInstData.miSelectedInstance)];
        if (isSkinnedChar(cand))
        {
            activeInst = cand;
        }
    }
    if (!activeInst && modInstData.miFollowInstance >= 0 &&
        modInstData.miFollowInstance < static_cast<int>(modInstData.miModelInstances.size()))
    {
        const auto& cand = modInstData.miModelInstances[static_cast<size_t>(modInstData.miFollowInstance)];
        if (isSkinnedChar(cand))
        {
            activeInst = cand;
        }
    }
    if (!activeInst)
    {
        for (const auto& cand : modInstData.miModelInstances)
        {
            if (isSkinnedChar(cand) && cand->GetModel()->HasIKRig())
            {
                activeInst = cand;
                break;
            }
        }
    }
    if (!activeInst)
    {
        for (const auto& cand : modInstData.miModelInstances)
        {
            if (isSkinnedChar(cand))
            {
                activeInst = cand;
                break;
            }
        }
    }

    if (!activeInst)
    {
        ImGui::TextDisabled("No skinned character loaded in the scene.");
        ImGui::End();
        return;
    }

    Model& model = *activeInst->GetModel();
    const auto& nodeList = model.GetNodeList();
    const auto& parents = model.GetNodeParentIndices();
    const auto& bindPose = model.GetBindPose();
    const size_t nodeCount = std::min({nodeList.size(), parents.size(), bindPose.size()});
    if (nodeCount == 0)
    {
        ImGui::TextDisabled("Character model has no skeleton nodes.");
        ImGui::End();
        return;
    }

    IKRuntimeSettings fallbackSettings;
    IKRuntimeSettings& iks = mIKSystem != nullptr ? mIKSystem->GetSettings() : fallbackSettings;
    IKRigAsset* rig = model.HasIKRig() ? &model.MutableIKRig() : nullptr;
    if (mLastSkeletonModel != &model)
    {
        mLastSkeletonModel = &model;
        iks.selectedBoneIndex = -1;
    }

    // Top bar
    ImGui::Text("Character: Entity #%llu [%s] (%zu nodes)",
                static_cast<unsigned long long>(activeInst->GetEntityId()),
                ShortTierTag(activeInst->GetEffectiveEvalMode()),
                nodeCount);
    ImGui::SameLine();
    ImGui::Checkbox("3D Skeleton##skv", &iks.showSkeleton3D);
    ImGui::SameLine();
    ImGui::Checkbox("X-Ray##skv", &iks.skeletonXRay);
    ImGui::SameLine();
    ImGui::Checkbox("Limits##skv", &iks.showLimits);
    ImGui::SameLine();
    ImGui::Checkbox("Focused Only##skv", &iks.showLimitsFocusedOnly);
    ImGui::SameLine();
    ImGui::Checkbox("Show Fingers##skv", &mSkeletonShowFingers);
    ImGui::SameLine();
    if (ImGui::SmallButton("Reset View"))
    {
        mSkeletonZoom = 1.0f;
        mSkeletonPan = glm::vec2(0.0f);
    }
    if (iks.selectedBoneIndex >= 0)
    {
        ImGui::SameLine();
        if (ImGui::SmallButton("Clear Sel"))
        {
            iks.selectedBoneIndex = -1;
        }
    }
    ImGui::Separator();

    // Compute T-Pose model-space joint positions from bindPose
    std::vector<Transform> bindCopy = bindPose;
    Pose bindView{bindCopy.data(), static_cast<uint32_t>(bindCopy.size())};
    std::vector<glm::mat4> tposeGlobals;
    ComputeModelSpaceGlobals(parents, bindPose, bindView, tposeGlobals);

    auto toLowerStr = [](const std::string& in) -> std::string
    {
        std::string out = in;
        for (char& c : out)
        {
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        }
        return out;
    };
    auto isFingerName = [&](const std::string& name) -> bool
    {
        const std::string lo = toLowerStr(name);
        return lo.find("index") != std::string::npos ||
               lo.find("middle") != std::string::npos ||
               lo.find("ring") != std::string::npos ||
               lo.find("pinky") != std::string::npos ||
               lo.find("thumb") != std::string::npos ||
               lo.find("finger") != std::string::npos;
    };

    std::vector<uint8_t> isTwist(nodeCount, 0);
    std::vector<IKJointLimit*> limitByNode(nodeCount, nullptr);
    if (rig != nullptr)
    {
        for (const IKTwistDriver& td : rig->TwistDrivers())
        {
            if (td.drivenNode >= 0 && static_cast<size_t>(td.drivenNode) < nodeCount)
            {
                isTwist[static_cast<size_t>(td.drivenNode)] = 1;
            }
        }
        for (IKJointLimit& lim : rig->JointLimits())
        {
            if (lim.nodeIndex >= 0 && static_cast<size_t>(lim.nodeIndex) < nodeCount)
            {
                limitByNode[static_cast<size_t>(lim.nodeIndex)] = &lim;
            }
        }
    }

    // Determine anatomical front-view horizontal sign so *_l is on viewer's RIGHT, *_r on viewer's LEFT.
    float xSign = 1.0f;
    {
        float xL = 0.0f, xR = 0.0f;
        bool hasL = false, hasR = false;
        for (size_t i = 0; i < nodeCount; ++i)
        {
            if (!nodeList[i]) continue;
            const std::string lo = toLowerStr(nodeList[i]->GetNodeName());
            if (!hasL && (lo == "upperarm_l" || lo == "hand_l"))
            {
                xL = tposeGlobals[i][3].x;
                hasL = true;
            }
            if (!hasR && (lo == "upperarm_r" || lo == "hand_r"))
            {
                xR = tposeGlobals[i][3].x;
                hasR = true;
            }
        }
        if (hasL && hasR && xL < xR)
        {
            xSign = -1.0f;
        }
    }

    const std::string searchLower = toLowerStr(std::string(mSkeletonSearch));
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float leftWidth = std::max(360.0f, avail.x * 0.57f);

    // ---- LEFT PANE: 2D T-Pose Interactive Skeleton Canvas -------------------------------------------
    ImGui::BeginChild("TPoseCanvasPane", ImVec2(leftWidth, avail.y), true,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    {
        const ImVec2 canvasPos = ImGui::GetCursorScreenPos();
        const ImVec2 canvasSize = ImGui::GetContentRegionAvail();
        const ImVec2 canvasMax(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y);
        ImDrawList* dl = ImGui::GetWindowDrawList();

        // Background + subtle grid
        dl->AddRectFilled(canvasPos, canvasMax, IM_COL32(22, 25, 32, 255), 4.0f);
        const float gridStep = 32.0f;
        for (float gx = canvasPos.x + gridStep; gx < canvasMax.x; gx += gridStep)
            dl->AddLine(ImVec2(gx, canvasPos.y), ImVec2(gx, canvasMax.y), IM_COL32(36, 42, 54, 140), 1.0f);
        for (float gy = canvasPos.y + gridStep; gy < canvasMax.y; gy += gridStep)
            dl->AddLine(ImVec2(canvasPos.x, gy), ImVec2(canvasMax.x, gy), IM_COL32(36, 42, 54, 140), 1.0f);

        ImGui::InvisibleButton("##TPoseCanvasBtn", ImVec2(std::max(1.0f, canvasSize.x), std::max(1.0f, canvasSize.y)),
                               ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        const bool canvasHovered = ImGui::IsItemHovered();
        const ImGuiIO& io = ImGui::GetIO();
        if (canvasHovered)
        {
            if (std::abs(io.MouseWheel) > 1e-4f)
            {
                mSkeletonZoom = std::clamp(mSkeletonZoom * (1.0f + io.MouseWheel * 0.12f), 0.5f, 4.5f);
            }
            if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
            {
                mSkeletonPan.x += io.MouseDelta.x;
                mSkeletonPan.y += io.MouseDelta.y;
            }
        }

        // Compute body bounding box in model (xSign * x, y)
        float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
        for (size_t i = 0; i < nodeCount; ++i)
        {
            if (!nodeList[i]) continue;
            const glm::vec3 p = glm::vec3(tposeGlobals[i][3]);
            const float px = p.x * xSign;
            minX = std::min(minX, px);
            maxX = std::max(maxX, px);
            minY = std::min(minY, p.y);
            maxY = std::max(maxY, p.y);
        }
        const float spanX = std::max(0.25f, maxX - minX);
        const float spanY = std::max(0.25f, maxY - minY);
        const float midX = 0.5f * (minX + maxX);
        const float midY = 0.5f * (minY + maxY);

        // Leave generous left/right columns for non-overlapping labels
        const float usableW = std::max(80.0f, canvasSize.x * 0.44f);
        const float usableH = std::max(80.0f, canvasSize.y * 0.84f);
        const float baseScale = std::min(usableW / spanX, usableH / spanY) * mSkeletonZoom;
        const ImVec2 center(canvasPos.x + canvasSize.x * 0.5f + mSkeletonPan.x,
                            canvasPos.y + canvasSize.y * 0.52f + mSkeletonPan.y);

        auto project = [&](size_t idx) -> ImVec2
        {
            const glm::vec3 p = glm::vec3(tposeGlobals[idx][3]);
            const float sx = center.x + (p.x * xSign - midX) * baseScale;
            const float sy = center.y - (p.y - midY) * baseScale;
            return ImVec2(sx, sy);
        };

        std::vector<ImVec2> screenPts(nodeCount);
        std::vector<uint8_t> isFinger(nodeCount, 0);
        for (size_t i = 0; i < nodeCount; ++i)
        {
            screenPts[i] = project(i);
            if (nodeList[i] && isFingerName(nodeList[i]->GetNodeName()))
            {
                isFinger[i] = 1;
            }
        }

        dl->PushClipRect(canvasPos, canvasMax, true);

        // Collect label candidates (all non-finger bones, or matching search)
        struct LabelItem
        {
            int nodeIdx;
            ImVec2 jointPos;
            float labelY;
            ImVec2 boxMin;
            ImVec2 boxMax;
            bool rightSide;
        };
        std::vector<LabelItem> leftLabels;
        std::vector<LabelItem> rightLabels;
        for (size_t i = 0; i < nodeCount; ++i)
        {
            if (!nodeList[i]) continue;
            const std::string& name = nodeList[i]->GetNodeName();
            if (!searchLower.empty())
            {
                if (toLowerStr(name).find(searchLower) == std::string::npos) continue;
            }
            else if (isFinger[i])
            {
                continue;
            }
            const ImVec2 pt = screenPts[i];
            const bool rightSide = (pt.x > center.x + 1.5f) ||
                                   (std::abs(pt.x - center.x) <= 1.5f && (i % 2 == 0));
            LabelItem item{static_cast<int>(i), pt, pt.y, ImVec2(0, 0), ImVec2(0, 0), rightSide};
            if (rightSide) rightLabels.push_back(item);
            else leftLabels.push_back(item);
        }

        const float insetW = 165.0f;
        const float insetH = 160.0f;
        const ImVec2 rightHandBoxMin(canvasPos.x + 8.0f, canvasPos.y + 8.0f);
        const ImVec2 rightHandBoxMax(canvasPos.x + 8.0f + insetW, canvasPos.y + 8.0f + insetH);
        const ImVec2 leftHandBoxMin(canvasMax.x - 8.0f - insetW, canvasPos.y + 8.0f);
        const ImVec2 leftHandBoxMax(canvasMax.x - 8.0f, canvasPos.y + 8.0f + insetH);

        auto layoutColumn = [&](std::vector<LabelItem>& col, bool rightSide)
        {
            std::sort(col.begin(), col.end(), [](const LabelItem& a, const LabelItem& b)
            {
                return a.jointPos.y < b.jointPos.y;
            });
            const float lineH = ImGui::GetTextLineHeight() + 3.0f;
            // Keep label columns below the magnified hand insets when Show Fingers is active.
            const float topMargin = mSkeletonShowFingers ? (insetH + 18.0f) : 12.0f;
            const float topLimit = canvasPos.y + topMargin + lineH * 0.5f;
            const float botLimit = canvasMax.y - 24.0f - lineH * 0.5f;
            for (size_t k = 0; k < col.size(); ++k)
            {
                col[k].labelY = std::clamp(col[k].labelY, topLimit, botLimit);
                if (k > 0 && col[k].labelY < col[k - 1].labelY + lineH)
                {
                    col[k].labelY = col[k - 1].labelY + lineH;
                }
            }
            if (!col.empty() && col.back().labelY > botLimit)
            {
                col.back().labelY = botLimit;
                for (int k = static_cast<int>(col.size()) - 2; k >= 0; --k)
                {
                    if (col[static_cast<size_t>(k)].labelY > col[static_cast<size_t>(k + 1)].labelY - lineH)
                    {
                        col[static_cast<size_t>(k)].labelY = col[static_cast<size_t>(k + 1)].labelY - lineH;
                    }
                }
            }
            for (LabelItem& it : col)
            {
                const std::string& nm = nodeList[static_cast<size_t>(it.nodeIdx)]->GetNodeName();
                const ImVec2 ts = ImGui::CalcTextSize(nm.c_str());
                const float padX = 4.0f;
                const float padY = 1.5f;
                if (rightSide)
                {
                    const float rx = canvasMax.x - 8.0f;
                    it.boxMax = ImVec2(rx, it.labelY + ts.y * 0.5f + padY);
                    it.boxMin = ImVec2(rx - ts.x - padX * 2.0f, it.labelY - ts.y * 0.5f - padY);
                }
                else
                {
                    const float lx = canvasPos.x + 8.0f;
                    it.boxMin = ImVec2(lx, it.labelY - ts.y * 0.5f - padY);
                    it.boxMax = ImVec2(lx + ts.x + padX * 2.0f, it.labelY + ts.y * 0.5f + padY);
                }
            }
        };
        layoutColumn(leftLabels, false);
        layoutColumn(rightLabels, true);

        // Prepare hand inset node sets & projections up front so hit-testing intercepts clicks before main labels.
        struct HandInsetData
        {
            const char* title = "";
            ImVec2 boxMin{};
            ImVec2 boxMax{};
            std::vector<int> nodes;
            std::vector<ImVec2> pts;
        };
        auto buildHandInset = [&](const char* title, const char* handKey, ImVec2 boxMin, ImVec2 boxMax) -> HandInsetData
        {
            HandInsetData out;
            out.title = title;
            out.boxMin = boxMin;
            out.boxMax = boxMax;
            int handIdx = -1;
            for (size_t i = 0; i < nodeCount; ++i)
            {
                if (nodeList[i] && toLowerStr(nodeList[i]->GetNodeName()) == handKey)
                {
                    handIdx = static_cast<int>(i);
                    break;
                }
            }
            if (handIdx < 0) return out;

            out.nodes.push_back(handIdx);
            for (size_t i = 0; i < nodeCount; ++i)
            {
                if (static_cast<int>(i) == handIdx) continue;
                int cur = parents[i];
                while (cur >= 0 && static_cast<size_t>(cur) < nodeCount)
                {
                    if (cur == handIdx)
                    {
                        out.nodes.push_back(static_cast<int>(i));
                        break;
                    }
                    cur = parents[static_cast<size_t>(cur)];
                }
            }
            if (out.nodes.size() <= 1)
            {
                out.nodes.clear();
                return out;
            }

            float hMinX = 1e9f, hMaxX = -1e9f, hMinV = 1e9f, hMaxV = -1e9f;
            float hMinZ = 1e9f, hMaxZ = -1e9f;
            for (int ni : out.nodes)
            {
                const glm::vec3 p = glm::vec3(tposeGlobals[static_cast<size_t>(ni)][3]);
                hMinX = std::min(hMinX, p.x * xSign);
                hMaxX = std::max(hMaxX, p.x * xSign);
                hMinV = std::min(hMinV, p.y);
                hMaxV = std::max(hMaxV, p.y);
                hMinZ = std::min(hMinZ, p.z);
                hMaxZ = std::max(hMaxZ, p.z);
            }
            const bool useZ = (hMaxZ - hMinZ) > (hMaxV - hMinV);
            const float vMin = useZ ? hMinZ : hMinV;
            const float vMax = useZ ? hMaxZ : hMaxV;
            const float sx = std::max(0.02f, hMaxX - hMinX);
            const float sv = std::max(0.02f, vMax - vMin);
            const float pad = 20.0f;
            const float sc = std::min((boxMax.x - boxMin.x - pad * 2.0f) / sx,
                                      (boxMax.y - boxMin.y - pad * 2.0f - 14.0f) / sv);
            const ImVec2 hCenter(0.5f * (boxMin.x + boxMax.x), 0.5f * (boxMin.y + 16.0f + boxMax.y));
            const float hxMid = 0.5f * (hMinX + hMaxX);
            const float hvMid = 0.5f * (vMin + vMax);

            out.pts.reserve(out.nodes.size());
            for (int ni : out.nodes)
            {
                const glm::vec3 p = glm::vec3(tposeGlobals[static_cast<size_t>(ni)][3]);
                const float v = useZ ? p.z : p.y;
                out.pts.emplace_back(hCenter.x + (p.x * xSign - hxMid) * sc,
                                     hCenter.y - (v - hvMid) * sc);
            }
            return out;
        };

        HandInsetData rightInset, leftInset;
        if (mSkeletonShowFingers)
        {
            rightInset = buildHandInset("Right Hand (Fingers)", "hand_r", rightHandBoxMin, rightHandBoxMax);
            leftInset = buildHandInset("Left Hand (Fingers)", "hand_l", leftHandBoxMin, leftHandBoxMax);
        }

        // Hit-test active hand insets FIRST (consuming clicks inside their bounds), then labels, then joint dots.
        int canvasHoverBone = -1;
        if (canvasHovered)
        {
            const ImVec2 mp = io.MousePos;
            bool consumedByInset = false;
            auto testInset = [&](const HandInsetData& in)
            {
                if (in.nodes.empty()) return;
                if (mp.x >= in.boxMin.x && mp.x <= in.boxMax.x && mp.y >= in.boxMin.y && mp.y <= in.boxMax.y)
                {
                    consumedByInset = true;
                    float bestD2 = 8.0f * 8.0f;
                    for (size_t k = 0; k < in.nodes.size(); ++k)
                    {
                        const float dx = mp.x - in.pts[k].x;
                        const float dy = mp.y - in.pts[k].y;
                        if (dx * dx + dy * dy < bestD2)
                        {
                            bestD2 = dx * dx + dy * dy;
                            canvasHoverBone = in.nodes[k];
                        }
                    }
                }
            };
            if (mSkeletonShowFingers)
            {
                testInset(rightInset);
                if (!consumedByInset) testInset(leftInset);
            }
            if (!consumedByInset)
            {
                auto testLabels = [&](const std::vector<LabelItem>& col)
                {
                    for (const LabelItem& it : col)
                    {
                        if (mp.x >= it.boxMin.x && mp.x <= it.boxMax.x &&
                            mp.y >= it.boxMin.y && mp.y <= it.boxMax.y)
                        {
                            canvasHoverBone = it.nodeIdx;
                            return;
                        }
                    }
                };
                testLabels(leftLabels);
                if (canvasHoverBone < 0) testLabels(rightLabels);
                if (canvasHoverBone < 0)
                {
                    float bestDist2 = 8.5f * 8.5f;
                    for (size_t i = 0; i < nodeCount; ++i)
                    {
                        if (!nodeList[i]) continue;
                        if (isFinger[i] && !mSkeletonShowFingers && searchLower.empty()) continue;
                        const float dx = mp.x - screenPts[i].x;
                        const float dy = mp.y - screenPts[i].y;
                        const float d2 = dx * dx + dy * dy;
                        if (d2 < bestDist2)
                        {
                            bestDist2 = d2;
                            canvasHoverBone = static_cast<int>(i);
                        }
                    }
                }
            }
        }

        if (canvasHoverBone >= 0)
        {
            mNextHoveredBone = canvasHoverBone;
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            {
                iks.selectedBoneIndex = canvasHoverBone;
            }
        }
        // Zero-frame-lag when hovering canvas directly; falls back to last frame's hover when hovering BoneListScroll / drawIKPanel.
        const int displayHoverBone = canvasHovered ? canvasHoverBone : iks.hoveredBoneIndex;

        // Draw skeleton bone segments
        for (size_t i = 0; i < nodeCount; ++i)
        {
            const int pIdx = parents[i];
            if (pIdx < 0 || static_cast<size_t>(pIdx) >= nodeCount) continue;
            const bool touchesHov = (static_cast<int>(i) == displayHoverBone || pIdx == displayHoverBone);
            const bool touchesSel = (static_cast<int>(i) == iks.selectedBoneIndex || pIdx == iks.selectedBoneIndex);
            ImU32 segCol = isFinger[i] ? IM_COL32(70, 155, 190, 125)
                                       : (isTwist[i] ? IM_COL32(255, 190, 50, 245) : IM_COL32(75, 215, 255, 225));
            float width = isFinger[i] ? 1.2f : (isTwist[i] ? 2.6f : 2.1f);
            if (touchesSel)
            {
                segCol = IM_COL32(255, 95, 225, 255);
                width = 3.2f;
            }
            if (touchesHov)
            {
                segCol = IM_COL32(255, 245, 70, 255);
                width = 3.6f;
            }
            dl->AddLine(screenPts[static_cast<size_t>(pIdx)], screenPts[i], segCol, width);
        }

        // Draw joint dots
        for (size_t i = 0; i < nodeCount; ++i)
        {
            if (!nodeList[i]) continue;
            const bool isHov = (static_cast<int>(i) == displayHoverBone);
            const bool isSel = (static_cast<int>(i) == iks.selectedBoneIndex);
            ImU32 dotCol = isTwist[i] ? IM_COL32(255, 200, 60, 255)
                                      : (limitByNode[i] != nullptr ? IM_COL32(110, 245, 185, 240)
                                                                   : IM_COL32(130, 215, 255, 220));
            float radius = isFinger[i] ? 2.2f : (isTwist[i] ? 4.4f : 3.6f);
            if (isSel)
            {
                dotCol = IM_COL32(255, 95, 225, 255);
                radius = 6.0f;
            }
            if (isHov)
            {
                dotCol = IM_COL32(255, 245, 70, 255);
                radius = 6.5f;
            }
            dl->AddCircleFilled(screenPts[i], radius, dotCol);
            if (isHov || isSel)
            {
                dl->AddCircle(screenPts[i], radius + 3.0f, dotCol, 16, 1.8f);
            }
        }

        // Draw leader lines & non-overlapping labels
        auto drawLabels = [&](const std::vector<LabelItem>& col, bool rightSide)
        {
            for (const LabelItem& it : col)
            {
                const int ni = it.nodeIdx;
                const bool isHov = (ni == displayHoverBone);
                const bool isSel = (ni == iks.selectedBoneIndex);
                const bool tw = isTwist[static_cast<size_t>(ni)] != 0;
                const bool hasLim = limitByNode[static_cast<size_t>(ni)] != nullptr;

                const ImVec2 edgePt(rightSide ? it.boxMin.x : it.boxMax.x, it.labelY);
                const ImVec2 elbowPt(rightSide ? (it.boxMin.x - 10.0f) : (it.boxMax.x + 10.0f), it.labelY);
                const ImU32 lineCol = isHov ? IM_COL32(255, 245, 70, 255)
                                            : (isSel ? IM_COL32(255, 95, 225, 240)
                                                     : (tw ? IM_COL32(225, 175, 55, 150) : IM_COL32(110, 130, 160, 120)));
                dl->AddLine(it.jointPos, elbowPt, lineCol, (isHov || isSel) ? 2.0f : 1.0f);
                dl->AddLine(elbowPt, edgePt, lineCol, (isHov || isSel) ? 2.0f : 1.0f);

                const ImU32 bgCol = isHov ? IM_COL32(85, 75, 20, 245)
                                          : (isSel ? IM_COL32(75, 25, 70, 235) : IM_COL32(26, 31, 42, 215));
                const ImU32 borderCol = isHov ? IM_COL32(255, 245, 70, 255)
                                              : (isSel ? IM_COL32(255, 95, 225, 245)
                                                       : (tw ? IM_COL32(240, 180, 45, 190)
                                                             : (hasLim ? IM_COL32(85, 195, 145, 160) : IM_COL32(65, 80, 105, 150))));
                const ImU32 txtCol = isHov ? IM_COL32(255, 250, 160, 255)
                                           : (tw ? IM_COL32(255, 210, 95, 255) : IM_COL32(220, 232, 245, 245));

                dl->AddRectFilled(it.boxMin, it.boxMax, bgCol, 3.0f);
                dl->AddRect(it.boxMin, it.boxMax, borderCol, 3.0f, 0, (isHov || isSel) ? 1.6f : 1.0f);
                dl->AddText(ImVec2(it.boxMin.x + 4.0f, it.boxMin.y + 1.5f), txtCol,
                            nodeList[static_cast<size_t>(ni)]->GetNodeName().c_str());
            }
        };
        drawLabels(leftLabels, false);
        drawLabels(rightLabels, true);

        auto renderHandInset = [&](const HandInsetData& in)
        {
            if (in.nodes.empty()) return;
            dl->AddRectFilled(in.boxMin, in.boxMax, IM_COL32(16, 20, 28, 238), 4.0f);
            dl->AddRect(in.boxMin, in.boxMax, IM_COL32(95, 130, 175, 220), 4.0f, 0, 1.2f);
            dl->AddText(ImVec2(in.boxMin.x + 6.0f, in.boxMin.y + 4.0f), IM_COL32(200, 220, 255, 255), in.title);

            for (size_t k = 0; k < in.nodes.size(); ++k)
            {
                const int ni = in.nodes[k];
                const int pIdx = parents[static_cast<size_t>(ni)];
                auto pIt = std::find(in.nodes.begin(), in.nodes.end(), pIdx);
                if (pIt != in.nodes.end())
                {
                    const size_t pk = static_cast<size_t>(pIt - in.nodes.begin());
                    const bool hi = (ni == displayHoverBone || ni == iks.selectedBoneIndex);
                    dl->AddLine(in.pts[pk], in.pts[k],
                                hi ? IM_COL32(255, 240, 60, 255) : IM_COL32(90, 210, 255, 220),
                                hi ? 2.5f : 1.6f);
                }
            }
            for (size_t k = 0; k < in.nodes.size(); ++k)
            {
                const int ni = in.nodes[k];
                const bool isHov = (ni == displayHoverBone);
                const bool isSel = (ni == iks.selectedBoneIndex);
                const ImU32 col = isHov ? IM_COL32(255, 245, 60, 255)
                                        : (isSel ? IM_COL32(255, 90, 220, 255) : IM_COL32(150, 235, 255, 235));
                dl->AddCircleFilled(in.pts[k], (isHov || isSel) ? 4.5f : 3.0f, col);
                if (isHov && nodeList[static_cast<size_t>(ni)])
                {
                    dl->AddText(ImVec2(in.boxMin.x + 6.0f, in.boxMax.y - 16.0f), IM_COL32(255, 245, 110, 255),
                                nodeList[static_cast<size_t>(ni)]->GetNodeName().c_str());
                }
            }
        };
        if (mSkeletonShowFingers)
        {
            renderHandInset(rightInset);
            renderHandInset(leftInset);
        }

        // Bottom legend
        dl->AddText(ImVec2(canvasPos.x + 10.0f, canvasMax.y - 18.0f), IM_COL32(150, 170, 195, 215),
                    "Cyan=Bone | Amber=Twist | GreenDot=Limited | Wheel=Zoom | RMB=Pan | Hover=3D Highlight | Click=Lock");

        dl->PopClipRect();
    }
    ImGui::EndChild();

    ImGui::SameLine();

    // ---- RIGHT PANE: 2D Swing/Twist Live Gauge + Bone Inspector + Searchable Bone Tree --------------
    ImGui::BeginChild("BoneInspectorPane", ImVec2(0.0f, avail.y), true);
    {
        const int inspectorHover = (mNextHoveredBone >= 0) ? mNextHoveredBone : iks.hoveredBoneIndex;
        const int focusBone = (inspectorHover >= 0) ? inspectorHover : iks.selectedBoneIndex;
        const bool hasLiveCpuPose = EvalModeIsCpuAuthoritative(activeInst->GetEffectiveEvalMode()) &&
                                    activeInst->HasCleanCpuPose();
        const std::vector<Transform>& livePose = hasLiveCpuPose ? activeInst->EnsureCpuPose() : bindPose;

        if (focusBone >= 0 && static_cast<size_t>(focusBone) < nodeCount && nodeList[static_cast<size_t>(focusBone)])
        {
            const size_t fi = static_cast<size_t>(focusBone);
            const std::string& boneName = nodeList[fi]->GetNodeName();
            const int pIdx = parents[fi];
            const char* parentName = (pIdx >= 0 && static_cast<size_t>(pIdx) < nodeCount && nodeList[static_cast<size_t>(pIdx)])
                                             ? nodeList[static_cast<size_t>(pIdx)]->GetNodeName().c_str()
                                             : "(root)";

            ImGui::TextColored(ImVec4(1.0f, 0.92f, 0.35f, 1.0f), "%s", boneName.c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("[#%d]  parent: %s", focusBone, parentName);

            if (!hasLiveCpuPose)
            {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.30f, 1.0f),
                                   "B/C-tier GPU pose (showing bind pose; switch to A-tier for live needles)");
            }

            const Transform& curT = livePose[fi];
            const Transform& restT = bindPose[fi];
            glm::quat qDelta = glm::normalize(glm::inverse(restT.R) * curT.R);
            if (qDelta.w < 0.0f) qDelta = -qDelta;
            const glm::vec3 eulerDeg = glm::degrees(glm::eulerAngles(qDelta));
            ImGui::TextDisabled("Delta Euler: (%.1f, %.1f, %.1f) deg | Local Pos: (%.3f, %.3f, %.3f)",
                                eulerDeg.x, eulerDeg.y, eulerDeg.z, curT.T.x, curT.T.y, curT.T.z);

            // Twist driver badge
            if (rig != nullptr)
            {
                for (const IKTwistDriver& td : rig->TwistDrivers())
                {
                    if (td.drivenNode == focusBone)
                    {
                        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.25f, 1.0f),
                                           "Twist Bone: driven by %s (ratio %.2f)",
                                           td.sourceBone.c_str(), td.ratio);
                    }
                }
                std::string chainList;
                for (const IKChainDesc& ch : rig->Chains())
                {
                    if (std::find(ch.nodeIndices.begin(), ch.nodeIndices.end(), focusBone) != ch.nodeIndices.end())
                    {
                        if (!chainList.empty()) chainList += ", ";
                        chainList += ch.name;
                    }
                }
                if (!chainList.empty())
                {
                    ImGui::TextDisabled("IK Chains: %s", chainList.c_str());
                }
            }

            // Embedded 2D Swing / Twist / Hinge Live Gauge + Direct Limit Sliders
            if (IKJointLimit* lim = limitByNode[fi])
            {
                ImGui::SeparatorText("2D Joint Limit Gauge (Live)");
                const float kPi = 3.14159265359f;
                const float kRadToDeg = 180.0f / kPi;
                const float soft = std::clamp(lim->softness, 0.0f, kMaxJointLimitSoftness);

                if (lim->type == IKLimitType::Hinge)
                {
                    const glm::vec3 axis = glm::length(lim->hingeAxis) > 1e-4f
                                                   ? glm::normalize(lim->hingeAxis)
                                                   : glm::vec3(1.0f, 0.0f, 0.0f);
                    glm::quat qSwing, qTwist;
                    float angRad = 0.0f;
                    DecomposeSwingTwist(qDelta, axis, qSwing, qTwist, angRad);
                    float angDeg = angRad * kRadToDeg;
                    while (angDeg > 180.0f) angDeg -= 360.0f;
                    while (angDeg < -180.0f) angDeg += 360.0f;

                    const ImVec2 gSize(180.0f, 150.0f);
                    const ImVec2 gPos = ImGui::GetCursorScreenPos();
                    ImGui::InvisibleButton("##HingeGauge", gSize);
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    dl->AddRectFilled(gPos, ImVec2(gPos.x + gSize.x, gPos.y + gSize.y), IM_COL32(20, 24, 32, 255), 4.0f);
                    dl->AddRect(gPos, ImVec2(gPos.x + gSize.x, gPos.y + gSize.y), IM_COL32(70, 82, 102, 200), 4.0f);

                    const ImVec2 c(gPos.x + gSize.x * 0.5f, gPos.y + gSize.y * 0.55f);
                    const float R = 52.0f;
                    dl->AddCircle(c, R, IM_COL32(60, 72, 92, 180), 36, 1.0f);

                    // Fan from minAngleDeg to maxAngleDeg (0 deg at top, clockwise positive)
                    const int segs = 32;
                    for (int s = 0; s < segs; ++s)
                    {
                        const float a0 = glm::radians(glm::mix(lim->minAngleDeg, lim->maxAngleDeg, static_cast<float>(s) / segs)) - kPi * 0.5f;
                        const float a1 = glm::radians(glm::mix(lim->minAngleDeg, lim->maxAngleDeg, static_cast<float>(s + 1) / segs)) - kPi * 0.5f;
                        const ImVec2 p0(c.x + std::cos(a0) * R, c.y + std::sin(a0) * R);
                        const ImVec2 p1(c.x + std::cos(a1) * R, c.y + std::sin(a1) * R);
                        dl->AddTriangleFilled(c, p0, p1, IM_COL32(255, 220, 60, 55));
                        dl->AddLine(p0, p1, IM_COL32(255, 220, 60, 230), 2.0f);
                    }
                    // 0-deg reference tick
                    dl->AddLine(c, ImVec2(c.x, c.y - R - 4.0f), IM_COL32(180, 195, 215, 180), 1.0f);
                    // Live needle (matches IKSystem::BuildDebugLines caution thresholds)
                    const float curA = glm::radians(angDeg) - kPi * 0.5f;
                    const float span = std::max(1.0f, lim->maxAngleDeg - lim->minAngleDeg);
                    const float softMarginDeg = soft * 0.5f * span;
                    const bool atLim = (angDeg <= lim->minAngleDeg + 0.5f || angDeg >= lim->maxAngleDeg - 0.5f);
                    const bool inSoft = (!atLim) && (soft > 1e-4f) &&
                                        (angDeg >= lim->maxAngleDeg - softMarginDeg ||
                                         (lim->minAngleDeg < -0.1f && angDeg <= lim->minAngleDeg + softMarginDeg));
                    const ImU32 nCol = atLim ? IM_COL32(255, 70, 70, 255)
                                             : (inSoft ? IM_COL32(255, 220, 55, 255)
                                                       : IM_COL32(75, 245, 110, 255));
                    dl->AddLine(c, ImVec2(c.x + std::cos(curA) * (R * 1.05f), c.y + std::sin(curA) * (R * 1.05f)), nCol, 2.8f);
                    dl->AddCircleFilled(c, 3.5f, nCol);

                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "Hinge: %.1f deg [%.0f, %.0f]", angDeg, lim->minAngleDeg, lim->maxAngleDeg);
                    dl->AddText(ImVec2(gPos.x + 8.0f, gPos.y + gSize.y - 18.0f), IM_COL32(220, 232, 245, 240), buf);
                }
                else
                {
                    const glm::vec3 tAxis = glm::length(lim->twistAxis) > 1e-4f
                                                    ? glm::normalize(lim->twistAxis)
                                                    : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec3 xAxis = glm::vec3(1.0f, 0.0f, 0.0f);
                    if (std::abs(glm::dot(xAxis, tAxis)) > 0.9f) xAxis = glm::vec3(0.0f, 0.0f, 1.0f);
                    xAxis = glm::normalize(xAxis - tAxis * glm::dot(xAxis, tAxis));
                    const glm::vec3 zAxis = glm::normalize(glm::cross(xAxis, tAxis));

                    glm::quat qSwing, qTwist;
                    float twistRad = 0.0f;
                    DecomposeSwingTwist(qDelta, tAxis, qSwing, qTwist, twistRad);
                    float twistDeg = twistRad * kRadToDeg;
                    while (twistDeg > 180.0f) twistDeg -= 360.0f;
                    while (twistDeg < -180.0f) twistDeg += 360.0f;

                    glm::vec3 sv(qSwing.x, qSwing.y, qSwing.z);
                    const float slen = glm::length(sv);
                    float sxDeg = 0.0f, szDeg = 0.0f;
                    if (slen > 1e-5f)
                    {
                        const float sAng = 2.0f * std::atan2(slen, qSwing.w) * kRadToDeg;
                        const glm::vec3 sVec = (sv / slen) * sAng;
                        sxDeg = glm::dot(sVec, xAxis);
                        szDeg = glm::dot(sVec, zAxis);
                    }
                    const float lx = std::max(1.0f, sxDeg >= 0.0f ? lim->swingPosXDeg : lim->swingNegXDeg);
                    const float lz = std::max(1.0f, szDeg >= 0.0f ? lim->swingPosZDeg : lim->swingNegZDeg);
                    const float u = std::sqrt((sxDeg / lx) * (sxDeg / lx) + (szDeg / lz) * (szDeg / lz));

                    const float gaugeW = std::max(135.0f, (ImGui::GetContentRegionAvail().x - 10.0f) * 0.5f);
                    const float gaugeH = 158.0f;

                    // (a) 2D 4-Quadrant Swing Ellipse Gauge
                    {
                        const ImVec2 gPos = ImGui::GetCursorScreenPos();
                        ImGui::InvisibleButton("##SwingGauge", ImVec2(gaugeW, gaugeH));
                        ImDrawList* dl = ImGui::GetWindowDrawList();
                        dl->AddRectFilled(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(20, 24, 32, 255), 4.0f);
                        dl->AddRect(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(70, 82, 102, 200), 4.0f);

                        const ImVec2 c(gPos.x + gaugeW * 0.5f, gPos.y + gaugeH * 0.47f);
                        const float maxSpanDeg = std::max({35.0f, lim->swingPosXDeg, lim->swingNegXDeg,
                                                           lim->swingPosZDeg, lim->swingNegZDeg,
                                                           std::abs(sxDeg), std::abs(szDeg)}) * 1.15f;
                        const float R = std::min(gaugeW, gaugeH - 28.0f) * 0.42f;
                        const float degToPx = R / maxSpanDeg;

                        // Crosshairs & axis labels
                        dl->AddLine(ImVec2(c.x - R - 4, c.y), ImVec2(c.x + R + 4, c.y), IM_COL32(65, 78, 98, 170), 1.0f);
                        dl->AddLine(ImVec2(c.x, c.y - R - 4), ImVec2(c.x, c.y + R + 4), IM_COL32(65, 78, 98, 170), 1.0f);
                        dl->AddText(ImVec2(c.x + R - 10, c.y + 2), IM_COL32(255, 110, 90, 200), "+X");
                        dl->AddText(ImVec2(c.x - R - 6, c.y + 2), IM_COL32(255, 150, 90, 200), "-X");
                        dl->AddText(ImVec2(c.x + 3, c.y - R - 6), IM_COL32(100, 175, 255, 200), "+Z");
                        dl->AddText(ImVec2(c.x + 3, c.y + R - 8), IM_COL32(120, 210, 255, 200), "-Z");

                        // 4-quadrant outer ellipse + inner softness ellipse
                        const int segs = 48;
                        ImVec2 prevOuter, prevInner;
                        for (int s = 0; s <= segs; ++s)
                        {
                            const float phi = (static_cast<float>(s) / segs) * 2.0f * kPi;
                            const float cp = std::cos(phi);
                            const float sp = std::sin(phi);
                            const float ex = cp * (cp >= 0.0f ? lim->swingPosXDeg : lim->swingNegXDeg);
                            const float ez = sp * (sp >= 0.0f ? lim->swingPosZDeg : lim->swingNegZDeg);
                            const ImVec2 ptO(c.x + ex * degToPx, c.y - ez * degToPx);
                            const ImVec2 ptI(c.x + ex * (1.0f - soft) * degToPx, c.y - ez * (1.0f - soft) * degToPx);
                            if (s > 0)
                            {
                                dl->AddTriangleFilled(c, prevOuter, ptO, IM_COL32(255, 150, 50, 38));
                                dl->AddLine(prevOuter, ptO, IM_COL32(255, 150, 50, 235), 2.0f);
                                if (soft > 0.01f)
                                {
                                    dl->AddLine(prevInner, ptI, IM_COL32(255, 225, 110, 140), 1.0f);
                                }
                            }
                            prevOuter = ptO;
                            prevInner = ptI;
                        }

                        // Live dot (matches IKSystem::BuildDebugLines thresholds: >=0.98 red, >=1-soft amber)
                        const ImVec2 livePt(c.x + sxDeg * degToPx, c.y - szDeg * degToPx);
                        const ImU32 dCol = (u >= 0.98f) ? IM_COL32(255, 70, 70, 255)
                                                        : ((soft > 1e-4f && u >= 1.0f - soft) ? IM_COL32(255, 220, 55, 255)
                                                                                              : IM_COL32(75, 245, 110, 255));
                        dl->AddLine(c, livePt, dCol, 1.8f);
                        dl->AddCircleFilled(livePt, 4.5f, dCol);

                        char buf[64];
                        std::snprintf(buf, sizeof(buf), "Swing X:%.0f Z:%.0f (%.0f%%)", sxDeg, szDeg, u * 100.0f);
                        dl->AddText(ImVec2(gPos.x + 6.0f, gPos.y + gaugeH - 17.0f), IM_COL32(220, 232, 245, 240), buf);
                    }

                    ImGui::SameLine();

                    // (b) 2D Twist Fan Gauge
                    {
                        const ImVec2 gPos = ImGui::GetCursorScreenPos();
                        ImGui::InvisibleButton("##TwistGauge", ImVec2(gaugeW, gaugeH));
                        ImDrawList* dl = ImGui::GetWindowDrawList();
                        dl->AddRectFilled(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(20, 24, 32, 255), 4.0f);
                        dl->AddRect(gPos, ImVec2(gPos.x + gaugeW, gPos.y + gaugeH), IM_COL32(70, 82, 102, 200), 4.0f);

                        const ImVec2 c(gPos.x + gaugeW * 0.5f, gPos.y + gaugeH * 0.47f);
                        const float R = std::min(gaugeW, gaugeH - 28.0f) * 0.42f;
                        dl->AddCircle(c, R, IM_COL32(60, 72, 92, 180), 36, 1.0f);

                        const int segs = 32;
                        for (int s = 0; s < segs; ++s)
                        {
                            const float a0 = glm::radians(glm::mix(lim->twistMinDeg, lim->twistMaxDeg, static_cast<float>(s) / segs)) - kPi * 0.5f;
                            const float a1 = glm::radians(glm::mix(lim->twistMinDeg, lim->twistMaxDeg, static_cast<float>(s + 1) / segs)) - kPi * 0.5f;
                            const ImVec2 p0(c.x + std::cos(a0) * R, c.y + std::sin(a0) * R);
                            const ImVec2 p1(c.x + std::cos(a1) * R, c.y + std::sin(a1) * R);
                            dl->AddTriangleFilled(c, p0, p1, IM_COL32(190, 85, 255, 58));
                            dl->AddLine(p0, p1, IM_COL32(195, 95, 255, 235), 2.0f);
                        }
                        dl->AddLine(c, ImVec2(c.x, c.y - R - 4.0f), IM_COL32(180, 195, 215, 180), 1.0f);

                        const float curA = glm::radians(twistDeg) - kPi * 0.5f;
                        const float span = std::max(1.0f, lim->twistMaxDeg - lim->twistMinDeg);
                        const float twSoftDeg = soft * 0.5f * span;
                        const bool twAtLim = (twistDeg <= lim->twistMinDeg + 0.5f || twistDeg >= lim->twistMaxDeg - 0.5f);
                        const bool twInSoft = (!twAtLim) && (soft > 1e-4f) &&
                                              (twistDeg >= lim->twistMaxDeg - twSoftDeg || twistDeg <= lim->twistMinDeg + twSoftDeg);
                        const ImU32 nCol = twAtLim ? IM_COL32(255, 70, 70, 255)
                                                   : (twInSoft ? IM_COL32(255, 220, 55, 255)
                                                               : IM_COL32(80, 235, 255, 255));
                        dl->AddLine(c, ImVec2(c.x + std::cos(curA) * (R * 1.05f), c.y + std::sin(curA) * (R * 1.05f)), nCol, 2.8f);
                        dl->AddCircleFilled(c, 3.5f, nCol);

                        char buf[64];
                        std::snprintf(buf, sizeof(buf), "Twist: %.0f [%.0f, %.0f]", twistDeg, lim->twistMinDeg, lim->twistMaxDeg);
                        dl->AddText(ImVec2(gPos.x + 6.0f, gPos.y + gaugeH - 17.0f), IM_COL32(220, 232, 245, 240), buf);
                    }
                }

                // Inline live sliders for the focused joint limit
                ImGui::PushID(focusBone);
                if (lim->type == IKLimitType::Hinge)
                {
                    if (ImGui::SliderFloat("Min Deg##skl", &lim->minAngleDeg, -180.0f, 180.0f, "%.1f"))
                        lim->maxAngleDeg = std::max(lim->maxAngleDeg, lim->minAngleDeg);
                    if (ImGui::SliderFloat("Max Deg##skl", &lim->maxAngleDeg, -180.0f, 180.0f, "%.1f"))
                        lim->minAngleDeg = std::min(lim->minAngleDeg, lim->maxAngleDeg);
                }
                else
                {
                    ImGui::SliderFloat("Swing +X##skl", &lim->swingPosXDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing -X##skl", &lim->swingNegXDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing +Z##skl", &lim->swingPosZDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Swing -Z##skl", &lim->swingNegZDeg, 0.0f, 160.0f, "%.1f");
                    ImGui::SliderFloat("Twist Min##skl", &lim->twistMinDeg, -160.0f, 0.0f, "%.1f");
                    ImGui::SliderFloat("Twist Max##skl", &lim->twistMaxDeg, 0.0f, 160.0f, "%.1f");
                }
                ImGui::SliderFloat("Softness##skl", &lim->softness, 0.0f, kMaxJointLimitSoftness, "%.2f");
                ImGui::SliderFloat("Stiffness##skl", &lim->stiffness, 0.0f, 1.0f, "%.2f");
                ImGui::PopID();
            }
            else
            {
                ImGui::TextDisabled("No IK joint limit authored on this bone.");
            }
        }
        else
        {
            ImGui::TextDisabled("Hover or click any bone on the T-Pose diagram or list below.");
            ImGui::TextDisabled("Hovering immediately highlights that bone in the 3D viewport.");
        }

        ImGui::SeparatorText("Bone List (Hover -> 3D Highlight)");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::InputTextWithHint("##BoneSearch", "Filter bones (e.g. twist, thigh, hand, spine)...",
                                 mSkeletonSearch, sizeof(mSkeletonSearch));

        ImGui::BeginChild("BoneListScroll", ImVec2(0.0f, 0.0f), false);
        for (size_t i = 0; i < nodeCount; ++i)
        {
            if (!nodeList[i]) continue;
            const std::string& nm = nodeList[i]->GetNodeName();
            if (!searchLower.empty() && toLowerStr(nm).find(searchLower) == std::string::npos)
            {
                continue;
            }
            const bool isSel = (iks.selectedBoneIndex == static_cast<int>(i));
            std::string rowLabel = nm;
            if (isTwist[i]) rowLabel += "  [Twist]";
            if (limitByNode[i] != nullptr)
            {
                rowLabel += (limitByNode[i]->type == IKLimitType::Hinge) ? "  [Hinge]" : "  [SwingTwist]";
            }
            rowLabel += "##bn" + std::to_string(i);

            if (isTwist[i])
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.82f, 0.30f, 1.0f));
            }
            if (ImGui::Selectable(rowLabel.c_str(), isSel))
            {
                iks.selectedBoneIndex = static_cast<int>(i);
            }
            if (isTwist[i])
            {
                ImGui::PopStyleColor();
            }
            if (ImGui::IsItemHovered())
            {
                mNextHoveredBone = static_cast<int>(i);
            }
        }
        ImGui::EndChild();
    }
    ImGui::EndChild();

    ImGui::End();
}

void UserInterface::drawGhostReplayWindow(ModelAndInstanceData&)
{
    ImGui::SetNextWindowSize(ImVec2(430.0f, 640.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Ghost & Replay Analyzer", &mShowGhostReplayWindow))
    {
        ImGui::End();
        return;
    }

    if (mGhostReplay == nullptr)
    {
        ImGui::TextDisabled("GhostReplaySystem is not attached.");
        ImGui::End();
        return;
    }

    GhostVisualSettings& cfg = mGhostReplay->Settings();
    const ReplayMode mode = mGhostReplay->Mode();

    const char* modeLabel = "IDLE";
    ImVec4 modeColor(0.65f, 0.70f, 0.78f, 1.0f);
    if (mode == ReplayMode::Recording)
    {
        modeLabel = "RECORDING";
        modeColor = ImVec4(1.0f, 0.25f, 0.22f, 1.0f);
    }
    else if (mode == ReplayMode::Replaying)
    {
        modeLabel = "REPLAYING";
        modeColor = ImVec4(0.20f, 0.88f, 1.0f, 1.0f);
    }
    else if (mode == ReplayMode::Frozen)
    {
        modeLabel = "FROZEN (INSPECT)";
        modeColor = ImVec4(1.0f, 0.85f, 0.25f, 1.0f);
    }

    ImGui::TextColored(modeColor, "State: %s", modeLabel);
    ImGui::SameLine();
    ImGui::TextDisabled("| Active: %d f  Rolling: %d f  Baseline: %d f",
                        mGhostReplay->ActivePoses().FrameCount(),
                        mGhostReplay->RollingPoses().FrameCount(),
                        mGhostReplay->BaselinePoses().FrameCount());
    if (!mGhostStatus.empty())
    {
        ImGui::TextWrapped("%s", mGhostStatus.c_str());
    }

    ImGui::Separator();
    if (ImGui::CollapsingHeader("Record / Replay / Instant Replay", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::InputText("Clip Name", mReplayNameBuf, sizeof(mReplayNameBuf));

        if (mode != ReplayMode::Recording)
        {
            if (ImGui::Button("Record") && mGhostReplayHooks.startRecording)
            {
                mGhostReplayHooks.startRecording(mReplayNameBuf, mGhostStatus);
            }
        }
        else
        {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.16f, 0.16f, 1.0f));
            if (ImGui::Button("Stop Rec") && mGhostReplayHooks.stopRecording)
            {
                mGhostReplayHooks.stopRecording(mGhostStatus);
            }
            ImGui::PopStyleColor();
        }

        ImGui::SameLine();
        if (mode != ReplayMode::Replaying)
        {
            ImGui::BeginDisabled(!mGhostReplay->HasActiveClip() || mode == ReplayMode::Recording);
            if (ImGui::Button("Replay") && mGhostReplayHooks.startReplay)
            {
                mGhostReplayHooks.startReplay(mGhostStatus);
            }
            ImGui::EndDisabled();
        }
        else
        {
            if (ImGui::Button("Stop Replay") && mGhostReplayHooks.stopReplay)
            {
                mGhostReplayHooks.stopReplay(true, mGhostStatus);
            }
        }

        ImGui::SameLine();
        if (mode != ReplayMode::Frozen)
        {
            ImGui::BeginDisabled(mGhostReplay->RollingPoses().Empty() || mode == ReplayMode::Recording);
            if (ImGui::Button("Freeze Instant"))
            {
                if (mGhostReplay->FreezeInstantReplay())
                {
                    mGhostStatus = fmt::format("Froze {} rolling frames for ghost inspection.",
                                               mGhostReplay->ActivePoses().FrameCount());
                }
            }
            ImGui::EndDisabled();
        }
        else
        {
            if (ImGui::Button("Resume Live"))
            {
                mGhostReplay->ExitFrozen();
                mGhostStatus = "Resumed live simulation.";
            }
        }

        ImGui::SameLine();
        {
            const bool exporting = mGhostReplayHooks.isExportingVideo && mGhostReplayHooks.isExportingVideo();
            const bool hasInMemoryTrack = !mGhostReplay->ActivePoses().Empty() ||
                                          !mGhostReplay->RollingPoses().Empty() ||
                                          mGhostReplay->HasActiveClip() ||
                                          mode == ReplayMode::Frozen ||
                                          mode == ReplayMode::Replaying;
            ImGui::BeginDisabled(mode == ReplayMode::Recording || exporting || !hasInMemoryTrack);
            if (ImGui::Button("Clear Track"))
            {
                if (mode == ReplayMode::Replaying && mGhostReplayHooks.stopReplay)
                {
                    mGhostReplayHooks.stopReplay(false, mGhostStatus);
                }
                mGhostReplay->ClearTrack();
                if (cfg.displayMode != GhostDisplayMode::ABCompare)
                {
                    cfg.displayMode = GhostDisplayMode::Off;
                }
                mGhostStatus = "Cleared in-memory ghost track and rolling buffer (disk files untouched).";
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            {
                ImGui::SetTooltip("Clear in-memory recorded/rolling ghosts and active clip, and hide non-A/B ghosts (does not delete files on disk or A/B baseline).");
            }
        }

        ImGui::Checkbox("Instant Replay Rolling Buffer", &cfg.instantReplayEnabled);
        ImGui::SliderInt("Rolling Capacity (frames)", &cfg.instantReplayMaxFrames, 60, 1200);
        float fps = 1.0f / std::max(1.0f / 240.0f, cfg.fixedDt);
        if (ImGui::SliderFloat("Fixed Record FPS", &fps, 24.0f, 120.0f, "%.0f fps"))
        {
            cfg.fixedDt = 1.0f / std::clamp(fps, 24.0f, 120.0f);
        }
    }

    if (ImGui::CollapsingHeader("Ghost Appearance & Sampling", ImGuiTreeNodeFlags_DefaultOpen))
    {
        static const char* kDisplayModes[] = {"Off", "Live Trail", "Range Spread", "A/B Compare"};
        int dm = static_cast<int>(cfg.displayMode);
        if (ImGui::Combo("Display Mode", &dm, kDisplayModes, IM_ARRAYSIZE(kDisplayModes)))
        {
            cfg.displayMode = static_cast<GhostDisplayMode>(dm);
        }

        static const char* kStyles[] = {"Fresnel Rim", "Wireframe", "Rim + Wireframe"};
        int st = static_cast<int>(cfg.style);
        if (ImGui::Combo("Ghost Style", &st, kStyles, IM_ARRAYSIZE(kStyles)))
        {
            cfg.style = static_cast<GhostStyle>(st);
        }

        static const char* kSampleModes[] = {"By Frames", "By Seconds", "By Distance (m)"};
        int sm = static_cast<int>(cfg.sampleMode);
        if (ImGui::Combo("Sample Spacing", &sm, kSampleModes, IM_ARRAYSIZE(kSampleModes)))
        {
            cfg.sampleMode = static_cast<GhostSampleMode>(sm);
        }

        if (cfg.sampleMode == GhostSampleMode::ByFrames)
        {
            ImGui::SliderInt("Frame Step", &cfg.frameStep, 1, 30);
        }
        else if (cfg.sampleMode == GhostSampleMode::BySeconds)
        {
            ImGui::SliderFloat("Second Step", &cfg.secondStep, 0.03f, 0.60f, "%.2f s");
        }
        else
        {
            ImGui::SliderFloat("Distance Step", &cfg.distanceStep, 0.05f, 1.50f, "%.2f m");
        }

        ImGui::SliderInt("Ghost Count", &cfg.ghostCount, 1, static_cast<int>(GhostRenderList::kMaxGhosts));
        ImGui::SliderFloat("Opacity", &cfg.opacity, 0.10f, 0.95f, "%.2f");
        ImGui::SliderFloat("Rim Sharpness", &cfg.rimPower, 0.6f, 5.0f, "%.2f");
        ImGui::SliderFloat("Interior Fill", &cfg.fillAlpha, 0.0f, 0.60f, "%.2f");
        ImGui::Checkbox("Overlay Key-Bone Trails (pelvis/feet/hands)", &cfg.showBoneTrails);
    }

    if (ImGui::CollapsingHeader("Timeline & Range Scrubber", ImGuiTreeNodeFlags_DefaultOpen))
    {
        const PoseTrack& track = !mGhostReplay->ActivePoses().Empty() ? mGhostReplay->ActivePoses()
                                                                      : mGhostReplay->RollingPoses();
        const int nFrames = track.FrameCount();
        if (nFrames <= 0)
        {
            ImGui::TextDisabled("No captured frames yet.");
        }
        else
        {
            int scrub = mGhostReplay->ScrubFrame();
            if (ImGui::Button("|<")) mGhostReplay->SetScrubFrame(mGhostReplay->RangeStart());
            ImGui::SameLine();
            if (ImGui::Button("<")) mGhostReplay->StepScrub(-1);
            ImGui::SameLine();
            if (ImGui::Button(mGhostReplay->FrozenPlaying() ? "Pause" : "Play"))
            {
                mGhostReplay->SetFrozenPlaying(!mGhostReplay->FrozenPlaying());
            }
            ImGui::SameLine();
            if (ImGui::Button(">")) mGhostReplay->StepScrub(1);
            ImGui::SameLine();
            if (ImGui::Button(">|")) mGhostReplay->SetScrubFrame(mGhostReplay->RangeEnd());

            if (ImGui::SliderInt("Scrub Frame", &scrub, 0, nFrames - 1))
            {
                mGhostReplay->SetFrozenPlaying(false);
                mGhostReplay->SetScrubFrame(scrub);
            }
            int rStart = mGhostReplay->RangeStart();
            int rEnd = mGhostReplay->RangeEnd();
            bool rangeChanged = false;
            rangeChanged |= ImGui::SliderInt("Range Start", &rStart, 0, nFrames - 1);
            rangeChanged |= ImGui::SliderInt("Range End", &rEnd, rStart, nFrames - 1);
            if (rangeChanged)
            {
                mGhostReplay->SetRange(rStart, rEnd);
            }

            const int clamped = std::clamp(mGhostReplay->ScrubFrame(), 0, nFrames - 1);
            const PoseFrameSnapshot& sf = track.frames[static_cast<size_t>(clamped)];
            ImGui::Text("Frame %d / %d (%.2fs)  State: %s",
                        clamped,
                        nFrames - 1,
                        sf.timeSec,
                        sf.stateName.empty() ? "-" : sf.stateName.c_str());
        }
    }

    if (ImGui::CollapsingHeader("Save / Load & A/B Baseline"))
    {
        ImGui::InputText("Replay JSON", mReplayFileBuf, sizeof(mReplayFileBuf));
        if (ImGui::Button("Save Replay + Poses"))
        {
            std::string err;
            const bool okClip = GhostReplaySystem::SaveReplayJson(mReplayFileBuf, mGhostReplay->ActiveClip(), err);
            std::filesystem::path p(mReplayFileBuf);
            std::string stem = p.filename().string();
            const std::string suffix = ".replay.json";
            if (stem.size() > suffix.size() && stem.compare(stem.size() - suffix.size(), suffix.size(), suffix) == 0)
            {
                stem.resize(stem.size() - suffix.size());
            }
            else
            {
                stem = p.stem().string();
            }
            const std::string posesPath = (p.parent_path() / (stem + ".poses.bin")).string();
            bool okPoses = true;
            std::string err2;
            if (!mGhostReplay->ActivePoses().Empty())
            {
                okPoses = GhostReplaySystem::SavePosesBin(posesPath, mGhostReplay->ActivePoses(), err2);
            }
            if (okClip && okPoses)
            {
                mGhostStatus = fmt::format("Saved '{}' + '{}'", mReplayFileBuf, posesPath);
            }
            else
            {
                mGhostStatus = fmt::format("Save failed: {} {}", err, err2);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Load Replay"))
        {
            ReplayClip loaded{};
            std::string err;
            if (GhostReplaySystem::LoadReplayJson(mReplayFileBuf, loaded, err))
            {
                mGhostReplay->SetActiveClip(std::move(loaded));
                mGhostStatus = fmt::format("Loaded replay '{}' ({} frames)",
                                           mGhostReplay->ActiveClip().name,
                                           mGhostReplay->ActiveClip().totalFrames);
            }
            else
            {
                mGhostStatus = fmt::format("Load failed: {}", err);
            }
        }

        ImGui::Separator();
        ImGui::InputText("Baseline Poses", mBaselineFileBuf, sizeof(mBaselineFileBuf));
        if (ImGui::Button("Load Baseline (A/B)"))
        {
            PoseTrack base{};
            std::string err;
            if (GhostReplaySystem::LoadPosesBin(mBaselineFileBuf, base, err))
            {
                mGhostReplay->SetBaselinePoses(std::move(base));
                cfg.displayMode = GhostDisplayMode::ABCompare;
                mGhostStatus = fmt::format("Loaded A/B baseline ({} frames). Orange=Before, Cyan=After.",
                                           mGhostReplay->BaselinePoses().FrameCount());
            }
            else
            {
                mGhostStatus = fmt::format("Baseline load failed: {}", err);
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Use Current as Baseline"))
        {
            const PoseTrack& src = !mGhostReplay->ActivePoses().Empty() ? mGhostReplay->ActivePoses()
                                                                        : mGhostReplay->RollingPoses();
            if (!src.Empty())
            {
                mGhostReplay->SetBaselinePoses(src);
                cfg.displayMode = GhostDisplayMode::ABCompare;
                mGhostStatus = fmt::format("Pinned {} current frames as A/B baseline.", src.FrameCount());
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Clear A/B"))
        {
            mGhostReplay->ClearBaseline();
            if (cfg.displayMode == GhostDisplayMode::ABCompare)
            {
                cfg.displayMode = GhostDisplayMode::RangeSpread;
            }
            mGhostStatus = "Cleared A/B baseline.";
        }
    }

    if (ImGui::CollapsingHeader("Export PNG / MP4 Video / Report"))
    {
        ImGui::InputText("PNG Path", mCapturePngBuf, sizeof(mCapturePngBuf));
        if (ImGui::Button("Capture Clean PNG") && mGhostReplayHooks.capturePng)
        {
            mGhostReplayHooks.capturePng(mCapturePngBuf);
            mGhostStatus = fmt::format("Queued clean PNG capture -> '{}'", mCapturePngBuf);
        }

        ImGui::InputText("MP4 Path", mExportMp4Buf, sizeof(mExportMp4Buf));
        const bool exporting = mGhostReplayHooks.isExportingVideo && mGhostReplayHooks.isExportingVideo();
        ImGui::BeginDisabled(exporting);
        if (ImGui::Button(exporting ? "Exporting MP4..." : "Export Range to MP4") && mGhostReplayHooks.exportVideo)
        {
            mGhostReplayHooks.exportVideo(mExportMp4Buf, mGhostStatus);
        }
        ImGui::EndDisabled();

        ImGui::InputText("Report JSON", mReportJsonBuf, sizeof(mReportJsonBuf));
        if (ImGui::Button("Export Report JSON"))
        {
            mGhostReplay->RecomputeAnalysis();
            std::string err;
            if (GhostReplaySystem::SaveReportJson(mReportJsonBuf, mGhostReplay->LastReport(), err))
            {
                mGhostStatus = fmt::format("Saved analysis report -> '{}'", mReportJsonBuf);
            }
            else
            {
                mGhostStatus = fmt::format("Report export failed: {}", err);
            }
        }
    }

    if (ImGui::CollapsingHeader("Quantitative Diagnostics", ImGuiTreeNodeFlags_DefaultOpen))
    {
        if (ImGui::Button("Recompute Metrics"))
        {
            mGhostReplay->RecomputeAnalysis();
        }
        const ReplayAnalysisReport& rep = mGhostReplay->LastReport();
        ImGui::Text("Frames: %d   Bones: %d   Travel: %.2f m",
                    rep.framesSimulated, rep.boneCount, rep.rootTravelMeters);
        const ImVec4 posCol = rep.maxBonePosJumpCm > 15.0f ? ImVec4(1.0f, 0.35f, 0.25f, 1.0f)
                                                           : ImVec4(0.35f, 0.95f, 0.55f, 1.0f);
        const ImVec4 rotCol = rep.maxBoneRotJumpDeg > 25.0f ? ImVec4(1.0f, 0.35f, 0.25f, 1.0f)
                                                            : ImVec4(0.35f, 0.95f, 0.55f, 1.0f);
        ImGui::TextColored(posCol, "Max Bone Pos Jump: %.2f cm (%s @ f%d)",
                           rep.maxBonePosJumpCm, rep.maxBonePosJumpBone.c_str(), rep.maxBonePosJumpFrame);
        ImGui::TextColored(rotCol, "Max Bone Rot Jump: %.2f deg (%s @ f%d)",
                           rep.maxBoneRotJumpDeg, rep.maxBoneRotJumpBone.c_str(), rep.maxBoneRotJumpFrame);
        if (rep.abEnabled)
        {
            ImGui::Separator();
            ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.25f, 1.0f),
                               "A/B (%d f): MaxPos %.2f cm (%s @ f%d) | Mean %.2f cm",
                               rep.abComparedFrames,
                               rep.abMaxPosDiffCm,
                               rep.abMaxPosDiffBone.c_str(),
                               rep.abMaxPosDiffFrame,
                               rep.abMeanPosDiffCm);
            ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.25f, 1.0f),
                               "A/B MaxRot: %.2f deg (%s @ f%d)",
                               rep.abMaxRotDiffDeg,
                               rep.abMaxRotDiffBone.c_str(),
                               rep.abMaxRotDiffFrame);
        }
    }

    ImGui::End();
}

void UserInterface::Render(RRenderData& renderData)
{
    mUIDrawTimer.Start();
    ImGui::Render();
    renderData.rdUIDrawTime = mUIDrawTimer.Stop();
}

void UserInterface::Cleanup(RRenderData& renderData)
{
    if (renderData.rdImgui != nullptr)
    {
        renderData.NRI.DestroyImgui(renderData.rdImgui);
        renderData.rdImgui = nullptr;
    }

    ImGui_ImplSDL3_Shutdown();

    if (ImGui::GetCurrentContext() != nullptr)
    {
        mAnimGraphPanel.Shutdown();
        mBehaviorTreePanel.Shutdown();
        ImGui::DestroyContext();
    }
}
