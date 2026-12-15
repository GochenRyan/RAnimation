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
    mAnimGraphPanel.PresetDir = ASSETS_SRC_DIR "/SkeletalAnimControls/animgraph";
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
    modInstData.miFollowInstance = targetIndex;
    rig.active = static_cast<int>(camType);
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
            rig.ResetActive();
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
    mAnimGraphPanel.Draw(sceneEditor);
    mBehaviorTreePanel.Draw(sceneEditor);
    if (mShowInspectorWindow)
    {
        drawCharacterInspector(renderData, sceneEditor);
    }

    if (!mShowControlWindow)
    {
        renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
        return;
    }

    if (!ImGui::Begin("Control", &mShowControlWindow))
    {
        ImGui::End();
        renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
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
            rig.ResetActive();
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
                char headBuf[128];
                std::snprintf(headBuf, sizeof(headBuf), "%s", cam.headBoneName.c_str());
                if (ImGui::InputText("Head Bone", headBuf, sizeof(headBuf)))
                {
                    cam.headBoneName = headBuf;
                }
                ImGui::SliderFloat("Distance", &cam.distance, 0.5f, 50.0f, "%.2f", sliderFlags);
                ImGui::SliderFloat("Yaw (azimuth)", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch (elevation)", &cam.pitchDeg, -89.0f, 89.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Damping", &cam.damping, 0.5f, 30.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Mouse Sensitivity", &cam.mouseSensitivity, 0.01f, 1.0f, "%.3f", sliderFlags);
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
        ImGui::TextDisabled("1..4 / F1..F4 camera | F follow | Esc exit | P proj | R reset | RMB look");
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

    renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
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
        const std::shared_ptr<AnimGraphAsset> graphAsset = instance->GetGraphAsset();
        if (graphAsset && !graphAsset->Path.empty())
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
