#include <algorithm>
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

#include <Model\InstanceSettings.h>
#include <Model\Model.h>
#include <Model\ModelInstance.h>
#include <Model\UsdSceneExporter.h>
#include <AnimGraph/AnimGraphAsset.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <Editor/Command.h>
#include <Editor/SceneEditor.h>
#include <Renderer/UserInterface.h>
#include <Agent/CharacterSystem.h>
#include <fmt/format.h>
#include <cmath>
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
} // namespace

bool UserInterface::Init(RRenderData& renderData)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    mAnimGraphPanel.PresetDir = ASSETS_SRC_DIR "/SkeletalAnimControls/animgraph";
    mAnimGraphPanel.Initialize();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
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

void UserInterface::drawMenuBarAndHotkeys(RRenderData& renderData, SceneEditor& sceneEditor)
{
    ImGuiIO& io = ImGui::GetIO();
    const bool editMode = sceneEditor.IsEditMode();

    // Editor hotkeys. Ignore while a text field has focus (e.g. the import file dialog) so typing
    // does not steal Ctrl+Z/Y. Undo/redo only act in Edit mode; mode toggle works in either.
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
            // Importing mutates the scene (adds models/instances), so it needs Edit mode like Import Model.
            if (ImGui::MenuItem("Import Scene from USD...", nullptr, false, editMode))
            {
                IGFD::FileDialogConfig config;
                config.path = ".";
                config.countSelectionMax = 1;
                config.flags = ImGuiFileDialogFlags_Modal;
                ImGuiFileDialog::Instance()->OpenDialog(
                        "ImportSceneFromUSD", "Import Scene from USD", "USD Scene{.usda,.usd,.usdc}", config);
            }

            if (ImGui::MenuItem("Export Scene to USD..."))
            {
                IGFD::FileDialogConfig config;
                config.path = ".";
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

        const char* modeText = editMode ? "[ EDIT ]" : "[ VIEW ]";
        ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::CalcTextSize(modeText).x - 20.0f);
        ImGui::TextUnformatted(modeText);

        ImGui::EndMainMenuBar();
    }

    // Resolve the export dialog (opened from the File menu). Pure CPU/USD work, no Renderer involvement.
    if (ImGuiFileDialog::Instance()->Display("ExportSceneToUSD"))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            const std::string outPath = ImGuiFileDialog::Instance()->GetFilePathName();
            ExportSceneToUsd(sceneEditor.ModelData(), renderData.rdCameraRig, outPath);
        }
        ImGuiFileDialog::Instance()->Close();
    }

    // Resolve the import dialog: parse the scene USD, then load each asset and recreate its instances.
    if (ImGuiFileDialog::Instance()->Display("ImportSceneFromUSD"))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            ModelAndInstanceData& modInstData = sceneEditor.ModelData();
            const std::string scenePath = ImGuiFileDialog::Instance()->GetFilePathName();

            ImportedScene imported;
            if (ImportSceneFromUsd(scenePath, imported))
            {
                renderData.rdCameraRig = imported.camera;
                sceneEditor.ImportScene(imported);

                modInstData.miSelectedModel = std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1);
                modInstData.miSelectedInstance =
                        std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1);
            }
        }
        ImGuiFileDialog::Instance()->Close();
    }
}

void UserInterface::trackSettingsEdit(SceneEditor& sceneEditor,
                                      const std::shared_ptr<ModelInstance>& instance,
                                      const InstanceSettings& edited,
                                      const char* editName)
{
    // Coalesce a continuous slider drag into a single command: snapshot the pre-edit settings when
    // the widget becomes active (the instance still holds the previous frame's applied value), push
    // one command (before -> final) when the edit finishes.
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

    const bool editMode = sceneEditor.IsEditMode();

    // Viewport left-click (not over an ImGui window) requests a GPU pick. The Renderer issues the
    // 1px ID readback next frame and resolves the selection. MousePos is in points; scale to pixels.
    {
        ImGuiIO& io = ImGui::GetIO();
        if (io.MouseClicked[0] && !io.WantCaptureMouse)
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

    // Camera hotkeys: Alt+1..4 select the camera slot, P toggles projection, Alt+R resets the active
    // camera. Gated on !WantTextInput so typing in the file dialog doesn't trigger them.
    {
        ImGuiIO& io = ImGui::GetIO();
        if (!io.WantTextInput)
        {
            CameraRig& rig = renderData.rdCameraRig;
            if (ImGui::IsKeyChordPressed(ImGuiMod_Alt | ImGuiKey_1))
            {
                rig.active = 0;
            }
            if (ImGui::IsKeyChordPressed(ImGuiMod_Alt | ImGuiKey_2))
            {
                rig.active = 1;
            }
            if (ImGui::IsKeyChordPressed(ImGuiMod_Alt | ImGuiKey_3))
            {
                rig.active = 2;
            }
            if (ImGui::IsKeyChordPressed(ImGuiMod_Alt | ImGuiKey_4))
            {
                rig.active = 3;
            }
            rig.active = std::clamp(rig.active, 0, 3);

            if (ImGui::IsKeyChordPressed(ImGuiMod_Alt | ImGuiKey_R))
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

    modInstData.miSelectedModel = std::clamp(modInstData.miSelectedModel,
                                             0,
                                             std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1));
    modInstData.miSelectedInstance = std::clamp(modInstData.miSelectedInstance,
                                                0,
                                                std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1));

    ImGuiSliderFlags sliderFlags = ImGuiSliderFlags_AlwaysClamp;

    // The AnimGraph editor is its own dockable window; draw it before the Control window so the early
    // returns below never skip it.
    mAnimGraphPanel.Draw(sceneEditor);
    mBehaviorTreePanel.Draw(sceneEditor);

    if (!ImGui::Begin("Control"))
    {
        ImGui::End();
        renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
        return;
    }

    ImGui::Text("FPS: %10.4f", mFramesPerSecond);

    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageFPS = 0.0f;
        for (const auto value : mFPSValues) {
        averageFPS += value;
        }
        averageFPS /= static_cast<float>(mNumFPSValues);
        std::string fpsOverlay = "now:     " + std::to_string(mFramesPerSecond) + "\n30s avg: " + std::to_string(averageFPS);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("FPS");
        ImGui::SameLine();
        ImGui::PlotLines("##FrameTimes", mFPSValues.data(), mFPSValues.size(), mFpsOffset, fpsOverlay.c_str(), 0.0f,
                        std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
    }

    if (ImGui::CollapsingHeader("Info", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("Triangles:              %10i", renderData.rdTriangleCount);

        std::string unit = "B";
        float memoryUsage = renderData.rdMatricesSize;

        if (memoryUsage > 1024.0f * 1024.0f) {
        memoryUsage /= 1024.0f * 1024.0f;
        unit = "MB";
        } else  if (memoryUsage > 1024.0f) {
        memoryUsage /= 1024.0f;
        unit = "KB";
        }

        ImGui::Text("Instance Matrix Size:  %8.2f %2s", memoryUsage, unit.c_str());

        std::string windowDims = std::to_string(renderData.rdOutputResolution.x) + "x" + std::to_string(renderData.rdOutputResolution.y);
        ImGui::Text("Window Dimensions:      %10s", windowDims.c_str());

        std::string imgWindowPos = std::to_string(static_cast<int>(ImGui::GetWindowPos().x)) + "/" + std::to_string(static_cast<int>(ImGui::GetWindowPos().y));
        ImGui::Text("ImGui Window Position:  %10s", imgWindowPos.c_str());
    }

    if (ImGui::CollapsingHeader("Budget", ImGuiTreeNodeFlags_DefaultOpen))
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

    if (ImGui::CollapsingHeader("Camera", ImGuiTreeNodeFlags_DefaultOpen))
    {
        CameraRig& rig = renderData.rdCameraRig;
        rig.active = std::clamp(rig.active, 0, 3);

        static const char* kCameraNames[] = {"1: Free", "2: FirstPerson", "3: ThirdPerson", "4: Stationary"};
        if (ImGui::BeginCombo("Active Camera", kCameraNames[rig.active]))
        {
            for (int i = 0; i < 4; ++i)
            {
                const bool selected = (rig.active == i);
                if (ImGui::Selectable(kCameraNames[i], selected))
                {
                    rig.active = i;
                }
                if (selected)
                {
                    ImGui::SetItemDefaultFocus();
                }
            }
            ImGui::EndCombo();
        }

        CameraCommon& c = rig.ActiveCommon();
        static const char* kProjNames[] = {"Perspective", "Orthographic"};
        int proj = static_cast<int>(c.projection);
        if (ImGui::Combo("Projection", &proj, kProjNames, IM_ARRAYSIZE(kProjNames)))
        {
            c.projection = static_cast<ProjectionType>(proj);
        }

        if (ImGui::Button("Reset Camera"))
        {
            rig.ResetActive();
        }

        ImGui::Separator();

        // Shared projection parameter (FOV or ortho extent) then the type-specific controls.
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
                ImGui::Text("Position: %s", glm::to_string(cam.position).c_str());
                ImGui::SliderFloat3("Position", glm::value_ptr(cam.position), -50.0f, 50.0f, "%.2f", sliderFlags);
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
                ImGui::TextDisabled("Offsets scale with the instance, not the skeleton.");
                if (cam.headStatus == HeadPoseStatus::InvalidTransform)
                {
                    ImGui::TextWrapped("Invalid head transform: requires positive instance scale and non-degenerate, "
                                       "orthogonal, right-handed head axes. View retained.");
                }
                else if (cam.headStatus == HeadPoseStatus::Missing)
                {
                    ImGui::TextWrapped("No head joint available. View retained.");
                }
                ImGui::SliderFloat("Yaw Offset", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch Offset", &cam.pitchDeg, -89.0f, 89.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Roll", &cam.rollDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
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
                // ThirdPerson yaw/pitch are really an orbit (azimuth/elevation) - annotate the true meaning.
                ImGui::SliderFloat("Yaw (azimuth)", &cam.yawDeg, 0.0f, 360.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Pitch (elevation)", &cam.pitchDeg, -89.0f, 89.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Damping", &cam.damping, 0.5f, 30.0f, "%.1f", sliderFlags);
                ImGui::SliderFloat("Mouse Sensitivity", &cam.mouseSensitivity, 0.01f, 1.0f, "%.3f", sliderFlags);
                break;
            }

            case CameraType::Stationary:
            {
                StationaryCamera& cam = rig.stationary;
                ImGui::Text("Position: %s", glm::to_string(cam.position).c_str());
                ImGui::SliderFloat3("Position", glm::value_ptr(cam.position), -50.0f, 50.0f, "%.2f", sliderFlags);
                ImGui::SliderFloat("Damping", &cam.damping, 0.5f, 30.0f, "%.1f", sliderFlags);
                break;
            }
        }

        ImGui::Separator();
        ImGui::TextDisabled("Alt+1..4 switch | P projection | Alt+R reset | RMB look");
    }

    if (ImGui::CollapsingHeader("Timers", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("Frame Time:             %10.4f ms", renderData.rdFrameTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageFrameTime = 0.0f;
        for (const auto value : mFrameTimeValues) {
            averageFrameTime += value;
        }
        averageFrameTime /= static_cast<float>(mNumMatrixGenerationValues);
        std::string frameTimeOverlay = "now:     " + std::to_string(renderData.rdFrameTime) +
            " ms\n30s avg: " + std::to_string(averageFrameTime) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("Frame Time       ");
        ImGui::SameLine();
        ImGui::PlotLines("##FrameTime", mFrameTimeValues.data(), mFrameTimeValues.size(), mFrameTimeOffset,
            frameTimeOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }

        ImGui::Text("Model Upload Time:      %10.4f ms", renderData.rdUploadToVBOTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageModelUpload = 0.0f;
        for (const auto value : mModelUploadValues) {
            averageModelUpload += value;
        }
        averageModelUpload /= static_cast<float>(mNumModelUploadValues);
        std::string modelUploadOverlay = "now:     " + std::to_string(renderData.rdUploadToVBOTime) +
            " ms\n30s avg: " + std::to_string(averageModelUpload) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("VBO Upload");
        ImGui::SameLine();
        ImGui::PlotLines("##ModelUploadTimes", mModelUploadValues.data(), mModelUploadValues.size(), mModelUploadOffset,
            modelUploadOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }

        ImGui::Text("Matrix Generation Time: %10.4f ms", renderData.rdMatrixGenerateTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageMatGen = 0.0f;
        for (const auto value : mMatrixGenerationValues) {
            averageMatGen += value;
        }
        averageMatGen /= static_cast<float>(mNumMatrixGenerationValues);
        std::string matrixGenOverlay = "now:     " + std::to_string(renderData.rdMatrixGenerateTime) +
            " ms\n30s avg: " + std::to_string(averageMatGen) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("Matrix Generation");
        ImGui::SameLine();
        ImGui::PlotLines("##MatrixGenTimes", mMatrixGenerationValues.data(), mMatrixGenerationValues.size(), mMatrixGenOffset,
            matrixGenOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }

        ImGui::Text("Matrix Upload Time:     %10.4f ms", renderData.rdUploadToUBOTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageMatrixUpload = 0.0f;
        for (const auto value : mMatrixUploadValues) {
            averageMatrixUpload += value;
        }
        averageMatrixUpload /= static_cast<float>(mNumMatrixUploadValues);
        std::string matrixUploadOverlay = "now:     " + std::to_string(renderData.rdUploadToUBOTime) +
            " ms\n30s avg: " + std::to_string(averageMatrixUpload) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("UBO Upload");
        ImGui::SameLine();
        ImGui::PlotLines("##MatrixUploadTimes", mMatrixUploadValues.data(), mMatrixUploadValues.size(), mMatrixUploadOffset,
            matrixUploadOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }

        ImGui::Text("UI Generation Time:     %10.4f ms", renderData.rdUIGenerateTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageUiGen = 0.0f;
        for (const auto value : mUiGenValues) {
            averageUiGen += value;
        }
        averageUiGen /= static_cast<float>(mNumUiGenValues);
        std::string uiGenOverlay = "now:     " + std::to_string(renderData.rdUIGenerateTime) +
            " ms\n30s avg: " + std::to_string(averageUiGen) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("UI Generation");
        ImGui::SameLine();
        ImGui::PlotLines("##UIGenTimes", mUiGenValues.data(), mUiGenValues.size(), mUiGenOffset,
            uiGenOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }

        ImGui::Text("UI Draw Time:           %10.4f ms", renderData.rdUIDrawTime);

        if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        float averageUiDraw = 0.0f;
        for (const auto value : mUiDrawValues) {
            averageUiDraw += value;
        }
        averageUiDraw /= static_cast<float>(mNumUiDrawValues);
        std::string uiDrawOverlay = "now:     " + std::to_string(renderData.rdUIDrawTime) +
            " ms\n30s avg: " + std::to_string(averageUiDraw) + " ms";
        ImGui::AlignTextToFramePadding();
        ImGui::Text("UI Draw");
        ImGui::SameLine();
        ImGui::PlotLines("##UIDrawTimes", mUiDrawValues.data(), mUiDrawValues.size(), mUiDrawOffset,
            uiDrawOverlay.c_str(), 0.0f, std::numeric_limits<float>::max(), ImVec2(0, 80));
        ImGui::EndTooltip();
        }
    }

    if (ImGui::CollapsingHeader("Models", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::BeginDisabled(!editMode);
        if (ImGui::Button("Import Model"))
        {
            IGFD::FileDialogConfig config;
            config.path = ".";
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
                modInstData.miSelectedInstance =
                        std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1);
            }

            ImGuiFileDialog::Instance()->Close();
        }
        ImGui::EndDisabled();

        if (!modInstData.miModelList.empty())
        {
            std::string selectedModelName = modInstData.miModelList[modInstData.miSelectedModel]->GetModelFileName();
            if (ImGui::BeginCombo("Model", selectedModelName.data()))
            {
                for (int i = 0; i < static_cast<int>(modInstData.miModelList.size()); ++i)
                {
                    const bool isSelected = modInstData.miSelectedModel == i;
                    if (ImGui::Selectable(selectedModelName.data(), isSelected))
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
                sceneEditor.DeleteModel(
                        modInstData.miModelList[modInstData.miSelectedModel]->GetModelFileNamePath());
                modInstData.miSelectedModel =
                        std::clamp(modInstData.miSelectedModel - 1,
                                   0,
                                   std::max(0, static_cast<int>(modInstData.miModelList.size()) - 1));
                modInstData.miSelectedInstance =
                        std::clamp(modInstData.miSelectedInstance,
                                   0,
                                   std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1));

                if (modInstData.miModelList.empty())
                {
                    ImGui::EndDisabled();
                    ImGui::End();
                    renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
                    return;
                }
            }
            ImGui::EndDisabled();
        }
    }

    if (ImGui::CollapsingHeader("Instances", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::Text("Instance Count: %d", static_cast<int>(modInstData.miModelInstances.size()));

        if (!modInstData.miModelInstances.empty())
        {
            ImGui::SliderInt("Selected Instance",
                             &modInstData.miSelectedInstance,
                             0,
                             static_cast<int>(modInstData.miModelInstances.size()) - 1,
                             "%d",
                             sliderFlags);

            std::shared_ptr<ModelInstance> instance = modInstData.miModelInstances[modInstData.miSelectedInstance];
            InstanceSettings settings = instance->GetInstanceSettings();
            // A static layer's display instance is read-only: colliders / zones / markers are an import-time
            // snapshot of the DCC layer (D22), so moving / cloning / deleting the display would desync them.
            const bool isStaticDisplay = modInstData.IsStaticLayerModel(instance->GetModel().get());

            ImGui::BeginDisabled(!editMode || isStaticDisplay);
            if (ImGui::Button("Clone Instance"))
            {
                sceneEditor.CloneInstance(instance);
                modInstData.miSelectedInstance = std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1);
            }
            ImGui::EndDisabled();

            ImGui::SameLine();
            const std::string modelName = instance->GetModel()->GetModelFileName();
            const size_t perModelCount = modInstData.miModelInstancesPerModel[modelName].size();
            ImGui::BeginDisabled(!editMode || isStaticDisplay || perModelCount < 2);
            if (ImGui::Button("Delete Instance"))
            {
                sceneEditor.DeleteInstance(instance);
                modInstData.miSelectedInstance =
                        std::clamp(modInstData.miSelectedInstance - 1,
                                   0,
                                   std::max(0, static_cast<int>(modInstData.miModelInstances.size()) - 1));

                if (modInstData.miModelInstances.empty())
                {
                    ImGui::EndDisabled();
                    ImGui::End();
                    renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
                    return;
                }
            }
            ImGui::EndDisabled();

            // Camera focus is a viewing aid, available in both modes.
            if (ImGui::Button("Center on Instance"))
            {
                sceneEditor.FocusCameraOn(instance);
            }

            // Identity / behaviour setup (§9.1 "Agent" area).
            ImGui::Text("Entity id: %llu", static_cast<unsigned long long>(instance->GetEntityId()));
            if (isStaticDisplay)
            {
                ImGui::SameLine();
                ImGui::TextDisabled("(static layer display, read-only)");
                ImGui::TextDisabled("Edit the layer in Maya and re-export it; colliders and markers follow the file.");
            }
            else
            {
                ImGui::PushID("AgentConfig"); // own ID scope: the Agent header below has a "Possess" button too
                drawAgentConfig(sceneEditor, instance);
                ImGui::PopID();
            }

            ImGui::BeginDisabled(!editMode || isStaticDisplay);

            ImGui::SliderFloat3(
                    "World Position", glm::value_ptr(settings.mWorldPosition), -25.0f, 25.0f, "%.2f", sliderFlags);
            trackSettingsEdit(sceneEditor, instance, settings, "Move Instance");
            ImGui::SliderFloat3(
                    "World Rotation", glm::value_ptr(settings.mWorldRotation), -180.0f, 180.0f, "%.1f", sliderFlags);
            trackSettingsEdit(sceneEditor, instance, settings, "Rotate Instance");
            ImGui::SliderFloat("Scale", &settings.mScale, 0.01f, 10.0f, "%.3f", sliderFlags);
            trackSettingsEdit(sceneEditor, instance, settings, "Scale Instance");

            instance->SetInstanceSettings(settings);

            if (ImGui::Button("Create Multiple Instances")) {
                std::shared_ptr<Model> currentModel = modInstData.miModelList[modInstData.miSelectedModel];
                sceneEditor.AddInstances(currentModel, mManyInstanceCreateNum);
                modInstData.miSelectedInstance = modInstData.miModelInstances.size() - 1;
            }
            ImGui::SameLine();
            ImGui::SliderInt("##MassInstanceCreation", &mManyInstanceCreateNum, 1, 100, "%d", ImGuiSliderFlags_AlwaysClamp);

            ImGui::EndDisabled();
        }
    }

    if (ImGui::CollapsingHeader("Level (static layers)"))
    {
        ImGui::Checkbox("Show colliders / zones / markers", &modInstData.miShowLevelStatics);
        if (modInstData.miStaticLayers.empty())
        {
            ImGui::TextDisabled("no static layer (import a level whose subLayers hold a DCC .static.usda)");
        }
        for (const StaticLayer& layer : modInstData.miStaticLayers)
        {
            const std::string file = std::filesystem::path(layer.path).filename().generic_string();
            if (ImGui::TreeNode(layer.path.c_str(), "%s", file.c_str()))
            {
                ImGui::Text("display model: %s", layer.model ? "yes" : "none (no visible mesh)");
                ImGui::Text("%zu collider(s), %zu zone(s), %zu marker(s)", layer.statics.colliders.size(), layer.statics.zones.size(), layer.statics.markers.size());
                for (const StaticCollider& c : layer.statics.colliders)
                {
                    ImGui::BulletText("%s %s  centre (%.2f, %.2f, %.2f)  size (%.2f, %.2f, %.2f)",
                                      c.tag == StaticColliderTag::Boundary ? "boundary" : "obstacle",
                                      c.name.c_str(),
                                      c.box.center.x, c.box.center.y, c.box.center.z,
                                      2.0f * c.box.halfExtents.x, 2.0f * c.box.halfExtents.y, 2.0f * c.box.halfExtents.z);
                }
                for (const StaticZone& z : layer.statics.zones)
                {
                    ImGui::BulletText("zone %s  centre (%.2f, %.2f, %.2f)", z.name.c_str(), z.box.center.x, z.box.center.y, z.box.center.z);
                }
                for (const StaticMarker& m : layer.statics.markers)
                {
                    ImGui::BulletText("%s %s  (%.2f, %.2f, %.2f)", m.kind == StaticMarkerKind::Spawn ? "spawn" : "waypoint", m.name.c_str(), m.position.x, m.position.y, m.position.z);
                }
                for (const std::string& w : layer.statics.warnings)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "%s", w.c_str());
                }
                ImGui::TreePop();
            }
        }
    }

    if (ImGui::CollapsingHeader("AnimGraph / GPU Eval", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::Checkbox("Show AnimGraph Editor", &mAnimGraphPanel.bVisible);

        int mode = static_cast<int>(modInstData.miEvalMode);
        const char* modeNames[] = {EvalModeName(EvalMode::Cpu), EvalModeName(EvalMode::PerCharacter),
                                   EvalModeName(EvalMode::PerNpc), EvalModeName(EvalMode::Tracks)};
        if (ImGui::Combo("Eval mode", &mode, modeNames, 4))
        {
            modInstData.miEvalMode = static_cast<EvalMode>(mode);
        }
        ImGui::SliderInt("Track phases (C)", &modInstData.miTrackPhases, 1, 16, "%d", sliderFlags);
        ImGui::Checkbox("Interpolate texture rows", &modInstData.miTrsInterpolate);
        if (modInstData.miEvalMode == EvalMode::Tracks)
        {
            ImGui::TextDisabled("tier C ignores per-instance graphs: pose = (clip, phase bucket) track");
        }

        const HybridEvalStats& hs = renderData.rdHybridStats;
        const ModelAndInstanceData::AnimStats& as = modInstData.miAnimStats;
        ImGui::Text("GPU: %u dispatch(es), %u thread group(s), %u work(s), %u term(s)", hs.dispatches, hs.threadGroups, hs.works, hs.terms);
        ImGui::Text("slots: %u transforms (%.1f KB) | upload %.1f KB/frame | TRS textures %.1f KB resident",
                    hs.slotTransforms, hs.slotBytes / 1024.0, hs.uploadBytes / 1024.0, hs.trsTextureBytes / 1024.0);
        ImGui::Text("CPU graphs: %.3f ms | ticked %d | tracked %d | failed %d | visits update %d / evaluate %d",
                    as.cpuMs, as.instancesTicked, as.instancesTracked, as.instancesFailed, as.updateVisits, as.evaluateVisits);
        if (hs.crowdInstances > 0)
        {
            ImGui::Text("crowd instances drawn: %u", hs.crowdInstances);
        }

        for (const auto& model : modInstData.miModelList)
        {
            const bool ready = model->IsTrsTexReady() && model->TrsTexGpu().IsReady();
            ImGui::TextColored(ready ? ImVec4(0.4f, 0.9f, 0.4f, 1.0f) : ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                               "%s: %s", model->GetModelFileName().c_str(), model->GetTrsTexStatus().c_str());
        }

        if (!modInstData.miModelInstances.empty())
        {
            std::shared_ptr<ModelInstance> instance = modInstData.miModelInstances[modInstData.miSelectedInstance];
            std::shared_ptr<AnimGraphAsset> asset = instance->GetGraphAsset();
            AnimGraphInstance* graph = instance->GetGraph();
            ImGui::Text("selected: graph '%s' | mode %s | evaluator %s",
                        asset ? asset->Name.c_str() : "(single clip)",
                        EvalModeName(instance->GetEffectiveEvalMode()),
                        graph != nullptr ? std::string(graph->EvaluatorName()).c_str() : "-");
            if (graph != nullptr)
            {
                ImGui::TextDisabled("%s | tick %.3f ms", graph->Plan().Summary.c_str(), graph->LastTickMs);
            }
            if (!instance->GetGraphError().empty())
            {
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "graph error: %s", instance->GetGraphError().c_str());
            }
        }

        ImGui::BeginDisabled(!editMode || modInstData.miModelList.empty());
        ImGui::SliderInt("Crowd cols", &mCrowdCols, 1, 100, "%d", sliderFlags);
        ImGui::SliderInt("Crowd rows", &mCrowdRows, 1, 100, "%d", sliderFlags);
        ImGui::SliderFloat("Crowd spacing", &mCrowdSpacing, 0.5f, 5.0f, "%.2f", sliderFlags);
        const int maxInstances = static_cast<int>(renderData.rdResourceBudget.maxWorldMatrices);
        if (ImGui::Button("Spawn crowd"))
        {
            std::shared_ptr<Model> model = modInstData.miModelList[modInstData.miSelectedModel];
            const int clipCount = static_cast<int>(model->GetAnimClips().size());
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
            sceneEditor.AddInstances(model, settings, "Spawn Crowd");
            modInstData.miSelectedInstance = static_cast<int>(modInstData.miModelInstances.size()) - 1;
        }
        ImGui::SameLine();
        ImGui::TextDisabled("budget: %d animated instances", maxInstances);
        ImGui::EndDisabled();
    }

    if (ImGui::CollapsingHeader("Agent (character + decisions)", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushID("CharacterPanel");
        drawCharacterPanel(modInstData);
        ImGui::PopID();
    }

    if (ImGui::CollapsingHeader("Collision (Jolt)", ImGuiTreeNodeFlags_DefaultOpen))
    {
        drawCollisionPanel(modInstData);
    }

    if (ImGui::CollapsingHeader("Animation", ImGuiTreeNodeFlags_DefaultOpen))
    {
        if (!modInstData.miModelInstances.empty())
        {
            std::shared_ptr<ModelInstance> instance = modInstData.miModelInstances[modInstData.miSelectedInstance];
            const auto& clips = instance->GetModel()->GetAnimClips();

            if (!clips.empty())
            {
                InstanceSettings settings = instance->GetInstanceSettings();
                if (settings.mAnimClipNr >= clips.size())
                {
                    settings.mAnimClipNr = 0;
                    settings.mAnimPlayTimePos = 0.0f;
                }
                
                std::string selectedClipNameStr = clips[settings.mAnimClipNr]->GetClipName();

                ImGui::BeginDisabled(!editMode);

                const unsigned int clipBefore = settings.mAnimClipNr;
                if (ImGui::BeginCombo("Clip", selectedClipNameStr.data()))
                {
                    for (int i = 0; i < static_cast<int>(clips.size()); ++i)
                    {
                        const bool isSelected = settings.mAnimClipNr == static_cast<unsigned int>(i);
                        if (ImGui::Selectable(clips[i]->GetClipName().c_str(), isSelected))
                        {
                            settings.mAnimClipNr = i;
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
                    // Discrete combo selection: record immediately (before = previous clip index).
                    InstanceSettings before = settings;
                    before.mAnimClipNr = clipBefore;
                    sceneEditor.RecordInstanceEdit(instance, before, settings, "Change Clip");
                }

                ImGui::SliderFloat("Speed", &settings.mAnimSpeedFactor, 0.0f, 2.0f, "%.2f", sliderFlags);
                trackSettingsEdit(sceneEditor, instance, settings, "Change Speed");
                instance->SetInstanceSettings(settings);

                // Graph assignment: implicit single clip, or one of the presets (opened in the editor too).
                {
                    std::shared_ptr<AnimGraphAsset> current = instance->GetGraphAsset();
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
                    if (ImGui::BeginCombo("Graph", label.c_str()))
                    {
                        if (ImGui::Selectable("(single clip)", !current))
                        {
                            assign(nullptr);
                        }
                        // Only the graphs of this model's skeleton family (animgraph/<family>/): a graph
                        // refers to clips and mask bones by name, so other families' graphs would not bake.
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
                    if (current && ImGui::Button("Open in AnimGraph Editor"))
                    {
                        mAnimGraphPanel.bVisible = true;
                        if (!current->Path.empty())
                        {
                            std::shared_ptr<AnimGraphAsset> opened = mAnimGraphPanel.LoadGraphFile(current->Path);
                            if (opened)
                            {
                                mGraphAssetCache[current->Path] = opened;
                                assign(opened);
                            }
                        }
                    }
                }

                ImGui::EndDisabled();
            }
            else
            {
                ImGui::TextUnformatted("Selected instance has no animation clips.");
            }
        }
    }

    ImGui::End();

    renderData.rdUIGenerateTime = mUIGenerateTimer.Stop();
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
    ImGui::Checkbox("Show AABB", &settings.showAABB);
    ImGui::SameLine();
    ImGui::Checkbox("Show shapes", &settings.showShapes);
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
    ImGui::Text("bodies %u | manifolds %u | pushes %u | %s (%d threads)",
                t.bodies,
                t.manifolds,
                t.pushes,
                t.usedThreadPool ? "thread pool" : "single-threaded",
                collision->World().ThreadPoolSize());
    ImGui::Text("pose %.0f us | write %.0f us | update %.0f us | resolve %.0f us | lines %.0f us",
                t.poseUs,
                t.writeUs,
                t.updateUs,
                t.resolveUs,
                t.drawUs);
    ImGui::Text("debug lines: %zu%s", modInstData.miDebugLines.LineCount(), collision->LinesDropped() ? " (budget exceeded, some dropped)" : "");
    for (const auto& [model, status] : collision->ModelStatus())
    {
        ImGui::TextDisabled("%s: %s", model ? model->GetModelFileName().c_str() : "?", status.c_str());
    }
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

// Agent config of one instance; every change is one undoable command (a slider drag coalesces).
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
    // tree picker: behavior/*.behaviortree.usda
    if (ImGui::BeginCombo("tree", config->tree.empty() ? "(none: idle)" : config->tree.c_str()))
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
            instance->SetAgentConfig(edited); // live while dragging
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
    if (mCharacterSystem != nullptr)
    {
        if (Agent* agent = mCharacterSystem->FindByInstance(instance.get()))
        {
            const bool isPlayer = mCharacterSystem->Possessed() == agent->entity;
            if (ImGui::Button(isPlayer ? "Release (stop possessing)" : "Possess"))
            {
                mCharacterSystem->Possess(isPlayer ? kInvalidEntityId : agent->entity);
            }
            ImGui::SameLine();
            if (ImGui::Button("Open tree"))
            {
                if (!config->tree.empty())
                    mBehaviorTreePanel.LoadTree(config->tree);
                mBehaviorTreePanel.bVisible = true;
            }
        }
        else
        {
            ImGui::TextDisabled("(no agent yet: the model needs a character profile)");
        }
    }
}

void UserInterface::drawCharacterPanel(ModelAndInstanceData& modInstData)
{
    CharacterSystem* characters = mCharacterSystem;
    if (characters == nullptr || !characters->IsInitialized())
    {
        ImGui::TextDisabled("agents unavailable (state machine definition missing)");
        return;
    }
    ImGui::Checkbox("Show Behavior Tree Editor", &mBehaviorTreePanel.bVisible);
    if (!mModeStatus.empty())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", mModeStatus.c_str());
    }
    // checkpoint (§8.4): executed at the end of the frame by the application
    ImGui::SetNextItemWidth(320.0f);
    ImGui::InputText("##slot", mCheckpointSlot, sizeof(mCheckpointSlot));
    ImGui::SameLine();
    if (ImGui::Button("Save checkpoint") && mSaveCheckpoint)
    {
        mSaveCheckpoint(mCheckpointSlot);
    }
    ImGui::SameLine();
    if (ImGui::Button("Load") && mLoadCheckpoint)
    {
        mLoadCheckpoint(mCheckpointSlot);
    }
    if (!characters->EventLog().empty())
    {
        ImGui::TextDisabled("last: %s", characters->EventLog().back().c_str());
    }
    ImGui::TextDisabled("definition: %s", characters->Shared()->source.c_str());
    {
        const CharacterSystem::Stats& st = characters->LastStats();
        ImGui::TextDisabled("%d agent(s), world time %.2f s, ticked %d (woken %d), rays %d | perception %.0f us, decisions %.0f us, "
                            "execution %.0f us",
                            st.agents, characters->WorldTime(), st.ticked, st.woken, st.rays, st.perceptionUs, st.decisionUs,
                            st.executionUs);
    }

    const bool hasInstances = !modInstData.miModelInstances.empty();
    std::shared_ptr<ModelInstance> selected = hasInstances ? modInstData.miModelInstances[modInstData.miSelectedInstance] : nullptr;
    Agent* agent = selected ? characters->FindByInstance(selected.get()) : nullptr;

    if (agent == nullptr)
    {
        ImGui::BeginDisabled(!hasInstances || modInstData.IsStaticLayerModel(selected ? selected->GetModel().get() : nullptr));
        if (ImGui::Button("Make selected instance an agent (idle)"))
        {
            std::string error;
            if (characters->AddAgent(selected, nullptr, error) == nullptr)
                mCharacterStatus = error;
            else
                mCharacterStatus.clear();
        }
        ImGui::EndDisabled();
        if (!mCharacterStatus.empty())
        {
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", mCharacterStatus.c_str());
        }
        ImGui::TextDisabled("the selected instance is not an agent (give it an agent config, or use the button)");
        return;
    }

    CharacterController* controller = agent->controller.get();
    const bool possessed = characters->Possessed() == agent->entity;
    ImGui::Text("agent %llu: brain %s%s", static_cast<unsigned long long>(agent->entity), agent->brain->Describe().c_str(),
                agent->parkedBrain ? fmt::format(" (own brain parked: {})", agent->parkedBrain->Describe()).c_str() : "");
    if (!possessed)
    {
        if (ImGui::Button("Possess"))
        {
            characters->Possess(agent->entity);
        }
    }
    else if (ImGui::Button("Release"))
    {
        characters->Possess(kInvalidEntityId);
    }
    ImGui::SameLine();
    if (!agent->fromConfig && ImGui::Button("Remove agent"))
    {
        characters->RemoveAgent(agent->entity);
        return;
    }
    const AgentSchedule& s = agent->schedule;
    ImGui::TextDisabled("schedule: %s, ticks %llu (woken %llu), next timer %s", s.intervalSec > 0.0f ? fmt::format("{:.1f} Hz", 1.0f / s.intervalSec).c_str() : "every frame",
                        static_cast<unsigned long long>(s.ticks), static_cast<unsigned long long>(s.wakeTicks),
                        std::isinf(s.nextWakeTime) ? "none" : fmt::format("{:.2f} s", s.nextWakeTime).c_str());
    ImGui::Text("active: %s", controller->ActiveStatesText().c_str());
    if (possessed)
    {
        ImGui::TextDisabled("keys (non-Free camera): W/S A/D move, Q/E turn, Shift jog, Alt sprint, Ctrl crouch, V aim (Up/Down pitch),");
        ImGui::TextDisabled("Space jump, F punch, H hit, G weapon, K die, U interact");
    }
    {
        const ExecutionFeedback& fb = agent->feedback;
        ImGui::TextDisabled("feedback: %s%s target %.2f m, facing error %.0f deg%s%s", fb.armed ? "armed, " : "", fb.dead ? "dead, " : "",
                            fb.distanceToTarget, fb.facingErrorDeg, fb.arrived ? ", arrived" : "", fb.blocked ? ", BLOCKED" : "");
        std::string requests;
        for (auto it = fb.requests.rbegin(); it != fb.requests.rend() && std::distance(fb.requests.rbegin(), it) < 6; ++it)
        {
            requests += fmt::format("#{} {}  ", it->first, RequestStatusName(it->second));
        }
        ImGui::TextDisabled("requests: %s", requests.empty() ? "-" : requests.c_str());
    }
    {
        const MotionState& m = controller->Motion();
        ImGui::TextDisabled("motion: %s speed %.2f m/s yaw %.0f pos (%.2f, %.2f, %.2f)%s", m.airborne ? "airborne" : "grounded", m.speed,
                            m.yawDeg, m.position.x, m.position.y, m.position.z, m.movementLocked ? " [locked]" : "");
        if (controller->Profile() != nullptr)
        {
            ImGui::TextDisabled("profile: %s", controller->Profile()->path.c_str());
        }
    }
    ImGui::TextDisabled("(movement is not recorded in the undo history; transitions and notifies go to the console)");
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
