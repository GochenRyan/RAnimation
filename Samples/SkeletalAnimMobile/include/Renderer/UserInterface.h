/* Dear ImGui Dual-Mode UI (Win64 Full Workbench + iOS Touch Drawer) */
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <imgui.h>

#include <Editor/SceneEditor.h>
#include <Model/InstanceSettings.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Model/RenderData.h>
#include <Platform/GameplayInput.h>
#include <Platform/InputState.h>
#include <Platform/PlatformConfig.h>
#include <Platform/Window.h>
#include <Tools/Timer.h>
#include <UI/TouchControlsOverlay.h>

struct ImGuiIO;

namespace RAnimation
{
    class CharacterSystem;
    class CollisionSystem;
    class BehaviorSystem;
    class IKSystem;
    class IKInteractionSystem;
    class GhostReplaySystem;

    struct GhostReplayHooks
    {
        std::function<bool(const std::string& name, std::string& outStatus)> startRecording;
        std::function<void(std::string& outStatus)> stopRecording;
        std::function<bool(std::string& outStatus)> startReplay;
        std::function<void(bool enterFrozen, std::string& outStatus)> stopReplay;
        std::function<void(const std::string& pngPath)> capturePng;
        std::function<bool(const std::string& mp4Path, std::string& outStatus)> exportVideo;
        std::function<bool()> isExportingVideo;
        std::function<bool(std::string& outStatus)> uploadLatestReplayToPc;
    };

    struct MobileUiHooks
    {
        std::function<bool(const std::string& levelLogicalPath, std::string& outStatus)> loadLevel;
        std::function<bool(std::string& outStatus)> syncAndReloadRemote;
        std::function<void(float scale)> setResolutionScale;
        std::function<void(int targetFps)> setTargetFps;
        std::function<void(int count)> spawnCrowd;
        std::function<std::string()> getCurrentLevelName;
    };

    enum class UiPresentationMode : uint8_t
    {
        Desktop = 0, // Full multi-panel desktop workbench ported from SkeletalAnimIK (Win64/Desktop default)
        Mobile = 1,  // Touch virtual joystick + collapsible right drawer (iOS only, or Desktop preview)
    };

    class UserInterface
    {
    public:
        bool Init(RRenderData& renderData);
        void HideMouse(bool hide);

        UiPresentationMode GetPresentationMode() const { return mPresentationMode; }
        void SetPresentationMode(UiPresentationMode mode);

        void SetCharacterSystem(CharacterSystem* characters) { mCharacterSystem = characters; }
        void SetBehaviorSystem(BehaviorSystem* behavior) { mBehaviorSystem = behavior; }
        void SetCollisionSystem(CollisionSystem* collision) { mCollisionSystem = collision; }
        void SetIKSystem(IKSystem* ikSystem) { mIKSystem = ikSystem; }
        void SetIKInteractionSystem(IKInteractionSystem* interactionSystem) { mIKInteractionSystem = interactionSystem; }
        void SetGhostReplaySystem(GhostReplaySystem* ghostReplay, GhostReplayHooks hooks)
        {
            mGhostReplay = ghostReplay;
            mGhostReplayHooks = std::move(hooks);
        }
        void SetMobileHooks(MobileUiHooks hooks) { mMobileHooks = std::move(hooks); }
        void SetCheckpointHooks(std::function<void(const std::string&)> save, std::function<void(const std::string&)> load)
        {
            mSaveCheckpoint = std::move(save);
            mLoadCheckpoint = std::move(load);
        }

        // Kept as a no-op stub for CLI compatibility (--show-bt-editor).
        void ShowBehaviorTreeEditor(bool) {}

        // Optional test hook for injected ImGui input.
        std::function<void(ImGuiIO&)> inputInjector;

        void SetWindowMetrics(const IWindow* window);
        void CreateFrame(RRenderData& renderData, SceneEditor& sceneEditor, const InputState& rawInput, float deltaTime);
        void Render(RRenderData& renderData);
        void Cleanup(RRenderData& renderData);

        const GameplayInputSnapshot& LastGameplayInput() const { return mLastInput; }
        bool IsDrawerOpen() const { return mDrawerOpen; }
        void SetDrawerOpen(bool open) { mDrawerOpen = open; }
        void SetActiveTab(int tab) { mActiveTab = (tab >= 0 && tab < 4) ? tab : mActiveTab; }

    private:
        // Mobile Touch HUD + Collapsible Right Drawer (available on iOS & Desktop Mobile Preview)
        void drawTopHudBar(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawDrawer(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawSceneTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawIKDebugTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawPerfTierTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawGhostReplayTab(RRenderData& renderData, SceneEditor& sceneEditor);

        std::shared_ptr<ModelInstance> resolveActiveCharacter(const ModelAndInstanceData& scene) const;
        void cycleCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData);
        void resetActiveCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData);
        std::string findNearbyStationHint(const ModelAndInstanceData& scene) const;

#if RANIM_ENABLE_DESKTOP_UI
        // Full Win64 Desktop Workbench ported from SkeletalAnimIK (USD-free, NodeEditor-free, FileDialog-free)
        void drawDesktopUi(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawMenuBarAndHotkeys(RRenderData& renderData, SceneEditor& sceneEditor);
        void handleCameraAndFollowHotkeys(RRenderData& renderData, SceneEditor& sceneEditor);
        bool followTarget(RRenderData& renderData, ModelAndInstanceData& modInstData, int targetIndex, CameraType camType);
        void toggleFollowSelected(RRenderData& renderData, ModelAndInstanceData& modInstData);
        void exitFollow(RRenderData& renderData, ModelAndInstanceData& modInstData);
        void requestModeToggle(SceneEditor& sceneEditor);
        void drawControlWindow(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawCharacterInspector(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawGlobalAgentPanel();
        void drawAgentConfig(SceneEditor& sceneEditor, const std::shared_ptr<ModelInstance>& instance);
        void drawCollisionPanel(ModelAndInstanceData& modInstData);
        void drawIKPanel(ModelAndInstanceData& modInstData);
        void drawSkeletonVisualizerWindow(ModelAndInstanceData& modInstData);
        void drawGhostReplayWindow(ModelAndInstanceData& modInstData);
        void trackSettingsEdit(SceneEditor& sceneEditor,
                               const std::shared_ptr<ModelInstance>& instance,
                               const InstanceSettings& edited,
                               const char* editName);
#endif

        CharacterSystem* mCharacterSystem = nullptr;
        BehaviorSystem* mBehaviorSystem = nullptr;
        CollisionSystem* mCollisionSystem = nullptr;
        IKSystem* mIKSystem = nullptr;
        IKInteractionSystem* mIKInteractionSystem = nullptr;
        GhostReplaySystem* mGhostReplay = nullptr;
        GhostReplayHooks mGhostReplayHooks{};
        MobileUiHooks mMobileHooks{};
        std::function<void(const std::string&)> mSaveCheckpoint;
        std::function<void(const std::string&)> mLoadCheckpoint;

        TouchControlsOverlay mTouchOverlay{};
        GameplayInputSnapshot mLastInput{};

        float mWinWidth = 1280.0f;
        float mWinHeight = 720.0f;
        float mFbWidth = 1280.0f;
        float mFbHeight = 720.0f;
        float mDisplayScale = 1.0f;
        float mUiScale = 1.0f;
        float mAppliedStyleScale = -1.0f;
        UiPresentationMode mAppliedStyleMode = UiPresentationMode::Mobile;
        ImGuiStyle mDesktopBaseStyle{};
        ImGuiStyle mMobileBaseStyle{};
        SafeAreaRect mSafeArea{0, 0, 1280, 720};
        SafeAreaRect mSafeAreaPx{0, 0, 1280, 720};

        bool mDrawerOpen = false;
        bool mTouchHudEnabled = true;
        int mActiveTab = 0; // 0:Scene, 1:IK&Debug, 2:Perf&Tier, 3:Ghost&Replay
        int mMobileSelectedLimitIdx = 0;
        int mMobileManualTargetIdx = 0;

        float mFramesPerSecond = 60.0f;
        float mResolutionScale = 1.0f;
        int mTargetFps = 60;

        char mRemoteUrlBuf[256] = "";
        bool mRemoteEnabled = false;
        std::string mSceneStatus;
        std::string mIKStatus;
        std::string mGhostStatus;
        char mReplayNameBuf[128] = "mobile_replay";

#if RANIM_ENABLE_DESKTOP_UI
        UiPresentationMode mPresentationMode = UiPresentationMode::Desktop;
        InstanceSettings mPendingSettingsBefore{};
        std::shared_ptr<ModelInstance> mPendingSettingsInstance = nullptr;
        float mAveragingAlpha = 0.96f;
        std::vector<float> mFPSValues{};
        int mNumFPSValues = 90;
        std::vector<float> mFrameTimeValues{};
        int mNumFrameTimeValues = 90;
        std::vector<float> mModelUploadValues{};
        int mNumModelUploadValues = 90;
        std::vector<float> mMatrixGenerationValues{};
        int mNumMatrixGenerationValues = 90;
        std::vector<float> mMatrixUploadValues{};
        int mNumMatrixUploadValues = 90;
        std::vector<float> mUiGenValues{};
        int mNumUiGenValues = 90;
        std::vector<float> mUiDrawValues{};
        int mNumUiDrawValues = 90;
        float mNewFps = 0.0f;
        double mUpdateTime = 0.0;
        int mFpsOffset = 0;
        int mFrameTimeOffset = 0;
        int mModelUploadOffset = 0;
        int mMatrixGenOffset = 0;
        int mMatrixUploadOffset = 0;
        int mUiGenOffset = 0;
        int mUiDrawOffset = 0;
        int mManyInstanceCreateNum = 1;
        std::map<std::string, std::shared_ptr<AnimGraphAsset>> mGraphAssetCache;
        char mCheckpointSlot[256] = "saves/quick";
        std::string mModeStatus;
        std::optional<AgentConfig> mPendingAgentBefore;
        std::shared_ptr<ModelInstance> mPendingAgentInstance;
        std::string mCharacterStatus;
        char mReplayFileBuf[256] = "Replays/my_replay.replay.json";
        char mBaselineFileBuf[256] = "Replays/my_replay.poses.bin";
        char mCapturePngBuf[256] = "Replays/ghost_capture.png";
        char mExportMp4Buf[256] = "Replays/ghost_replay.mp4";
        char mReportJsonBuf[256] = "Replays/ghost_report.json";
        int mCrowdCols = 20;
        int mCrowdRows = 20;
        float mCrowdSpacing = 1.5f;
        float mCrowdAgentRatio = 0.0f;
        bool mShowControlWindow = true;
        bool mShowInspectorWindow = true;
        bool mShowSkeletonWindow = false;
        bool mShowGhostReplayWindow = false;
        bool mSkeletonShowFingers = false;
        float mSkeletonZoom = 1.0f;
        glm::vec2 mSkeletonPan = glm::vec2(0.0f);
        char mSkeletonSearch[64] = {};
        int mNextHoveredBone = -1;
        const Model* mLastSkeletonModel = nullptr;
        int mInspectorFilter = 0;
        bool mLeftPressedOnViewport = false;
        glm::vec2 mLeftPressPos = glm::vec2(0.0f);
        Timer mUIGenerateTimer{};
        Timer mUIDrawTimer{};
#else
        UiPresentationMode mPresentationMode = UiPresentationMode::Mobile;
#endif
    };
} // namespace RAnimation
