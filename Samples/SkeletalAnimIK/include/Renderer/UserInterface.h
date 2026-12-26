/* Dear ImGui */
#pragma once

#include <map>
#include <memory>
#include <string>

#include <Model/RenderData.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/InstanceSettings.h>
#include <Model/ModelInstance.h>
#include <Editor/SceneEditor.h>
#include <Editor/AnimGraph/AnimGraphPanel.h>
#include <Editor/BehaviorTree/BehaviorTreePanel.h>
#include <functional>
#include <optional>
#include <Tools/Timer.h>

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
    };

    class UserInterface
    {
    public:
        bool Init(RRenderData& renderData);
        void HideMouse(bool hide);
        // Optional: the "Agent" header shows / drives the selected instance's agent (possession, events).
        void SetCharacterSystem(CharacterSystem* characters)
        {
            mCharacterSystem = characters;
        }
        // Optional: behaviour trees (editor window, agent tree picker). Call after SetCharacterSystem.
        void SetBehaviorSystem(BehaviorSystem* behavior)
        {
            mBehaviorSystem = behavior;
            mBehaviorTreePanel.Initialize(behavior, mCharacterSystem);
        }
        void ShowBehaviorTreeEditor(bool visible) { mBehaviorTreePanel.bVisible = visible; }
        // Test hook: called every frame between the platform backend's NewFrame and ImGui::NewFrame, so injected
        // events are the last ones in the queue for that frame (--editor-smoke).
        std::function<void(ImGuiIO&)> inputInjector;
        BehaviorTreePanel& BehaviorTrees() { return mBehaviorTreePanel; }
        // Checkpoint buttons (§8.4): the application executes them at the end of the frame.
        void SetCheckpointHooks(std::function<void(const std::string&)> save, std::function<void(const std::string&)> load)
        {
            mSaveCheckpoint = std::move(save);
            mLoadCheckpoint = std::move(load);
        }
        // Optional: the "Collision (Jolt)" header drives this system (toggles, threading, telemetry).
        void SetCollisionSystem(CollisionSystem* collision)
        {
            mCollisionSystem = collision;
        }
        // Optional: the "IK System" header drives live IK parameters, solver hot-swap, chains & .ik.json I/O.
        void SetIKSystem(IKSystem* ikSystem)
        {
            mIKSystem = ikSystem;
        }
        void SetIKInteractionSystem(IKInteractionSystem* interactionSystem)
        {
            mIKInteractionSystem = interactionSystem;
        }
        void SetGhostReplaySystem(GhostReplaySystem* ghostReplay, GhostReplayHooks hooks)
        {
            mGhostReplay = ghostReplay;
            mGhostReplayHooks = std::move(hooks);
        }

        void CreateFrame(RRenderData& renderData, SceneEditor& sceneEditor);
        void Render(RRenderData& renderData);

        void Cleanup(RRenderData& renderData);

    private:
        // Builds the top menu bar (File / Edit / Window) and processes editor + camera/follow hotkeys.
        void drawMenuBarAndHotkeys(RRenderData& renderData, SceneEditor& sceneEditor);
        void handleCameraAndFollowHotkeys(RRenderData& renderData, SceneEditor& sceneEditor);
        bool followTarget(RRenderData& renderData,
                          ModelAndInstanceData& modInstData,
                          int targetIndex,
                          CameraType camType);
        void toggleFollowSelected(RRenderData& renderData, ModelAndInstanceData& modInstData);
        void exitFollow(RRenderData& renderData, ModelAndInstanceData& modInstData);
        void resetActiveCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData);

        // Independent dockable inspector for the selected character (tier/collision status + overrides,
        // transform, animation, agent state, and Follow/Possess actions; zero logs).
        void drawCharacterInspector(RRenderData& renderData, SceneEditor& sceneEditor);

        // Global agent summary & checkpoint save/load (inside Control, collapsed by default; zero logs).
        void drawGlobalAgentPanel();
        // Selected character's undoable AgentConfig editor (used inside Character Inspector).
        void drawAgentConfig(SceneEditor& sceneEditor, const std::shared_ptr<ModelInstance>& instance);
        // Edit -> View is refused while the behaviour tree editor has unsaved / invalid changes (D17).
        void requestModeToggle(SceneEditor& sceneEditor);

        // "Collision (Jolt)" header: mode, toggles, thread mode + threshold, split per-frame timings.
        void drawCollisionPanel(ModelAndInstanceData& modInstData);
        // "IK System" header: solver hot-swap, live parameters, manual targets, telemetry, chain & limit editors.
        void drawIKPanel(ModelAndInstanceData& modInstData);
        // Standalone "Skeleton Visualizer (T-Pose)" window: 2D T-Pose diagram, hover->3D highlight, 2D Swing/Twist gauges.
        void drawSkeletonVisualizerWindow(ModelAndInstanceData& modInstData);
        // Standalone "Ghost & Replay Analyzer" window: onion-skinning, instant replay, record/replay, A/B overlay, PNG/MP4 export.
        void drawGhostReplayWindow(ModelAndInstanceData& modInstData);

        // Helper invoked right after a slider widget: coalesces a drag into one settings-edit command.
        // `edited` is the live working copy (the value being applied this frame), used as the "after".
        void trackSettingsEdit(SceneEditor& sceneEditor,
                               const std::shared_ptr<ModelInstance>& instance,
                               const InstanceSettings& edited,
                               const char* editName);

    private:
        // Pending instance-settings edit: snapshot captured when a slider/combo became active, used to
        // form the command's "before" state once editing finishes. Only one widget edits at a time.
        InstanceSettings mPendingSettingsBefore{};
        std::shared_ptr<ModelInstance> mPendingSettingsInstance = nullptr;

        float mFramesPerSecond = 0.0f;
        /* averaging speed */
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

        // AnimGraph editor window + the graph assets picked from the Animation header (keyed by path).
        AnimGraphPanel mAnimGraphPanel{};
        std::map<std::string, std::shared_ptr<AnimGraphAsset>> mGraphAssetCache;

        CharacterSystem* mCharacterSystem = nullptr;
        BehaviorSystem* mBehaviorSystem = nullptr;
        BehaviorTreePanel mBehaviorTreePanel{};
        std::function<void(const std::string&)> mSaveCheckpoint;
        std::function<void(const std::string&)> mLoadCheckpoint;
        char mCheckpointSlot[256] = ASSETS_SRC_DIR "/SkeletalAnimIK/saves/quick";
        std::string mModeStatus;
        std::optional<AgentConfig> mPendingAgentBefore;
        std::shared_ptr<ModelInstance> mPendingAgentInstance;
        CollisionSystem* mCollisionSystem = nullptr;
        IKSystem* mIKSystem = nullptr;
        IKInteractionSystem* mIKInteractionSystem = nullptr;
        GhostReplaySystem* mGhostReplay = nullptr;
        GhostReplayHooks mGhostReplayHooks{};
        std::string mIKStatus;
        std::string mCharacterStatus;
        std::string mGhostStatus;
        char mReplayNameBuf[128] = "my_replay";
        char mReplayFileBuf[256] = "Replays/my_replay.replay.json";
        char mBaselineFileBuf[256] = "Replays/my_replay.poses.bin";
        char mCapturePngBuf[256] = "Replays/ghost_capture.png";
        char mExportMp4Buf[256] = "Replays/ghost_replay.mp4";
        char mReportJsonBuf[256] = "Replays/ghost_report.json";

        // Crowd spawn: N x M grid of the selected model with random clip / phase / yaw + optional Agent ratio.
        int mCrowdCols = 20;
        int mCrowdRows = 20;
        float mCrowdSpacing = 1.5f;
        float mCrowdAgentRatio = 0.0f; // 0..1 fraction of spawned crowd marked as Agents (stays >= B-tier)

        // Window visibility flags (toggled from the top Window menu).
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
        int mInspectorFilter = 0; // 0=All, 1=A, 2=B, 3=C, 4=Agent, 5=Pinned

        // Left-button press tracking so picking triggers on release with < 4 px drag.
        bool mLeftPressedOnViewport = false;
        glm::vec2 mLeftPressPos = glm::vec2(0.0f);

        // UI timing (moved out of the Renderer); written into RRenderData for the stats panel.
        Timer mUIGenerateTimer{};
        Timer mUIDrawTimer{};
    };
} // namespace RAnimation