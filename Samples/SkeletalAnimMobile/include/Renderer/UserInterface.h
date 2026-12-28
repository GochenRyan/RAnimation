/* Dear ImGui Mobile Drawer UI */
#pragma once

#include <functional>
#include <string>
#include <vector>

#include <Editor/SceneEditor.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/RenderData.h>
#include <Platform/GameplayInput.h>
#include <Platform/InputState.h>
#include <Platform/Window.h>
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

    class UserInterface
    {
    public:
        bool Init(RRenderData& renderData);
        void HideMouse(bool hide);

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

    private:
        void drawTopHudBar(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawDrawer(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawSceneTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawIKDebugTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawPerfTierTab(RRenderData& renderData, SceneEditor& sceneEditor);
        void drawGhostReplayTab(RRenderData& renderData, SceneEditor& sceneEditor);

        void cycleCamera(RRenderData& renderData, const ModelAndInstanceData& modInstData);
        std::string findNearbyStationHint(const ModelAndInstanceData& scene) const;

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
        float mDisplayScale = 1.0f;
        SafeAreaRect mSafeArea{0, 0, 1280, 720};

        bool mDrawerOpen = false;
        bool mTouchHudEnabled = true;
        int mActiveTab = 0; // 0:Scene, 1:IK&Debug, 2:Perf&Tier, 3:Ghost&Replay

        float mFramesPerSecond = 60.0f;
        float mResolutionScale = 1.0f;
        int mTargetFps = 60;

        char mRemoteUrlBuf[256] = "";
        bool mRemoteEnabled = false;
        std::string mSceneStatus;
        std::string mGhostStatus;
        char mReplayNameBuf[96] = "mobile_replay";
    };
} // namespace RAnimation
