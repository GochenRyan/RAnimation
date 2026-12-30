#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Platform/MobileDevBridge.h>
#include <Platform/SDL/SDLPlatform.h>
#include <Renderer/Renderer.h>
#include <Renderer/UserInterface.h>
#include <Editor/SceneEditor.h>
#include <AnimGraph/AnimationSystem.h>
#include <AnimGraph/TierScheduler.h>
#include <Agent/CharacterSystem.h>
#include <Behavior/BehaviorSystem.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKInteractionSystem.h>
#include <IK/IKSystem.h>
#include <Tools/GhostReplaySystem.h>

namespace RAnimation
{
    // Command-line smoke test (see Program.cpp). Empty / negative values mean "not set".
    struct SmokeTestOptions
    {
        std::string scenePath;
        std::string evalMode;  // cpu | a | b | c
        std::string graphPath;
        int crowd = 0;
        int frames = -1;
        bool verify = false; // compare GPU skinning matrices with the CPU pose at the final frame
        float fixedDeltaTime = 0.0f;       // > 0: fixed frame delta (deterministic runs)
        bool controller = false;           // attach the character state machine to the first instance + scripted input
        std::string saveStateMachinePath;  // write the built-in character definition here and continue
        bool noCollision = false;          // skip CollisionSystem::Init (bodies are never created)
        bool collisionDebugDraw = false;   // start with "Show AABB" + "Show shapes" on (exercises the line path)
        std::string collisionThreads;      // auto | single | pool (Jolt job system for PhysicsSystem::Update)
        int collisionThreshold = -1;       // auto mode: bodies >= threshold -> thread pool (-1 = default)
        bool collisionBench = false;       // run the collision benchmark instead of the main loop (needs --scene)
        std::string collisionBenchSizes;   // comma-separated instance counts (default 1,2,4,...,256)
        int collisionBenchFrames = 300;
        std::string levelRoundTripPath;    // export the imported scene here, re-import and compare (needs --scene)
        bool behavior = false;             // behaviour smoke test (needs --scene behavior_test.level.usda)
        bool showBehaviorEditor = false;   // open the behaviour tree editor window at start
        bool editorSmoke = false;          // drive the behaviour tree editor with injected input (needs behavior_test)
        uint64_t selectEntity = 0;         // select this entity's instance at start (cameras / editor follow it)
        bool viewMode = false;             // start in View mode (agents run; the editor starts in Edit)
        bool mobileUi = false;             // --mobile-ui: launch Desktop build directly in Mobile Touch HUD preview mode
        int behaviorBench = 0;             // > 0: spawn this many extra tree agents and time the agent stage

        // Ghost & Replay Analyzer CLI (Agent automation & deterministic A/B regression):
        std::string replayPath;            // --replay <file.replay.json>
        std::string replayAbPath;          // --replay-ab <baseline.poses.bin>
        std::string replayGhostStyle;      // --replay-ghost-style rim|wireframe|both
        int replayGhostCount = -1;         // --replay-ghost-count <N>
        std::string replayCaptureDir;      // --replay-capture-dir <dir> (PNG ghost captures)
        std::string replayVideoPath;       // --replay-video <out.mp4> (ffmpeg H.264 video)
        std::string replayReportPath;      // --replay-report <out.json> (metrics + assertions)
        std::string replaySavePosesPath;   // --replay-save-poses <out.poses.bin> (save new baseline)
    };

    class Application final
    {
    public:
        bool init(unsigned int width, unsigned int height, std::string title);
        // Applies the smoke-test options after init (scene import, tier, graph, crowd). Returns false on error.
        bool ApplySmokeTestOptions(const SmokeTestOptions& options);
        // Executes one frame (shared by desktop MainLoop and iOS SDL_AppIterate). Returns false to exit.
        bool StepFrame(bool pollEvents = true);
        void HandleCallbackEvent(const SDL_Event& e);
        void BeginCallbackFrame();
        void MainLoop();
        void Cleanup();
        // Mobile UI helpers
        bool LoadLevelByLogicalPath(const std::string& levelLogicalPath, std::string& outStatus);
        bool SyncRemoteAndReload(std::string& outStatus);
        bool UploadLatestReplayToPc(std::string& outStatus);
        void SpawnCrowdNpcs(int count);
    private:
        void printFrameStats(const char* tag) const;
        void runVerification();
        // Keyboard -> the possessed agent's PlayerInputBuffer (ImGui IO, like the cameras).
        void updateCharacterInput(float deltaTime);
        // ApplicationBehavior.cpp: behaviour system setup, the agent stage of a frame, frame-end requests.
        void initBehavior();
        void updateAgents(float deltaTime);
        void updateBehaviorFrameEnd();
        // --controller: the scripted agent (ScriptBrain) is checked by frame number; the transition log at the end.
        void checkControllerFrame(int frame);
        void verifyControllerLog();
        Agent* scriptAgent();
        // Two-phase collision stages (decision 1A):
        //   Phase 1 (before AnimationSystem): root sync + root pushback so world positions are final before IK.
        //   Phase 2 (after  AnimationSystem): A-tier per-bone compound updates (zero re-eval) + debug lines.
        void updateRootCollision(float deltaTime);
        void updatePerBoneCollision();
        // --collision-bench: spawn N instances (spread / packed), time the collision stage single vs pool.
        void runCollisionBench();
        // --level-roundtrip: export -> re-import -> compare entity ids / agents / static layers; clone check.
        bool runLevelRoundTrip(const std::string& outPath);

        int mFrameLimit = -1;
        int mFramesRendered = 0;
        bool mVerifyAtEnd = false;
        bool mVerifyFailed = false;
        float mFixedDeltaTime = 0.0f;
        bool mControllerScript = false;
        EntityId mScriptEntity = kInvalidEntityId; // --controller: the agent run by ScriptBrain
        bool mCollisionBench = false;
        glm::vec3 mControllerStart = glm::vec3(0.0f); // --controller: position at frame 0 (motion assertions)
        std::vector<int> mCollisionBenchSizes;
        int mCollisionBenchFrames = 300;

    public:
        bool VerificationFailed() const { return mVerifyFailed; }

        // Checkpoint (§8.4). slotPath "<dir>/<name>" -> <name>.level.usda + <name>.behaviorsave.usda. Executed at
        // the end of the frame (Draw done), when every system is consistent.
        void RequestCheckpointSave(const std::string& slotPath) { mSaveRequest = slotPath; }
        void RequestCheckpointLoad(const std::string& slotPath) { mLoadRequest = slotPath; }
        float saveRadius = 30.0f; // agents within this distance of the possessed one are saved (D15)

    private:
        bool saveCheckpoint(const std::string& slotPath, std::string& outError);
        bool loadCheckpoint(const std::string& slotPath, std::string& outError);
        std::string mSaveRequest;
        std::string mLoadRequest;
        std::function<void()> mAfterCheckpointLoad; // smoke test: re-install its scripted brains

        // --behavior (ApplicationBehaviorSmoke.cpp)
        struct BehaviorSmoke;
        std::shared_ptr<BehaviorSmoke> mBehaviorSmoke;
        bool setupBehaviorSmoke();
        // --editor-smoke (ApplicationEditorSmoke.cpp): drives the behaviour tree editor with injected input
        struct EditorSmoke;
        std::shared_ptr<EditorSmoke> mEditorSmoke;
        bool setupEditorSmoke();
        // --behavior-bench
        int mBehaviorBench = 0;
        double mBenchSums[5] = {0, 0, 0, 0, 0}; // perception, decision, execution us, ticked, frames
        void spawnBehaviorBench(int count);
        void installBehaviorSmokeBrains();
        void observeBehaviorFrame(int frame);
        void verifyBehaviorSmoke();

        // ApplicationGhostReplay.cpp: deterministic recording, replay, A/B ghosting, PNG & MP4 export, CLI runner.
        struct CliReplayRunner
        {
            bool active = false;
            std::string captureDir;
            std::string videoPath;
            std::string videoTmpDir;
            std::string reportPath;
            std::string savePosesPath;
            int videoFrameCounter = 0;
            bool inPostCapturePhase = false;
            size_t postCaptureIndex = 0;
            std::vector<ReplayCameraPreset> postCaptureQueue;
            bool finishedAndExit = false;
        };
        struct UiVideoExportState
        {
            bool active = false;
            std::string outMp4Path;
            std::string tmpDir;
            int startFrame = 0;
            int endFrame = 0;
            int cursorFrame = 0;
            int fps = 60;
            int frameCounter = 0;
            GhostDisplayMode savedDisplayMode = GhostDisplayMode::RangeSpread;
        };
        bool setupCliReplay(const SmokeTestOptions& options);
        bool startGhostRecording(const std::string& name, std::string& outStatus);
        void stopGhostRecording(std::string& outStatus);
        bool startGhostReplay(std::string& outStatus);
        void stopGhostReplay(bool enterFrozen, std::string& outStatus);
        bool startUiVideoExport(const std::string& mp4Path, std::string& outStatus);
        void applyReplayCamera(const ReplayCameraPreset& cam);
        void tickGhostReplayPreSimulation(float& ioDeltaTime, bool& outPausedForFrozen);
        void tickGhostReplayPostAgents();
        void tickGhostReplayPostAnimation(float deltaTime);
        void tickGhostReplayPreDraw();
        bool tickGhostReplayPostDraw(); // returns true when CLI replay runner requests clean exit
        ModelInstance* findGhostTargetInstance(CharacterController** outController = nullptr);
        std::vector<ReplayCameraPreset> buildPostCaptureCameras() const;

    private:

        std::unique_ptr<Renderer> mRenderer = nullptr;
        std::unique_ptr<SDLPlatform> mPlatform = nullptr;

        // Editor control layer (owns scene data + undo/redo + mode) and the UI that drives it. The
        // Renderer knows about neither; the Application is the only place they meet.
        SceneEditor mSceneEditor{};
        UserInterface mUserInterface{};

        // Per-frame tier & collision policy scheduler (runs before updateAgents).
        TierScheduler mTierScheduler{};

        // Explicit per-frame animation stage (graph update, CPU seams, Work records). GPU-free; the
        // renderer only packs what this produced.
        AnimationSystem mAnimationSystem{};

        // Behaviour trees: node types, compiled tree cache, Global / TreeShared blackboards. Declared before the
        // agents: their brains unregister from it when they are destroyed.
        BehaviorSystem mBehaviorSystem{};

        // Agents (one CharacterController + decision maker each), scheduled, steered and perceiving. Ticked
        // right before the animation stage so the graph inputs they chose are the ones evaluated this frame.
        CharacterSystem mCharacterSystem{};

        // Character-vs-character collision (Jolt). Runs after the animation stage with this frame's CPU poses
        // and writes its pushes back into the instances before the renderer reads their transforms.
        CollisionSystem mCollisionSystem{};

        // 4-Layer IK System: terrain probes, Foot IK, Look-At/Gaze, B-tier throttled probes, debug lines.
        IKSystem mIKSystem{};
        // Iter 2: Contact_Lab interaction coordinator (Hand Reach, Root Motion, Motion Warping, dynamic props).
        IKInteractionSystem mIKInteractionSystem{};
        glm::vec2 mRawPlayerMoveInput = glm::vec2(0.0f); // unprojected raw WASD for 4-way RockFace & Ladder climbing
        bool mPlayerFastMod = false;                     // Shift/Alt held (e.g. Shift+S fast ladder slide)
        bool mJumpPressedThisFrame = false;              // Space pressed (e.g. mid-ladder dismount)
        bool mStationInteractPressedThisFrame = false;

        // Multi-frame Ghosting, Instant Replay, Deterministic Replay, A/B Overlay & Video Export.
        GhostReplaySystem mGhostReplay{};
        ReplayBrain* mActiveReplayBrain = nullptr; // non-owning pointer while Replaying (owned by Agent)
        std::string mCurrentScenePath;
        CliReplayRunner mCliReplay{};
        UiVideoExportState mUiVideoExport{};

        // Window title without the mode suffix; a "  [edit]" tag is appended while in Edit mode.
        std::string mBaseTitle;

        void tickDevBridgePreFrame();
        void tickDevBridgePostFrame();
        std::string buildDevTelemetryJson(bool ok = true, const std::string& message = "") const;

        // Mobile runtime state (StepFrame timing, resolution scaling, ProMotion pacing).
        float mResolutionScale = 1.0f;
        int mTargetFps = 60;
        double mLastFrameTimeSec = 0.0;
        bool mFrameClockInitialized = false;
        bool mLastEditModeTitle = false;

        // Live PC <-> Device remote automation & screenshot bridge (Tools/MobileBuild/file_server.py).
        MobileDevBridge mDevBridge{};
        struct PendingRemoteInput
        {
            bool active = false;
            int commandId = 0;
            int totalFrames = 0;
            int remainingFrames = 0;
            int captureAtFrame = -1; // >=0: trigger mid-motion screenshot on this elapsed frame
            std::string captureName;
            bool captureTriggered = false;
            bool captureFailed = false;
            GameplayInputSnapshot snapshot{};
        };
        struct PendingRemoteShot
        {
            bool active = false;
            int commandId = 0;
            int waitFrames = 0;
            std::string localPath;
            std::string uploadRelPath;
        };
        PendingRemoteInput mRemoteInput{};
        PendingRemoteShot mRemoteShot{};
    };
} // namespace RAnimation