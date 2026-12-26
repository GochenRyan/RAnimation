#pragma once

#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Agent/IDecisionMaker.h>
#include <Tools/DebugLines.h>
#include <Tools/GhostReplayTypes.h>

namespace RAnimation
{
    class CharacterController;
    class Model;
    class ModelInstance;

    // Frame-indexed decision maker that drives a character directly from a ReplayClip during deterministic replay.
    class ReplayBrain final : public IDecisionMaker
    {
    public:
        explicit ReplayBrain(const ReplayClip* clip) : mClip(clip) {}

        void Tick(DecisionContext&, AgentIntent& intent) override;
        void Halt(AgentIntent& intent) override
        {
            intent.direct.reset();
            intent.ResetChannels();
        }
        void Reset() override { mFrame = 0; }
        bool SaveRuntime(SaveNode& out) const override
        {
            out.Set("frame", mFrame);
            return true;
        }
        bool LoadRuntime(const SaveNode& in, std::string&) override
        {
            in.Get("frame", mFrame);
            return true;
        }
        const char* Kind() const override { return "Replay"; }
        int Frame() const { return mFrame; }
        bool IsFinished() const { return mClip == nullptr || mFrame >= mClip->totalFrames; }
        glm::vec2 CurrentRawMove() const { return mLastRawMove; }
        bool CurrentFastMod() const { return mLastFastMod; }
        bool ConsumeStationInteract()
        {
            const bool v = mPendingStationInteract;
            mPendingStationInteract = false;
            return v;
        }
        bool ConsumeJump()
        {
            const bool v = mPendingJump;
            mPendingJump = false;
            return v;
        }

    private:
        const ReplayClip* mClip = nullptr;
        int mFrame = 0;
        glm::vec2 mLastRawMove = glm::vec2(0.0f);
        bool mLastFastMod = false;
        bool mPendingStationInteract = false;
        bool mPendingJump = false;
    };

    // Engine-native Ghosting (Onion-Skinning), Instant Replay, Deterministic Input Replay,
    // A/B Baseline Comparison, and Quantitative Pose Analysis System.
    class GhostReplaySystem final
    {
    public:
        // ---- Runtime State & Controls -------------------------------------------------------------
        ReplayMode Mode() const { return mMode; }
        GhostVisualSettings& Settings() { return mSettings; }
        const GhostVisualSettings& Settings() const { return mSettings; }

        EntityId TargetEntity() const { return mTargetEntity; }
        void SetTargetEntity(EntityId entity) { mTargetEntity = entity; }

        // Starts a fresh deterministic input + pose recording from the character's current state.
        bool StartRecording(const std::string& name,
                            const std::string& scenePath,
                            EntityId entityId,
                            const ReplayStartState& startState);
        // Stops active recording and transitions to Frozen inspection mode (or Idle if empty).
        void StopRecording();

        // Records one frame's player input & commands while in Recording mode.
        void RecordInputFrame(const CharacterInput& input,
                              const glm::vec2& rawMove,
                              const std::vector<IntentCommand>& commands,
                              bool stationInteractPressed);

        // Loads a ReplayClip in memory as the active clip (ready for StartReplay or editing).
        void SetActiveClip(ReplayClip clip);
        const ReplayClip& ActiveClip() const { return mActiveClip; }
        ReplayClip& MutableActiveClip() { return mActiveClip; }
        bool HasActiveClip() const { return mActiveClip.totalFrames > 0; }

        // Begins replaying mActiveClip from frame 0. Caller restores character start state & installs ReplayBrain.
        bool StartReplay();
        void StopReplay(bool enterFrozen = true);
        int ReplayFrameIndex() const { return mReplayFrameIndex; }
        void AdvanceReplayFrame();
        bool IsReplayFinished() const;

        // Instant Replay: freezes the rolling pose buffer into the inspectable pose track.
        bool FreezeInstantReplay();
        void ExitFrozen();

        // Frozen scrubber / playback controls.
        bool FrozenPlaying() const { return mFrozenPlaying; }
        void SetFrozenPlaying(bool playing) { mFrozenPlaying = playing; }
        int ScrubFrame() const { return mScrubFrame; }
        void SetScrubFrame(int frame);
        void StepScrub(int deltaFrames);
        void TickFrozenPlayback(float deltaTime);

        int RangeStart() const { return mRangeStart; }
        int RangeEnd() const { return mRangeEnd; }
        void SetRange(int startFrame, int endFrame);

        // Captures this frame's clean A-tier CPU pose into the rolling buffer / active pose track.
        // Never touches B/C-tier CPU evaluation (requires inst.HasCleanCpuPose()).
        void CaptureFramePose(ModelInstance& inst, const CharacterController* ctrl, float deltaTime);

        // Baseline (A/B compare) management.
        bool HasBaseline() const { return !mBaselinePoses.Empty(); }
        const PoseTrack& BaselinePoses() const { return mBaselinePoses; }
        void SetBaselinePoses(PoseTrack track);
        void ClearBaseline() { mBaselinePoses.Clear(); }

        const PoseTrack& ActivePoses() const { return mActivePoses; }
        const PoseTrack& RollingPoses() const { return mRollingPoses; }
        const ReplayAnalysisReport& LastReport() const { return mLastReport; }
        void RecomputeAnalysis();

        // Emits GhostDrawItems (for GhostDrawPass) and optional key-bone trail lines (for GizmoDrawPass).
        void BuildGhostRenderList(const Model* targetModel,
                                  GhostRenderList& outGhosts,
                                  DebugLineList* outTrails = nullptr) const;

        // Clears transient buffers (e.g. on scene reload).
        void Reset();
        // Clears in-memory active clip, captured pose track, rolling buffer, and analysis report (keeps A/B baseline and never deletes disk files).
        void ClearTrack();

        // ---- Pure Stateless Helpers (used by UI, CLI, and Unit Tests) -----------------------------
        static bool CapturePoseSnapshot(ModelInstance& inst,
                                        const CharacterController* ctrl,
                                        int frameIndex,
                                        float timeSec,
                                        PoseFrameSnapshot& out,
                                        std::vector<std::string>* outBoneNames = nullptr);

        static bool SaveReplayJson(const std::string& path, const ReplayClip& clip, std::string& outError);
        static bool LoadReplayJson(const std::string& path, ReplayClip& outClip, std::string& outError);

        static bool SavePosesBin(const std::string& path, const PoseTrack& track, std::string& outError);
        static bool LoadPosesBin(const std::string& path, PoseTrack& outTrack, std::string& outError);

        static ReplayAnalysisReport AnalyzePoses(const std::string& replayName,
                                                 const PoseTrack& current,
                                                 const PoseTrack* baseline,
                                                 const ReplayAssertions& assertions);

        static bool SaveReportJson(const std::string& path, const ReplayAnalysisReport& report, std::string& outError);

        static std::vector<int> SelectGhostIndices(const PoseTrack& track,
                                                   int rangeStart,
                                                   int rangeEnd,
                                                   GhostSampleMode sampleMode,
                                                   int maxCount,
                                                   int frameStep,
                                                   float secStep,
                                                   float distStep);

        // Encodes a directory of PNG frames (frame_%05d.png) into an H.264 MP4 using ffmpeg if available.
        static bool EncodePngSequenceToMp4(const std::string& framesDir,
                                           int fps,
                                           const std::string& outMp4Path,
                                           std::string& outMessage);

    private:
        const PoseTrack& currentDisplayTrack() const;

        ReplayMode mMode = ReplayMode::Idle;
        EntityId mTargetEntity = kInvalidEntityId;
        GhostVisualSettings mSettings{};

        ReplayClip mActiveClip{};
        PoseTrack mActivePoses{};
        PoseTrack mRollingPoses{};
        PoseTrack mBaselinePoses{};
        ReplayAnalysisReport mLastReport{};

        int mRecordFrameIndex = 0;
        int mReplayFrameIndex = 0;
        float mRollingTimeSec = 0.0f;

        bool mFrozenPlaying = false;
        float mFrozenAccumSec = 0.0f;
        int mScrubFrame = 0;
        int mRangeStart = 0;
        int mRangeEnd = 0;
    };
} // namespace RAnimation
