#include <Tools/GhostReplaySystem.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fmt/format.h>
#include <glm/gtc/matrix_transform.hpp>
#include <pxr/base/js/json.h>

#include <Controls/CharacterController.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>

PXR_NAMESPACE_USING_DIRECTIVE

namespace RAnimation
{
    namespace
    {
        constexpr char kPosesMagic[4] = {'R', 'G', 'H', 'P'};
        constexpr uint32_t kPosesVersion = 1;

        float ReadFloat(const JsObject& obj, const char* key, float fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end()) return fallback;
            if (it->second.IsReal()) return static_cast<float>(it->second.GetReal());
            if (it->second.IsInt()) return static_cast<float>(it->second.GetInt());
            return fallback;
        }

        int ReadInt(const JsObject& obj, const char* key, int fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end()) return fallback;
            if (it->second.IsInt()) return static_cast<int>(it->second.GetInt());
            if (it->second.IsReal()) return static_cast<int>(it->second.GetReal());
            return fallback;
        }

        uint64_t ReadUInt64(const JsObject& obj, const char* key, uint64_t fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end()) return fallback;
            if (it->second.IsUInt64()) return it->second.GetUInt64();
            if (it->second.IsInt()) return static_cast<uint64_t>(std::max<int64_t>(0, it->second.GetInt64()));
            if (it->second.IsReal()) return static_cast<uint64_t>(std::max(0.0, it->second.GetReal()));
            return fallback;
        }

        bool ReadBool(const JsObject& obj, const char* key, bool fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->second.IsBool() ? it->second.GetBool() : fallback;
        }

        std::string ReadString(const JsObject& obj, const char* key, const std::string& fallback = "")
        {
            auto it = obj.find(key);
            return it != obj.end() && it->second.IsString() ? it->second.GetString() : fallback;
        }

        glm::vec3 ReadVec3(const JsObject& obj, const char* key, const glm::vec3& fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->second.IsArray()) return fallback;
            const JsArray& arr = it->second.GetJsArray();
            if (arr.size() < 3) return fallback;
            auto at = [&](size_t i) -> float
            {
                if (arr[i].IsReal()) return static_cast<float>(arr[i].GetReal());
                if (arr[i].IsInt()) return static_cast<float>(arr[i].GetInt());
                return fallback[static_cast<int>(i)];
            };
            return glm::vec3(at(0), at(1), at(2));
        }

        JsArray MakeVec3(const glm::vec3& v)
        {
            return JsArray{JsValue(static_cast<double>(v.x)),
                           JsValue(static_cast<double>(v.y)),
                           JsValue(static_cast<double>(v.z))};
        }

        const char* CommandKindToString(ReplayCommandKind kind)
        {
            switch (kind)
            {
                case ReplayCommandKind::Jump: return "Jump";
                case ReplayCommandKind::Action: return "Action";
                case ReplayCommandKind::CancelAction: return "CancelAction";
                case ReplayCommandKind::Die: return "Die";
                case ReplayCommandKind::ToggleWeapon: return "ToggleWeapon";
                case ReplayCommandKind::Interact: return "Interact";
                case ReplayCommandKind::StationInteract: return "StationInteract";
            }
            return "Jump";
        }

        bool StringToCommandKind(const std::string& s, ReplayCommandKind& out)
        {
            if (s == "Jump") { out = ReplayCommandKind::Jump; return true; }
            if (s == "Action") { out = ReplayCommandKind::Action; return true; }
            if (s == "CancelAction") { out = ReplayCommandKind::CancelAction; return true; }
            if (s == "Die") { out = ReplayCommandKind::Die; return true; }
            if (s == "ToggleWeapon") { out = ReplayCommandKind::ToggleWeapon; return true; }
            if (s == "Interact") { out = ReplayCommandKind::Interact; return true; }
            if (s == "StationInteract") { out = ReplayCommandKind::StationInteract; return true; }
            return false;
        }

        ReplayCommandKind FromIntentCommand(CommandType t)
        {
            switch (t)
            {
                case CommandType::Jump: return ReplayCommandKind::Jump;
                case CommandType::Action: return ReplayCommandKind::Action;
                case CommandType::CancelAction: return ReplayCommandKind::CancelAction;
                case CommandType::Die: return ReplayCommandKind::Die;
                case CommandType::ToggleWeapon: return ReplayCommandKind::ToggleWeapon;
                case CommandType::Interact: return ReplayCommandKind::Interact;
            }
            return ReplayCommandKind::Jump;
        }

        glm::quat ExtractWorldRotation(const glm::mat4& m)
        {
            glm::vec3 c0(m[0]);
            glm::vec3 c1(m[1]);
            glm::vec3 c2(m[2]);
            const float l0 = glm::length(c0);
            const float l1 = glm::length(c1);
            const float l2 = glm::length(c2);
            if (l0 > 1e-6f) c0 /= l0; else c0 = glm::vec3(1, 0, 0);
            if (l1 > 1e-6f) c1 /= l1; else c1 = glm::vec3(0, 1, 0);
            if (l2 > 1e-6f) c2 /= l2; else c2 = glm::vec3(0, 0, 1);
            glm::mat3 r(c0, c1, c2);
            if (glm::determinant(r) < 0.0f)
            {
                r[2] = -r[2];
            }
            return glm::normalize(glm::quat_cast(r));
        }

        float QuatAngleDeg(const glm::quat& a, const glm::quat& b)
        {
            const float d = std::clamp(std::abs(glm::dot(glm::normalize(a), glm::normalize(b))), 0.0f, 1.0f);
            return glm::degrees(2.0f * std::acos(d));
        }

        template <typename T>
        void WritePod(std::ofstream& os, const T& v)
        {
            os.write(reinterpret_cast<const char*>(&v), sizeof(T));
        }

        template <typename T>
        bool ReadPod(std::ifstream& is, T& v)
        {
            return static_cast<bool>(is.read(reinterpret_cast<char*>(&v), sizeof(T)));
        }

        void WriteStr(std::ofstream& os, const std::string& s)
        {
            const uint32_t len = static_cast<uint32_t>(s.size());
            WritePod(os, len);
            if (len > 0)
            {
                os.write(s.data(), len);
            }
        }

        bool ReadStr(std::ifstream& is, std::string& s)
        {
            uint32_t len = 0;
            if (!ReadPod(is, len) || len > (1u << 20))
            {
                return false;
            }
            s.resize(len);
            if (len > 0 && !is.read(s.data(), len))
            {
                return false;
            }
            return true;
        }
    } // namespace

    // ------------------------------------------------------------------------------------------------
    // ReplayBrain
    // ------------------------------------------------------------------------------------------------
    void ReplayBrain::Tick(DecisionContext&, AgentIntent& intent)
    {
        intent.ResetChannels();
        intent.commands.clear();
        mLastRawMove = glm::vec2(0.0f);
        mLastFastMod = false;
        mPendingStationInteract = false;
        mPendingJump = false;

        if (mClip == nullptr || mFrame >= mClip->totalFrames)
        {
            intent.direct = CharacterInput{};
            return;
        }

        if (mFrame >= 0 && mFrame < static_cast<int>(mClip->frames.size()))
        {
            intent.direct = mClip->frames[static_cast<size_t>(mFrame)].input;
            mLastRawMove = mClip->frames[static_cast<size_t>(mFrame)].rawMove;
            mLastFastMod = intent.direct->run || intent.direct->sprint;
        }
        else
        {
            intent.direct = CharacterInput{};
        }

        for (const ReplayCommandEvent& ev : mClip->commands)
        {
            if (ev.frame != mFrame)
            {
                continue;
            }
            if (ev.type == ReplayCommandKind::StationInteract)
            {
                mPendingStationInteract = true;
                continue;
            }
            IntentCommand cmd{};
            switch (ev.type)
            {
                case ReplayCommandKind::Jump:
                    cmd.type = CommandType::Jump;
                    mPendingJump = true;
                    break;
                case ReplayCommandKind::Action: cmd.type = CommandType::Action; cmd.montage = ev.montage; break;
                case ReplayCommandKind::CancelAction: cmd.type = CommandType::CancelAction; break;
                case ReplayCommandKind::Die: cmd.type = CommandType::Die; break;
                case ReplayCommandKind::ToggleWeapon: cmd.type = CommandType::ToggleWeapon; break;
                case ReplayCommandKind::Interact: cmd.type = CommandType::Interact; break;
                case ReplayCommandKind::StationInteract: continue;
            }
            intent.commands.push_back(std::move(cmd));
        }

        ++mFrame;
    }

    // ------------------------------------------------------------------------------------------------
    // GhostReplaySystem runtime control
    // ------------------------------------------------------------------------------------------------
    bool GhostReplaySystem::StartRecording(const std::string& name,
                                           const std::string& scenePath,
                                           EntityId entityId,
                                           const ReplayStartState& startState)
    {
        mActiveClip = ReplayClip{};
        mActiveClip.version = 1;
        mActiveClip.name = name.empty() ? "recorded_replay" : name;
        mActiveClip.scenePath = scenePath;
        mActiveClip.entityId = entityId;
        mActiveClip.fixedDt = std::max(1.0f / 240.0f, mSettings.fixedDt);
        mActiveClip.startState = startState;
        mActiveClip.startState.hasStartState = true;

        mActivePoses.Clear();
        mActivePoses.fixedDt = mActiveClip.fixedDt;
        mTargetEntity = entityId;
        mRecordFrameIndex = 0;
        mMode = ReplayMode::Recording;
        if (mSettings.displayMode == GhostDisplayMode::Off)
        {
            mSettings.displayMode = GhostDisplayMode::LiveTrail;
        }
        return true;
    }

    void GhostReplaySystem::StopRecording()
    {
        if (mMode != ReplayMode::Recording)
        {
            return;
        }
        mActiveClip.totalFrames = static_cast<int>(mActiveClip.frames.size());
        if (!mActivePoses.Empty())
        {
            mMode = ReplayMode::Frozen;
            mFrozenPlaying = false;
            mRangeStart = 0;
            mRangeEnd = mActivePoses.FrameCount() - 1;
            mScrubFrame = mRangeEnd;
            if (mSettings.displayMode == GhostDisplayMode::LiveTrail)
            {
                mSettings.displayMode = GhostDisplayMode::RangeSpread;
            }
            RecomputeAnalysis();
        }
        else
        {
            mMode = ReplayMode::Idle;
        }
    }

    void GhostReplaySystem::RecordInputFrame(const CharacterInput& input,
                                             const glm::vec2& rawMove,
                                             const std::vector<IntentCommand>& commands,
                                             bool stationInteractPressed)
    {
        if (mMode != ReplayMode::Recording)
        {
            return;
        }
        ReplayInputFrame rf{};
        rf.input = input;
        rf.rawMove = rawMove;
        mActiveClip.frames.push_back(rf);
        for (const IntentCommand& cmd : commands)
        {
            ReplayCommandEvent ev{};
            ev.frame = mRecordFrameIndex;
            ev.type = FromIntentCommand(cmd.type);
            ev.montage = cmd.montage;
            mActiveClip.commands.push_back(std::move(ev));
        }
        if (stationInteractPressed)
        {
            ReplayCommandEvent ev{};
            ev.frame = mRecordFrameIndex;
            ev.type = ReplayCommandKind::StationInteract;
            mActiveClip.commands.push_back(std::move(ev));
        }
        ++mRecordFrameIndex;
        mActiveClip.totalFrames = mRecordFrameIndex;
    }

    void GhostReplaySystem::SetActiveClip(ReplayClip clip)
    {
        mActiveClip = std::move(clip);
        if (mActiveClip.totalFrames <= 0)
        {
            mActiveClip.totalFrames = static_cast<int>(mActiveClip.frames.size());
        }
        if (mActiveClip.entityId != kInvalidEntityId)
        {
            mTargetEntity = mActiveClip.entityId;
        }
    }

    bool GhostReplaySystem::StartReplay()
    {
        if (mActiveClip.totalFrames <= 0)
        {
            return false;
        }
        mActivePoses.Clear();
        mActivePoses.fixedDt = std::max(1.0f / 240.0f, mActiveClip.fixedDt);
        mReplayFrameIndex = 0;
        mMode = ReplayMode::Replaying;
        mFrozenPlaying = false;
        if (HasBaseline())
        {
            mSettings.displayMode = GhostDisplayMode::ABCompare;
        }
        else if (mSettings.displayMode == GhostDisplayMode::Off)
        {
            mSettings.displayMode = GhostDisplayMode::LiveTrail;
        }
        return true;
    }

    void GhostReplaySystem::StopReplay(bool enterFrozen)
    {
        if (mMode != ReplayMode::Replaying)
        {
            return;
        }
        if (enterFrozen && !mActivePoses.Empty())
        {
            mMode = ReplayMode::Frozen;
            mFrozenPlaying = false;
            mRangeStart = 0;
            mRangeEnd = mActivePoses.FrameCount() - 1;
            mScrubFrame = mRangeEnd;
            if (!HasBaseline())
            {
                mSettings.displayMode = GhostDisplayMode::RangeSpread;
            }
            else
            {
                mSettings.displayMode = GhostDisplayMode::ABCompare;
            }
            RecomputeAnalysis();
        }
        else
        {
            mMode = ReplayMode::Idle;
            RecomputeAnalysis();
        }
    }

    void GhostReplaySystem::AdvanceReplayFrame()
    {
        if (mMode == ReplayMode::Replaying)
        {
            ++mReplayFrameIndex;
        }
    }

    bool GhostReplaySystem::IsReplayFinished() const
    {
        return mMode == ReplayMode::Replaying && mReplayFrameIndex >= mActiveClip.totalFrames;
    }

    bool GhostReplaySystem::FreezeInstantReplay()
    {
        if (mRollingPoses.Empty())
        {
            return false;
        }
        mActivePoses = mRollingPoses;
        // Re-index consecutively 0..N-1 for clean scrubbing & reporting.
        for (int i = 0; i < mActivePoses.FrameCount(); ++i)
        {
            mActivePoses.frames[static_cast<size_t>(i)].frameIndex = i;
        }
        mRangeStart = 0;
        mRangeEnd = mActivePoses.FrameCount() - 1;
        mScrubFrame = mRangeEnd;
        mFrozenPlaying = false;
        mMode = ReplayMode::Frozen;
        if (mSettings.displayMode == GhostDisplayMode::Off || mSettings.displayMode == GhostDisplayMode::LiveTrail)
        {
            mSettings.displayMode = HasBaseline() ? GhostDisplayMode::ABCompare : GhostDisplayMode::RangeSpread;
        }
        RecomputeAnalysis();
        return true;
    }

    void GhostReplaySystem::ExitFrozen()
    {
        if (mMode == ReplayMode::Frozen)
        {
            mFrozenPlaying = false;
            mMode = ReplayMode::Idle;
        }
    }

    void GhostReplaySystem::SetScrubFrame(int frame)
    {
        const PoseTrack& track = currentDisplayTrack();
        if (track.Empty())
        {
            mScrubFrame = 0;
            return;
        }
        mScrubFrame = std::clamp(frame, 0, track.FrameCount() - 1);
    }

    void GhostReplaySystem::StepScrub(int deltaFrames)
    {
        mFrozenPlaying = false;
        SetScrubFrame(mScrubFrame + deltaFrames);
    }

    void GhostReplaySystem::TickFrozenPlayback(float deltaTime)
    {
        if (mMode != ReplayMode::Frozen || !mFrozenPlaying)
        {
            return;
        }
        const PoseTrack& track = currentDisplayTrack();
        if (track.Empty())
        {
            mFrozenPlaying = false;
            return;
        }
        const float stepDt = std::max(1.0f / 240.0f, track.fixedDt);
        mFrozenAccumSec += std::max(0.0f, deltaTime);
        while (mFrozenAccumSec >= stepDt)
        {
            mFrozenAccumSec -= stepDt;
            ++mScrubFrame;
            if (mScrubFrame > mRangeEnd || mScrubFrame >= track.FrameCount())
            {
                mScrubFrame = std::clamp(mRangeStart, 0, track.FrameCount() - 1);
            }
        }
    }

    void GhostReplaySystem::SetRange(int startFrame, int endFrame)
    {
        const PoseTrack& track = currentDisplayTrack();
        if (track.Empty())
        {
            mRangeStart = 0;
            mRangeEnd = 0;
            return;
        }
        const int last = track.FrameCount() - 1;
        mRangeStart = std::clamp(startFrame, 0, last);
        mRangeEnd = std::clamp(endFrame, mRangeStart, last);
    }

    void GhostReplaySystem::SetBaselinePoses(PoseTrack track)
    {
        mBaselinePoses = std::move(track);
        RecomputeAnalysis();
    }

    void GhostReplaySystem::CaptureFramePose(ModelInstance& inst, const CharacterController* ctrl, float deltaTime)
    {
        if (mMode == ReplayMode::Frozen)
        {
            return;
        }

        if (mMode == ReplayMode::Recording || mMode == ReplayMode::Replaying)
        {
            const int frameIdx = mActivePoses.FrameCount();
            const float dt = mActivePoses.fixedDt > 0.0f ? mActivePoses.fixedDt : std::max(1e-4f, deltaTime);
            PoseFrameSnapshot snap{};
            std::vector<std::string>* namesOut = mActivePoses.boneNames.empty() ? &mActivePoses.boneNames : nullptr;
            if (CapturePoseSnapshot(inst, ctrl, frameIdx, frameIdx * dt, snap, namesOut))
            {
                mActivePoses.frames.push_back(std::move(snap));
            }
            return;
        }

        if (mMode == ReplayMode::Idle && mSettings.instantReplayEnabled)
        {
            mRollingTimeSec += std::max(1e-4f, deltaTime);
            PoseFrameSnapshot snap{};
            std::vector<std::string>* namesOut = mRollingPoses.boneNames.empty() ? &mRollingPoses.boneNames : nullptr;
            if (CapturePoseSnapshot(inst, ctrl, mRollingPoses.FrameCount(), mRollingTimeSec, snap, namesOut))
            {
                mRollingPoses.fixedDt = std::max(1.0f / 240.0f, deltaTime);
                mRollingPoses.frames.push_back(std::move(snap));
                const int cap = std::max(30, mSettings.instantReplayMaxFrames);
                if (mRollingPoses.FrameCount() > cap)
                {
                    const int excess = mRollingPoses.FrameCount() - cap;
                    mRollingPoses.frames.erase(mRollingPoses.frames.begin(), mRollingPoses.frames.begin() + excess);
                }
            }
        }
    }

    void GhostReplaySystem::RecomputeAnalysis()
    {
        const PoseTrack& track = currentDisplayTrack();
        const PoseTrack* baseline = HasBaseline() ? &mBaselinePoses : nullptr;
        const std::string name = mActiveClip.name.empty() ? "instant_replay" : mActiveClip.name;
        mLastReport = AnalyzePoses(name, track, baseline, mActiveClip.assertions);
    }

    const PoseTrack& GhostReplaySystem::currentDisplayTrack() const
    {
        if (!mActivePoses.Empty())
        {
            return mActivePoses;
        }
        return mRollingPoses;
    }

    void GhostReplaySystem::BuildGhostRenderList(const Model* targetModel,
                                                 GhostRenderList& outGhosts,
                                                 DebugLineList* outTrails) const
    {
        outGhosts.Clear();
        outGhosts.style = mSettings.style;

        if (targetModel == nullptr || mSettings.displayMode == GhostDisplayMode::Off)
        {
            return;
        }

        const PoseTrack& track = currentDisplayTrack();
        const int maxTotal = static_cast<int>(GhostRenderList::kMaxGhosts);
        const int wantCount = std::clamp(mSettings.ghostCount, 1, maxTotal);

        auto appendTrackGhosts = [&](const PoseTrack& src,
                                     int rStart,
                                     int rEnd,
                                     int countLimit,
                                     const glm::vec3& colorOld,
                                     const glm::vec3& colorNew,
                                     bool isBaseline,
                                     int highlightFrame)
        {
            if (src.Empty() || countLimit <= 0)
            {
                return;
            }
            const std::vector<int> indices = SelectGhostIndices(src,
                                                                rStart,
                                                                rEnd,
                                                                mSettings.sampleMode,
                                                                countLimit,
                                                                mSettings.frameStep,
                                                                mSettings.secondStep,
                                                                mSettings.distanceStep);
            const size_t n = indices.size();
            for (size_t k = 0; k < n; ++k)
            {
                if (outGhosts.items.size() >= GhostRenderList::kMaxGhosts)
                {
                    break;
                }
                const int idx = indices[k];
                const PoseFrameSnapshot& snap = src.frames[static_cast<size_t>(idx)];
                if (snap.skinMatrices.empty())
                {
                    continue;
                }
                const float t = n > 1 ? static_cast<float>(k) / static_cast<float>(n - 1) : 1.0f;
                const bool isHighlight = (highlightFrame >= 0 && idx == highlightFrame);

                GhostDrawItem item{};
                item.model = targetModel;
                item.skinMatrices = snap.skinMatrices;
                glm::vec3 rgb = glm::mix(colorOld, colorNew, t);
                float alpha = mSettings.opacity * (0.50f + 0.50f * t);
                if (isHighlight)
                {
                    rgb = glm::vec3(1.0f, 0.95f, 0.35f);
                    alpha = std::min(0.95f, mSettings.opacity * 1.25f);
                }
                item.color = glm::vec4(rgb, std::clamp(alpha, 0.05f, 0.98f));
                item.rimPower = mSettings.rimPower;
                item.fillAlpha = isHighlight ? std::min(0.45f, mSettings.fillAlpha * 1.8f) : mSettings.fillAlpha;
                item.isBaseline = isBaseline;
                outGhosts.items.push_back(std::move(item));
            }
        };

        auto appendKeyBoneTrails = [&](const PoseTrack& src,
                                       int rStart,
                                       int rEnd,
                                       const glm::vec3& tint)
        {
            if (outTrails == nullptr || !mSettings.showBoneTrails || src.FrameCount() < 2)
            {
                return;
            }
            const int s = std::clamp(rStart, 0, src.FrameCount() - 1);
            const int e = std::clamp(rEnd, s, src.FrameCount() - 1);
            if (e <= s)
            {
                return;
            }
            static const char* kTrailBones[] = {"pelvis", "foot_l", "foot_r", "hand_l", "hand_r"};
            const glm::vec3 boneColors[] = {
                    glm::vec3(1.0f, 0.85f, 0.25f),
                    glm::vec3(0.30f, 0.95f, 0.45f),
                    glm::vec3(0.25f, 0.75f, 1.0f),
                    glm::vec3(1.0f, 0.45f, 0.75f),
                    glm::vec3(1.0f, 0.60f, 0.25f),
            };
            for (int b = 0; b < 5; ++b)
            {
                int boneIdx = -1;
                for (size_t bi = 0; bi < src.boneNames.size(); ++bi)
                {
                    if (src.boneNames[bi] == kTrailBones[b])
                    {
                        boneIdx = static_cast<int>(bi);
                        break;
                    }
                }
                if (boneIdx < 0)
                {
                    continue;
                }
                const glm::vec3 col = glm::mix(boneColors[b], tint, 0.35f);
                for (int fi = s; fi < e; ++fi)
                {
                    const auto& p0v = src.frames[static_cast<size_t>(fi)].boneWorldPos;
                    const auto& p1v = src.frames[static_cast<size_t>(fi + 1)].boneWorldPos;
                    if (static_cast<size_t>(boneIdx) < p0v.size() && static_cast<size_t>(boneIdx) < p1v.size())
                    {
                        outTrails->Line(p0v[static_cast<size_t>(boneIdx)],
                                        p1v[static_cast<size_t>(boneIdx)],
                                        col);
                    }
                }
            }
        };

        if (mSettings.displayMode == GhostDisplayMode::LiveTrail)
        {
            if (track.FrameCount() >= 2)
            {
                // Exclude the very last frame (already drawn solid as the live character).
                const int endIdx = track.FrameCount() - 2;
                const int windowFrames = std::max(1, wantCount * std::max(1, mSettings.frameStep));
                const int startIdx = std::max(0, endIdx - windowFrames);
                appendTrackGhosts(track,
                                  startIdx,
                                  endIdx,
                                  wantCount,
                                  glm::vec3(0.12f, 0.42f, 0.95f),
                                  glm::vec3(0.25f, 0.95f, 0.85f),
                                  false,
                                  -1);
                appendKeyBoneTrails(track, startIdx, endIdx, glm::vec3(0.25f, 0.95f, 0.85f));
            }
        }
        else if (mSettings.displayMode == GhostDisplayMode::RangeSpread)
        {
            if (!track.Empty())
            {
                const int rStart = mMode == ReplayMode::Frozen ? mRangeStart : 0;
                const int rEnd = mMode == ReplayMode::Frozen ? mRangeEnd : (track.FrameCount() - 1);
                const int hl = mMode == ReplayMode::Frozen ? mScrubFrame : -1;
                appendTrackGhosts(track,
                                  rStart,
                                  rEnd,
                                  wantCount,
                                  glm::vec3(0.15f, 0.45f, 1.0f),
                                  glm::vec3(0.20f, 0.95f, 0.72f),
                                  false,
                                  hl);
                // Ensure the scrubbed frame itself is always visible when frozen.
                if (hl >= 0 && hl < track.FrameCount() && outGhosts.items.size() < GhostRenderList::kMaxGhosts)
                {
                    bool already = false;
                    const PoseFrameSnapshot& hs = track.frames[static_cast<size_t>(hl)];
                    for (const GhostDrawItem& it : outGhosts.items)
                    {
                        if (it.color.r > 0.99f && it.color.g > 0.94f)
                        {
                            already = true;
                            break;
                        }
                    }
                    if (!already && !hs.skinMatrices.empty())
                    {
                        GhostDrawItem hi{};
                        hi.model = targetModel;
                        hi.skinMatrices = hs.skinMatrices;
                        hi.color = glm::vec4(1.0f, 0.95f, 0.35f, std::min(0.95f, mSettings.opacity * 1.45f));
                        hi.rimPower = mSettings.rimPower;
                        hi.fillAlpha = std::min(0.45f, mSettings.fillAlpha * 1.8f);
                        outGhosts.items.push_back(std::move(hi));
                    }
                }
                appendKeyBoneTrails(track, rStart, rEnd, glm::vec3(0.20f, 0.90f, 0.85f));
            }
        }
        else if (mSettings.displayMode == GhostDisplayMode::ABCompare)
        {
            const int halfBudget = std::max(1, wantCount / 2);
            // Baseline (Before) = warm orange-red
            if (!mBaselinePoses.Empty())
            {
                const int bStart = mMode == ReplayMode::Frozen
                                           ? std::clamp(mRangeStart, 0, mBaselinePoses.FrameCount() - 1)
                                           : 0;
                const int bEnd = mMode == ReplayMode::Frozen
                                         ? std::clamp(mRangeEnd, bStart, mBaselinePoses.FrameCount() - 1)
                                         : (mMode == ReplayMode::Replaying
                                                    ? std::min(mReplayFrameIndex, mBaselinePoses.FrameCount() - 1)
                                                    : mBaselinePoses.FrameCount() - 1);
                appendTrackGhosts(mBaselinePoses,
                                  bStart,
                                  bEnd,
                                  halfBudget,
                                  glm::vec3(0.95f, 0.25f, 0.12f),
                                  glm::vec3(1.0f, 0.55f, 0.18f),
                                  true,
                                  -1);
                appendKeyBoneTrails(mBaselinePoses, bStart, bEnd, glm::vec3(1.0f, 0.40f, 0.15f));
            }
            // Current (After) = cool cyan-blue
            if (!track.Empty())
            {
                const int cStart = mMode == ReplayMode::Frozen ? mRangeStart : 0;
                const int cEnd = mMode == ReplayMode::Frozen ? mRangeEnd : (track.FrameCount() - 1);
                const int hl = mMode == ReplayMode::Frozen ? mScrubFrame : -1;
                appendTrackGhosts(track,
                                  cStart,
                                  cEnd,
                                  halfBudget,
                                  glm::vec3(0.10f, 0.65f, 1.0f),
                                  glm::vec3(0.25f, 1.0f, 0.90f),
                                  false,
                                  hl);
                appendKeyBoneTrails(track, cStart, cEnd, glm::vec3(0.18f, 0.88f, 1.0f));
            }
        }
    }

    void GhostReplaySystem::Reset()
    {
        mMode = ReplayMode::Idle;
        mActivePoses.Clear();
        mRollingPoses.Clear();
        mRecordFrameIndex = 0;
        mReplayFrameIndex = 0;
        mRollingTimeSec = 0.0f;
        mFrozenPlaying = false;
        mFrozenAccumSec = 0.0f;
        mScrubFrame = 0;
        mRangeStart = 0;
        mRangeEnd = 0;
    }

    void GhostReplaySystem::ClearTrack()
    {
        Reset();
        mActiveClip = ReplayClip{};
        mLastReport = ReplayAnalysisReport{};
    }

    // ------------------------------------------------------------------------------------------------
    // Stateless capture, sampling, analysis & file I/O
    // ------------------------------------------------------------------------------------------------
    bool GhostReplaySystem::CapturePoseSnapshot(ModelInstance& inst,
                                                const CharacterController* ctrl,
                                                int frameIndex,
                                                float timeSec,
                                                PoseFrameSnapshot& out,
                                                std::vector<std::string>* outBoneNames)
    {
        // Strict guardrail: never trigger CPU pose evaluation on B/C GPU-authoritative instances.
        if (!inst.IsCpuAuthoritative() || !inst.HasCleanCpuPose())
        {
            return false;
        }
        std::shared_ptr<Model> model = inst.GetModel();
        if (!model || !model->HasAnimations() || model->GetBoneList().empty())
        {
            return false;
        }

        const Pose pose = inst.GetCpuPose(false);
        std::vector<glm::mat4> globals;
        model->ComputeNodeGlobals(pose, inst.GetLocalTransformMatrix(), globals);

        uint32_t maxBoneId = 0;
        for (const std::shared_ptr<Bone>& bone : model->GetBoneList())
        {
            if (bone)
            {
                maxBoneId = std::max(maxBoneId, bone->GetBoneId());
            }
        }
        const size_t boneCount = static_cast<size_t>(maxBoneId) + 1;

        out.frameIndex = frameIndex;
        out.timeSec = timeSec;
        out.rootPosition = inst.GetWorldPosition();
        out.rootYawDeg = ctrl != nullptr ? ctrl->Motion().yawDeg : inst.GetRotation().y;
        out.stateName = ctrl != nullptr ? ctrl->ActiveStatesText() : std::string();
        out.skinMatrices.assign(boneCount, glm::mat4(1.0f));
        out.boneWorldPos.assign(boneCount, out.rootPosition);
        out.boneWorldRot.assign(boneCount, glm::quat(1.0f, 0.0f, 0.0f, 0.0f));

        if (outBoneNames != nullptr)
        {
            outBoneNames->assign(boneCount, std::string());
        }

        for (const std::shared_ptr<Bone>& bone : model->GetBoneList())
        {
            if (!bone)
            {
                continue;
            }
            const size_t bid = static_cast<size_t>(bone->GetBoneId());
            if (outBoneNames != nullptr && bid < outBoneNames->size())
            {
                (*outBoneNames)[bid] = bone->GetBoneName();
            }
            const int32_t nodeIdx = model->FindNodeIndex(bone->GetBoneName());
            if (nodeIdx >= 0 && static_cast<size_t>(nodeIdx) < globals.size())
            {
                const glm::mat4& gw = globals[static_cast<size_t>(nodeIdx)];
                out.skinMatrices[bid] = gw * bone->GetOffsetMatrix();
                out.boneWorldPos[bid] = glm::vec3(gw[3]);
                out.boneWorldRot[bid] = ExtractWorldRotation(gw);
            }
        }
        return true;
    }

    std::vector<int> GhostReplaySystem::SelectGhostIndices(const PoseTrack& track,
                                                           int rangeStart,
                                                           int rangeEnd,
                                                           GhostSampleMode sampleMode,
                                                           int maxCount,
                                                           int frameStep,
                                                           float secStep,
                                                           float distStep)
    {
        std::vector<int> result;
        if (track.Empty() || maxCount <= 0)
        {
            return result;
        }
        const int last = track.FrameCount() - 1;
        const int s = std::clamp(rangeStart, 0, last);
        const int e = std::clamp(rangeEnd, s, last);
        if (s == e)
        {
            result.push_back(s);
            return result;
        }

        if (sampleMode == GhostSampleMode::ByFrames)
        {
            const int step = std::max(1, frameStep);
            for (int i = s; i <= e; i += step)
            {
                result.push_back(i);
            }
            if (result.back() != e)
            {
                result.push_back(e);
            }
        }
        else if (sampleMode == GhostSampleMode::BySeconds)
        {
            const float step = std::max(0.01f, secStep);
            float lastT = track.frames[static_cast<size_t>(s)].timeSec;
            result.push_back(s);
            for (int i = s + 1; i <= e; ++i)
            {
                const float t = track.frames[static_cast<size_t>(i)].timeSec;
                if (t - lastT >= step - 1e-4f)
                {
                    result.push_back(i);
                    lastT = t;
                }
            }
            if (result.back() != e)
            {
                result.push_back(e);
            }
        }
        else // ByDistance
        {
            const float step = std::max(0.02f, distStep);
            glm::vec3 lastP = track.frames[static_cast<size_t>(s)].rootPosition;
            result.push_back(s);
            for (int i = s + 1; i <= e; ++i)
            {
                const glm::vec3 p = track.frames[static_cast<size_t>(i)].rootPosition;
                if (glm::length(p - lastP) >= step)
                {
                    result.push_back(i);
                    lastP = p;
                }
            }
            if (result.back() != e)
            {
                result.push_back(e);
            }
        }

        // Downsample evenly if candidate list exceeds maxCount while keeping endpoints.
        if (static_cast<int>(result.size()) > maxCount)
        {
            std::vector<int> trimmed;
            trimmed.reserve(static_cast<size_t>(maxCount));
            if (maxCount == 1)
            {
                trimmed.push_back(result.back());
            }
            else
            {
                for (int k = 0; k < maxCount; ++k)
                {
                    const size_t idx = static_cast<size_t>(
                            std::round(static_cast<double>(k) * static_cast<double>(result.size() - 1) /
                                       static_cast<double>(maxCount - 1)));
                    trimmed.push_back(result[std::min(idx, result.size() - 1)]);
                }
            }
            result = std::move(trimmed);
        }

        return result;
    }

    ReplayAnalysisReport GhostReplaySystem::AnalyzePoses(const std::string& replayName,
                                                         const PoseTrack& current,
                                                         const PoseTrack* baseline,
                                                         const ReplayAssertions& assertions)
    {
        ReplayAnalysisReport r{};
        r.replayName = replayName;
        r.framesSimulated = current.FrameCount();
        r.fixedDt = current.fixedDt;
        r.boneCount = static_cast<int>(current.boneNames.size());

        auto boneNameAt = [&](const PoseTrack& t, size_t idx) -> std::string
        {
            if (idx < t.boneNames.size() && !t.boneNames[idx].empty())
            {
                return t.boneNames[idx];
            }
            return fmt::format("bone_{}", idx);
        };

        std::string lastState;
        for (int i = 0; i < current.FrameCount(); ++i)
        {
            const PoseFrameSnapshot& f = current.frames[static_cast<size_t>(i)];
            if (!f.stateName.empty() && f.stateName != lastState)
            {
                r.stateTransitions.emplace_back(i, f.stateName);
                lastState = f.stateName;
            }
            if (i == 0)
            {
                continue;
            }
            const PoseFrameSnapshot& prev = current.frames[static_cast<size_t>(i - 1)];
            const float rootDeltaM = glm::length(f.rootPosition - prev.rootPosition);
            r.rootTravelMeters += rootDeltaM;
            r.maxRootPosJumpCm = std::max(r.maxRootPosJumpCm, rootDeltaM * 100.0f);

            const size_t nPos = std::min(f.boneWorldPos.size(), prev.boneWorldPos.size());
            for (size_t b = 0; b < nPos; ++b)
            {
                const float jumpCm = glm::length(f.boneWorldPos[b] - prev.boneWorldPos[b]) * 100.0f;
                if (jumpCm > r.maxBonePosJumpCm)
                {
                    r.maxBonePosJumpCm = jumpCm;
                    r.maxBonePosJumpBone = boneNameAt(current, b);
                    r.maxBonePosJumpFrame = i;
                }
            }
            const size_t nRot = std::min(f.boneWorldRot.size(), prev.boneWorldRot.size());
            for (size_t b = 0; b < nRot; ++b)
            {
                const float deg = QuatAngleDeg(f.boneWorldRot[b], prev.boneWorldRot[b]);
                if (deg > r.maxBoneRotJumpDeg)
                {
                    r.maxBoneRotJumpDeg = deg;
                    r.maxBoneRotJumpBone = boneNameAt(current, b);
                    r.maxBoneRotJumpFrame = i;
                }
            }
        }

        if (baseline != nullptr && !baseline->Empty() && !current.Empty())
        {
            r.abEnabled = true;
            const int cmpFrames = std::min(current.FrameCount(), baseline->FrameCount());
            r.abComparedFrames = cmpFrames;
            double posSumCm = 0.0;
            uint64_t posSamples = 0;

            for (int i = 0; i < cmpFrames; ++i)
            {
                const PoseFrameSnapshot& a = current.frames[static_cast<size_t>(i)];
                const PoseFrameSnapshot& b = baseline->frames[static_cast<size_t>(i)];
                const size_t nPos = std::min(a.boneWorldPos.size(), b.boneWorldPos.size());
                for (size_t bi = 0; bi < nPos; ++bi)
                {
                    const float diffCm = glm::length(a.boneWorldPos[bi] - b.boneWorldPos[bi]) * 100.0f;
                    posSumCm += static_cast<double>(diffCm);
                    ++posSamples;
                    if (diffCm > r.abMaxPosDiffCm)
                    {
                        r.abMaxPosDiffCm = diffCm;
                        r.abMaxPosDiffBone = boneNameAt(current, bi);
                        r.abMaxPosDiffFrame = i;
                    }
                }
                const size_t nRot = std::min(a.boneWorldRot.size(), b.boneWorldRot.size());
                for (size_t bi = 0; bi < nRot; ++bi)
                {
                    const float deg = QuatAngleDeg(a.boneWorldRot[bi], b.boneWorldRot[bi]);
                    if (deg > r.abMaxRotDiffDeg)
                    {
                        r.abMaxRotDiffDeg = deg;
                        r.abMaxRotDiffBone = boneNameAt(current, bi);
                        r.abMaxRotDiffFrame = i;
                    }
                }
            }
            if (posSamples > 0)
            {
                r.abMeanPosDiffCm = static_cast<float>(posSumCm / static_cast<double>(posSamples));
            }
        }

        // Evaluate optional assertions.
        r.assertionsPassed = true;
        if (assertions.maxPosJumpCm > 0.0f && r.maxBonePosJumpCm > assertions.maxPosJumpCm)
        {
            r.assertionsPassed = false;
            r.failedAssertions.push_back(fmt::format("maxBonePosJumpCm {:.2f} > {:.2f} (bone={} frame={})",
                                                     r.maxBonePosJumpCm,
                                                     assertions.maxPosJumpCm,
                                                     r.maxBonePosJumpBone,
                                                     r.maxBonePosJumpFrame));
        }
        if (assertions.maxRotJumpDeg > 0.0f && r.maxBoneRotJumpDeg > assertions.maxRotJumpDeg)
        {
            r.assertionsPassed = false;
            r.failedAssertions.push_back(fmt::format("maxBoneRotJumpDeg {:.2f} > {:.2f} (bone={} frame={})",
                                                     r.maxBoneRotJumpDeg,
                                                     assertions.maxRotJumpDeg,
                                                     r.maxBoneRotJumpBone,
                                                     r.maxBoneRotJumpFrame));
        }
        if (r.abEnabled && assertions.maxAbPosDiffCm > 0.0f && r.abMaxPosDiffCm > assertions.maxAbPosDiffCm)
        {
            r.assertionsPassed = false;
            r.failedAssertions.push_back(fmt::format("abMaxPosDiffCm {:.2f} > {:.2f} (bone={} frame={})",
                                                     r.abMaxPosDiffCm,
                                                     assertions.maxAbPosDiffCm,
                                                     r.abMaxPosDiffBone,
                                                     r.abMaxPosDiffFrame));
        }
        if (r.abEnabled && assertions.maxAbRotDiffDeg > 0.0f && r.abMaxRotDiffDeg > assertions.maxAbRotDiffDeg)
        {
            r.assertionsPassed = false;
            r.failedAssertions.push_back(fmt::format("abMaxRotDiffDeg {:.2f} > {:.2f} (bone={} frame={})",
                                                     r.abMaxRotDiffDeg,
                                                     assertions.maxAbRotDiffDeg,
                                                     r.abMaxRotDiffBone,
                                                     r.abMaxRotDiffFrame));
        }

        return r;
    }

    bool GhostReplaySystem::SaveReplayJson(const std::string& path, const ReplayClip& clip, std::string& outError)
    {
        try
        {
            const std::filesystem::path p(path);
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("create_directories failed: {}", e.what());
            return false;
        }

        JsObject root;
        root["version"] = JsValue(clip.version);
        root["name"] = JsValue(clip.name);
        root["scene"] = JsValue(clip.scenePath);
        root["entityId"] = JsValue(static_cast<uint64_t>(clip.entityId));
        root["fixedDt"] = JsValue(static_cast<double>(clip.fixedDt));
        const int total = clip.totalFrames > 0 ? clip.totalFrames : static_cast<int>(clip.frames.size());
        root["totalFrames"] = JsValue(total);

        if (clip.startState.hasStartState)
        {
            JsObject ss;
            ss["position"] = JsValue(MakeVec3(clip.startState.position));
            ss["yawDeg"] = JsValue(static_cast<double>(clip.startState.yawDeg));
            ss["grounded"] = JsValue(clip.startState.grounded);
            ss["speed"] = JsValue(static_cast<double>(clip.startState.speed));
            ss["verticalVelocity"] = JsValue(static_cast<double>(clip.startState.verticalVelocity));
            ss["crouch"] = JsValue(clip.startState.crouch);
            ss["weaponArmed"] = JsValue(clip.startState.weaponArmed);
            ss["gazeOrbitPhaseSec"] = JsValue(static_cast<double>(clip.startState.gazeOrbitPhaseSec));
            root["startState"] = JsValue(std::move(ss));
        }

        // Run-length encode contiguous equal input frames.
        JsArray inputsArr;
        size_t i = 0;
        while (i < clip.frames.size())
        {
            size_t j = i;
            while (j + 1 < clip.frames.size() && clip.frames[i].NearlyEquals(clip.frames[j + 1]))
            {
                ++j;
            }
            const ReplayInputFrame& rf = clip.frames[i];
            JsObject span;
            span["startFrame"] = JsValue(static_cast<int>(i));
            span["endFrame"] = JsValue(static_cast<int>(j));
            span["moveX"] = JsValue(static_cast<double>(rf.input.moveX));
            span["moveY"] = JsValue(static_cast<double>(rf.input.moveY));
            span["rawMoveX"] = JsValue(static_cast<double>(rf.rawMove.x));
            span["rawMoveY"] = JsValue(static_cast<double>(rf.rawMove.y));
            span["turn"] = JsValue(static_cast<double>(rf.input.turn));
            span["run"] = JsValue(rf.input.run);
            span["sprint"] = JsValue(rf.input.sprint);
            span["crouch"] = JsValue(rf.input.crouch);
            span["aim"] = JsValue(rf.input.aim);
            span["aimPitch"] = JsValue(static_cast<double>(rf.input.aimPitch));
            span["hasTargetYaw"] = JsValue(rf.input.hasTargetYaw);
            span["targetYawDeg"] = JsValue(static_cast<double>(rf.input.targetYawDeg));
            span["targetYawRateDeg"] = JsValue(static_cast<double>(rf.input.targetYawRateDeg));
            inputsArr.push_back(JsValue(std::move(span)));
            i = j + 1;
        }
        root["inputs"] = JsValue(std::move(inputsArr));

        JsArray cmdsArr;
        for (const ReplayCommandEvent& ev : clip.commands)
        {
            JsObject co;
            co["frame"] = JsValue(ev.frame);
            co["type"] = JsValue(std::string(CommandKindToString(ev.type)));
            if (!ev.montage.empty())
            {
                co["montage"] = JsValue(ev.montage);
            }
            cmdsArr.push_back(JsValue(std::move(co)));
        }
        root["commands"] = JsValue(std::move(cmdsArr));

        if (!clip.cameras.empty())
        {
            JsArray camsArr;
            for (const ReplayCameraPreset& cam : clip.cameras)
            {
                JsObject co;
                co["name"] = JsValue(cam.name);
                co["position"] = JsValue(MakeVec3(cam.position));
                co["yawDeg"] = JsValue(static_cast<double>(cam.yawDeg));
                co["pitchDeg"] = JsValue(static_cast<double>(cam.pitchDeg));
                co["fov"] = JsValue(static_cast<double>(cam.fov));
                co["frame"] = JsValue(cam.frame);
                camsArr.push_back(JsValue(std::move(co)));
            }
            root["cameras"] = JsValue(std::move(camsArr));
        }

        JsObject asrt;
        asrt["maxPosJumpCm"] = JsValue(static_cast<double>(clip.assertions.maxPosJumpCm));
        asrt["maxRotJumpDeg"] = JsValue(static_cast<double>(clip.assertions.maxRotJumpDeg));
        asrt["maxAbPosDiffCm"] = JsValue(static_cast<double>(clip.assertions.maxAbPosDiffCm));
        asrt["maxAbRotDiffDeg"] = JsValue(static_cast<double>(clip.assertions.maxAbRotDiffDeg));
        root["assertions"] = JsValue(std::move(asrt));

        std::ofstream os(path, std::ios::binary);
        if (!os)
        {
            outError = fmt::format("cannot open '{}' for writing", path);
            return false;
        }
        JsWriteToStream(JsValue(std::move(root)), os);
        os << "\n";
        if (!os.good())
        {
            outError = fmt::format("write error on '{}'", path);
            return false;
        }
        return true;
    }

    bool GhostReplaySystem::LoadReplayJson(const std::string& path, ReplayClip& outClip, std::string& outError)
    {
        std::ifstream is(path, std::ios::binary);
        if (!is)
        {
            outError = fmt::format("cannot open '{}'", path);
            return false;
        }
        JsParseError parseErr{};
        const JsValue val = JsParseStream(is, &parseErr);
        if (val.IsNull() || !val.IsObject())
        {
            outError = fmt::format("JSON parse error in '{}' (line {}, col {}): {}",
                                   path,
                                   parseErr.line,
                                   parseErr.column,
                                   parseErr.reason);
            return false;
        }

        const JsObject& root = val.GetJsObject();
        ReplayClip clip{};
        clip.version = ReadInt(root, "version", 1);
        clip.name = ReadString(root, "name", std::filesystem::path(path).stem().string());
        clip.scenePath = ReadString(root, "scene", "");
        clip.entityId = static_cast<EntityId>(ReadUInt64(root, "entityId", 1));
        clip.fixedDt = std::max(1.0f / 240.0f, ReadFloat(root, "fixedDt", 1.0f / 60.0f));
        clip.totalFrames = std::max(0, ReadInt(root, "totalFrames", 0));

        if (auto it = root.find("startState"); it != root.end() && it->second.IsObject())
        {
            const JsObject& ss = it->second.GetJsObject();
            clip.startState.hasStartState = true;
            clip.startState.position = ReadVec3(ss, "position", glm::vec3(0.0f));
            clip.startState.yawDeg = ReadFloat(ss, "yawDeg", 0.0f);
            clip.startState.grounded = ReadBool(ss, "grounded", true);
            clip.startState.speed = ReadFloat(ss, "speed", 0.0f);
            clip.startState.verticalVelocity = ReadFloat(ss, "verticalVelocity", 0.0f);
            clip.startState.crouch = ReadBool(ss, "crouch", false);
            clip.startState.weaponArmed = ReadBool(ss, "weaponArmed", false);
            clip.startState.gazeOrbitPhaseSec = ReadFloat(ss, "gazeOrbitPhaseSec", 0.0f);
        }

        int maxEndFrame = -1;
        if (auto it = root.find("inputs"); it != root.end() && it->second.IsArray())
        {
            const JsArray& arr = it->second.GetJsArray();
            for (const JsValue& elem : arr)
            {
                if (!elem.IsObject()) continue;
                const JsObject& span = elem.GetJsObject();
                const int sf = std::max(0, ReadInt(span, "startFrame", 0));
                const int ef = std::max(sf, ReadInt(span, "endFrame", sf));
                maxEndFrame = std::max(maxEndFrame, ef);
                if (static_cast<int>(clip.frames.size()) <= ef)
                {
                    clip.frames.resize(static_cast<size_t>(ef) + 1);
                }
                ReplayInputFrame rf{};
                rf.input.moveX = ReadFloat(span, "moveX", 0.0f);
                rf.input.moveY = ReadFloat(span, "moveY", 0.0f);
                rf.rawMove.x = ReadFloat(span, "rawMoveX", rf.input.moveX);
                rf.rawMove.y = ReadFloat(span, "rawMoveY", rf.input.moveY);
                rf.input.turn = ReadFloat(span, "turn", 0.0f);
                rf.input.run = ReadBool(span, "run", false);
                rf.input.sprint = ReadBool(span, "sprint", false);
                rf.input.crouch = ReadBool(span, "crouch", false);
                rf.input.aim = ReadBool(span, "aim", false);
                rf.input.aimPitch = ReadFloat(span, "aimPitch", 0.0f);
                rf.input.hasTargetYaw = ReadBool(span, "hasTargetYaw", false);
                rf.input.targetYawDeg = ReadFloat(span, "targetYawDeg", 0.0f);
                rf.input.targetYawRateDeg = ReadFloat(span, "targetYawRateDeg", 540.0f);
                for (int f = sf; f <= ef; ++f)
                {
                    clip.frames[static_cast<size_t>(f)] = rf;
                }
            }
        }

        if (clip.totalFrames <= 0)
        {
            clip.totalFrames = maxEndFrame + 1;
        }
        if (static_cast<int>(clip.frames.size()) < clip.totalFrames)
        {
            clip.frames.resize(static_cast<size_t>(clip.totalFrames));
        }

        if (auto it = root.find("commands"); it != root.end() && it->second.IsArray())
        {
            for (const JsValue& elem : it->second.GetJsArray())
            {
                if (!elem.IsObject()) continue;
                const JsObject& co = elem.GetJsObject();
                ReplayCommandKind kind = ReplayCommandKind::Jump;
                if (!StringToCommandKind(ReadString(co, "type", ""), kind))
                {
                    continue;
                }
                ReplayCommandEvent ev{};
                ev.frame = std::max(0, ReadInt(co, "frame", 0));
                ev.type = kind;
                ev.montage = ReadString(co, "montage", "");
                clip.commands.push_back(std::move(ev));
            }
        }

        if (auto it = root.find("cameras"); it != root.end() && it->second.IsArray())
        {
            for (const JsValue& elem : it->second.GetJsArray())
            {
                if (!elem.IsObject()) continue;
                const JsObject& co = elem.GetJsObject();
                ReplayCameraPreset cam{};
                cam.name = ReadString(co, "name", "cam");
                cam.position = ReadVec3(co, "position", glm::vec3(0.0f, 1.8f, 4.0f));
                cam.yawDeg = ReadFloat(co, "yawDeg", 0.0f);
                cam.pitchDeg = ReadFloat(co, "pitchDeg", -10.0f);
                cam.fov = ReadFloat(co, "fov", 55.0f);
                cam.frame = ReadInt(co, "frame", -1);
                clip.cameras.push_back(std::move(cam));
            }
        }

        if (auto it = root.find("assertions"); it != root.end() && it->second.IsObject())
        {
            const JsObject& asrt = it->second.GetJsObject();
            clip.assertions.maxPosJumpCm = ReadFloat(asrt, "maxPosJumpCm", -1.0f);
            clip.assertions.maxRotJumpDeg = ReadFloat(asrt, "maxRotJumpDeg", -1.0f);
            clip.assertions.maxAbPosDiffCm = ReadFloat(asrt, "maxAbPosDiffCm", -1.0f);
            clip.assertions.maxAbRotDiffDeg = ReadFloat(asrt, "maxAbRotDiffDeg", -1.0f);
        }

        outClip = std::move(clip);
        return true;
    }

    bool GhostReplaySystem::SavePosesBin(const std::string& path, const PoseTrack& track, std::string& outError)
    {
        try
        {
            const std::filesystem::path p(path);
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("create_directories failed: {}", e.what());
            return false;
        }

        std::ofstream os(path, std::ios::binary);
        if (!os)
        {
            outError = fmt::format("cannot open '{}' for writing", path);
            return false;
        }

        os.write(kPosesMagic, 4);
        WritePod(os, kPosesVersion);
        WritePod(os, track.fixedDt);
        const uint32_t boneCount = static_cast<uint32_t>(track.boneNames.size());
        const uint32_t frameCount = static_cast<uint32_t>(track.frames.size());
        WritePod(os, boneCount);
        WritePod(os, frameCount);

        for (const std::string& bn : track.boneNames)
        {
            WriteStr(os, bn);
        }

        for (const PoseFrameSnapshot& f : track.frames)
        {
            WritePod(os, f.frameIndex);
            WritePod(os, f.timeSec);
            WritePod(os, f.rootPosition);
            WritePod(os, f.rootYawDeg);
            WriteStr(os, f.stateName);

            const uint32_t nSkin = static_cast<uint32_t>(f.skinMatrices.size());
            const uint32_t nPos = static_cast<uint32_t>(f.boneWorldPos.size());
            const uint32_t nRot = static_cast<uint32_t>(f.boneWorldRot.size());
            WritePod(os, nSkin);
            if (nSkin > 0)
            {
                os.write(reinterpret_cast<const char*>(f.skinMatrices.data()), nSkin * sizeof(glm::mat4));
            }
            WritePod(os, nPos);
            if (nPos > 0)
            {
                os.write(reinterpret_cast<const char*>(f.boneWorldPos.data()), nPos * sizeof(glm::vec3));
            }
            WritePod(os, nRot);
            if (nRot > 0)
            {
                os.write(reinterpret_cast<const char*>(f.boneWorldRot.data()), nRot * sizeof(glm::quat));
            }
        }

        if (!os.good())
        {
            outError = fmt::format("write error on '{}'", path);
            return false;
        }
        return true;
    }

    bool GhostReplaySystem::LoadPosesBin(const std::string& path, PoseTrack& outTrack, std::string& outError)
    {
        std::ifstream is(path, std::ios::binary);
        if (!is)
        {
            outError = fmt::format("cannot open '{}'", path);
            return false;
        }

        char magic[4] = {};
        if (!is.read(magic, 4) || std::memcmp(magic, kPosesMagic, 4) != 0)
        {
            outError = fmt::format("'{}' is not a valid RGHP poses file", path);
            return false;
        }

        uint32_t version = 0;
        float fixedDt = 1.0f / 60.0f;
        uint32_t boneCount = 0;
        uint32_t frameCount = 0;
        if (!ReadPod(is, version) || version != kPosesVersion ||
            !ReadPod(is, fixedDt) || !ReadPod(is, boneCount) || !ReadPod(is, frameCount))
        {
            outError = fmt::format("corrupt header in '{}'", path);
            return false;
        }
        if (boneCount > 1024 || frameCount > 100000)
        {
            outError = fmt::format("implausible dimensions ({} bones, {} frames) in '{}'", boneCount, frameCount, path);
            return false;
        }

        PoseTrack track{};
        track.fixedDt = fixedDt;
        track.boneNames.resize(boneCount);
        for (uint32_t i = 0; i < boneCount; ++i)
        {
            if (!ReadStr(is, track.boneNames[i]))
            {
                outError = fmt::format("truncated bone name table in '{}'", path);
                return false;
            }
        }

        track.frames.resize(frameCount);
        for (uint32_t fi = 0; fi < frameCount; ++fi)
        {
            PoseFrameSnapshot& f = track.frames[fi];
            if (!ReadPod(is, f.frameIndex) || !ReadPod(is, f.timeSec) ||
                !ReadPod(is, f.rootPosition) || !ReadPod(is, f.rootYawDeg) ||
                !ReadStr(is, f.stateName))
            {
                outError = fmt::format("truncated frame {} header in '{}'", fi, path);
                return false;
            }
            uint32_t nSkin = 0, nPos = 0, nRot = 0;
            if (!ReadPod(is, nSkin) || nSkin > 1024)
            {
                outError = fmt::format("corrupt skin count at frame {}", fi);
                return false;
            }
            f.skinMatrices.resize(nSkin);
            if (nSkin > 0 && !is.read(reinterpret_cast<char*>(f.skinMatrices.data()), nSkin * sizeof(glm::mat4)))
            {
                outError = fmt::format("truncated skin matrices at frame {}", fi);
                return false;
            }
            if (!ReadPod(is, nPos) || nPos > 1024)
            {
                outError = fmt::format("corrupt pos count at frame {}", fi);
                return false;
            }
            f.boneWorldPos.resize(nPos);
            if (nPos > 0 && !is.read(reinterpret_cast<char*>(f.boneWorldPos.data()), nPos * sizeof(glm::vec3)))
            {
                outError = fmt::format("truncated bone positions at frame {}", fi);
                return false;
            }
            if (!ReadPod(is, nRot) || nRot > 1024)
            {
                outError = fmt::format("corrupt rot count at frame {}", fi);
                return false;
            }
            f.boneWorldRot.resize(nRot);
            if (nRot > 0 && !is.read(reinterpret_cast<char*>(f.boneWorldRot.data()), nRot * sizeof(glm::quat)))
            {
                outError = fmt::format("truncated bone rotations at frame {}", fi);
                return false;
            }
        }

        outTrack = std::move(track);
        return true;
    }

    bool GhostReplaySystem::SaveReportJson(const std::string& path,
                                           const ReplayAnalysisReport& report,
                                           std::string& outError)
    {
        try
        {
            const std::filesystem::path p(path);
            if (p.has_parent_path())
            {
                std::filesystem::create_directories(p.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("create_directories failed: {}", e.what());
            return false;
        }

        JsObject root;
        root["replayName"] = JsValue(report.replayName);
        root["framesSimulated"] = JsValue(report.framesSimulated);
        root["fixedDt"] = JsValue(static_cast<double>(report.fixedDt));
        root["boneCount"] = JsValue(report.boneCount);

        JsObject metrics;
        metrics["maxBonePosJumpCm"] = JsValue(static_cast<double>(report.maxBonePosJumpCm));
        metrics["maxBonePosJumpBone"] = JsValue(report.maxBonePosJumpBone);
        metrics["maxBonePosJumpFrame"] = JsValue(report.maxBonePosJumpFrame);
        metrics["maxBoneRotJumpDeg"] = JsValue(static_cast<double>(report.maxBoneRotJumpDeg));
        metrics["maxBoneRotJumpBone"] = JsValue(report.maxBoneRotJumpBone);
        metrics["maxBoneRotJumpFrame"] = JsValue(report.maxBoneRotJumpFrame);
        metrics["maxRootPosJumpCm"] = JsValue(static_cast<double>(report.maxRootPosJumpCm));
        metrics["rootTravelMeters"] = JsValue(static_cast<double>(report.rootTravelMeters));
        root["metrics"] = JsValue(std::move(metrics));

        JsObject ab;
        ab["enabled"] = JsValue(report.abEnabled);
        ab["comparedFrames"] = JsValue(report.abComparedFrames);
        ab["maxPosDiffCm"] = JsValue(static_cast<double>(report.abMaxPosDiffCm));
        ab["maxPosDiffBone"] = JsValue(report.abMaxPosDiffBone);
        ab["maxPosDiffFrame"] = JsValue(report.abMaxPosDiffFrame);
        ab["meanPosDiffCm"] = JsValue(static_cast<double>(report.abMeanPosDiffCm));
        ab["maxRotDiffDeg"] = JsValue(static_cast<double>(report.abMaxRotDiffDeg));
        ab["maxRotDiffBone"] = JsValue(report.abMaxRotDiffBone);
        ab["maxRotDiffFrame"] = JsValue(report.abMaxRotDiffFrame);
        root["abComparison"] = JsValue(std::move(ab));

        JsArray trans;
        for (const auto& [fr, st] : report.stateTransitions)
        {
            JsObject o;
            o["frame"] = JsValue(fr);
            o["state"] = JsValue(st);
            trans.push_back(JsValue(std::move(o)));
        }
        root["stateTransitions"] = JsValue(std::move(trans));

        root["assertionsPassed"] = JsValue(report.assertionsPassed);
        JsArray fails;
        for (const std::string& f : report.failedAssertions)
        {
            fails.push_back(JsValue(f));
        }
        root["failedAssertions"] = JsValue(std::move(fails));

        std::ofstream os(path, std::ios::binary);
        if (!os)
        {
            outError = fmt::format("cannot open '{}' for writing", path);
            return false;
        }
        JsWriteToStream(JsValue(std::move(root)), os);
        os << "\n";
        return os.good();
    }

    bool GhostReplaySystem::EncodePngSequenceToMp4(const std::string& framesDir,
                                                   int fps,
                                                   const std::string& outMp4Path,
                                                   std::string& outMessage)
    {
        try
        {
            const std::filesystem::path outP(outMp4Path);
            if (outP.has_parent_path())
            {
                std::filesystem::create_directories(outP.parent_path());
            }
        }
        catch (const std::exception& e)
        {
            outMessage = fmt::format("failed to create output dir: {}", e.what());
            return false;
        }

        const int safeFps = std::clamp(fps, 1, 120);
        const std::filesystem::path pattern = std::filesystem::path(framesDir) / "frame_%05d.png";
        // Ensure even width/height for yuv420p compatibility across all players.
        const std::string cmd = fmt::format(
                "ffmpeg -y -loglevel error -framerate {} -i \"{}\" -vf \"pad=ceil(iw/2)*2:ceil(ih/2)*2\" "
                "-c:v libx264 -pix_fmt yuv420p -crf 20 -movflags +faststart \"{}\"",
                safeFps,
                pattern.string(),
                outMp4Path);

        const int rc = std::system(cmd.c_str());
        if (rc != 0)
        {
            outMessage = fmt::format("ffmpeg failed (exit {}); PNG frames retained in '{}'", rc, framesDir);
            return false;
        }
        outMessage = fmt::format("Encoded MP4: '{}' ({} fps)", outMp4Path, safeFps);
        return true;
    }
} // namespace RAnimation
