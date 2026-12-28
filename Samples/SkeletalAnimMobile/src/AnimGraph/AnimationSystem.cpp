#include <AnimGraph/AnimationSystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include <AnimGraph/AnimGraphInstance.h>
#include <Model/AnimClip.h>
#include <Model/ClipSampling.h>
#include <Model/InstanceSettings.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    EvalMode AnimationSystem::EffectiveMode(const Model& model, EvalMode requested)
    {
        // Both copies are needed: the CPU one (baked file loaded and fingerprint-matched) and the GPU one
        // (upload may be refused, e.g. a texture above the device limit).
        if (EvalModeUsesTrsTexture(requested) && (!model.IsTrsTexReady() || !model.TrsTexGpu().IsReady()))
        {
            return EvalMode::PerCharacter;
        }
        return requested;
    }

    int AnimationSystem::TrackBucket(float phase, int phases)
    {
        phases = std::max(1, phases);
        const float p = phase - std::floor(phase); // [0,1)
        return std::min(static_cast<int>(p * static_cast<float>(phases)), phases - 1);
    }

    int AnimationSystem::TrackIndexFor(const InstanceSettings& settings, int phases)
    {
        return static_cast<int>(settings.mAnimClipNr) * std::max(1, phases) + TrackBucket(settings.mAnimPhase, phases);
    }

    float AnimationSystem::TrackClipTimeSec(const AnimClip& clip, int bucket, int phases, float globalTimeSec)
    {
        const float duration = ClipDurationSeconds(clip);
        if (duration <= 0.0f)
        {
            return 0.0f;
        }
        phases = std::max(1, phases);
        // Tracks always loop: a frozen track would make every bucket collapse onto the same last row.
        const float t = std::fmod(globalTimeSec + static_cast<float>(bucket) / static_cast<float>(phases) * duration, duration);
        return t < 0.0f ? t + duration : t;
    }

    void AnimationSystem::Update(float deltaTime, ModelAndInstanceData& scene)
    {
        const auto t0 = std::chrono::steady_clock::now();
        mStats = Stats{};

        scene.miTrackGlobalTimeSec += deltaTime;
        const int phases = std::max(1, scene.miTrackPhases);

        for (const std::shared_ptr<ModelInstance>& instance : scene.miModelInstances)
        {
            if (!instance)
            {
                continue;
            }
            std::shared_ptr<Model> model = instance->GetModel();
            if (!model || !model->HasAnimations() || model->GetAnimClips().empty())
            {
                continue;
            }

            // Per-instance tier decided by TierScheduler (with .trstex capability safety check).
            const EvalMode mode = EffectiveMode(*model, instance->GetEffectiveEvalMode());
            instance->SetEffectiveEvalMode(mode);

            if (mode == EvalMode::Tracks)
            {
                // No per-instance graph work: the drawn pose is the track's clip at the track's time.
                const int clip = std::min<int>(static_cast<int>(instance->GetEffectiveTrackClip()),
                                               static_cast<int>(model->GetAnimClips().size()) - 1);
                const int bucket = TrackBucket(instance->GetEffectiveTrackPhase(), phases);
                const float timeSec = TrackClipTimeSec(*model->GetAnimClips()[static_cast<size_t>(clip)], bucket, phases, scene.miTrackGlobalTimeSec);
                instance->SetTrackPoseSource(clip, timeSec);
                ++mStats.instancesTracked;
                continue;
            }

            AnimGraphInstance* graph = instance->EnsureGraph(mode, scene.miTrackGlobalTimeSec);
            if (graph == nullptr)
            {
                ++mStats.instancesFailed;
                continue;
            }
            graph->Tick(deltaTime);

            if (EvalModeIsCpuAuthoritative(mode))
            {
                // Single-pass CPU-authoritative pose: move the freshly evaluated slot directly into
                // mCpuPose (zero copy) and mark it clean so CollisionSystem, Camera, and
                // HybridEvalComputePass all reuse the exact same pose without re-evaluating.
                if (graph->Work().slotCount == 1 && graph->Work().slotData.size() == model->GetNodeList().size())
                {
                    instance->MutableCpuPose().swap(graph->Work().slotData);
                    // Keep graph->Work() internally consistent now that its slot payload was moved out.
                    graph->Work().slotCount = 0;
                    graph->Work().slotData.clear();
                    graph->Work().terms.clear();
                    instance->MarkCpuPoseClean();
                    mStats.slotTransforms += instance->MutableCpuPose().size();
                }
                else
                {
                    instance->MarkCpuPoseDirty();
                }
            }
            else
            {
                // GPU-authoritative (tier B): do not compute mCpuPose; mark dirty so only --verify can ask.
                instance->MarkCpuPoseDirty();
                mStats.slotTransforms += graph->Work().slotData.size();
            }

            ++mStats.instancesTicked;
            mStats.updateVisits += graph->NumUpdateVisits;
            mStats.evaluateVisits += graph->NumEvaluateVisits;
            mStats.terms += graph->Work().terms.size();
        }

        mStats.cpuMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();

        scene.miAnimStats.instancesTicked = mStats.instancesTicked;
        scene.miAnimStats.instancesTracked = mStats.instancesTracked;
        scene.miAnimStats.instancesFailed = mStats.instancesFailed;
        scene.miAnimStats.updateVisits = mStats.updateVisits;
        scene.miAnimStats.evaluateVisits = mStats.evaluateVisits;
        scene.miAnimStats.slotTransforms = mStats.slotTransforms;
        scene.miAnimStats.terms = mStats.terms;
        scene.miAnimStats.cpuMs = mStats.cpuMs;
    }
} // namespace RAnimation
