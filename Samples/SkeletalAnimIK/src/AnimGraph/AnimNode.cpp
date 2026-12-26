#include <AnimGraph/AnimNode.h>

#include <AnimGraph/BoneMask.h>

#include <algorithm>
#include <array>
#include <cmath>

#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/PoseBlend.h>
#include <IK/HandReach.h>
#include <IK/IKMath.h>
#include <IK/IKSolvers.h>
#include <MemStack/MemStack.h>
#include <Model/ClipSampling.h>
#include <Model/Model.h>

namespace RAnimation
{
    namespace
    {
        void FillBindPose(const PoseContext& C)
        {
            const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;
            if (model == nullptr)
            {
                return;
            }
            const std::vector<Transform>& bind = model->GetBindPose();
            for (uint32_t i = 0; i < C.OutPose.count && i < bind.size(); ++i)
            {
                C.OutPose.bones[i] = bind[i];
            }
        }
    } // namespace

    // ---- Root -------------------------------------------------------------------------------------------

    void Root::Update_AnyThread(const UpdateContext& C)
    {
        Result.Update(C);
    }

    void Root::Evaluate_AnyThread(PoseContext& C)
    {
        Result.Evaluate(C);
    }

    // ---- ClipPlayer -------------------------------------------------------------------------------------

    void ClipPlayer::Initialize_AnyThread(const InitContext& C)
    {
        Clip = nullptr;
        const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;
        if (model != nullptr && ClipIndex >= 0 && static_cast<size_t>(ClipIndex) < model->GetAnimClips().size())
        {
            Clip = model->GetAnimClips()[static_cast<size_t>(ClipIndex)].get();
        }
    }

    float ClipPlayer::DurationSec() const
    {
        return Clip != nullptr ? ClipDurationSeconds(*Clip) : 0.0f;
    }

    void ClipPlayer::NormalizeTime()
    {
        const float duration = DurationSec();
        if (duration <= 0.0f)
        {
            Time = 0.0f;
            return;
        }
        if (bLooping)
        {
            Time = std::fmod(Time, duration);
            if (Time < 0.0f)
            {
                Time += duration;
            }
        }
        else
        {
            Time = std::clamp(Time, 0.0f, duration);
        }
    }

    void ClipPlayer::Update_AnyThread(const UpdateContext& C)
    {
        Time += C.DeltaTime * PlayRate;
        NormalizeTime();
    }

    void ClipPlayer::Evaluate_AnyThread(PoseContext& C)
    {
        const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;
        if (model == nullptr || Clip == nullptr)
        {
            FillBindPose(C);
            return;
        }
        SampleClipPose(model->GetBindPose(),
                       *Clip,
                       model->GetChannelToNodeTable(static_cast<size_t>(ClipIndex)),
                       ClipSecondsToFrames(*Clip, Time),
                       C.OutPose.bones);
    }

    // ---- TwoWayBlend ------------------------------------------------------------------------------------

    void TwoWayBlend::Initialize_AnyThread(const InitContext& C)
    {
        A.Initialize(C);
        B.Initialize(C);
    }

    void TwoWayBlend::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        A.CacheBones(C);
        B.CacheBones(C);
    }

    void TwoWayBlend::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        outLinks.push_back(&A);
        outLinks.push_back(&B);
    }

    void TwoWayBlend::Update_AnyThread(const UpdateContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        // Update always propagates, even at weight 0, so hidden branches keep advancing their clocks.
        A.Update(C.FractionalWeight(1.0f - alpha));
        B.Update(C.FractionalWeight(alpha));
    }

    void TwoWayBlend::Evaluate_AnyThread(PoseContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        if (alpha <= kSmallestRelevantWeight)
        {
            A.Evaluate(C);
            return;
        }
        if (1.0f - alpha <= kSmallestRelevantWeight)
        {
            B.Evaluate(C);
            return;
        }
        PoseContext a = C.Child();
        PoseContext b = C.Child();
        A.Evaluate(a);
        B.Evaluate(b);
        BlendPoses(a.OutPose, b.OutPose, alpha, C.OutPose);
    }

    // ---- BlendSpace1D -----------------------------------------------------------------------------------

    void BlendSpace1D::Initialize_AnyThread(const InitContext& C)
    {
        for (Sample& s : Samples)
        {
            s.Link.Initialize(C);
        }
    }

    void BlendSpace1D::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        for (Sample& s : Samples)
        {
            s.Link.CacheBones(C);
        }
    }

    void BlendSpace1D::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        for (Sample& s : Samples)
        {
            outLinks.push_back(&s.Link);
        }
    }

    void BlendSpace1D::Resolve(int& OutLow, int& OutHigh, float& OutFrac) const
    {
        OutLow = OutHigh = 0;
        OutFrac = 0.0f;
        if (Samples.empty())
        {
            OutLow = OutHigh = -1;
            return;
        }
        const int last = static_cast<int>(Samples.size()) - 1;
        if (Input <= Samples.front().Position)
        {
            return;
        }
        if (Input >= Samples[static_cast<size_t>(last)].Position)
        {
            OutLow = OutHigh = last;
            return;
        }
        for (int i = 0; i < last; ++i)
        {
            const float p0 = Samples[static_cast<size_t>(i)].Position;
            const float p1 = Samples[static_cast<size_t>(i) + 1].Position;
            if (Input >= p0 && Input <= p1)
            {
                OutLow = i;
                OutHigh = i + 1;
                OutFrac = p1 > p0 ? (Input - p0) / (p1 - p0) : 0.0f;
                return;
            }
        }
    }

    void BlendSpace1D::Update_AnyThread(const UpdateContext& C)
    {
        int low, high;
        float frac;
        Resolve(low, high, frac);
        for (int i = 0; i < static_cast<int>(Samples.size()); ++i)
        {
            float w = 0.0f;
            if (i == low)
            {
                w += 1.0f - frac;
            }
            if (i == high)
            {
                w += frac;
            }
            Samples[static_cast<size_t>(i)].Link.Update(C.FractionalWeight(w));
        }
    }

    void BlendSpace1D::Evaluate_AnyThread(PoseContext& C)
    {
        int low, high;
        float frac;
        Resolve(low, high, frac);
        if (low < 0)
        {
            FillBindPose(C);
            return;
        }
        if (low == high || frac <= TwoWayBlend::kSmallestRelevantWeight)
        {
            Samples[static_cast<size_t>(low)].Link.Evaluate(C);
            return;
        }
        if (1.0f - frac <= TwoWayBlend::kSmallestRelevantWeight)
        {
            Samples[static_cast<size_t>(high)].Link.Evaluate(C);
            return;
        }
        PoseContext a = C.Child();
        PoseContext b = C.Child();
        Samples[static_cast<size_t>(low)].Link.Evaluate(a);
        Samples[static_cast<size_t>(high)].Link.Evaluate(b);
        BlendPoses(a.OutPose, b.OutPose, frac, C.OutPose);
    }

    // ---- AnimSlot -----------------------------------------------------------------------------------

    void AnimSlot::Initialize_AnyThread(const InitContext& C)
    {
        Base.Initialize(C);
        mInstance = C.Instance;
        Playing.clear();
    }

    bool AnimSlot::Play(const MontageDesc& request, const Model& model)
    {
        MontageDesc desc = request;
        if (desc.clipIndex < 0)
        {
            desc.clipIndex = model.FindClipIndex(desc.clipName);
        }
        if (desc.clipIndex < 0 || static_cast<size_t>(desc.clipIndex) >= model.GetAnimClips().size())
        {
            return false;
        }
        desc.durationSec = ClipDurationSeconds(*model.GetAnimClips()[static_cast<size_t>(desc.clipIndex)]);
        return StartMontage(Playing, desc);
    }

    void AnimSlot::Stop(float blendOutSec)
    {
        for (MontagePlayback& p : Playing)
        {
            p.Stop(blendOutSec);
        }
        std::erase_if(Playing, [](const MontagePlayback& p) { return p.Finished(); });
    }

    bool AnimSlot::IsBlendingOut() const
    {
        const MontagePlayback* current = Current();
        return current != nullptr && current->BlendingOut();
    }

    const MontagePlayback* AnimSlot::Current() const
    {
        for (auto it = Playing.rbegin(); it != Playing.rend(); ++it)
        {
            if (!it->Finished())
            {
                return &*it;
            }
        }
        return nullptr;
    }

    float AnimSlot::MontageWeight() const
    {
        float sum = 0.0f;
        for (const MontagePlayback& p : Playing)
        {
            sum += p.Weight();
        }
        return std::min(1.0f, sum);
    }

    void AnimSlot::Update_AnyThread(const UpdateContext& C)
    {
        mCrossed.clear();
        for (MontagePlayback& p : Playing)
        {
            p.Advance(C.DeltaTime, &mCrossed);
        }
        Playing.erase(std::remove_if(Playing.begin(), Playing.end(), [](const MontagePlayback& p) { return p.Finished(); }),
                      Playing.end());
        if (mInstance != nullptr)
        {
            for (const std::string& name : mCrossed)
            {
                mInstance->DispatchNotify(SlotName, name);
            }
        }
        Base.Update(C.FractionalWeight(1.0f - MontageWeight()));
    }

    void AnimSlot::Evaluate_AnyThread(PoseContext& C)
    {
        const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;
        const float montageWeight = MontageWeight();
        if (model == nullptr || montageWeight <= TwoWayBlend::kSmallestRelevantWeight)
        {
            Base.Evaluate(C);
            return;
        }
        PoseAccumulator acc(C.OutPose);
        const float baseWeight = 1.0f - montageWeight;
        if (baseWeight > TwoWayBlend::kSmallestRelevantWeight && Base.IsLinked())
        {
            PoseContext base = C.Child();
            Base.Evaluate(base);
            acc.Add(base.OutPose, baseWeight);
        }
        for (const MontagePlayback& p : Playing)
        {
            if (p.Weight() <= TwoWayBlend::kSmallestRelevantWeight)
            {
                continue;
            }
            const AnimClip& clip = *model->GetAnimClips()[static_cast<size_t>(p.Desc().clipIndex)];
            PoseContext child = C.Child();
            SampleClipPose(model->GetBindPose(),
                           clip,
                           model->GetChannelToNodeTable(static_cast<size_t>(p.Desc().clipIndex)),
                           ClipSecondsToFrames(clip, p.Time()),
                           child.OutPose.bones);
            if (p.Desc().consumeRootMotion && clip.HasRootMotion())
            {
                const int32_t rootNode = model->HasIKRig() ? model->GetIKRig().FindSemanticNode("root") : model->FindNodeIndex("root");
                if (rootNode >= 0 && static_cast<uint32_t>(rootNode) < child.OutPose.count &&
                    static_cast<size_t>(rootNode) < model->GetBindPose().size())
                {
                    child.OutPose.bones[rootNode].T = model->GetBindPose()[static_cast<size_t>(rootNode)].T;
                    child.OutPose.bones[rootNode].R = model->GetBindPose()[static_cast<size_t>(rootNode)].R;
                }
            }
            acc.Add(child.OutPose, p.Weight());
        }
        acc.Finish();
    }

    // ---- BlendSpace2D -------------------------------------------------------------------------------

    void BlendSpace2D::Initialize_AnyThread(const InitContext& C)
    {
        for (Sample& s : Samples)
        {
            s.Link.Initialize(C);
        }
    }

    void BlendSpace2D::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        for (Sample& s : Samples)
        {
            s.Link.CacheBones(C);
        }
    }

    void BlendSpace2D::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        for (Sample& s : Samples)
        {
            outLinks.push_back(&s.Link);
        }
    }

    int BlendSpace2D::Resolve(GridWeight out[4]) const
    {
        std::vector<GridSample> positions;
        positions.reserve(Samples.size());
        for (const Sample& s : Samples)
        {
            positions.push_back(s.Position);
        }
        return ResolvePolarGrid(positions, InputX, InputY, bWrapX, WrapPeriod, out);
    }

    void BlendSpace2D::Update_AnyThread(const UpdateContext& C)
    {
        GridWeight weights[4];
        const int count = Resolve(weights);
        for (int i = 0; i < static_cast<int>(Samples.size()); ++i)
        {
            float w = 0.0f;
            for (int k = 0; k < count; ++k)
            {
                if (weights[k].index == i)
                {
                    w += weights[k].weight;
                }
            }
            Samples[static_cast<size_t>(i)].Link.Update(C.FractionalWeight(w));
        }
    }

    void BlendSpace2D::Evaluate_AnyThread(PoseContext& C)
    {
        GridWeight weights[4];
        int count = Resolve(weights);
        // drop samples that are unconnected or negligible
        int live = 0;
        for (int k = 0; k < count; ++k)
        {
            if (weights[k].weight > TwoWayBlend::kSmallestRelevantWeight && weights[k].index >= 0 &&
                static_cast<size_t>(weights[k].index) < Samples.size() && Samples[static_cast<size_t>(weights[k].index)].Link.IsLinked())
            {
                weights[live++] = weights[k];
            }
        }
        count = live;
        if (count == 0)
        {
            FillBindPose(C);
            return;
        }
        if (count == 1)
        {
            Samples[static_cast<size_t>(weights[0].index)].Link.Evaluate(C);
            return;
        }
        PoseAccumulator acc(C.OutPose);
        for (int k = 0; k < count; ++k)
        {
            PoseContext child = C.Child();
            Samples[static_cast<size_t>(weights[k].index)].Link.Evaluate(child);
            acc.Add(child.OutPose, weights[k].weight);
        }
        acc.Finish();
    }

    // ---- CrossfadeSelect ---------------------------------------------------------------------------

    void CrossfadeSelect::Initialize_AnyThread(const InitContext& C)
    {
        for (PoseLink& link : Inputs)
        {
            link.Initialize(C);
        }
        mTracker.Clear();
        mStarted = false;
        mSettled = true;
        mApplyIdleMirror = (C.Instance != nullptr && C.Instance->FindNode("LocoSelect") == this);
    }

    void CrossfadeSelect::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        for (PoseLink& link : Inputs)
        {
            link.CacheBones(C);
        }
    }

    void CrossfadeSelect::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        for (PoseLink& link : Inputs)
        {
            outLinks.push_back(&link);
        }
    }

    int CrossfadeSelect::FindInput(std::string_view name) const
    {
        for (size_t i = 0; i < InputNames.size() && i < Inputs.size(); ++i)
        {
            if (!name.empty() && InputNames[i] == name)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void CrossfadeSelect::RewindClips(AnimNode* node, int depth)
    {
        if (node == nullptr || depth > 64)
        {
            return;
        }
        if (auto* clip = dynamic_cast<ClipPlayer*>(node))
        {
            clip->Time = 0.0f;
        }
        std::vector<PoseLink*> links;
        node->GatherLinks(links);
        for (PoseLink* link : links)
        {
            RewindClips(link->LinkedNode, depth + 1);
        }
    }

    bool CrossfadeSelect::ClipsDone(const AnimNode* node, int depth, bool& sawOneShot)
    {
        if (node == nullptr || depth > 64)
        {
            return true;
        }
        if (const auto* clip = dynamic_cast<const ClipPlayer*>(node))
        {
            if (clip->bLooping)
            {
                return true;
            }
            sawOneShot = true;
            return clip->Time >= clip->DurationSec() - 1e-4f;
        }
        std::vector<PoseLink*> links;
        const_cast<AnimNode*>(node)->GatherLinks(links);
        bool done = true;
        for (PoseLink* link : links)
        {
            done = ClipsDone(link->LinkedNode, depth + 1, sawOneShot) && done;
        }
        return done;
    }

    bool CrossfadeSelect::SetActive(int index, bool restart)
    {
        if (index < 0 || static_cast<size_t>(index) >= Inputs.size())
        {
            return false;
        }
        if (restart)
        {
            RewindClips(Inputs[static_cast<size_t>(index)].LinkedNode, 0);
        }
        ActiveIndex = index;
        mTracker.SetActive(index, /*seedFull*/ !mStarted);
        mSettled = false;
        return true;
    }

    bool CrossfadeSelect::SetActiveByName(std::string_view name, bool restart)
    {
        const int index = FindInput(name);
        return index >= 0 && SetActive(index, restart);
    }

    bool CrossfadeSelect::IsActiveDone() const
    {
        if (ActiveIndex < 0 || static_cast<size_t>(ActiveIndex) >= Inputs.size())
        {
            return false;
        }
        bool sawOneShot = false;
        const bool done = ClipsDone(Inputs[static_cast<size_t>(ActiveIndex)].LinkedNode, 0, sawOneShot);
        return sawOneShot && done; // a branch of looping clips never completes
    }

    void CrossfadeSelect::Update_AnyThread(const UpdateContext& C)
    {
        const int count = static_cast<int>(Inputs.size());
        const int wanted = count > 0 ? std::clamp(ActiveIndex, 0, count - 1) : -1;
        if (!mStarted)
        {
            // First update: the authored input is in play at full weight, no fade from nothing.
            mTracker.SetActive(wanted, /*seedFull*/ true);
            mStarted = true;
        }
        else if (wanted != mTracker.Active())
        {
            mTracker.SetActive(wanted, false); // parameter edited directly (editor / controller)
        }
        mSettled = mTracker.Step(C.DeltaTime, BlendTimeSec);
        // Every input keeps its clock running; weight 0 for the ones not in play.
        for (int i = 0; i < count; ++i)
        {
            Inputs[static_cast<size_t>(i)].Update(C.FractionalWeight(mTracker.WeightOf(i)));
        }
    }

    void CrossfadeSelect::Evaluate_AnyThread(PoseContext& C)
    {
        const auto& layers = mTracker.Layers();
        std::vector<const CrossfadeTracker::Layer*> live;
        for (const auto& l : layers)
        {
            if (l.weight > TwoWayBlend::kSmallestRelevantWeight && l.index >= 0 &&
                static_cast<size_t>(l.index) < Inputs.size() && Inputs[static_cast<size_t>(l.index)].IsLinked())
            {
                live.push_back(&l);
            }
        }
        if (live.empty())
        {
            // Nothing in play yet (Evaluate before the first Update): the authored input, or bind pose.
            if (ActiveIndex >= 0 && static_cast<size_t>(ActiveIndex) < Inputs.size() &&
                Inputs[static_cast<size_t>(ActiveIndex)].IsLinked())
            {
                Inputs[static_cast<size_t>(ActiveIndex)].Evaluate(C);
            }
            else
            {
                FillBindPose(C);
            }
        }
        else if (live.size() == 1)
        {
            Inputs[static_cast<size_t>(live.front()->index)].Evaluate(C);
        }
        else
        {
            // Weighted sum with the same conventions as the kernel: hemisphere alignment towards the first
            // term, then per-node renormalisation by the total weight.
            PoseAccumulator acc(C.OutPose);
            for (const auto* l : live)
            {
                PoseContext child = C.Child();
                Inputs[static_cast<size_t>(l->index)].Evaluate(child);
                acc.Add(child.OutPose, l->weight);
            }
            acc.Finish();
        }

        // Apply runtime Idle stance mirroring strictly on the base locomotion pose (LocoSelect) BEFORE
        // UpperBodyLayer / RightArmLayer / RightHandFingersLayer / FullBody slots blend on top, so right-handed
        // pickups, armed aiming, and full-body montages are never mirrored onto the left arm.
        if (mApplyIdleMirror && C.Instance != nullptr)
        {
            const Model* model = C.Instance->GetModel();
            IKTargetContext& ctx = C.Instance->IKTargets();
            if (model != nullptr && !ctx.idleMirrorAppliedThisFrame)
            {
                if (ctx.settings != nullptr && ctx.settings->enableIdleStanceMirror && ctx.idleMirrorAlpha > 1e-3f)
                {
                    ApplyPoseMirrorX(*model, C.OutPose, ctx.idleMirrorAlpha);
                }
                ctx.idleMirrorAppliedThisFrame = true;
            }
        }
    }

    // ---- LayeredBlend ------------------------------------------------------------------------------

    void LayeredBlend::Initialize_AnyThread(const InitContext& C)
    {
        Base.Initialize(C);
        Layer.Initialize(C);
        Mask.clear();
        const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;
        if (model != nullptr)
        {
            Mask = BuildBoneMask(model->GetNodeParentIndices(), model->FindNodeIndex(MaskRoot), BlendDepth);
        }
    }

    void LayeredBlend::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        Base.CacheBones(C);
        Layer.CacheBones(C);
    }

    void LayeredBlend::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        outLinks.push_back(&Base);
        outLinks.push_back(&Layer);
    }

    void LayeredBlend::Update_AnyThread(const UpdateContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        // The base always shows through where the mask is 0, so it keeps the full weight; the layer
        // carries Alpha. Hidden layers keep advancing their clocks (weight 0 still updates).
        Base.Update(C);
        Layer.Update(C.FractionalWeight(alpha));
    }

    void LayeredBlend::Evaluate_AnyThread(PoseContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        if (alpha <= TwoWayBlend::kSmallestRelevantWeight || Mask.size() != C.OutPose.count || !Layer.IsLinked())
        {
            Base.Evaluate(C);
            return;
        }
        PoseContext base = C.Child();
        PoseContext layer = C.Child();
        Base.Evaluate(base);
        Layer.Evaluate(layer);
        for (uint32_t n = 0; n < C.OutPose.count; ++n)
        {
            C.OutPose[n] = BlendTransform(base.OutPose[n], layer.OutPose[n], alpha * Mask[n]);
        }
    }

    // ---- AdditiveBlend ----------------------------------------------------------------------------------

    void AdditiveBlend::Initialize_AnyThread(const InitContext& C)
    {
        Base.Initialize(C);
        Additive.Initialize(C);
        if (Ref.IsLinked())
        {
            Ref.Initialize(C);
        }
    }

    void AdditiveBlend::CacheBones_AnyThread(const CacheBonesContext& C)
    {
        Base.CacheBones(C);
        Additive.CacheBones(C);
        if (Ref.IsLinked())
        {
            Ref.CacheBones(C);
        }
    }

    void AdditiveBlend::GatherLinks(std::vector<PoseLink*>& outLinks)
    {
        outLinks.push_back(&Base);
        outLinks.push_back(&Additive);
        outLinks.push_back(&Ref);
    }

    void AdditiveBlend::Update_AnyThread(const UpdateContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        Base.Update(C);
        Additive.Update(C.FractionalWeight(alpha));
        if (Ref.IsLinked())
        {
            Ref.Update(C.FractionalWeight(alpha));
        }
    }

    void AdditiveBlend::Evaluate_AnyThread(PoseContext& C)
    {
        const float alpha = std::clamp(Alpha, 0.0f, 1.0f);
        if (alpha <= TwoWayBlend::kSmallestRelevantWeight || !Additive.IsLinked())
        {
            Base.Evaluate(C);
            return;
        }

        PoseContext baseCtx = C.Child();
        PoseContext addCtx = C.Child();
        PoseContext refCtx = C.Child();
        Base.Evaluate(baseCtx);
        Additive.Evaluate(addCtx);
        if (Ref.IsLinked())
        {
            Ref.Evaluate(refCtx);
        }
        else
        {
            FillBindPose(refCtx);
        }

        const uint32_t count = C.OutPose.count;
        const Model* model = C.Instance != nullptr ? C.Instance->GetModel() : nullptr;

        if (!bMeshSpace || model == nullptr || model->GetNodeParentIndices().size() < count)
        {
            // Local Space Additive: out = base * slerp(I, inv(ref) * add, alpha)
            for (uint32_t i = 0; i < count; ++i)
            {
                const Transform& b = baseCtx.OutPose[i];
                const Transform& a = addCtx.OutPose[i];
                const Transform& r = refCtx.OutPose[i];

                Transform out;
                out.T = b.T + (a.T - r.T) * alpha;
                const glm::vec3 safeRefS = glm::max(r.S, glm::vec3(1e-4f));
                out.S = b.S * glm::mix(glm::vec3(1.0f), a.S / safeRefS, alpha);

                glm::quat deltaR = glm::normalize(glm::inverse(glm::normalize(r.R)) * glm::normalize(a.R));
                if (deltaR.w < 0.0f)
                {
                    deltaR = -deltaR;
                }
                const glm::quat scaledDelta = glm::normalize(glm::slerp(glm::quat(1.0f, 0.0f, 0.0f, 0.0f), deltaR, alpha));
                out.R = glm::normalize(glm::normalize(b.R) * scaledDelta);
                C.OutPose[i] = out;
            }
            return;
        }

        // Mesh Space Additive: apply rotation delta in model space so torso yaw preserves aim orientation.
        const std::vector<int32_t>& parents = model->GetNodeParentIndices();
        std::vector<glm::quat> qBaseGlob(count);
        std::vector<glm::quat> qAddGlob(count);
        std::vector<glm::quat> qRefGlob(count);
        std::vector<glm::quat> qOutGlob(count);

        for (uint32_t i = 0; i < count; ++i)
        {
            const int32_t p = parents[i];
            const bool hasP = (p >= 0 && static_cast<uint32_t>(p) < i);
            const Transform& b = baseCtx.OutPose[i];
            const Transform& a = addCtx.OutPose[i];
            const Transform& r = refCtx.OutPose[i];

            qBaseGlob[i] = hasP ? glm::normalize(qBaseGlob[static_cast<size_t>(p)] * glm::normalize(b.R)) : glm::normalize(b.R);
            qAddGlob[i] = hasP ? glm::normalize(qAddGlob[static_cast<size_t>(p)] * glm::normalize(a.R)) : glm::normalize(a.R);
            qRefGlob[i] = hasP ? glm::normalize(qRefGlob[static_cast<size_t>(p)] * glm::normalize(r.R)) : glm::normalize(r.R);

            glm::quat deltaMesh = glm::normalize(qAddGlob[i] * glm::inverse(qRefGlob[i]));
            if (deltaMesh.w < 0.0f)
            {
                deltaMesh = -deltaMesh;
            }
            const glm::quat scaledMesh = glm::normalize(glm::slerp(glm::quat(1.0f, 0.0f, 0.0f, 0.0f), deltaMesh, alpha));
            qOutGlob[i] = glm::normalize(scaledMesh * qBaseGlob[i]);

            Transform out;
            out.T = b.T + (a.T - r.T) * alpha;
            const glm::vec3 safeRefS = glm::max(r.S, glm::vec3(1e-4f));
            out.S = b.S * glm::mix(glm::vec3(1.0f), a.S / safeRefS, alpha);
            out.R = hasP ? glm::normalize(glm::inverse(qOutGlob[static_cast<size_t>(p)]) * qOutGlob[i]) : qOutGlob[i];
            C.OutPose[i] = out;
        }
    }

    // ---- SaveCachedPose / UseCachedPose -----------------------------------------------------------------

    void SaveCachedPose::Initialize_AnyThread(const InitContext& C)
    {
        Source.Initialize(C);
        bCacheValid = false;
    }

    void SaveCachedPose::Update_AnyThread(const UpdateContext& C)
    {
        bCacheValid = false;
        Source.Update(C);
    }

    void SaveCachedPose::EvaluateCache(AnimGraphInstance& Instance)
    {
        Cached.resize(Instance.NodeCount());
        Pose p;
        p.bones = Cached.data();
        p.count = static_cast<uint32_t>(Cached.size());
        PoseContext ctx(&Instance, Instance.Stack(), p);
        ctx.SetNodeId(NodeId);
        Source.Evaluate(ctx);
        bCacheValid = true;
    }

    void SaveCachedPose::Evaluate_AnyThread(PoseContext& C)
    {
        if (!bCacheValid && C.Instance != nullptr)
        {
            EvaluateCache(*C.Instance);
        }
        Pose cached;
        cached.bones = Cached.data();
        cached.count = static_cast<uint32_t>(Cached.size());
        CopyPose(cached, C.OutPose);
    }

    void UseCachedPose::Evaluate_AnyThread(PoseContext& C)
    {
        if (Source == nullptr)
        {
            FillBindPose(C);
            return;
        }
        Source->Evaluate_AnyThread(C);
    }

    // ---- IK Nodes (CPU A-tier evaluation) ---------------------------------------------------------------

    void IKChainNode::Evaluate_AnyThread(PoseContext& C)
    {
        Source.Evaluate(C);
        if (C.Instance == nullptr || Alpha <= 1e-4f)
        {
            return;
        }
        const Model* model = C.Instance->GetModel();
        if (model == nullptr || !model->HasIKRig())
        {
            return;
        }
        IKTargetContext& ctx = C.Instance->IKTargets();
        const IKRigAsset& rig = model->GetIKRig();
        const IKRuntimeSettings* settings = ctx.settings;
        const bool isLimbChain =
                (ChainName == "LeftLeg" || ChainName == "RightLeg" || ChainName == "LeftArm" || ChainName == "RightArm");

        // Fallback idle stance mirroring for standalone graphs without a LocoSelect node:
        // never mirror if any upper-body / arm / finger / full-body slot montage is active.
        if (isLimbChain && !ctx.idleMirrorAppliedThisFrame)
        {
            bool anySlotActive = false;
            for (const char* s : {"UpperBody", "RightArm", "RightHandFingers", "FullBody"})
            {
                if (const AnimSlot* sl = C.Instance->FindSlot(s); sl != nullptr && !sl->IsIdle())
                {
                    anySlotActive = true;
                    break;
                }
            }
            if (!anySlotActive && settings != nullptr && settings->enableIdleStanceMirror && ctx.idleMirrorAlpha > 1e-3f)
            {
                ApplyPoseMirrorX(*model, C.OutPose, ctx.idleMirrorAlpha);
            }
            ctx.idleMirrorAppliedThisFrame = true;
        }

        // Capture clean Pre-IK foot/ball positions once per frame BEFORE pelvis shift, FullBodyIK, or leg IK
        // executes (and even when Foot IK is temporarily disabled so re-enabling never reads stale coordinates).
        if (isLimbChain && !ctx.preIKFootCapturedThisFrame && C.OutPose.bones != nullptr)
        {
            std::vector<glm::mat4> preGlobals;
            ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), C.OutPose, preGlobals);
            auto readNodePos = [&](const char* sem, glm::vec3& outPos)
            {
                const int32_t idx = rig.FindSemanticNode(sem);
                if (idx >= 0 && static_cast<size_t>(idx) < preGlobals.size())
                {
                    outPos = glm::vec3(preGlobals[static_cast<size_t>(idx)][3]);
                }
            };
            readNodePos("foot_l", ctx.preIKFootLModel);
            readNodePos("ball_l", ctx.preIKBallLModel);
            readNodePos("foot_r", ctx.preIKFootRModel);
            readNodePos("ball_r", ctx.preIKBallRModel);
            readNodePos("hand_l", ctx.preIKHandLModel);
            readNodePos("hand_r", ctx.preIKHandRModel);
            readNodePos("upperarm_l", ctx.preIKUpperArmLModel);
            readNodePos("upperarm_r", ctx.preIKUpperArmRModel);
            readNodePos("thigh_l", ctx.preIKThighLModel);
            readNodePos("thigh_r", ctx.preIKThighRModel);
            ctx.preIKFootCapturedThisFrame = true;
            ctx.hasPreIKFootSample = true;
        }

        if (ctx.capturePreIKPose && ctx.preIKPoseSnapshot.empty() && C.OutPose.bones != nullptr)
        {
            ctx.preIKPoseSnapshot.assign(C.OutPose.bones, C.OutPose.bones + C.OutPose.count);
        }
        if (settings != nullptr && !settings->enabled)
        {
            return;
        }

        auto applyDistalToeRoll = [&](const char* ballSemantic, float toeRollRad, float rollWeight)
        {
            if (settings == nullptr || !settings->enableToeRoll || std::fabs(toeRollRad) <= 1e-4f || rollWeight <= 1e-4f)
            {
                return;
            }
            const int32_t ballNode = rig.FindSemanticNode(ballSemantic);
            if (ballNode >= 0 && static_cast<uint32_t>(ballNode) < C.OutPose.count)
            {
                const IKJointLimit* ballLim = rig.FindLimitForNode(ballNode);
                const glm::vec3 hingeAx = (ballLim != nullptr && glm::length(ballLim->hingeAxis) > 1e-4f)
                                                  ? glm::normalize(ballLim->hingeAxis)
                                                  : glm::vec3(1.0f, 0.0f, 0.0f);
                const float wClamped = std::clamp(rollWeight, 0.0f, 1.0f);
                glm::quat qBallNew = glm::normalize(C.OutPose.bones[ballNode].R * glm::angleAxis(toeRollRad * wClamped, hingeAx));
                if (ballLim != nullptr)
                {
                    qBallNew = ClampJointRotation(model->GetBindPose()[static_cast<size_t>(ballNode)].R, qBallNew, *ballLim, nullptr);
                }
                C.OutPose.bones[ballNode].R = qBallNew;
            }
        };

        // Iter 3 (Decision 1A): when Full-Body Multi-Effector IK is active on A-tier, run the unified
        // PBIK / JacobianDLS solve on the first limb chain visited (BEFORE LookAtNode and TwistSolverNode)
        // so pelvis, spine & all active limbs solve together without overwriting LookAt gaze rotations.
        if (ctx.enableFullBodySolver && isLimbChain)
        {
            if (!ctx.fullBodySolvedThisFrame)
            {
                IKSolverTelemetry fbTel = SolveFullBodyIK(*model, rig, ctx, C.OutPose, ctx.fullBodySolver, 1.0f);
                ctx.fullBodySolvedThisFrame = true;
                if (ctx.forcePelvisDrop && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
                {
                    ctx.pelvisOffsetApplied = true;
                    ctx.appliedPelvisDy = ctx.pelvisOffsetY;
                }
                // Stage 4 (Decision 4C-1): also apply distal ball_l/r toe roll after FullBodyIK leg solve.
                if (settings != nullptr && settings->enableFootIK)
                {
                    const float footW = std::clamp(settings->footWeight, 0.0f, 1.0f);
                    for (const auto& [legName, ballSem] : std::array<std::pair<const char*, const char*>, 2>{
                                 {{"LeftLeg", "ball_l"}, {"RightLeg", "ball_r"}}})
                    {
                        if (const IKChainDesc* legCh = rig.FindChain(legName); legCh != nullptr && legCh->enabled)
                        {
                            if (const IKTarget* legT = ctx.FindTarget(legCh->targetName); legT != nullptr && legT->active)
                            {
                                applyDistalToeRoll(ballSem, legT->toeRollRad, legT->weight * legCh->weight * footW);
                            }
                        }
                    }
                }
                if (ctx.openPalmAlphaL > 1e-3f)
                {
                    ApplyOpenPalmFingers(*model, rig, false, ctx.openPalmAlphaL, C.OutPose);
                }
                if (ctx.openPalmAlphaR > 1e-3f)
                {
                    ApplyOpenPalmFingers(*model, rig, true, ctx.openPalmAlphaR, C.OutPose);
                }
                if (fbTel.active)
                {
                    ctx.telemetry.push_back(std::move(fbTel));
                }
            }
            return;
        }

        const IKChainDesc* chain = rig.FindChain(ChainName);
        if (chain == nullptr || !chain->enabled)
        {
            return;
        }

        const bool isFootChain = (ChainName == "LeftLeg" || ChainName == "RightLeg");

        // Forced pelvis drop (e.g. FullBodyIK_Seat): apply even if Foot IK is disabled or ungrounded.
        if (isFootChain && ctx.forcePelvisDrop && !ctx.pelvisOffsetApplied && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
        {
            const int32_t pelvisNode = rig.FindSemanticNode("pelvis");
            if (pelvisNode >= 0 && static_cast<uint32_t>(pelvisNode) < C.OutPose.count)
            {
                std::vector<glm::mat4> globals;
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), C.OutPose, globals);
                const int32_t pIdx = model->GetNodeParentIndices()[static_cast<size_t>(pelvisNode)];
                const glm::mat4 parentMat =
                        (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                const float dy = ctx.pelvisOffsetY;
                const glm::vec3 localDelta = glm::vec3(glm::inverse(parentMat) * glm::vec4(0.0f, dy, 0.0f, 0.0f));
                C.OutPose.bones[pelvisNode].T += localDelta;
                ctx.pelvisOffsetApplied = true;
                ctx.appliedPelvisDy = dy;
            }
        }

        float effAlpha = std::clamp(Alpha, 0.0f, 1.0f);
        if (isFootChain && settings != nullptr)
        {
            if (!settings->enableFootIK)
            {
                return;
            }
            effAlpha *= std::clamp(settings->footWeight, 0.0f, 1.0f);
        }
        if (effAlpha <= 1e-4f)
        {
            return;
        }

        const std::string targetKey = !TargetName.empty() ? TargetName : chain->targetName;
        const IKTarget* target = ctx.FindTarget(targetKey);
        if (target == nullptr || !target->active)
        {
            return;
        }

        IKTarget effTarget = *target;
        effTarget.weight *= effAlpha;

        // Apply smoothed Foot IK pelvis offset once before the first active leg chain solve,
        // regardless of graph node ordering or whether LeftLeg is disabled / zero-weighted.
        float appliedPelvisDy = ctx.pelvisOffsetApplied ? ctx.appliedPelvisDy : 0.0f;
        const int32_t pelvisNode = rig.FindSemanticNode("pelvis");
        const float effFootWeight = std::clamp(effTarget.weight * chain->weight, 0.0f, 1.0f);
        if (isFootChain && !ctx.pelvisOffsetApplied && effFootWeight > 1e-4f && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
        {
            if (pelvisNode >= 0 && static_cast<uint32_t>(pelvisNode) < C.OutPose.count)
            {
                std::vector<glm::mat4> globals;
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), C.OutPose, globals);
                const int32_t pIdx = model->GetNodeParentIndices()[static_cast<size_t>(pelvisNode)];
                const glm::mat4 parentMat =
                        (pIdx >= 0 && static_cast<size_t>(pIdx) < globals.size()) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
                appliedPelvisDy = ctx.pelvisOffsetY * std::clamp(ctx.pelvisOffsetWeight, 0.0f, 1.0f) * effFootWeight;
                const glm::vec3 localDelta = glm::vec3(glm::inverse(parentMat) * glm::vec4(0.0f, appliedPelvisDy, 0.0f, 0.0f));
                C.OutPose.bones[pelvisNode].T += localDelta;
                ctx.pelvisOffsetApplied = true;
                ctx.appliedPelvisDy = appliedPelvisDy;
            }
        }

        if (effTarget.additiveTerrainDelta && !chain->nodeIndices.empty())
        {
            const int32_t endNode = chain->nodeIndices.back();
            if (endNode >= 0 && static_cast<uint32_t>(endNode) < C.OutPose.count)
            {
                std::vector<glm::mat4> globals;
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), C.OutPose, globals);
                const glm::vec3 pEndShifted = glm::vec3(globals[static_cast<size_t>(endNode)][3]);
                const glm::vec3 pEndAnim = pEndShifted - glm::vec3(0.0f, appliedPelvisDy, 0.0f);
                const float invScale = ctx.instanceScale > 1e-4f ? (1.0f / ctx.instanceScale) : 1.0f;
                const float deltaModelY = effTarget.terrainDeltaY * invScale;
                const glm::vec3 deltaModelXZ = glm::vec3(ctx.instanceWorldInv * glm::vec4(effTarget.terrainOffsetXZ, 0.0f));
                const glm::vec3 targetModel = pEndAnim + glm::vec3(deltaModelXZ.x, deltaModelY, deltaModelXZ.z);
                effTarget.position = glm::vec3(ctx.instanceWorld * glm::vec4(targetModel, 1.0f));
                // Smoothly fade ground-normal alignment as the foot lifts in mid-stride (Decision 2A:
                // eliminates the 40-58 deg/frame ankle pop caused by a hard liftThresh cliff).
                const float liftThresh = std::max(0.01f, settings != nullptr ? settings->footLiftThreshold : 0.14f);
                const float footLift = std::max(0.0f, pEndAnim.y - rig.Metrics().footHeightOffset);
                const float liftLo = 0.25f * liftThresh;
                const float tLift = std::clamp((footLift - liftLo) / std::max(1e-4f, liftThresh - liftLo), 0.0f, 1.0f);
                const float normalFade = 1.0f - tLift * tLift * (3.0f - 2.0f * tLift);
                effTarget.groundNormalWeight *= normalFade;
                if (effTarget.groundNormalWeight <= 1e-4f)
                {
                    effTarget.hasGroundNormal = false;
                }
            }
        }

        IKChainDesc effChain = *chain;
        if (!SolverOverride.empty())
        {
            effChain.solver = ParseIKSolverType(SolverOverride);
        }
        if (isFootChain && settings != nullptr)
        {
            effChain.softExtensionStart = settings->softExtensionStart;
        }

        const bool alignGround = isFootChain && effTarget.hasGroundNormal;
        const float maxPitchRad = settings != nullptr ? glm::radians(settings->maxFootPitchDeg) : 0.61f;
        const float maxRollRad = settings != nullptr ? glm::radians(settings->maxFootRollDeg) : 0.349f;

        if (effTarget.space != IKTargetSpace::World)
        {
            effTarget = ResolveIKTargetToWorld(*model, rig, C.OutPose, ctx, effTarget);
        }

        if ((ChainName == "LeftArm" || ChainName == "RightArm") && ctx.clavicleFollowWeight > 1e-4f)
        {
            ApplyClavicleFollow(*model,
                                rig,
                                ChainName == "RightArm",
                                effTarget,
                                ctx.instanceWorldInv,
                                ctx.clavicleFollowWeight,
                                22.0f,
                                C.OutPose);
        }

        IKSolverTelemetry tel = SolveChainIK(
                *model, rig, effChain, effTarget, ctx.instanceWorldInv, C.OutPose, alignGround, maxPitchRad, maxRollRad);

        // Station 05 Wall Brace / Shimmy: smoothly open flat palm fingers after LeftArm/RightArm solve.
        if (ChainName == "LeftArm" && ctx.openPalmAlphaL > 1e-3f)
        {
            ApplyOpenPalmFingers(*model, rig, false, ctx.openPalmAlphaL, C.OutPose);
        }
        else if (ChainName == "RightArm" && ctx.openPalmAlphaR > 1e-3f)
        {
            ApplyOpenPalmFingers(*model, rig, true, ctx.openPalmAlphaR, C.OutPose);
        }

        // Stage 4 (Decision 4C-1): Distal leaf ball_l/r toe roll after ankle solve (zero upstream feedback).
        if (isFootChain)
        {
            applyDistalToeRoll(ChainName == "LeftLeg" ? "ball_l" : "ball_r",
                               effTarget.toeRollRad,
                               effTarget.weight * effChain.weight);
        }

        ctx.telemetry.push_back(std::move(tel));
    }

    void LookAtNode::Evaluate_AnyThread(PoseContext& C)
    {
        Source.Evaluate(C);
        if (C.Instance == nullptr || Alpha <= 1e-4f)
        {
            return;
        }
        const Model* model = C.Instance->GetModel();
        if (model == nullptr || !model->HasIKRig())
        {
            return;
        }
        IKTargetContext& ctx = C.Instance->IKTargets();
        if (ctx.capturePreIKPose && ctx.preIKPoseSnapshot.empty() && C.OutPose.bones != nullptr)
        {
            ctx.preIKPoseSnapshot.assign(C.OutPose.bones, C.OutPose.bones + C.OutPose.count);
        }
        const IKRuntimeSettings* settings = ctx.settings;
        if (settings != nullptr && (!settings->enabled || !settings->enableLookAt))
        {
            return;
        }

        const IKRigAsset& rig = model->GetIKRig();
        const std::string chainKey = ChainName.empty() ? "LookAt" : ChainName;
        const IKChainDesc* chain = rig.FindChain(chainKey);
        if (chain == nullptr || !chain->enabled)
        {
            return;
        }

        const std::string targetKey = !TargetName.empty() ? TargetName : chain->targetName;
        const IKTarget* target = ctx.FindTarget(targetKey);
        if (target == nullptr || !target->active)
        {
            return;
        }

        float effAlpha = std::clamp(Alpha, 0.0f, 1.0f);
        IKChainDesc effChain = *chain;
        if (settings != nullptr)
        {
            effAlpha *= std::clamp(settings->lookAtWeight, 0.0f, 1.0f);
            effChain.clampAngleDeg = settings->maxHeadAngleDeg;
            effChain.deadZoneDeg = settings->deadZoneDeg;
            effChain.fadeOutAngleDeg = settings->fadeOutAngleDeg;
        }
        if (effAlpha <= 1e-4f)
        {
            return;
        }

        IKTarget effTarget = *target;
        effTarget.weight *= effAlpha;

        IKSolverTelemetry tel = SolveAimIK(*model, rig, effChain, effTarget, ctx.instanceWorldInv, C.OutPose);
        ctx.telemetry.push_back(std::move(tel));
    }

    void FullBodyIKNode::Evaluate_AnyThread(PoseContext& C)
    {
        Source.Evaluate(C);
        if (C.Instance == nullptr || Alpha <= 1e-4f)
        {
            return;
        }
        const Model* model = C.Instance->GetModel();
        if (model == nullptr || !model->HasIKRig())
        {
            return;
        }
        IKTargetContext& ctx = C.Instance->IKTargets();
        if (ctx.capturePreIKPose && ctx.preIKPoseSnapshot.empty() && C.OutPose.bones != nullptr)
        {
            ctx.preIKPoseSnapshot.assign(C.OutPose.bones, C.OutPose.bones + C.OutPose.count);
        }
        if (ctx.settings != nullptr && !ctx.settings->enabled)
        {
            return;
        }
        const IKRigAsset& rig = model->GetIKRig();
        // Multi-effector Full-Body solve when ChainName is empty or "FullBody" (Iter 3).
        // Explicit FullBodyIKNode instances evaluate independently without setting ctx.fullBodySolvedThisFrame
        // so multi-branch AnimGraphs with blended FullBodyIKNodes do not suppress sibling branches.
        if (ChainName.empty() || ChainName == "FullBody")
        {
            const IKSolverType solverOv = SolverOverride.empty() ? IKSolverType::Count : ParseIKSolverType(SolverOverride);
            IKSolverTelemetry tel = SolveFullBodyIK(*model, rig, ctx, C.OutPose, solverOv, Alpha);
            if (tel.active)
            {
                ctx.telemetry.push_back(std::move(tel));
            }
            return;
        }
        const IKChainDesc* chain = rig.FindChain(ChainName);
        if (chain == nullptr || !chain->enabled)
        {
            return;
        }
        const IKTarget* target = ctx.FindTarget(chain->targetName);
        if (target == nullptr || !target->active)
        {
            return;
        }
        IKChainDesc effChain = *chain;
        if (!SolverOverride.empty())
        {
            effChain.solver = ParseIKSolverType(SolverOverride);
        }
        IKTarget effTarget = *target;
        effTarget.weight *= std::clamp(Alpha, 0.0f, 1.0f);
        if (effTarget.space != IKTargetSpace::World)
        {
            effTarget = ResolveIKTargetToWorld(*model, rig, C.OutPose, ctx, effTarget);
        }
        IKSolverTelemetry tel = SolveChainIK(*model, rig, effChain, effTarget, ctx.instanceWorldInv, C.OutPose);
        ctx.telemetry.push_back(std::move(tel));
    }

    void TwistSolverNode::Evaluate_AnyThread(PoseContext& C)
    {
        Source.Evaluate(C);
        if (C.Instance == nullptr || Alpha <= 1e-4f)
        {
            return;
        }
        const Model* model = C.Instance->GetModel();
        if (model == nullptr || !model->HasIKRig())
        {
            return;
        }
        IKTargetContext& ctx = C.Instance->IKTargets();
        if (ctx.capturePreIKPose && ctx.preIKPoseSnapshot.empty() && C.OutPose.bones != nullptr)
        {
            ctx.preIKPoseSnapshot.assign(C.OutPose.bones, C.OutPose.bones + C.OutPose.count);
        }
        if (ctx.settings != nullptr && !ctx.settings->enabled)
        {
            return;
        }
        // Fallback for custom AnimGraphs without limb IKChainNodes: run Full-Body IK before procedural Twist.
        if (ctx.enableFullBodySolver && !ctx.fullBodySolvedThisFrame)
        {
            IKSolverTelemetry fbTel = SolveFullBodyIK(*model, model->GetIKRig(), ctx, C.OutPose, ctx.fullBodySolver, 1.0f);
            ctx.fullBodySolvedThisFrame = true;
            if (ctx.forcePelvisDrop && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
            {
                ctx.pelvisOffsetApplied = true;
                ctx.appliedPelvisDy = ctx.pelvisOffsetY;
            }
            if (fbTel.active)
            {
                ctx.telemetry.push_back(std::move(fbTel));
            }
        }
        if (ctx.settings != nullptr && !ctx.settings->enableTwist)
        {
            return;
        }
        ApplyProceduralTwist(*model, model->GetIKRig(), C.OutPose, std::clamp(Alpha, 0.0f, 1.0f));
    }
} // namespace RAnimation
