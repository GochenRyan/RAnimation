#include <AnimGraph/HybridEvaluator.h>

#include <algorithm>
#include <cmath>

#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/GraphBaker.h>
#include <AnimGraph/GraphRunner.h>
#include <AnimGraph/HybridWork.h>
#include <MemStack/MemStack.h>
#include <Model/Model.h>

namespace RAnimation
{
    namespace
    {
        void PackGpuIkWork(AnimGraphInstance& instance,
                           const std::vector<GpuIKNodeVisit>& visits,
                           HybridWorkCpu& out)
        {
            out.hasGpuIk = false;
            out.gpuIk = GpuIKInstanceWork{};
            if (visits.empty())
            {
                return;
            }
            const Model* model = instance.GetModel();
            if (model == nullptr || !model->HasIKRig())
            {
                return;
            }
            IKTargetContext& ctx = instance.IKTargets();
            const IKRuntimeSettings* settings = ctx.settings;
            if (settings != nullptr && (!settings->enabled || !settings->enableBTierGpuIK))
            {
                return;
            }

            const IKRigAsset& rig = model->GetIKRig();
            const std::vector<Transform>& bind = model->GetBindPose();
            GpuIKInstanceWork& work = out.gpuIk;
            work.nodeCount = out.nodeCount;

            uint32_t twoBoneCount = 0;
            bool hasAim = false;
            bool pelvisApplied = false;
            float twistAlpha = 0.0f;

            for (const GpuIKNodeVisit& visit : visits)
            {
                if (visit.node == nullptr || visit.weight <= 1e-4f)
                {
                    continue;
                }

                if (const auto* ikNode = dynamic_cast<const IKChainNode*>(visit.node))
                {
                    if (twoBoneCount >= kGpuIkMaxTwoBone)
                    {
                        continue;
                    }
                    const IKChainDesc* chain = rig.FindChain(ikNode->ChainName);
                    if (chain == nullptr || !chain->enabled || chain->nodeIndices.size() < 3)
                    {
                        continue;
                    }
                    const bool isFootChain = (ikNode->ChainName == "LeftLeg" || ikNode->ChainName == "RightLeg");
                    if (isFootChain && settings != nullptr && !settings->enableFootIK)
                    {
                        continue;
                    }

                    const std::string targetKey = !ikNode->TargetName.empty() ? ikNode->TargetName : chain->targetName;
                    const IKTarget* target = ctx.FindTarget(targetKey);
                    if (target == nullptr || !target->active)
                    {
                        continue;
                    }

                    float effW = visit.weight * ikNode->Alpha * chain->weight * target->weight;
                    if (isFootChain && settings != nullptr)
                    {
                        effW *= settings->footWeight;
                    }
                    effW = std::clamp(effW, 0.0f, 1.0f);
                    if (effW <= 1e-4f)
                    {
                        continue;
                    }

                    const int32_t n0 = chain->nodeIndices[0];
                    const int32_t n1 = chain->nodeIndices[1];
                    const int32_t n2 = chain->nodeIndices[2];
                    if (n0 < 0 || n1 < 0 || n2 < 0 ||
                        static_cast<uint32_t>(n0) >= out.nodeCount ||
                        static_cast<uint32_t>(n1) >= out.nodeCount ||
                        static_cast<uint32_t>(n2) >= out.nodeCount)
                    {
                        continue;
                    }

                    // Pelvis offset driven by first active foot chain (independent of chain name or order)
                    if (isFootChain && !pelvisApplied && std::fabs(ctx.pelvisOffsetY) > 1e-5f)
                    {
                        const int32_t pelvisNode = rig.FindSemanticNode("pelvis");
                        if (pelvisNode >= 0 && static_cast<uint32_t>(pelvisNode) < out.nodeCount)
                        {
                            const float dy = ctx.pelvisOffsetY * std::clamp(ctx.pelvisOffsetWeight, 0.0f, 1.0f) * effW;
                            work.pelvisNode = static_cast<uint32_t>(pelvisNode);
                            work.pelvisOffsetModelAndFlags = glm::vec4(0.0f, dy, 0.0f, 1.0f);
                            pelvisApplied = true;
                        }
                    }

                    GpuIKTwoBoneCmd& cmd = work.twoBone[twoBoneCount++];
                    cmd.rootNode = static_cast<uint32_t>(n0);
                    cmd.midNode = static_cast<uint32_t>(n1);
                    cmd.endNode = static_cast<uint32_t>(n2);

                    const bool alignGround = isFootChain && target->hasGroundNormal;
                    cmd.flags = 1u | (alignGround ? 2u : 0u) | (target->additiveTerrainDelta ? 4u : 0u) | (target->hasPole ? 8u : 0u);

                    const glm::vec3 targetModel = target->additiveTerrainDelta
                                                          ? glm::vec3(0.0f,
                                                                      target->terrainDeltaY / std::max(ctx.instanceScale, 1e-4f),
                                                                      0.0f)
                                                          : glm::vec3(ctx.instanceWorldInv * glm::vec4(target->position, 1.0f));
                    cmd.targetModelAndWeight = glm::vec4(targetModel, effW);

                    glm::vec3 poleModel = chain->defaultPoleLocal;
                    if (target->hasPole)
                    {
                        // Store pole position in model space; GPU shader / CPU mirror computes polePosModel - pA.
                        poleModel = glm::vec3(ctx.instanceWorldInv * glm::vec4(target->polePosition, 1.0f));
                    }
                    const float softExt = (isFootChain && settings != nullptr) ? settings->softExtensionStart : chain->softExtensionStart;
                    cmd.poleModelAndSoftExt = glm::vec4(poleModel, softExt);

                    glm::vec3 normalModel(0.0f, 1.0f, 0.0f);
                    if (alignGround)
                    {
                        // Covector (normal) world->model transform is transpose(mat3(instanceWorld)).
                        const glm::vec3 nm = glm::transpose(glm::mat3(ctx.instanceWorld)) * target->groundNormal;
                        if (glm::length(nm) > 1e-4f)
                        {
                            normalModel = glm::normalize(nm);
                        }
                    }
                    const float maxPitchRad = settings != nullptr ? glm::radians(settings->maxFootPitchDeg) : 0.61f;
                    const float maxRollRad = settings != nullptr ? glm::radians(settings->maxFootRollDeg) : 0.349f;
                    const float liftThresh = settings != nullptr ? settings->footLiftThreshold : 0.14f;
                    cmd.groundNormalModelAndMaxPitch = glm::vec4(normalModel, maxPitchRad);
                    cmd.footUpLocalAndFootHeight = glm::vec4(rig.Metrics().footUpAxis, rig.Metrics().footHeightOffset);
                    cmd.footFwdLocalAndMaxRoll = glm::vec4(rig.Metrics().footForwardAxis, maxRollRad);
                    cmd.liftThresholdAndPad = glm::vec4(liftThresh, 0.0f, 0.0f, 0.0f);

                    IKSolverTelemetry tel;
                    tel.chainName = chain->name;
                    tel.solver = IKSolverType::TwoBone;
                    tel.iterations = 1;
                    tel.ranOnGpu = true;
                    tel.active = true;
                    ctx.telemetry.push_back(std::move(tel));
                }
                else if (const auto* lookNode = dynamic_cast<const LookAtNode*>(visit.node))
                {
                    if (hasAim || (settings != nullptr && !settings->enableLookAt))
                    {
                        continue;
                    }
                    const std::string chainKey = lookNode->ChainName.empty() ? "LookAt" : lookNode->ChainName;
                    const IKChainDesc* chain = rig.FindChain(chainKey);
                    if (chain == nullptr || !chain->enabled || chain->nodeIndices.empty())
                    {
                        continue;
                    }
                    const std::string targetKey = !lookNode->TargetName.empty() ? lookNode->TargetName : chain->targetName;
                    const IKTarget* target = ctx.FindTarget(targetKey);
                    if (target == nullptr || !target->active)
                    {
                        continue;
                    }

                    float effW = visit.weight * lookNode->Alpha * chain->weight * target->weight;
                    if (settings != nullptr)
                    {
                        effW *= settings->lookAtWeight;
                    }
                    effW = std::clamp(effW, 0.0f, 1.0f);
                    if (effW <= 1e-4f)
                    {
                        continue;
                    }

                    uint32_t cnt = 0;
                    for (size_t i = 0; i < chain->nodeIndices.size() && cnt < kGpuIkMaxAimNodes; ++i)
                    {
                        const int32_t idx = chain->nodeIndices[i];
                        if (idx < 0 || static_cast<uint32_t>(idx) >= out.nodeCount)
                        {
                            continue;
                        }
                        work.aim.nodes[static_cast<int>(cnt)] = static_cast<uint32_t>(idx);
                        work.aim.weights[static_cast<int>(cnt)] =
                                (i < chain->boneWeights.size()) ? chain->boneWeights[i] : (1.0f / static_cast<float>(chain->nodeIndices.size()));
                        ++cnt;
                    }
                    if (cnt == 0)
                    {
                        continue;
                    }
                    work.aim.nodeCount = cnt;
                    const glm::vec3 targetModel = glm::vec3(ctx.instanceWorldInv * glm::vec4(target->position, 1.0f));
                    work.aim.targetModelAndWeight = glm::vec4(targetModel, effW);

                    const float clampDeg = settings != nullptr ? settings->maxHeadAngleDeg : chain->clampAngleDeg;
                    const float deadZoneDeg = settings != nullptr ? settings->deadZoneDeg : chain->deadZoneDeg;
                    const float fadeOutDeg = settings != nullptr ? settings->fadeOutAngleDeg : chain->fadeOutAngleDeg;
                    work.aim.fadeOutRad = glm::radians(std::max(clampDeg + 5.0f, fadeOutDeg));
                    work.aim.aimAxisAndClampRad = glm::vec4(chain->aimAxis, glm::radians(clampDeg));
                    work.aim.upAxisAndDeadZoneRad = glm::vec4(chain->upAxis, glm::radians(deadZoneDeg));
                    hasAim = true;

                    IKSolverTelemetry tel;
                    tel.chainName = chain->name;
                    tel.solver = IKSolverType::Aim;
                    tel.iterations = 1;
                    tel.ranOnGpu = true;
                    tel.active = true;
                    ctx.telemetry.push_back(std::move(tel));
                }
                else if (const auto* twistNode = dynamic_cast<const TwistSolverNode*>(visit.node))
                {
                    if (settings == nullptr || settings->enableTwist)
                    {
                        const float effTwistAlpha = std::clamp(visit.weight * twistNode->Alpha, 0.0f, 1.0f);
                        twistAlpha = std::max(twistAlpha, effTwistAlpha);
                    }
                }
            }

            if (twoBoneCount == 0 && !hasAim)
            {
                // No GPU IK altered the pose; baked .trstex already carries exact Twist for clip blends.
                return;
            }

            if (twistAlpha > 1e-4f)
            {
                uint32_t twistCount = 0;
                for (const IKTwistDriver& d : rig.TwistDrivers())
                {
                    if (twistCount >= kGpuIkMaxTwist)
                    {
                        break;
                    }
                    if (d.drivenNode < 0 || d.sourceNode < 0 ||
                        static_cast<uint32_t>(d.drivenNode) >= out.nodeCount ||
                        static_cast<uint32_t>(d.sourceNode) >= out.nodeCount ||
                        static_cast<size_t>(d.drivenNode) >= bind.size() ||
                        static_cast<size_t>(d.sourceNode) >= bind.size())
                    {
                        continue;
                    }
                    GpuIKTwistCmd& tc = work.twist[twistCount++];
                    tc.drivenNode = static_cast<uint32_t>(d.drivenNode);
                    tc.sourceNode = static_cast<uint32_t>(d.sourceNode);
                    tc.active = 1u;
                    tc.ratio = d.ratio;
                    tc.twistAxisAndAlpha = glm::vec4(d.twistAxis, twistAlpha);
                    const glm::quat rs = bind[static_cast<size_t>(d.sourceNode)].R;
                    const glm::quat rd = bind[static_cast<size_t>(d.drivenNode)].R;
                    tc.restSourceRot = glm::vec4(rs.x, rs.y, rs.z, rs.w);
                    tc.restDrivenRot = glm::vec4(rd.x, rd.y, rd.z, rd.w);
                }
            }

            out.hasGpuIk = true;
        }
    } // namespace

    HybridEvaluator::HybridEvaluator(AnimGraphInstance& instance) : mInstance(instance)
    {
        if (mInstance.Baked() == nullptr)
        {
            mError = "graph is not baked";
            return;
        }
        // Static limits are known from the plan alone; term count is checked every frame (weights move).
        std::vector<HybridSample> probe;
        std::vector<float> probeRows;
        std::string err;
        if (!BuildHybridSamples(mInstance, probe, probeRows, err))
        {
            mError = err;
            return;
        }
        NormalizeHybrid(probe);
        const int probeRowCount = mInstance.NodeCount() > 0 ? static_cast<int>(probeRows.size() / mInstance.NodeCount()) : 0;
        if (!CheckHybridLimits(mInstance.Plan(),
                               probe,
                               static_cast<int>(kMaxTermsPerWork),
                               static_cast<int>(kMaxSlotsPerWork),
                               err,
                               probeRowCount,
                               static_cast<int>(kMaxMaskRowsPerWork)))
        {
            mError = err;
        }
    }

    void HybridEvaluator::Tick(float deltaTime, HybridWorkCpu& out)
    {
        out.Clear();
        out.nodeCount = mInstance.NodeCount();
        if (!Usable())
        {
            return;
        }

        // Pass 1 (whole graph): advance clocks and weights. Pass 1b: produce the cached poses.
        GraphRunner::Update(mInstance, deltaTime);
        GraphRunner::DrainCachedPoses(mInstance);

        // Pass 2 (CPU half only): evaluate every seam producer into its upload slot. Slots are allocated in
        // plan order so local slot s == plan.SlotSourceNodeIds[s].
        const ExecPlan& plan = mInstance.Plan();
        for (int producer : plan.SlotSourceNodeIds)
        {
            Pose pose;
            pose.bones = out.AllocateSlot();
            pose.count = out.nodeCount;
            GraphRunner::EvaluateNode(mInstance, producer, pose);
        }

        // GPU half: flatten to weighted terms using the nodes' current state.
        std::vector<GpuIKNodeVisit> ikVisits;
        std::string err;
        if (!BuildHybridSamples(mInstance, mSamples, out.maskRows, err, &ikVisits))
        {
            mError = err;
            out.Clear();
            return;
        }
        NormalizeHybrid(mSamples);
        out.maskRowCount = out.nodeCount > 0 ? static_cast<uint32_t>(out.maskRows.size() / out.nodeCount) : 0u;
        if (!CheckHybridLimits(plan,
                               mSamples,
                               static_cast<int>(kMaxTermsPerWork),
                               static_cast<int>(kMaxSlotsPerWork),
                               err,
                               static_cast<int>(out.maskRowCount),
                               static_cast<int>(kMaxMaskRowsPerWork)))
        {
            mError = err;
            out.Clear();
            return;
        }
        int bindRefSlot = -1;
        for (const HybridSample& s : mSamples)
        {
            if (!s.bExternal && s.Index < 0 && s.Channel == 2u)
            {
                // Unconnected AdditiveBlend.Ref: supply model bind pose via a local slot (zero CPU pose eval).
                if (bindRefSlot < 0)
                {
                    bindRefSlot = static_cast<int>(out.slotCount);
                    Transform* dst = out.AllocateSlot();
                    const Model* model = mInstance.GetModel();
                    if (model != nullptr)
                    {
                        const std::vector<Transform>& bind = model->GetBindPose();
                        for (uint32_t n = 0; n < out.nodeCount; ++n)
                        {
                            dst[n] = n < bind.size() ? bind[n] : Transform{};
                        }
                    }
                    else
                    {
                        for (uint32_t n = 0; n < out.nodeCount; ++n)
                        {
                            dst[n] = Transform{};
                        }
                    }
                }
                out.terms.push_back({true, static_cast<uint32_t>(bindRefSlot), 0.0f, s.Weight, s.MaskRow, s.Channel});
                continue;
            }
            out.terms.push_back({s.bExternal, static_cast<uint32_t>(s.Index), s.TimeSec, s.Weight, s.MaskRow, s.Channel});
        }
        mLastSlotCount = out.slotCount;
        PackGpuIkWork(mInstance, ikVisits, out);
    }

    CostModel HybridEvaluator::Cost() const
    {
        CostModel cost;
        const Model* model = mInstance.GetModel();
        if (model != nullptr && model->IsTrsTexReady())
        {
            cost.ResidentBytes = model->GetTrsTexCpu().TexelBytes();
        }
        const size_t uploadedSlots = std::max<size_t>(mLastSlotCount, static_cast<size_t>(mInstance.Plan().NumUploadSlots));
        cost.SlotUploadBytes = uploadedSlots * mInstance.NodeCount() * 48u;
        cost.CpuPosesPerFrame = static_cast<size_t>(mInstance.Plan().NumUploadSlots);
        cost.GpuTerms = mSamples.size();
        return cost;
    }
} // namespace RAnimation
