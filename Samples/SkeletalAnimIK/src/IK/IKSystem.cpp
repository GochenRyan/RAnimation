#include <IK/IKSystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimationSystem.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>
#include <Tools/Camera.h>

namespace RAnimation
{
    namespace
    {
        void DrawCross(DebugLineList& out, const glm::vec3& p, float r, const glm::vec3& color)
        {
            out.Line(p - glm::vec3(r, 0, 0), p + glm::vec3(r, 0, 0), color);
            out.Line(p - glm::vec3(0, r, 0), p + glm::vec3(0, r, 0), color);
            out.Line(p - glm::vec3(0, 0, r), p + glm::vec3(0, 0, r), color);
        }

        void DrawDiamond(DebugLineList& out, const glm::vec3& p, float r, const glm::vec3& color)
        {
            const glm::vec3 px = p + glm::vec3(r, 0, 0);
            const glm::vec3 nx = p - glm::vec3(r, 0, 0);
            const glm::vec3 py = p + glm::vec3(0, r, 0);
            const glm::vec3 ny = p - glm::vec3(0, r, 0);
            const glm::vec3 pz = p + glm::vec3(0, 0, r);
            const glm::vec3 nz = p - glm::vec3(0, 0, r);
            out.Line(py, px, color); out.Line(py, nx, color); out.Line(py, pz, color); out.Line(py, nz, color);
            out.Line(ny, px, color); out.Line(ny, nx, color); out.Line(ny, pz, color); out.Line(ny, nz, color);
            out.Line(px, pz, color); out.Line(pz, nx, color); out.Line(nx, nz, color); out.Line(nz, px, color);
        }

        void DrawArc(DebugLineList& out,
                     const glm::vec3& center,
                     const glm::vec3& axis,
                     const glm::vec3& startDir,
                     float minRad,
                     float maxRad,
                     float radius,
                     const glm::vec3& color)
        {
            constexpr int kSegs = 12;
            const glm::vec3 ax = glm::normalize(axis);
            glm::vec3 d0 = startDir - ax * glm::dot(startDir, ax);
            if (glm::length(d0) < 1e-4f)
            {
                d0 = std::fabs(ax.y) < 0.9f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
                d0 = d0 - ax * glm::dot(d0, ax);
            }
            d0 = glm::normalize(d0);

            glm::vec3 prev = center + (glm::angleAxis(minRad, ax) * d0) * radius;
            out.Line(center, prev, color);
            for (int i = 1; i <= kSegs; ++i)
            {
                const float t = static_cast<float>(i) / static_cast<float>(kSegs);
                const float a = glm::mix(minRad, maxRad, t);
                const glm::vec3 cur = center + (glm::angleAxis(a, ax) * d0) * radius;
                out.Line(prev, cur, color);
                prev = cur;
            }
            out.Line(center, prev, color);
        }
        uint64_t InstanceStateKey(const ModelInstance& inst)
        {
            const EntityId id = inst.GetEntityId();
            if (id != kInvalidEntityId)
            {
                return (static_cast<uint64_t>(id) << 1) | 1ULL;
            }
            return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&inst)) & ~1ULL;
        }
    } // namespace

    void IKSystem::ResetRuntimeState()
    {
        mStates.clear();
        mModelFeetCache.clear();
        mFrameCounter = 0;
        mOrbitTime = 0.0f;
    }

    const IKSystem::CachedModelFeet& IKSystem::GetCachedModelFeet(const Model& model)
    {
        const uint64_t curRev = model.HasIKRig() ? model.GetIKRig().Revision() : 0u;
        const size_t curNodes = model.GetNodeList().size();
        auto it = mModelFeetCache.find(&model);
        if (it != mModelFeetCache.end() && it->second.rigRevision == curRev && it->second.nodeCount == curNodes)
        {
            return it->second;
        }
        CachedModelFeet info;
        info.rigRevision = curRev;
        info.nodeCount = curNodes;
        if (model.HasIKRig())
        {
            const IKRigAsset& rig = model.GetIKRig();
            info.leftFootNode = rig.FindSemanticNode("foot_l");
            info.rightFootNode = rig.FindSemanticNode("foot_r");
            const auto& bind = model.GetBindPose();
            Pose bindView{const_cast<Transform*>(bind.data()), static_cast<uint32_t>(bind.size())};
            std::vector<glm::mat4> globals;
            ComputeModelSpaceGlobals(model.GetNodeParentIndices(), bind, bindView, globals);
            if (info.leftFootNode >= 0 && static_cast<size_t>(info.leftFootNode) < globals.size())
            {
                info.bindLeftPos = glm::vec3(globals[static_cast<size_t>(info.leftFootNode)][3]);
            }
            if (info.rightFootNode >= 0 && static_cast<size_t>(info.rightFootNode) < globals.size())
            {
                info.bindRightPos = glm::vec3(globals[static_cast<size_t>(info.rightFootNode)][3]);
            }
        }
        return mModelFeetCache.insert_or_assign(&model, info).first->second;
    }

    void IKSystem::PrepareTargets(float deltaTime,
                                  ModelAndInstanceData& scene,
                                  CollisionSystem& collision,
                                  const CameraRig& cameraRig)
    {
        const auto t0 = std::chrono::steady_clock::now();
        mStats = IKFrameStats{};
        ++mFrameCounter;
        const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
        mOrbitTime += dt * mSettings.gazeOrbitSpeed;

        // Compute current Gaze target world position.
        if (mSettings.gazeFollowCamera)
        {
            const glm::mat4 invView = glm::inverse(cameraRig.ActiveCommon().viewMatrix);
            mCurrentGazeWorld = glm::vec3(invView[3]);
        }
        else if (mSettings.gazeUseOrbitTarget)
        {
            glm::vec3 anchor = mSettings.gazeManualTarget;
            if (scene.miSelectedInstance >= 0 &&
                scene.miSelectedInstance < static_cast<int>(scene.miModelInstances.size()) &&
                scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)])
            {
                const auto& sel = scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)];
                anchor = sel->GetWorldPosition() + glm::vec3(0.0f, 1.55f, 0.0f);
            }
            const float radius = 2.0f;
            mCurrentGazeWorld = anchor + glm::vec3(std::cos(mOrbitTime) * radius,
                                                   0.30f * std::sin(mOrbitTime * 1.3f),
                                                   std::sin(mOrbitTime) * radius);
        }
        else
        {
            mCurrentGazeWorld = mSettings.gazeManualTarget;
        }

        const bool hasTerrain = collision.IsInitialized() && collision.HasTerrainMeshes();
        const int probeInterval = std::max(1, mSettings.bTierProbeInterval);
        std::vector<glm::mat4> scratchGlobals;

        for (size_t i = 0; i < scene.miModelInstances.size(); ++i)
        {
            const std::shared_ptr<ModelInstance>& inst = scene.miModelInstances[i];
            if (!inst)
            {
                continue;
            }
            const std::shared_ptr<Model> model = inst->GetModel();
            if (!model || !model->HasAnimations() || !model->HasIKRig() || scene.IsStaticLayerModel(model.get()))
            {
                continue;
            }

            const EvalMode effMode = AnimationSystem::EffectiveMode(*model, inst->GetEffectiveEvalMode());
            if (effMode == EvalMode::Tracks)
            {
                ++mStats.cTierSkipped;
                continue;
            }

            AnimGraphInstance* graph = inst->EnsureGraph(effMode, scene.miTrackGlobalTimeSec);
            if (graph == nullptr)
            {
                continue;
            }

            IKTargetContext& ctx = graph->IKTargets();
            ctx.settings = &mSettings;
            ctx.instanceWorld = inst->GetLocalTransformMatrix();
            ctx.instanceWorldInv = glm::inverse(ctx.instanceWorld);
            ctx.instanceScale = std::max(1e-4f, glm::length(glm::vec3(ctx.instanceWorld[0])));
            ctx.deltaTime = dt;
            ctx.targets.clear();
            ctx.pelvisOffsetY = 0.0f;
            ctx.pelvisOffsetWeight = mSettings.pelvisOffsetWeight;
            ctx.pelvisDriverChain.clear();
            ctx.pelvisOffsetApplied = false;
            ctx.appliedPelvisDy = 0.0f;
            ctx.fullBodySolvedThisFrame = false;
            ctx.comDesiredOffsetModel = glm::vec3(0.0f);
            ctx.enableFullBodySolver = mSettings.enableFullBodyIK;
            ctx.fullBodySolver = mSettings.fullBodySolver;
            ctx.fullBodyLockRoot = mSettings.fullBodyLockRoot;
            ctx.fullBodyPelvisStiffness = mSettings.fullBodyPelvisStiffness;
            ctx.fullBodyComPullWeight = mSettings.fullBodyComPullWeight;
            ctx.fullBodyDampingLambda = mSettings.fullBodyDampingLambda;
            ctx.fullBodyNullSpaceWeight = mSettings.fullBodyNullSpaceWeight;
            ctx.fullBodyMaxIterations = mSettings.fullBodyMaxIterations;

            if (!mSettings.enabled)
            {
                continue;
            }

            const bool isATier = EvalModeIsCpuAuthoritative(effMode);
            if (!isATier && !mSettings.enableBTierGpuIK)
            {
                continue;
            }
            if (isATier)
            {
                ++mStats.aTierActive;
            }
            else
            {
                ++mStats.bTierGpuActive;
            }

            InstanceState& st = mStates[InstanceStateKey(*inst)];
            if (st.lastModel != model.get())
            {
                st = InstanceState{};
                st.lastModel = model.get();
            }
            st.lastSeenFrame = mFrameCounter;

            const IKRigAsset& rig = model->GetIKRig();
            const CachedModelFeet& cachedFeet = GetCachedModelFeet(*model);
            const glm::vec3 rootWorldPos = glm::vec3(ctx.instanceWorld[3]);

            // ---- Foot IK terrain probes (Decision 4A: A-tier every frame, B-tier every N frames) ----
            if (mSettings.enableFootIK && hasTerrain)
            {
                const bool doProbe = isATier || !st.initialized || ((mFrameCounter + static_cast<uint32_t>(i)) % static_cast<uint32_t>(probeInterval) == 0u);

                glm::vec3 footLModel = cachedFeet.bindLeftPos;
                glm::vec3 footRModel = cachedFeet.bindRightPos;
                if (isATier && inst->HasCleanCpuPose())
                {
                    // Reuse previous frame's clean CPU pose (zero re-eval, never called on B-tier!).
                    const std::vector<Transform>& prevPose = inst->MutableCpuPose();
                    Pose pView{const_cast<Transform*>(prevPose.data()), static_cast<uint32_t>(prevPose.size())};
                    ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), pView, scratchGlobals);
                    if (cachedFeet.leftFootNode >= 0 && static_cast<size_t>(cachedFeet.leftFootNode) < scratchGlobals.size())
                    {
                        footLModel = glm::vec3(scratchGlobals[static_cast<size_t>(cachedFeet.leftFootNode)][3]);
                    }
                    if (cachedFeet.rightFootNode >= 0 && static_cast<size_t>(cachedFeet.rightFootNode) < scratchGlobals.size())
                    {
                        footRModel = glm::vec3(scratchGlobals[static_cast<size_t>(cachedFeet.rightFootNode)][3]);
                    }
                }

                const glm::vec3 worldFootL = glm::vec3(ctx.instanceWorld * glm::vec4(footLModel.x, 0.0f, footLModel.z, 1.0f));
                const glm::vec3 worldFootR = glm::vec3(ctx.instanceWorld * glm::vec4(footRModel.x, 0.0f, footRModel.z, 1.0f));

                if (doProbe)
                {
                    auto probeFoot = [&](const glm::vec3& xzWorld, FootProbeRecord& rec, float& outDelta, glm::vec3& outNormal, bool& outHit)
                    {
                        rec.rayStart = glm::vec3(xzWorld.x, rootWorldPos.y + mSettings.footProbeRayUp, xzWorld.z);
                        rec.rayEnd = glm::vec3(xzWorld.x, rootWorldPos.y - mSettings.footProbeRayDown, xzWorld.z);
                        TerrainRayHit hit;
                        ++mStats.rayCastsThisFrame;
                        if (collision.RayCastTerrain(rec.rayStart, rec.rayEnd, hit, /*recordForDebug=*/false))
                        {
                            rec.hit = true;
                            rec.hitPoint = hit.point;
                            rec.hitNormal = glm::length(hit.normal) > 1e-4f ? glm::normalize(hit.normal) : glm::vec3(0.0f, 1.0f, 0.0f);
                            outHit = true;
                            outDelta = std::clamp(hit.point.y - rootWorldPos.y, -mSettings.maxStepDown, mSettings.maxStepUp);
                            outNormal = rec.hitNormal;
                        }
                        else
                        {
                            rec.hit = false;
                            outHit = false;
                            outDelta = 0.0f;
                            outNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        }
                    };

                    probeFoot(worldFootL, st.leftProbe, st.rawLeftDeltaY, st.rawLeftNormal, st.leftHit);
                    probeFoot(worldFootR, st.rightProbe, st.rawRightDeltaY, st.rawRightNormal, st.rightHit);
                }

                if (!st.initialized)
                {
                    st.smoothLeftDeltaY = st.rawLeftDeltaY;
                    st.smoothRightDeltaY = st.rawRightDeltaY;
                    st.smoothLeftNormal = st.rawLeftNormal;
                    st.smoothRightNormal = st.rawRightNormal;
                    const float targetPelvis = std::min(0.0f, std::min(st.rawLeftDeltaY, st.rawRightDeltaY)) / ctx.instanceScale;
                    st.smoothPelvisOffsetY = targetPelvis;
                }
                else
                {
                    st.smoothLeftDeltaY = DampFloat(st.smoothLeftDeltaY, st.rawLeftDeltaY, mSettings.footHalfLifeSec, dt);
                    st.smoothRightDeltaY = DampFloat(st.smoothRightDeltaY, st.rawRightDeltaY, mSettings.footHalfLifeSec, dt);
                    st.smoothLeftNormal = glm::normalize(DampVec3(st.smoothLeftNormal, st.rawLeftNormal, mSettings.footHalfLifeSec, dt));
                    st.smoothRightNormal = glm::normalize(DampVec3(st.smoothRightNormal, st.rawRightNormal, mSettings.footHalfLifeSec, dt));
                    const float targetPelvis = std::min(0.0f, std::min(st.smoothLeftDeltaY, st.smoothRightDeltaY)) / ctx.instanceScale;
                    st.smoothPelvisOffsetY = DampFloat(st.smoothPelvisOffsetY, targetPelvis, mSettings.pelvisHalfLifeSec, dt);
                }

                if (st.leftHit || std::fabs(st.smoothLeftDeltaY) > 1e-4f)
                {
                    IKTarget tL;
                    tL.active = true;
                    tL.additiveTerrainDelta = true;
                    tL.terrainDeltaY = st.smoothLeftDeltaY;
                    tL.position = glm::vec3(worldFootL.x, rootWorldPos.y + st.smoothLeftDeltaY + mSettings.footHeightOffset * ctx.instanceScale, worldFootL.z);
                    tL.hasGroundNormal = st.leftHit;
                    tL.groundNormal = st.smoothLeftNormal;
                    tL.weight = 1.0f;
                    ctx.targets["FootL"] = tL;
                }
                if (st.rightHit || std::fabs(st.smoothRightDeltaY) > 1e-4f)
                {
                    IKTarget tR;
                    tR.active = true;
                    tR.additiveTerrainDelta = true;
                    tR.terrainDeltaY = st.smoothRightDeltaY;
                    tR.position = glm::vec3(worldFootR.x, rootWorldPos.y + st.smoothRightDeltaY + mSettings.footHeightOffset * ctx.instanceScale, worldFootR.z);
                    tR.hasGroundNormal = st.rightHit;
                    tR.groundNormal = st.smoothRightNormal;
                    tR.weight = 1.0f;
                    ctx.targets["FootR"] = tR;
                }

                ctx.pelvisOffsetY = st.smoothPelvisOffsetY;
                const IKChainDesc* leftLeg = rig.FindChain("LeftLeg");
                const IKChainDesc* rightLeg = rig.FindChain("RightLeg");
                if (leftLeg != nullptr && leftLeg->enabled && ctx.FindTarget("FootL") != nullptr)
                {
                    ctx.pelvisDriverChain = "LeftLeg";
                }
                else if (rightLeg != nullptr && rightLeg->enabled && ctx.FindTarget("FootR") != nullptr)
                {
                    ctx.pelvisDriverChain = "RightLeg";
                }
            }

            // ---- Look-At / Gaze ----
            if (mSettings.enableLookAt)
            {
                const glm::vec3 headApprox = rootWorldPos + glm::vec3(0.0f, 1.55f * ctx.instanceScale, 0.0f);
                if (glm::length(mCurrentGazeWorld - headApprox) <= 22.0f)
                {
                    if (!st.initialized)
                    {
                        st.smoothGazeTarget = mCurrentGazeWorld;
                    }
                    else
                    {
                        st.smoothGazeTarget = DampVec3(st.smoothGazeTarget, mCurrentGazeWorld, mSettings.headHalfLifeSec, dt);
                    }
                    IKTarget gaze;
                    gaze.active = true;
                    gaze.position = st.smoothGazeTarget;
                    gaze.weight = 1.0f;
                    ctx.targets["LookAt"] = gaze;
                }
            }

            st.initialized = true;
        }

        // Prune dead instances from mStates periodically.
        if ((mFrameCounter & 63u) == 0u)
        {
            for (auto it = mStates.begin(); it != mStates.end();)
            {
                if (mFrameCounter - it->second.lastSeenFrame > 120u)
                {
                    it = mStates.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }

        mStats.prepareUs = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }

    void IKSystem::BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const
    {
        if (!mSettings.enabled)
        {
            return;
        }
        if (!mSettings.showTargets && !mSettings.showProbes && !mSettings.showPoles && !mSettings.showLimits)
        {
            return;
        }

        if (mSettings.showTargets && mSettings.enableLookAt)
        {
            DrawDiamond(out, mCurrentGazeWorld, 0.14f, glm::vec3(1.0f, 0.9f, 0.15f));
        }

        // Focus debug overlays on selected character (or first A-tier character if none selected) to avoid clutter.
        std::vector<const ModelInstance*> drawList;
        if (scene.miSelectedInstance >= 0 &&
            scene.miSelectedInstance < static_cast<int>(scene.miModelInstances.size()) &&
            scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)])
        {
            drawList.push_back(scene.miModelInstances[static_cast<size_t>(scene.miSelectedInstance)].get());
        }
        else
        {
            for (const auto& inst : scene.miModelInstances)
            {
                if (inst && inst->IsCpuAuthoritative() && inst->GetModel() && inst->GetModel()->HasIKRig())
                {
                    drawList.push_back(inst.get());
                    if (drawList.size() >= 4) break;
                }
            }
        }

        std::vector<glm::mat4> globals;
        for (const ModelInstance* inst : drawList)
        {
            if (inst == nullptr) continue;
            auto* mutInst = const_cast<ModelInstance*>(inst);
            const std::shared_ptr<Model> model = mutInst->GetModel();
            if (!model || !model->HasIKRig()) continue;
            const IKRigAsset& rig = model->GetIKRig();
            const AnimGraphInstance* graph = inst->GetGraph();
            const glm::mat4 world = mutInst->GetLocalTransformMatrix();

            // 1) Foot probes
            if (mSettings.showProbes)
            {
                if (auto it = mStates.find(InstanceStateKey(*inst)); it != mStates.end())
                {
                    auto drawProbe = [&](const FootProbeRecord& rec)
                    {
                        out.Line(rec.rayStart, rec.rayEnd, glm::vec3(0.5f, 0.5f, 0.5f));
                        if (rec.hit)
                        {
                            DrawCross(out, rec.hitPoint, 0.05f, glm::vec3(0.2f, 1.0f, 0.3f));
                            out.Line(rec.hitPoint, rec.hitPoint + rec.hitNormal * 0.25f, glm::vec3(0.2f, 0.9f, 1.0f));
                        }
                        else
                        {
                            DrawCross(out, rec.rayEnd, 0.05f, glm::vec3(1.0f, 0.2f, 0.2f));
                        }
                    };
                    drawProbe(it->second.leftProbe);
                    drawProbe(it->second.rightProbe);
                }
            }

            // 2) Active targets & Manual overrides
            if (mSettings.showTargets && graph != nullptr)
            {
                const IKTargetContext& ctx = graph->IKTargets();
                for (const auto& [name, tgt] : ctx.targets)
                {
                    if (!tgt.active) continue;
                    const glm::vec3 color = (name == "LookAt") ? glm::vec3(1.0f, 0.85f, 0.1f) : glm::vec3(0.15f, 1.0f, 0.45f);
                    DrawCross(out, tgt.position, 0.08f, color);
                }
                for (const auto& [name, tgt] : ctx.manualOverrides)
                {
                    if (!tgt.active) continue;
                    DrawDiamond(out, tgt.position, 0.10f, glm::vec3(1.0f, 0.25f, 0.9f));
                }
            }

            // 3) Poles & Joint Limits (only when clean CPU pose exists — never calls EnsureCpuPose on B/C!)
            if ((mSettings.showPoles || mSettings.showLimits) && inst->IsCpuAuthoritative() && inst->HasCleanCpuPose())
            {
                const std::vector<Transform>& cpuPose = mutInst->MutableCpuPose();
                Pose pView{const_cast<Transform*>(cpuPose.data()), static_cast<uint32_t>(cpuPose.size())};
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), pView, globals);

                if (mSettings.showPoles)
                {
                    for (const IKChainDesc& chain : rig.Chains())
                    {
                        if (!chain.enabled || chain.nodeIndices.size() < 3) continue;
                        const int32_t mid = chain.nodeIndices[1];
                        if (mid < 0 || static_cast<size_t>(mid) >= globals.size()) continue;
                        const glm::vec3 midW = glm::vec3(world * globals[static_cast<size_t>(mid)][3]);
                        const glm::vec3 poleDirW = glm::normalize(glm::mat3(world) * chain.defaultPoleLocal);
                        out.Line(midW, midW + poleDirW * 0.35f, glm::vec3(1.0f, 0.2f, 0.9f));
                        DrawCross(out, midW + poleDirW * 0.35f, 0.04f, glm::vec3(1.0f, 0.2f, 0.9f));
                    }
                }

                if (mSettings.showLimits)
                {
                    for (const IKJointLimit& lim : rig.JointLimits())
                    {
                        if (lim.nodeIndex < 0 || static_cast<size_t>(lim.nodeIndex) >= globals.size()) continue;
                        const glm::mat4 mW = world * globals[static_cast<size_t>(lim.nodeIndex)];
                        const glm::vec3 posW = glm::vec3(mW[3]);
                        const glm::mat3 rotW(glm::normalize(glm::vec3(mW[0])),
                                             glm::normalize(glm::vec3(mW[1])),
                                             glm::normalize(glm::vec3(mW[2])));
                        if (lim.type == IKLimitType::Hinge)
                        {
                            const glm::vec3 axW = rotW * lim.hingeAxis;
                            const glm::vec3 refW = rotW * glm::vec3(0.0f, 1.0f, 0.0f);
                            DrawArc(out,
                                    posW,
                                    axW,
                                    refW,
                                    glm::radians(lim.minAngleDeg),
                                    glm::radians(lim.maxAngleDeg),
                                    0.14f,
                                    glm::vec3(1.0f, 0.85f, 0.1f));
                        }
                        else if (lim.type == IKLimitType::SwingTwist)
                        {
                            // Draw simplified elliptical swing cone rim along +twistAxis (right-handed u, tw, v=cross(u,tw))
                            const glm::vec3 tw = glm::length(lim.twistAxis) > 1e-5f ? glm::normalize(lim.twistAxis) : glm::vec3(0, 1, 0);
                            glm::vec3 u = std::fabs(tw.x) < 0.9f ? glm::vec3(1, 0, 0) : glm::vec3(0, 1, 0);
                            u = glm::normalize(u - tw * glm::dot(u, tw));
                            const glm::vec3 v = glm::normalize(glm::cross(u, tw));
                            constexpr int kConeSegs = 16;
                            const float r = 0.13f;
                            glm::vec3 prevPt(0.0f);
                            for (int s = 0; s <= kConeSegs; ++s)
                            {
                                const float phi = (static_cast<float>(s) / static_cast<float>(kConeSegs)) * glm::two_pi<float>();
                                const float cp = std::cos(phi);
                                const float sp = std::sin(phi);
                                const float angX = glm::radians(cp >= 0.0f ? lim.swingPosXDeg : lim.swingNegXDeg);
                                const float angZ = glm::radians(sp >= 0.0f ? lim.swingPosZDeg : lim.swingNegZDeg);
                                const float tilt = std::sqrt((cp * angX) * (cp * angX) + (sp * angZ) * (sp * angZ));
                                const glm::vec3 localDir = glm::normalize(tw * std::cos(tilt) + (u * cp + v * sp) * std::sin(tilt));
                                const glm::vec3 pt = posW + (rotW * localDir) * r;
                                if (s > 0)
                                {
                                    out.Line(prevPt, pt, glm::vec3(1.0f, 0.55f, 0.1f));
                                }
                                if ((s % 4) == 0)
                                {
                                    out.Line(posW, pt, glm::vec3(1.0f, 0.55f, 0.1f));
                                }
                                prevPt = pt;
                            }
                        }
                    }
                }
            }
        }
    }
} // namespace RAnimation
