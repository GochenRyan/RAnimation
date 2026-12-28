#include <IK/IKSystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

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
        mSettings.hoveredBoneIndex = -1;
        mSettings.selectedBoneIndex = -1;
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
            info.leftBallNode = rig.FindSemanticNode("ball_l");
            info.rightBallNode = rig.FindSemanticNode("ball_r");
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
            if (info.leftBallNode >= 0 && static_cast<size_t>(info.leftBallNode) < globals.size())
            {
                info.bindLeftBallPos = glm::vec3(globals[static_cast<size_t>(info.leftBallNode)][3]);
            }
            if (info.rightBallNode >= 0 && static_cast<size_t>(info.rightBallNode) < globals.size())
            {
                info.bindRightBallPos = glm::vec3(globals[static_cast<size_t>(info.rightBallNode)][3]);
            }
        }
        return mModelFeetCache.insert_or_assign(&model, info).first->second;
    }

    void IKSystem::EvaluateFootProbe(FootProbeMode mode,
                                     const FootProbeQuery& query,
                                     CollisionSystem& collision,
                                     FootProbeResult& out,
                                     uint32_t& ioQueryCount)
    {
        out = FootProbeResult{};
        out.modeUsed = mode;

        const float scale = std::max(0.05f, query.instanceScale);
        const float minGroundNormalY = std::cos(glm::radians(std::clamp(query.maxSlopeAngleDeg, 5.0f, 89.0f)));
        const glm::vec3 fwd = glm::length(query.footForwardWorld) > 1e-4f
                                      ? glm::normalize(glm::vec3(query.footForwardWorld.x, 0.0f, query.footForwardWorld.z))
                                      : glm::vec3(0.0f, 0.0f, -1.0f);
        const glm::vec3 right = glm::length(query.footRightWorld) > 1e-4f
                                        ? glm::normalize(glm::vec3(query.footRightWorld.x, 0.0f, query.footRightWorld.z))
                                        : glm::normalize(glm::cross(fwd, glm::vec3(0.0f, 1.0f, 0.0f)));

        auto sanitizeNormal = [&](const glm::vec3& n) -> glm::vec3
        {
            const float len = glm::length(n);
            if (len < 1e-4f) return glm::vec3(0.0f, 1.0f, 0.0f);
            glm::vec3 un = n / len;
            if (un.y < 0.0f) un = -un;
            return (un.y >= minGroundNormalY) ? un : glm::vec3(0.0f, 1.0f, 0.0f);
        };

        auto castSingle = [&](const glm::vec3& xzWorld, TerrainRayHit& hitOut, int dbgSlot) -> bool
        {
            const glm::vec3 rStart(xzWorld.x, query.rootWorldY + query.rayUp * scale, xzWorld.z);
            const glm::vec3 rEnd(xzWorld.x, query.rootWorldY - query.rayDown * scale, xzWorld.z);
            ++ioQueryCount;
            // Decision 4C-1: Foot IK strictly queries real terrain/steps (includeRamps = false).
            const bool ok = collision.RayCastTerrain(rStart, rEnd, hitOut, /*recordForDebug=*/false, /*includeRamps=*/false);
            if (dbgSlot >= 0 && dbgSlot < 3)
            {
                out.debugRayStart[dbgSlot] = rStart;
                out.debugRayEnd[dbgSlot] = rEnd;
                out.debugHitValid[dbgSlot] = ok;
                out.debugHitPoint[dbgSlot] = ok ? hitOut.point : rEnd;
                out.debugRayCount = std::max(out.debugRayCount, dbgSlot + 1);
            }
            return ok;
        };

        if (mode == FootProbeMode::SingleRay)
        {
            TerrainRayHit h;
            if (castSingle(query.ankleWorld, h, 0))
            {
                out.hit = true;
                out.unclampedDeltaY = h.point.y - query.rootWorldY;
                out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                out.groundNormal = sanitizeNormal(h.normal);
                out.onStepEdge = (glm::length(h.normal) > 1e-4f && glm::normalize(h.normal).y < minGroundNormalY);
            }
            return;
        }

        if (mode == FootProbeMode::MidFootSphereCast)
        {
            const float radius = std::clamp(query.sphereRadius, 0.02f, 0.20f) * scale;
            const glm::vec3 midXZ = query.ankleWorld + fwd * (0.5f * query.ballOffsetFwd * scale);
            const glm::vec3 rStart(midXZ.x, query.rootWorldY + query.rayUp * scale + radius, midXZ.z);
            const glm::vec3 rEnd(midXZ.x, query.rootWorldY - query.rayDown * scale, midXZ.z);
            TerrainRayHit h;
            ++ioQueryCount;
            const bool ok = collision.SphereCastTerrain(rStart, rEnd, radius, h, /*includeRamps=*/false);
            out.debugRayCount = 1;
            out.debugRayStart[0] = rStart;
            out.debugRayEnd[0] = rEnd;
            out.debugHitValid[0] = ok;
            out.debugHitPoint[0] = ok ? h.point : rEnd;
            out.debugIsSphere = true;
            out.debugSphereRadius = radius;
            out.debugSphereCenter = ok ? (rStart + (rEnd - rStart) * h.fraction) : rEnd;

            if (!ok)
            {
                return;
            }
            out.hit = true;
            const glm::vec3 rawN = glm::length(h.normal) > 1e-4f ? glm::normalize(h.normal) : glm::vec3(0.0f, 1.0f, 0.0f);
            out.groundNormal = sanitizeNormal(rawN);

            // Detect step-edge contact: either contact normal is steep (grazing riser), contact point sits ahead
            // of mid-foot on a higher lip (ascending), OR contact point drops near/below root (descending step-off
            // where forefoot hangs over lower step while heel/ankle is still supported on upper tread).
            const float alongFwd = glm::dot(glm::vec3(h.point.x - query.ankleWorld.x, 0.0f, h.point.z - query.ankleWorld.z), fwd);
            const bool steepEdge = rawN.y < minGroundNormalY;
            const bool highForeContact = (alongFwd > 0.55f * query.ballOffsetFwd * scale) && (h.point.y > query.rootWorldY + 0.05f * scale);
            const bool lowDropContact = (h.point.y < query.rootWorldY + 0.04f * scale);
            if (steepEdge || highForeContact || lowDropContact)
            {
                TerrainRayHit heelHit;
                const glm::vec3 heelXZ = query.ankleWorld - fwd * (query.heelOffsetBack * scale);
                if (castSingle(heelXZ, heelHit, 1))
                {
                    const float diffY = h.point.y - heelHit.point.y;
                    out.toeHeightDiff = diffY;
                    if (std::fabs(diffY) > 0.06f * scale)
                    {
                        out.onStepEdge = true;
                        out.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        const float maxPull = std::clamp(query.maxPullBackXZ, 0.0f, 0.14f) * scale;
                        if (diffY > 0.0f)
                        {
                            out.stepEdgeSign = +1;
                            if (heelHit.point.y < query.rootWorldY - 0.12f * scale)
                            {
                                // Majority of body already rose to the upper step: nudge forward onto upper tread.
                                out.unclampedDeltaY = h.point.y - query.rootWorldY;
                                out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                                out.pullBackHintXZ = fwd * std::min(maxPull, 0.055f * scale);
                            }
                            else
                            {
                                // Toe grazing higher riser ahead: pull back safely onto current tread.
                                out.unclampedDeltaY = heelHit.point.y - query.rootWorldY;
                                out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                                out.pullBackHintXZ = -fwd * std::min(maxPull, 0.07f * scale);
                            }
                        }
                        else
                        {
                            // Descending edge: forefoot hangs over lower step while heel is still over upper step.
                            // Keep foot supported on upper tread so descending legs never slice through the upper step nose.
                            out.stepEdgeSign = -1;
                            out.unclampedDeltaY = heelHit.point.y - query.rootWorldY;
                            out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                            out.pullBackHintXZ = -fwd * std::min(maxPull, 0.05f * scale);
                        }
                        return;
                    }
                }
            }

            out.unclampedDeltaY = h.point.y - query.rootWorldY;
            out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
            return;
        }

        // TwoPointHeelToe & ThreePointTriangle share heel/forefoot geometry and step-discontinuity logic.
        const glm::vec3 heelXZ = query.ankleWorld - fwd * (query.heelOffsetBack * scale);
        const float span = std::max(0.05f, (query.heelOffsetBack + query.ballOffsetFwd) * scale);
        const float maxContinuousDiff = span * std::tan(glm::radians(std::clamp(query.maxSlopeAngleDeg, 5.0f, 75.0f)));
        const float maxPull = std::clamp(query.maxPullBackXZ, 0.0f, 0.14f) * scale;

        if (mode == FootProbeMode::TwoPointHeelToe)
        {
            const glm::vec3 toeXZ = query.ankleWorld + fwd * (query.ballOffsetFwd * scale);
            TerrainRayHit hHeel, hToe;
            const bool okH = castSingle(heelXZ, hHeel, 0);
            const bool okT = castSingle(toeXZ, hToe, 1);
            if (!okH && !okT) return;
            out.hit = true;
            if (okH && okT)
            {
                const float diffY = hToe.point.y - hHeel.point.y;
                out.toeHeightDiff = diffY;
                const bool flatHeel = hHeel.normal.y > 0.96f;
                const bool flatToe = hToe.normal.y > 0.96f;
                const bool stepJump = (std::fabs(diffY) > maxContinuousDiff) || (flatHeel && flatToe && std::fabs(diffY) > 0.06f * scale);
                if (stepJump)
                {
                    out.onStepEdge = true;
                    out.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    if (diffY > 0.0f)
                    {
                        out.stepEdgeSign = +1;
                        if (hHeel.point.y < query.rootWorldY - 0.12f * scale)
                        {
                            out.unclampedDeltaY = hToe.point.y - query.rootWorldY;
                            out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                            out.pullBackHintXZ = fwd * std::min(maxPull, 0.055f * scale);
                        }
                        else
                        {
                            out.unclampedDeltaY = hHeel.point.y - query.rootWorldY;
                            out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                            out.pullBackHintXZ = -fwd * std::min(maxPull, 0.07f * scale);
                        }
                    }
                    else
                    {
                        out.stepEdgeSign = -1;
                        out.unclampedDeltaY = hHeel.point.y - query.rootWorldY;
                        out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                        out.pullBackHintXZ = -fwd * std::min(maxPull, 0.05f * scale);
                    }
                }
                else
                {
                    const float t = std::clamp((query.heelOffsetBack * scale) / span, 0.0f, 1.0f);
                    const float yAnkle = glm::mix(hHeel.point.y, hToe.point.y, t);
                    out.unclampedDeltaY = yAnkle - query.rootWorldY;
                    out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                    const glm::vec3 footVec = hToe.point - hHeel.point;
                    out.groundNormal = sanitizeNormal(glm::cross(right, footVec));
                }
            }
            else
            {
                const TerrainRayHit& h = okH ? hHeel : hToe;
                out.unclampedDeltaY = h.point.y - query.rootWorldY;
                out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                out.groundNormal = sanitizeNormal(h.normal);
                out.onStepEdge = true;
                out.stepEdgeSign = okH ? -1 : +1;
                out.pullBackHintXZ = (okH ? -fwd : fwd) * std::min(maxPull, 0.05f * scale);
            }
            return;
        }

        // ThreePointTriangle: heel + forefoot left + forefoot right
        const glm::vec3 toeL = query.ankleWorld + fwd * (query.ballOffsetFwd * scale) - right * (query.footHalfWidth * scale);
        const glm::vec3 toeR = query.ankleWorld + fwd * (query.ballOffsetFwd * scale) + right * (query.footHalfWidth * scale);
        TerrainRayHit hHeel, hToeL, hToeR;
        const bool okH = castSingle(heelXZ, hHeel, 0);
        const bool okL = castSingle(toeL, hToeL, 1);
        const bool okR = castSingle(toeR, hToeR, 2);
        if (!okH && !okL && !okR) return;
        out.hit = true;
        if (okH && okL && okR)
        {
            const float foreY = 0.5f * (hToeL.point.y + hToeR.point.y);
            const float diffY = foreY - hHeel.point.y;
            const float spreadY = std::max({hHeel.point.y, hToeL.point.y, hToeR.point.y}) -
                                  std::min({hHeel.point.y, hToeL.point.y, hToeR.point.y});
            out.toeHeightDiff = diffY;
            const bool flatAll = hHeel.normal.y > 0.96f && hToeL.normal.y > 0.96f && hToeR.normal.y > 0.96f;
            const bool stepJump = (spreadY > maxContinuousDiff) || (flatAll && spreadY > 0.06f * scale);
            if (stepJump)
            {
                out.onStepEdge = true;
                out.groundNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                if (diffY > 0.0f)
                {
                    out.stepEdgeSign = +1;
                    if (hHeel.point.y < query.rootWorldY - 0.12f * scale)
                    {
                        out.unclampedDeltaY = foreY - query.rootWorldY;
                        out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                        out.pullBackHintXZ = fwd * std::min(maxPull, 0.055f * scale);
                    }
                    else
                    {
                        out.unclampedDeltaY = hHeel.point.y - query.rootWorldY;
                        out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                        out.pullBackHintXZ = -fwd * std::min(maxPull, 0.07f * scale);
                    }
                }
                else
                {
                    out.stepEdgeSign = -1;
                    out.unclampedDeltaY = hHeel.point.y - query.rootWorldY;
                    out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
                    out.pullBackHintXZ = -fwd * std::min(maxPull, 0.05f * scale);
                }
            }
            else
            {
                // Fit macro support plane normal from the 3 contact points (immune to bevel noise).
                glm::vec3 planeN = glm::cross(hToeR.point - hHeel.point, hToeL.point - hHeel.point);
                out.groundNormal = sanitizeNormal(planeN);
                const float t = std::clamp((query.heelOffsetBack * scale) / span, 0.0f, 1.0f);
                const float yAnkle = glm::mix(hHeel.point.y, foreY, t);
                out.unclampedDeltaY = yAnkle - query.rootWorldY;
                out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
            }
        }
        else
        {
            const TerrainRayHit& h = okH ? hHeel : (okL ? hToeL : hToeR);
            out.unclampedDeltaY = h.point.y - query.rootWorldY;
            out.terrainDeltaY = std::clamp(out.unclampedDeltaY, -query.maxStepDown * scale, query.maxStepUp * scale);
            out.groundNormal = sanitizeNormal(h.normal);
            out.onStepEdge = true;
        }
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
            ModelInstance* anchorInst = nullptr;
            auto tryAnchorByIdx = [&](int idx) -> ModelInstance*
            {
                if (idx >= 0 && idx < static_cast<int>(scene.miModelInstances.size()) &&
                    scene.miModelInstances[static_cast<size_t>(idx)])
                {
                    const auto& cand = scene.miModelInstances[static_cast<size_t>(idx)];
                    if (cand->GetModel() && cand->GetModel()->HasIKRig() && !scene.IsStaticLayerModel(cand->GetModel().get()))
                    {
                        return cand.get();
                    }
                }
                return nullptr;
            };
            // Mirror BuildDebugLines priority: selected IK character -> followed IK character -> first A-tier IK character.
            anchorInst = tryAnchorByIdx(scene.miSelectedInstance);
            if (anchorInst == nullptr)
            {
                anchorInst = tryAnchorByIdx(scene.miFollowInstance);
            }
            if (anchorInst == nullptr)
            {
                for (const auto& inst : scene.miModelInstances)
                {
                    if (inst && inst->IsCpuAuthoritative() && inst->GetModel() && inst->GetModel()->HasIKRig() &&
                        !scene.IsStaticLayerModel(inst->GetModel().get()))
                    {
                        anchorInst = inst.get();
                        break;
                    }
                }
            }
            if (anchorInst != nullptr)
            {
                anchor = anchorInst->GetWorldPosition() + glm::vec3(0.0f, 1.55f, 0.0f);
            }
            const float radius = std::clamp(mSettings.gazeOrbitRadius, 0.4f, 6.0f);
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
            ctx.preIKFootCapturedThisFrame = false;
            ctx.idleMirrorAppliedThisFrame = false;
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

            // ---- Foot IK terrain probes (Decisions 3B + 4C-1 + airborne gating: Pre-IK driven, 4 swappable probe modes, 4-stage stair pipeline) ----
            if (mSettings.enableFootIK && hasTerrain)
            {
                if (ctx.isAirborne)
                {
                    // Airborne: immediately release FootLock, skip ground probes, and rapidly fade out Foot IK
                    // so jumping characters never get their pelvis/legs yanked toward the floor mid-air.
                    st.leftLock.locked = false;
                    st.rightLock.locked = false;
                    st.leftLock.lockAlpha = 0.0f;
                    st.rightLock.lockAlpha = 0.0f;
                    st.leftProbe = FootProbeRecord{};
                    st.rightProbe = FootProbeRecord{};
                    st.leftHit = false;
                    st.rightHit = false;
                    st.rawLeftDeltaY = 0.0f;
                    st.rawRightDeltaY = 0.0f;
                    st.rawLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    st.rawRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                    st.rawLeftPullBackXZ = glm::vec3(0.0f);
                    st.rawRightPullBackXZ = glm::vec3(0.0f);
                    st.rawLeftToeRollRad = 0.0f;
                    st.rawRightToeRollRad = 0.0f;

                    st.footIKGroundAlpha = DampFloat(st.footIKGroundAlpha, 0.0f, 0.025f, dt);
                    if (st.footIKGroundAlpha < 1e-3f)
                    {
                        st.footIKGroundAlpha = 0.0f;
                        st.smoothLeftDeltaY = 0.0f;
                        st.smoothRightDeltaY = 0.0f;
                        st.smoothLeftNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        st.smoothRightNormal = glm::vec3(0.0f, 1.0f, 0.0f);
                        st.smoothLeftPullBackXZ = glm::vec3(0.0f);
                        st.smoothRightPullBackXZ = glm::vec3(0.0f);
                        st.smoothLeftToeRollRad = 0.0f;
                        st.smoothRightToeRollRad = 0.0f;
                        st.smoothPelvisOffsetY = 0.0f;
                    }
                    else
                    {
                        st.smoothLeftDeltaY = DampFloat(st.smoothLeftDeltaY, 0.0f, 0.025f, dt);
                        st.smoothRightDeltaY = DampFloat(st.smoothRightDeltaY, 0.0f, 0.025f, dt);
                        st.smoothLeftNormal = glm::normalize(DampVec3(st.smoothLeftNormal, glm::vec3(0.0f, 1.0f, 0.0f), 0.025f, dt));
                        st.smoothRightNormal = glm::normalize(DampVec3(st.smoothRightNormal, glm::vec3(0.0f, 1.0f, 0.0f), 0.025f, dt));
                        st.smoothLeftPullBackXZ = DampVec3(st.smoothLeftPullBackXZ, glm::vec3(0.0f), 0.025f, dt);
                        st.smoothRightPullBackXZ = DampVec3(st.smoothRightPullBackXZ, glm::vec3(0.0f), 0.025f, dt);
                        st.smoothLeftToeRollRad = DampFloat(st.smoothLeftToeRollRad, 0.0f, 0.025f, dt);
                        st.smoothRightToeRollRad = DampFloat(st.smoothRightToeRollRad, 0.0f, 0.025f, dt);
                        st.smoothPelvisOffsetY = DampFloat(st.smoothPelvisOffsetY, 0.0f, 0.025f, dt);
                    }
                    st.wasAirborne = true;

                    // Emit decaying targets only during the brief ~0.05 s takeoff fade; skip completely once 0
                    // so B-tier skips GPU IK dispatch and A-tier skips leg solves cleanly.
                    if (st.footIKGroundAlpha > 1e-4f)
                    {
                        const glm::vec3 worldFootL = glm::vec3(ctx.instanceWorld * glm::vec4(cachedFeet.bindLeftPos.x, 0.0f, cachedFeet.bindLeftPos.z, 1.0f));
                        const glm::vec3 worldFootR = glm::vec3(ctx.instanceWorld * glm::vec4(cachedFeet.bindRightPos.x, 0.0f, cachedFeet.bindRightPos.z, 1.0f));
                        IKTarget tL;
                        tL.active = true;
                        tL.additiveTerrainDelta = true;
                        tL.terrainDeltaY = st.smoothLeftDeltaY;
                        tL.terrainOffsetXZ = isATier ? st.smoothLeftPullBackXZ : glm::vec3(0.0f);
                        tL.toeRollRad = isATier ? st.smoothLeftToeRollRad : 0.0f;
                        tL.position = glm::vec3(worldFootL.x, rootWorldPos.y + rig.Metrics().footHeightOffset * ctx.instanceScale + tL.terrainDeltaY, worldFootL.z);
                        tL.hasGroundNormal = false;
                        tL.weight = st.footIKGroundAlpha;
                        ctx.targets["FootL"] = tL;

                        IKTarget tR;
                        tR.active = true;
                        tR.additiveTerrainDelta = true;
                        tR.terrainDeltaY = st.smoothRightDeltaY;
                        tR.terrainOffsetXZ = isATier ? st.smoothRightPullBackXZ : glm::vec3(0.0f);
                        tR.toeRollRad = isATier ? st.smoothRightToeRollRad : 0.0f;
                        tR.position = glm::vec3(worldFootR.x, rootWorldPos.y + rig.Metrics().footHeightOffset * ctx.instanceScale + tR.terrainDeltaY, worldFootR.z);
                        tR.hasGroundNormal = false;
                        tR.weight = st.footIKGroundAlpha;
                        ctx.targets["FootR"] = tR;

                        // Do NOT double-multiply pelvisOffsetY by footIKGroundAlpha: A/B/FullBody solvers scale pelvis
                        // linearly by effFootWeight (which already carries target.weight == footIKGroundAlpha).
                        ctx.pelvisOffsetY = st.smoothPelvisOffsetY;
                    }
                    else
                    {
                        ctx.pelvisOffsetY = 0.0f;
                    }
                }
                else
                {
                const bool justLanded = st.wasAirborne;
                st.wasAirborne = false;
                if (justLanded)
                {
                    st.leftLock.locked = false;
                    st.rightLock.locked = false;
                }
                st.footIKGroundAlpha = st.initialized ? DampFloat(st.footIKGroundAlpha, 1.0f, 0.06f, dt) : 1.0f;
                if (st.footIKGroundAlpha > 0.999f)
                {
                    st.footIKGroundAlpha = 1.0f;
                }
                bool doProbe = justLanded || isATier || !st.initialized || ((mFrameCounter + static_cast<uint32_t>(i)) % static_cast<uint32_t>(probeInterval) == 0u);

                // Strictly use Pre-IK foot/ball positions (captured BEFORE Foot IK solved) on A-tier to sever
                // the Post-IK feedback oscillation loop; B-tier uses bindPose cache (zero CPU pose evals!).
                glm::vec3 footLModel = cachedFeet.bindLeftPos;
                glm::vec3 ballLModel = cachedFeet.bindLeftBallPos;
                glm::vec3 footRModel = cachedFeet.bindRightPos;
                glm::vec3 ballRModel = cachedFeet.bindRightBallPos;
                if (isATier && ctx.hasPreIKFootSample)
                {
                    footLModel = ctx.preIKFootLModel;
                    ballLModel = ctx.preIKBallLModel;
                    footRModel = ctx.preIKFootRModel;
                    ballRModel = ctx.preIKBallRModel;
                }

                const glm::vec3 worldFootL = glm::vec3(ctx.instanceWorld * glm::vec4(footLModel.x, 0.0f, footLModel.z, 1.0f));
                const glm::vec3 worldBallL = glm::vec3(ctx.instanceWorld * glm::vec4(ballLModel.x, 0.0f, ballLModel.z, 1.0f));
                const glm::vec3 worldFootR = glm::vec3(ctx.instanceWorld * glm::vec4(footRModel.x, 0.0f, footRModel.z, 1.0f));
                const glm::vec3 worldBallR = glm::vec3(ctx.instanceWorld * glm::vec4(ballRModel.x, 0.0f, ballRModel.z, 1.0f));
                const glm::vec3 charFwdWorld = glm::normalize(glm::vec3(ctx.instanceWorld * glm::vec4(0.0f, 0.0f, -1.0f, 0.0f)));
                const float maxSlopeDeg = collision.GetSettings().maxSlopeAngleDeg;

                // Unlock Stage-1 Foot Lock immediately whenever UI probe parameters change so edits give instant feedback.
                uint64_t probeConfigHash = 14695981039346656037ull;
                auto hashVal = [&](uint64_t v)
                {
                    probeConfigHash ^= v;
                    probeConfigHash *= 1099511628211ull;
                };
                auto floatBits = [](float f) -> uint32_t
                {
                    uint32_t bits = 0;
                    std::memcpy(&bits, &f, sizeof(bits));
                    return bits;
                };
                hashVal(static_cast<uint64_t>(mSettings.footProbeMode));
                hashVal(floatBits(mSettings.footProbeSphereRadius));
                hashVal(floatBits(mSettings.footProbeRayUp));
                hashVal(floatBits(mSettings.footProbeRayDown));
                hashVal(floatBits(mSettings.maxStepUp));
                hashVal(floatBits(mSettings.maxStepDown));
                hashVal(mSettings.enableFootPullBackXZ ? 1u : 0u);
                hashVal(floatBits(mSettings.maxFootPullBackXZ));
                hashVal(mSettings.enableToeRoll ? 1u : 0u);
                if (st.lastProbeConfigHash != probeConfigHash)
                {
                    st.lastProbeConfigHash = probeConfigHash;
                    st.leftLock.locked = false;
                    st.rightLock.locked = false;
                    doProbe = true;
                }

                auto runFootPipeline = [&](const glm::vec3& footModel,
                                           const glm::vec3& ankleW,
                                           const glm::vec3& ballW,
                                           FootLockState& lockSt,
                                           FootProbeRecord& rec,
                                           float& outRawDeltaY,
                                           float& outRawUnclampedDeltaY,
                                           glm::vec3& outRawNormal,
                                           glm::vec3& outRawPullBackXZ,
                                           float& outRawToeRoll,
                                           bool& outHit)
                {
                    glm::vec3 fwdXZ(ballW.x - ankleW.x, 0.0f, ballW.z - ankleW.z);
                    const float ballDist = glm::length(fwdXZ);
                    if (ballDist > 0.03f * ctx.instanceScale)
                    {
                        fwdXZ /= ballDist;
                    }
                    else
                    {
                        fwdXZ = glm::vec3(charFwdWorld.x, 0.0f, charFwdWorld.z);
                        if (glm::length(fwdXZ) > 1e-4f) fwdXZ = glm::normalize(fwdXZ);
                        else fwdXZ = glm::vec3(0.0f, 0.0f, -1.0f);
                    }
                    const glm::vec3 rightXZ = glm::normalize(glm::cross(fwdXZ, glm::vec3(0.0f, 1.0f, 0.0f)));

                    // Stage 1: Temporal Foot Lock hysteresis gate (A-tier only; prevents breathing micro-sway jitter on stair edges)
                    const glm::vec3 preIKWorldPos = glm::vec3(ctx.instanceWorld * glm::vec4(footModel, 1.0f));
                    float footSpeed = 0.0f;
                    if (lockSt.hasPrevPreIK && dt > 1e-4f)
                    {
                        footSpeed = glm::length(preIKWorldPos - lockSt.prevPreIKWorld) / dt;
                    }
                    lockSt.prevPreIKWorld = preIKWorldPos;
                    lockSt.hasPrevPreIK = true;

                    const float footLift = std::max(0.0f, footModel.y - rig.Metrics().footHeightOffset);
                    bool keepLocked = false;
                    if (isATier && mSettings.enableFootLock && st.initialized)
                    {
                        if (lockSt.locked)
                        {
                            const float driftXZ = glm::length(glm::vec2(ankleW.x - lockSt.lockedAnkleXZ.x, ankleW.z - lockSt.lockedAnkleXZ.z));
                            keepLocked = (footLift < 0.065f) && (footSpeed < 0.38f * ctx.instanceScale) && (driftXZ < 0.14f * ctx.instanceScale);
                        }
                    }

                    if (keepLocked)
                    {
                        outHit = true;
                        // Recompute terrainDeltaY from absolute world lockedGroundY so root height settling never drags a locked foot.
                        outRawUnclampedDeltaY = lockSt.lockedGroundY - rootWorldPos.y;
                        outRawDeltaY = std::clamp(outRawUnclampedDeltaY,
                                                  -mSettings.maxStepDown * ctx.instanceScale,
                                                  mSettings.maxStepUp * ctx.instanceScale);
                        outRawNormal = lockSt.lockedNormal;
                        outRawPullBackXZ = mSettings.enableFootPullBackXZ ? lockSt.lockedPullBackXZ : glm::vec3(0.0f);
                        outRawToeRoll = mSettings.enableToeRoll ? lockSt.lockedToeRollRad : 0.0f;
                        lockSt.lockAlpha = DampFloat(lockSt.lockAlpha, 1.0f, 0.04f, dt);
                        rec.locked = true;
                        rec.lockedAnchorWorld = glm::vec3(lockSt.lockedAnkleXZ.x, lockSt.lockedGroundY, lockSt.lockedAnkleXZ.z);
                        rec.appliedPullBackXZ = outRawPullBackXZ;
                        return;
                    }

                    lockSt.locked = false;
                    lockSt.lockAlpha = DampFloat(lockSt.lockAlpha, 0.0f, 0.04f, dt);

                    if (doProbe)
                    {
                        FootProbeQuery q;
                        q.ankleWorld = ankleW;
                        q.footForwardWorld = fwdXZ;
                        q.footRightWorld = rightXZ;
                        q.rootWorldY = rootWorldPos.y;
                        q.instanceScale = ctx.instanceScale;
                        q.heelOffsetBack = 0.04f;
                        q.ballOffsetFwd = std::clamp(ballDist / std::max(ctx.instanceScale, 1e-4f), 0.10f, 0.22f);
                        q.footHalfWidth = 0.05f;
                        q.sphereRadius = mSettings.footProbeSphereRadius;
                        q.rayUp = mSettings.footProbeRayUp;
                        q.rayDown = mSettings.footProbeRayDown;
                        q.maxStepUp = mSettings.maxStepUp;
                        q.maxStepDown = mSettings.maxStepDown;
                        q.maxSlopeAngleDeg = maxSlopeDeg;
                        q.maxPullBackXZ = mSettings.maxFootPullBackXZ;

                        FootProbeResult res;
                        EvaluateFootProbe(mSettings.footProbeMode, q, collision, res, mStats.rayCastsThisFrame);
                        rec.result = res;
                        outHit = res.hit;
                        outRawDeltaY = res.terrainDeltaY;
                        outRawUnclampedDeltaY = res.hit ? res.unclampedDeltaY : -10.0f * ctx.instanceScale;
                        outRawNormal = res.groundNormal;

                        // Stage 2: Clamped XZ pull-back (A-tier only; B-tier stays GPU-pure Y-delta)
                        if (isATier && mSettings.enableFootPullBackXZ && res.hit)
                        {
                            const float maxPull = std::clamp(mSettings.maxFootPullBackXZ, 0.0f, 0.14f) * ctx.instanceScale;
                            const float pLen = glm::length(res.pullBackHintXZ);
                            outRawPullBackXZ = (pLen > maxPull && pLen > 1e-5f)
                                                       ? (res.pullBackHintXZ * (maxPull / pLen))
                                                       : res.pullBackHintXZ;
                        }
                        else
                        {
                            outRawPullBackXZ = glm::vec3(0.0f);
                        }

                        // Stage 4: Distal ball_l/r toe roll angle when overhanging/stepping on an edge (A-tier only).
                        // ball_l/r local basis: +X=(1,0,0) hinge, +Y=(0,0,-1) toes forward, +Z=(0,1,0) up.
                        // Right-hand positive rotation around +X dorsiflexes toes UP (matches [-5, +43.5/+63.7] deg limits),
                        // so positive toeHeightDiff (toe hitting higher step) yields positive upward roll.
                        if (isATier && mSettings.enableToeRoll && res.hit && res.onStepEdge)
                        {
                            const float desiredDeg = std::clamp(res.toeHeightDiff / std::max(0.15f * ctx.instanceScale, 1e-4f) * 28.0f, -5.0f, 32.0f);
                            outRawToeRoll = glm::radians(desiredDeg);
                        }
                        else
                        {
                            outRawToeRoll = 0.0f;
                        }

                        // Latch into Stage 1 Foot Lock once foot is planted and settled on a valid safe target
                        if (isATier && mSettings.enableFootLock && res.hit && footLift < 0.035f && footSpeed < 0.18f * ctx.instanceScale)
                        {
                            lockSt.locked = true;
                            lockSt.lockedAnkleXZ = ankleW;
                            lockSt.lockedGroundY = rootWorldPos.y + outRawDeltaY;
                            lockSt.lockedNormal = outRawNormal;
                            lockSt.lockedPullBackXZ = outRawPullBackXZ;
                            lockSt.lockedToeRollRad = outRawToeRoll;
                        }
                    }

                    rec.locked = lockSt.locked;
                    rec.lockedAnchorWorld = glm::vec3(ankleW.x, rootWorldPos.y + outRawDeltaY, ankleW.z);
                    rec.appliedPullBackXZ = outRawPullBackXZ;
                };

                runFootPipeline(footLModel, worldFootL, worldBallL, st.leftLock, st.leftProbe,
                                st.rawLeftDeltaY, st.rawLeftUnclampedDeltaY, st.rawLeftNormal, st.rawLeftPullBackXZ, st.rawLeftToeRollRad, st.leftHit);
                runFootPipeline(footRModel, worldFootR, worldBallR, st.rightLock, st.rightProbe,
                                st.rawRightDeltaY, st.rawRightUnclampedDeltaY, st.rawRightNormal, st.rawRightPullBackXZ, st.rawRightToeRollRad, st.rightHit);

                // Decision 2A (Ledge Overhang Foot Guard):
                // When standing on a raised plinth/table/ledge whose drop exceeds the leg's maximum downward reach
                // (max(0.46 m, footMaxDownDelta + 0.01 m), e.g. Station 08 0.60 m plinth or raycast miss), one foot
                // may hang completely past the edge while the other foot stands solidly on top. Never let the
                // unreachable void foot crush the pelvis by -maxPelvisDrop (causing extreme single-leg squat) or poke
                // straight down into an unreachable floating target; smoothly fade its Foot IK weight while preserving
                // 0.18 m stairs, 0.42 m two-step strides (Reg17a), and 40-deg slopes.
                const float kLedgeDropThreshold = std::max(0.46f, mSettings.maxStepDown + 0.01f);
                const bool leftSolidOnLedge = st.leftHit && std::fabs(st.rawLeftUnclampedDeltaY) <= 0.16f * ctx.instanceScale;
                const bool rightSolidOnLedge = st.rightHit && std::fabs(st.rawRightUnclampedDeltaY) <= 0.16f * ctx.instanceScale;
                const bool overhangL = (!ctx.isAirborne && rightSolidOnLedge &&
                                        (!st.leftHit || st.rawLeftUnclampedDeltaY < -kLedgeDropThreshold * ctx.instanceScale));
                const bool overhangR = (!ctx.isAirborne && leftSolidOnLedge &&
                                        (!st.rightHit || st.rawRightUnclampedDeltaY < -kLedgeDropThreshold * ctx.instanceScale));
                if (overhangL) st.leftLock.locked = false;
                if (overhangR) st.rightLock.locked = false;
                const float targetLedgeWeightL = overhangL ? 0.0f : 1.0f;
                const float targetLedgeWeightR = overhangR ? 0.0f : 1.0f;

                // Track horizontal locomotion speed (A/B tier, zero CPU pose cost) for speed-adaptive damping (Decision 2A).
                float rootSpeedXZ = 0.0f;
                if (st.hasPrevRootPos && dt > 1e-4f)
                {
                    rootSpeedXZ = glm::length(glm::vec2(rootWorldPos.x - st.prevRootWorldPos.x,
                                                        rootWorldPos.z - st.prevRootWorldPos.z)) / dt;
                }
                st.prevRootWorldPos = rootWorldPos;
                st.hasPrevRootPos = true;

                // Stance gating (Decision 1A): smoothly separate planted stance feet from lifted swinging feet on A-tier
                // so a high-swinging trailing/reaching foot spanning 3-4 stair steps never crushes the pelvis or gets
                // yanked downward into lower steps. B-tier stays GPU-pure with stanceW = 1.0 and maxPelvisDrop cap.
                auto computeStanceWeight = [&](float liftModel) -> float
                {
                    if (!isATier || !ctx.hasPreIKFootSample)
                    {
                        return 1.0f;
                    }
                    const float liftLo = 0.025f;
                    const float liftHi = std::max(liftLo + 0.04f, mSettings.footLiftThreshold);
                    const float t = std::clamp((liftModel - liftLo) / (liftHi - liftLo), 0.0f, 1.0f);
                    return 1.0f - t * t * (3.0f - 2.0f * t);
                };

                const float liftL = (isATier && ctx.hasPreIKFootSample)
                                            ? std::max(0.0f, footLModel.y - rig.Metrics().footHeightOffset)
                                            : 0.0f;
                const float liftR = (isATier && ctx.hasPreIKFootSample)
                                            ? std::max(0.0f, footRModel.y - rig.Metrics().footHeightOffset)
                                            : 0.0f;
                const float stanceWeightL = computeStanceWeight(liftL);
                const float stanceWeightR = computeStanceWeight(liftR);

                auto shapeFootDelta = [&](float rawDeltaY, float liftModel, float stanceW) -> float
                {
                    if (stanceW >= 0.999f)
                    {
                        return rawDeltaY;
                    }
                    if (rawDeltaY < 0.0f)
                    {
                        // Never yank a mid-air swinging foot downward toward a lower stair step.
                        return rawDeltaY * stanceW;
                    }
                    // Swinging over a higher step: guarantee at least +5 cm clearance above the tread without
                    // double-stacking the animated running kick height on top of the full step rise.
                    const float clearDelta = std::max(0.0f, rawDeltaY + 0.05f * ctx.instanceScale - liftModel * ctx.instanceScale);
                    return glm::mix(clearDelta, rawDeltaY, stanceW);
                };

                const float effRawLeftDeltaY = overhangL ? 0.0f : shapeFootDelta(st.rawLeftDeltaY, liftL, stanceWeightL);
                const float effRawRightDeltaY = overhangR ? 0.0f : shapeFootDelta(st.rawRightDeltaY, liftR, stanceWeightR);
                const glm::vec3 effRawLeftPullBack = overhangL ? glm::vec3(0.0f) : (st.rawLeftPullBackXZ * stanceWeightL);
                const glm::vec3 effRawRightPullBack = overhangR ? glm::vec3(0.0f) : (st.rawRightPullBackXZ * stanceWeightR);
                const float effRawLeftToeRoll = overhangL ? 0.0f : (st.rawLeftToeRollRad * stanceWeightL);
                const float effRawRightToeRoll = overhangR ? 0.0f : (st.rawRightToeRollRad * stanceWeightR);

                // Speed-aware pelvis drop cap: walking/standing retains full maxPelvisDrop (default 0.25 m),
                // while running/sprinting animations already carry ~15 cm of stance crouch and only need a
                // tighter supplemental drop (~55%) so fast stair descents never fold the trailing knee past ~130 deg.
                const float runSpeedT = std::clamp((rootSpeedXZ - 1.2f) / 2.0f, 0.0f, 1.0f);
                const float maxDrop = std::clamp(mSettings.maxPelvisDrop, 0.0f, 0.50f) * glm::mix(1.0f, 0.55f, runSpeedT);

                // On first init OR touchdown after airborne, snap smooth targets directly to freshly probed ground
                // so landing never blends from stale pre-jump terrain heights; footIKGroundAlpha handles the smooth fade-in.
                if (!st.initialized || justLanded)
                {
                    st.smoothLeftDeltaY = effRawLeftDeltaY;
                    st.smoothRightDeltaY = effRawRightDeltaY;
                    st.smoothLeftLedgeWeight = targetLedgeWeightL;
                    st.smoothRightLedgeWeight = targetLedgeWeightR;
                    st.smoothLeftNormal = st.rawLeftNormal;
                    st.smoothRightNormal = st.rawRightNormal;
                    st.smoothLeftPullBackXZ = effRawLeftPullBack;
                    st.smoothRightPullBackXZ = effRawRightPullBack;
                    st.smoothLeftToeRollRad = effRawLeftToeRoll;
                    st.smoothRightToeRollRad = effRawRightToeRoll;
                    const float pelvL = (!overhangL && st.smoothLeftDeltaY < 0.0f) ? (st.smoothLeftDeltaY * stanceWeightL * st.smoothLeftLedgeWeight) : 0.0f;
                    const float pelvR = (!overhangR && st.smoothRightDeltaY < 0.0f) ? (st.smoothRightDeltaY * stanceWeightR * st.smoothRightLedgeWeight) : 0.0f;
                    const float targetPelvis = std::clamp(std::min(pelvL, pelvR) / ctx.instanceScale, -maxDrop, 0.0f);
                    st.smoothPelvisOffsetY = targetPelvis;
                }
                else
                {
                    // Decision 2A: speed-adaptive, asymmetric foot damping (fast upward anti-penetration, smooth downward).
                    const float speedBoost = 1.0f + std::clamp((rootSpeedXZ - 1.2f) / 1.5f, 0.0f, 3.0f);
                    const float hlDown = mSettings.footHalfLifeSec / speedBoost;
                    const float hlUp = std::min(hlDown * 0.35f, 0.015f);
                    const float hlL = (effRawLeftDeltaY > st.smoothLeftDeltaY) ? hlUp : hlDown;
                    const float hlR = (effRawRightDeltaY > st.smoothRightDeltaY) ? hlUp : hlDown;

                    st.smoothLeftDeltaY = DampFloat(st.smoothLeftDeltaY, effRawLeftDeltaY, hlL, dt);
                    st.smoothRightDeltaY = DampFloat(st.smoothRightDeltaY, effRawRightDeltaY, hlR, dt);
                    st.smoothLeftLedgeWeight = DampFloat(st.smoothLeftLedgeWeight, targetLedgeWeightL, 0.055f, dt);
                    st.smoothRightLedgeWeight = DampFloat(st.smoothRightLedgeWeight, targetLedgeWeightR, 0.055f, dt);
                    st.smoothLeftNormal = glm::normalize(DampVec3(st.smoothLeftNormal, st.rawLeftNormal, hlDown, dt));
                    st.smoothRightNormal = glm::normalize(DampVec3(st.smoothRightNormal, st.rawRightNormal, hlDown, dt));
                    st.smoothLeftPullBackXZ = DampVec3(st.smoothLeftPullBackXZ, effRawLeftPullBack, hlDown, dt);
                    st.smoothRightPullBackXZ = DampVec3(st.smoothRightPullBackXZ, effRawRightPullBack, hlDown, dt);
                    st.smoothLeftToeRollRad = DampFloat(st.smoothLeftToeRollRad, effRawLeftToeRoll, hlDown, dt);
                    st.smoothRightToeRollRad = DampFloat(st.smoothRightToeRollRad, effRawRightToeRoll, hlDown, dt);

                    // Stance-gated & capped pelvis drop (Decision 1A) with snappy upward recovery off stairs.
                    const float pelvL = (!overhangL && st.smoothLeftDeltaY < 0.0f) ? (st.smoothLeftDeltaY * stanceWeightL * st.smoothLeftLedgeWeight) : 0.0f;
                    const float pelvR = (!overhangR && st.smoothRightDeltaY < 0.0f) ? (st.smoothRightDeltaY * stanceWeightR * st.smoothRightLedgeWeight) : 0.0f;
                    const float targetPelvis = std::clamp(std::min(pelvL, pelvR) / ctx.instanceScale, -maxDrop, 0.0f);
                    const float pelvHlDown = mSettings.pelvisHalfLifeSec / speedBoost;
                    const float pelvHlUp = std::min(pelvHlDown * 0.5f, 0.030f);
                    const float pelvHl = (targetPelvis > st.smoothPelvisOffsetY) ? pelvHlUp : pelvHlDown;
                    st.smoothPelvisOffsetY = DampFloat(st.smoothPelvisOffsetY, targetPelvis, pelvHl, dt);
                }

                const float userFootOffsetDelta = (mSettings.footHeightOffset - rig.Metrics().footHeightOffset) * ctx.instanceScale;
                const float effWeightL = st.footIKGroundAlpha * st.smoothLeftLedgeWeight;
                const float effWeightR = st.footIKGroundAlpha * st.smoothRightLedgeWeight;
                if (effWeightL > 1e-4f &&
                    (st.leftHit || std::fabs(st.smoothLeftDeltaY) > 1e-4f || std::fabs(userFootOffsetDelta) > 1e-4f))
                {
                    IKTarget tL;
                    tL.active = true;
                    tL.additiveTerrainDelta = true;
                    tL.terrainDeltaY = st.smoothLeftDeltaY + userFootOffsetDelta;
                    tL.terrainOffsetXZ = isATier ? st.smoothLeftPullBackXZ : glm::vec3(0.0f);
                    tL.toeRollRad = isATier ? st.smoothLeftToeRollRad : 0.0f;
                    const float footAnimY = std::max(footLModel.y, rig.Metrics().footHeightOffset);
                    tL.position = glm::vec3(worldFootL.x + tL.terrainOffsetXZ.x,
                                            rootWorldPos.y + footAnimY * ctx.instanceScale + tL.terrainDeltaY,
                                            worldFootL.z + tL.terrainOffsetXZ.z);
                    tL.hasGroundNormal = st.leftHit;
                    tL.groundNormal = st.smoothLeftNormal;
                    tL.weight = effWeightL;
                    ctx.targets["FootL"] = tL;
                }
                if (effWeightR > 1e-4f &&
                    (st.rightHit || std::fabs(st.smoothRightDeltaY) > 1e-4f || std::fabs(userFootOffsetDelta) > 1e-4f))
                {
                    IKTarget tR;
                    tR.active = true;
                    tR.additiveTerrainDelta = true;
                    tR.terrainDeltaY = st.smoothRightDeltaY + userFootOffsetDelta;
                    tR.terrainOffsetXZ = isATier ? st.smoothRightPullBackXZ : glm::vec3(0.0f);
                    tR.toeRollRad = isATier ? st.smoothRightToeRollRad : 0.0f;
                    const float footAnimY = std::max(footRModel.y, rig.Metrics().footHeightOffset);
                    tR.position = glm::vec3(worldFootR.x + tR.terrainOffsetXZ.x,
                                            rootWorldPos.y + footAnimY * ctx.instanceScale + tR.terrainDeltaY,
                                            worldFootR.z + tR.terrainOffsetXZ.z);
                    tR.hasGroundNormal = st.rightHit;
                    tR.groundNormal = st.smoothRightNormal;
                    tR.weight = effWeightR;
                    ctx.targets["FootR"] = tR;
                }

                // Do NOT double-multiply pelvisOffsetY by footIKGroundAlpha (solvers scale by effFootWeight).
                ctx.pelvisOffsetY = st.footIKGroundAlpha > 1e-4f ? st.smoothPelvisOffsetY : 0.0f;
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

    void IKSystem::BuildDebugLines(DebugLineList& out, DebugLineList& outXRay, const ModelAndInstanceData& scene) const
    {
        const int focusBone = (mSettings.hoveredBoneIndex >= 0) ? mSettings.hoveredBoneIndex : mSettings.selectedBoneIndex;
        const bool wantSkeleton = mSettings.showSkeleton3D || focusBone >= 0;
        const bool wantIKDebug = mSettings.enabled &&
                                 (mSettings.showTargets || mSettings.showProbes || mSettings.showPoles || mSettings.showLimits);
        if (!wantSkeleton && !wantIKDebug)
        {
            return;
        }

        if (mSettings.enabled && mSettings.showTargets && mSettings.enableLookAt)
        {
            DrawDiamond(out, mCurrentGazeWorld, 0.14f, glm::vec3(1.0f, 0.9f, 0.15f));
        }

        // Focus debug overlays on selected character (then followed character, then first A-tier character)
        // matching UserInterface::drawSkeletonVisualizerWindow so 2D and 3D always inspect the same character.
        std::vector<const ModelInstance*> drawList;
        auto tryPushByIdx = [&](int idx)
        {
            if (idx >= 0 && idx < static_cast<int>(scene.miModelInstances.size()) &&
                scene.miModelInstances[static_cast<size_t>(idx)])
            {
                const auto& cand = scene.miModelInstances[static_cast<size_t>(idx)];
                if (cand->GetModel() && cand->GetModel()->HasIKRig())
                {
                    drawList.push_back(cand.get());
                }
            }
        };
        tryPushByIdx(scene.miSelectedInstance);
        if (drawList.empty())
        {
            tryPushByIdx(scene.miFollowInstance);
        }
        if (drawList.empty())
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

        auto extractOrthonormalMat3 = [](const glm::mat4& m) -> glm::mat3
        {
            glm::vec3 x(m[0]), y(m[1]), z(m[2]);
            if (glm::length(x) > 1e-6f) x = glm::normalize(x);
            if (glm::length(y) > 1e-6f) y = glm::normalize(y);
            if (glm::length(z) > 1e-6f) z = glm::normalize(z);
            return glm::mat3(x, y, z);
        };

        DebugLineList& overlayOut = mSettings.skeletonXRay ? outXRay : out;
        std::vector<glm::mat4> globals;
        for (size_t di = 0; di < drawList.size(); ++di)
        {
            const ModelInstance* inst = drawList[di];
            if (inst == nullptr) continue;
            auto* mutInst = const_cast<ModelInstance*>(inst);
            const std::shared_ptr<Model> model = mutInst->GetModel();
            if (!model || !model->HasIKRig()) continue;
            const IKRigAsset& rig = model->GetIKRig();
            const AnimGraphInstance* graph = inst->GetGraph();
            const glm::mat4 world = mutInst->GetLocalTransformMatrix();
            const glm::mat3 worldRot = extractOrthonormalMat3(world);

            // 1) Foot probes (supports all 4 strategies: SingleRay / MidFootSphereCast / TwoPointHeelToe / ThreePointTriangle + Lock & XZ Pull-back)
            if (mSettings.enabled && mSettings.showProbes)
            {
                if (auto it = mStates.find(InstanceStateKey(*inst)); it != mStates.end())
                {
                    auto drawRing = [&](const glm::vec3& c, float rad, const glm::vec3& u, const glm::vec3& v, const glm::vec3& col)
                    {
                        constexpr int kSegs = 16;
                        glm::vec3 prev = c + u * rad;
                        for (int s = 1; s <= kSegs; ++s)
                        {
                            const float a = glm::two_pi<float>() * static_cast<float>(s) / static_cast<float>(kSegs);
                            const glm::vec3 cur = c + (u * std::cos(a) + v * std::sin(a)) * rad;
                            out.Line(prev, cur, col);
                            prev = cur;
                        }
                    };
                    auto drawProbe = [&](const FootProbeRecord& rec)
                    {
                        const FootProbeResult& res = rec.result;
                        for (int r = 0; r < res.debugRayCount && r < 3; ++r)
                        {
                            out.Line(res.debugRayStart[r], res.debugRayEnd[r], glm::vec3(0.55f, 0.55f, 0.55f));
                            if (res.debugHitValid[r])
                            {
                                DrawCross(out, res.debugHitPoint[r], 0.04f, res.onStepEdge ? glm::vec3(1.0f, 0.65f, 0.1f) : glm::vec3(0.2f, 1.0f, 0.3f));
                            }
                            else
                            {
                                DrawCross(out, res.debugRayEnd[r], 0.04f, glm::vec3(1.0f, 0.2f, 0.2f));
                            }
                        }
                        if (res.debugIsSphere && res.debugSphereRadius > 1e-3f)
                        {
                            const glm::vec3 sc = res.debugSphereCenter;
                            const float sr = res.debugSphereRadius;
                            const glm::vec3 sCol = res.onStepEdge ? glm::vec3(1.0f, 0.65f, 0.1f) : glm::vec3(0.25f, 0.9f, 1.0f);
                            drawRing(sc, sr, glm::vec3(1, 0, 0), glm::vec3(0, 0, 1), sCol);
                            drawRing(sc, sr, glm::vec3(1, 0, 0), glm::vec3(0, 1, 0), sCol);
                            drawRing(sc, sr, glm::vec3(0, 0, 1), glm::vec3(0, 1, 0), sCol);
                        }
                        if (res.hit && res.debugRayCount > 0)
                        {
                            const glm::vec3 p = res.debugHitPoint[0];
                            out.Line(p, p + res.groundNormal * 0.25f, glm::vec3(0.2f, 0.9f, 1.0f));
                        }
                        if (rec.locked)
                        {
                            drawRing(rec.lockedAnchorWorld + glm::vec3(0.0f, 0.01f, 0.0f), 0.085f,
                                     glm::vec3(1, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1.0f, 0.85f, 0.15f));
                        }
                        if (glm::length(rec.appliedPullBackXZ) > 0.003f)
                        {
                            const glm::vec3 base = rec.lockedAnchorWorld + glm::vec3(0.0f, 0.03f, 0.0f);
                            out.Line(base, base + rec.appliedPullBackXZ, glm::vec3(1.0f, 0.2f, 0.9f));
                            DrawCross(out, base + rec.appliedPullBackXZ, 0.03f, glm::vec3(1.0f, 0.2f, 0.9f));
                        }
                    };
                    drawProbe(it->second.leftProbe);
                    drawProbe(it->second.rightProbe);
                }
            }

            // 2) Active targets & Manual overrides
            if (mSettings.enabled && mSettings.showTargets && graph != nullptr)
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

            // 3) 3D Skeleton, Hovered Bone Highlight, Poles & Parent-Rest-Anchored Swing/Twist/Hinge Limits
            // (only when clean CPU pose exists — never calls EnsureCpuPose on B/C!)
            const bool needPose = (mSettings.showPoles || mSettings.showLimits || (di == 0 && wantSkeleton));
            if (needPose && inst->IsCpuAuthoritative() && inst->HasCleanCpuPose())
            {
                const auto& parents = model->GetNodeParentIndices();
                const auto& bindPose = model->GetBindPose();
                const std::vector<Transform>& cpuPose = mutInst->MutableCpuPose();
                Pose pView{const_cast<Transform*>(cpuPose.data()), static_cast<uint32_t>(cpuPose.size())};
                ComputeModelSpaceGlobals(parents, bindPose, pView, globals);

                // 3a) 3D Skeleton & Hovered/Selected Bone Highlight on primary focused character (Decision 2A)
                if (di == 0 && wantSkeleton && !globals.empty())
                {
                    std::vector<uint8_t> isTwist(globals.size(), 0);
                    for (const IKTwistDriver& td : rig.TwistDrivers())
                    {
                        if (td.drivenNode >= 0 && static_cast<size_t>(td.drivenNode) < isTwist.size())
                        {
                            isTwist[static_cast<size_t>(td.drivenNode)] = 1;
                        }
                    }

                    if (mSettings.showSkeleton3D)
                    {
                        for (size_t ni = 0; ni < globals.size(); ++ni)
                        {
                            const glm::vec3 pCur = glm::vec3(world * globals[ni][3]);
                            const int32_t p = parents[ni];
                            if (p >= 0 && static_cast<size_t>(p) < globals.size())
                            {
                                const glm::vec3 pPar = glm::vec3(world * globals[static_cast<size_t>(p)][3]);
                                const glm::vec3 col = isTwist[ni] ? glm::vec3(1.0f, 0.65f, 0.15f) : glm::vec3(0.22f, 0.82f, 0.96f);
                                overlayOut.Line(pPar, pCur, col);
                            }
                            DrawCross(overlayOut, pCur, isTwist[ni] ? 0.018f : 0.012f,
                                      isTwist[ni] ? glm::vec3(1.0f, 0.78f, 0.25f) : glm::vec3(0.75f, 0.95f, 1.0f));
                        }
                    }

                    if (focusBone >= 0 && static_cast<size_t>(focusBone) < globals.size())
                    {
                        const glm::mat4 mW = world * globals[static_cast<size_t>(focusBone)];
                        const glm::vec3 posW = glm::vec3(mW[3]);
                        const glm::mat3 rotW = extractOrthonormalMat3(mW);
                        const glm::vec3 kHiCol(1.0f, 0.92f, 0.12f);
                        const glm::vec3 kHiLink(1.0f, 0.35f, 0.90f);

                        // Double diamond at joint pivot + local XYZ axes
                        DrawDiamond(overlayOut, posW, 0.036f, kHiCol);
                        DrawDiamond(overlayOut, posW, 0.020f, kHiLink);
                        const float axLen = 0.11f;
                        overlayOut.Line(posW, posW + rotW[0] * axLen, glm::vec3(1.0f, 0.18f, 0.18f));
                        overlayOut.Line(posW, posW + rotW[1] * axLen, glm::vec3(0.18f, 1.0f, 0.25f));
                        overlayOut.Line(posW, posW + rotW[2] * axLen, glm::vec3(0.25f, 0.55f, 1.0f));

                        // Highlight parent->focus and focus->direct children segments
                        const int32_t p = parents[static_cast<size_t>(focusBone)];
                        if (p >= 0 && static_cast<size_t>(p) < globals.size())
                        {
                            overlayOut.Line(glm::vec3(world * globals[static_cast<size_t>(p)][3]), posW, kHiCol);
                        }
                        for (size_t ci = 0; ci < parents.size(); ++ci)
                        {
                            if (parents[ci] == focusBone && ci < globals.size())
                            {
                                overlayOut.Line(posW, glm::vec3(world * globals[ci][3]), kHiLink);
                            }
                        }
                    }
                }

                // 3b) Pole vectors
                if (mSettings.enabled && mSettings.showPoles)
                {
                    for (const IKChainDesc& chain : rig.Chains())
                    {
                        if (!chain.enabled || chain.nodeIndices.size() < 3) continue;
                        const int32_t mid = chain.nodeIndices[1];
                        if (mid < 0 || static_cast<size_t>(mid) >= globals.size()) continue;
                        const glm::vec3 midW = glm::vec3(world * globals[static_cast<size_t>(mid)][3]);
                        const glm::vec3 poleDirW = glm::normalize(worldRot * chain.defaultPoleLocal);
                        overlayOut.Line(midW, midW + poleDirW * 0.35f, glm::vec3(1.0f, 0.2f, 0.9f));
                        DrawCross(overlayOut, midW + poleDirW * 0.35f, 0.04f, glm::vec3(1.0f, 0.2f, 0.9f));
                    }
                }

                // 3c) Parent-Rest-Anchored Swing / Twist / Hinge Limit Ranges + Live Needles (Decision 6A)
                if (mSettings.enabled && mSettings.showLimits)
                {
                    const bool filterToFocus = (di == 0 && mSettings.showLimitsFocusedOnly && focusBone >= 0 &&
                                                rig.FindLimitForNode(focusBone) != nullptr);
                    for (const IKJointLimit& lim : rig.JointLimits())
                    {
                        if (lim.nodeIndex < 0 || static_cast<size_t>(lim.nodeIndex) >= globals.size() ||
                            static_cast<size_t>(lim.nodeIndex) >= bindPose.size() ||
                            static_cast<size_t>(lim.nodeIndex) >= cpuPose.size())
                        {
                            continue;
                        }
                        if (filterToFocus && lim.nodeIndex != focusBone)
                        {
                            continue;
                        }

                        const bool isFocused = (di == 0 && lim.nodeIndex == focusBone);
                        const float radius = isFocused ? 0.21f : 0.13f;

                        // Anchor limit gizmo in Parent(current) * Rest(node) so limits stay fixed to parent frame
                        // while the live bone needle moves inside the allowed range.
                        const glm::vec3 posW = glm::vec3((world * globals[static_cast<size_t>(lim.nodeIndex)])[3]);
                        const int32_t p = parents[static_cast<size_t>(lim.nodeIndex)];
                        const glm::mat3 parentRotM = (p >= 0 && static_cast<size_t>(p) < globals.size())
                                                             ? extractOrthonormalMat3(globals[static_cast<size_t>(p)])
                                                             : glm::mat3(1.0f);
                        const glm::quat qRestLocal = glm::normalize(bindPose[static_cast<size_t>(lim.nodeIndex)].R);
                        const glm::mat3 rotRestW = worldRot * parentRotM * glm::mat3_cast(qRestLocal);

                        glm::quat qDelta = glm::normalize(glm::inverse(qRestLocal) * glm::normalize(cpuPose[static_cast<size_t>(lim.nodeIndex)].R));
                        if (qDelta.w < 0.0f) qDelta = -qDelta;

                        if (lim.type == IKLimitType::Hinge)
                        {
                            const glm::vec3 axL = glm::length(lim.hingeAxis) > 1e-5f ? glm::normalize(lim.hingeAxis) : glm::vec3(1, 0, 0);
                            glm::vec3 refL = (std::fabs(axL.y) < 0.9f) ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
                            refL = glm::normalize(refL - axL * glm::dot(refL, axL));
                            const glm::vec3 axW = glm::normalize(rotRestW * axL);
                            const glm::vec3 refW = glm::normalize(rotRestW * refL);

                            const float minRad = glm::radians(lim.minAngleDeg);
                            const float maxRad = glm::radians(lim.maxAngleDeg);
                            DrawArc(overlayOut, posW, axW, refW, minRad, maxRad, radius, glm::vec3(1.0f, 0.85f, 0.12f));
                            // 0-deg rest tick
                            overlayOut.Line(posW, posW + refW * (radius * 0.95f), glm::vec3(0.85f, 0.85f, 0.85f));

                            // Current live hinge angle needle
                            glm::quat qSw, qTw;
                            float curAng = 0.0f;
                            DecomposeSwingTwist(qDelta, axL, qSw, qTw, curAng);
                            const float softMargin = std::clamp(lim.softness, 0.0f, kMaxJointLimitSoftness) * 0.5f * std::max(0.01f, maxRad - minRad);
                            const bool atLim = (curAng <= minRad + 0.01f || curAng >= maxRad - 0.01f);
                            const bool inSoft = (!atLim) && (curAng >= maxRad - softMargin || (minRad < -1e-3f && curAng <= minRad + softMargin));
                            const glm::vec3 needleCol = atLim ? glm::vec3(1.0f, 0.2f, 0.2f)
                                                              : (inSoft ? glm::vec3(1.0f, 0.85f, 0.1f) : glm::vec3(0.2f, 1.0f, 0.35f));
                            const glm::vec3 needleTip = posW + (glm::angleAxis(curAng, axW) * refW) * (radius * 1.18f);
                            overlayOut.Line(posW, needleTip, needleCol);
                            DrawCross(overlayOut, needleTip, 0.016f, needleCol);
                        }
                        else if (lim.type == IKLimitType::SwingTwist)
                        {
                            // Exact same orthonormal basis as IKMath::ClampJointRotation
                            const glm::vec3 tAxis = glm::length(lim.twistAxis) > 1e-5f ? glm::normalize(lim.twistAxis) : glm::vec3(0, 1, 0);
                            const glm::vec3 refX = (std::fabs(tAxis.x) < 0.9f) ? glm::vec3(1, 0, 0) : glm::vec3(0, 0, 1);
                            const glm::vec3 xAxis = glm::normalize(refX - tAxis * glm::dot(refX, tAxis));
                            const glm::vec3 zAxis = glm::normalize(glm::cross(xAxis, tAxis));

                            // 1) Asymmetric 4-quadrant Swing elliptical cone (using exact angleAxis(sVec) * tAxis)
                            constexpr int kConeSegs = 32;
                            glm::vec3 prevPt(0.0f);
                            for (int s = 0; s <= kConeSegs; ++s)
                            {
                                const float phi = (static_cast<float>(s) / static_cast<float>(kConeSegs)) * glm::two_pi<float>();
                                const float cp = std::cos(phi);
                                const float sp = std::sin(phi);
                                const float limX = glm::radians(cp >= 0.0f ? lim.swingPosXDeg : lim.swingNegXDeg);
                                const float limZ = glm::radians(sp >= 0.0f ? lim.swingPosZDeg : lim.swingNegZDeg);
                                const glm::vec3 sVec = xAxis * (cp * limX) + zAxis * (sp * limZ);
                                const float theta = glm::length(sVec);
                                const glm::vec3 localDir =
                                        theta > 1e-5f ? (glm::angleAxis(theta, sVec / theta) * tAxis) : tAxis;
                                const glm::vec3 pt = posW + (rotRestW * localDir) * radius;
                                if (s > 0)
                                {
                                    overlayOut.Line(prevPt, pt, glm::vec3(1.0f, 0.55f, 0.12f));
                                }
                                if ((s % 4) == 0)
                                {
                                    // Color-code the 4 cardinal swing directions (+X red-orange, -X yellow-orange, +Z green, -Z teal)
                                    glm::vec3 ribCol(0.95f, 0.50f, 0.15f);
                                    if (s == 0 || s == kConeSegs) ribCol = glm::vec3(1.0f, 0.25f, 0.25f);      // +X swing
                                    else if (s == kConeSegs / 2) ribCol = glm::vec3(1.0f, 0.85f, 0.20f);       // -X swing
                                    else if (s == kConeSegs / 4) ribCol = glm::vec3(0.25f, 0.95f, 0.45f);      // +Z swing
                                    else if (s == (3 * kConeSegs) / 4) ribCol = glm::vec3(0.20f, 0.85f, 0.95f);// -Z swing
                                    overlayOut.Line(posW, pt, ribCol);
                                }
                                prevPt = pt;
                            }

                            // 2) Live Swing direction needle inside the cone
                            glm::quat qSwing, qTwist;
                            float twistRad = 0.0f;
                            DecomposeSwingTwist(qDelta, tAxis, qSwing, qTwist, twistRad);
                            float swingNormR = 0.0f;
                            {
                                const glm::vec3 sv(qSwing.x, qSwing.y, qSwing.z);
                                const float sh = glm::length(sv);
                                if (sh > 1e-6f)
                                {
                                    const float sa = 2.0f * std::atan2(sh, qSwing.w);
                                    const glm::vec3 sd = sv / sh;
                                    const float sx = sa * glm::dot(sd, xAxis);
                                    const float sz = sa * glm::dot(sd, zAxis);
                                    const float lx = std::max(glm::radians(1.0f), glm::radians(sx >= 0.0f ? lim.swingPosXDeg : lim.swingNegXDeg));
                                    const float lz = std::max(glm::radians(1.0f), glm::radians(sz >= 0.0f ? lim.swingPosZDeg : lim.swingNegZDeg));
                                    swingNormR = std::sqrt((sx * sx) / (lx * lx) + (sz * sz) / (lz * lz));
                                }
                            }
                            const float soft = std::clamp(lim.softness, 0.0f, kMaxJointLimitSoftness);
                            const glm::vec3 swCol = swingNormR >= 0.98f
                                                            ? glm::vec3(1.0f, 0.2f, 0.2f)
                                                            : (swingNormR >= 1.0f - soft ? glm::vec3(1.0f, 0.85f, 0.1f)
                                                                                         : glm::vec3(0.2f, 1.0f, 0.35f));
                            const glm::vec3 curDirW = glm::normalize(rotRestW * (qSwing * tAxis));
                            const glm::vec3 swTip = posW + curDirW * (radius * 1.18f);
                            overlayOut.Line(posW, swTip, swCol);
                            DrawCross(overlayOut, swTip, 0.016f, swCol);

                            // 3) Twist range fan arc in plane perpendicular to twistAxis + live Twist needle
                            const glm::vec3 tAxisW = glm::normalize(rotRestW * tAxis);
                            const glm::vec3 xAxisW = glm::normalize(rotRestW * xAxis);
                            const glm::vec3 twCenter = posW + tAxisW * (radius * 0.42f);
                            const float twRadius = radius * 0.62f;
                            const float twMinRad = glm::radians(lim.twistMinDeg);
                            const float twMaxRad = glm::radians(lim.twistMaxDeg);
                            DrawArc(overlayOut, twCenter, tAxisW, xAxisW, twMinRad, twMaxRad, twRadius, glm::vec3(0.72f, 0.38f, 1.0f));
                            // 0-deg twist tick
                            overlayOut.Line(twCenter, twCenter + xAxisW * (twRadius * 0.92f), glm::vec3(0.85f, 0.85f, 0.85f));
                            const float twSoft = soft * 0.5f * std::max(0.01f, twMaxRad - twMinRad);
                            const bool twAtLim = (twistRad <= twMinRad + 0.01f || twistRad >= twMaxRad - 0.01f);
                            const bool twInSoft = (!twAtLim) && (twistRad >= twMaxRad - twSoft || twistRad <= twMinRad + twSoft);
                            const glm::vec3 twCol = twAtLim ? glm::vec3(1.0f, 0.2f, 0.2f)
                                                            : (twInSoft ? glm::vec3(1.0f, 0.85f, 0.1f) : glm::vec3(0.15f, 0.95f, 1.0f));
                            const glm::vec3 twTip = twCenter + (glm::angleAxis(twistRad, tAxisW) * xAxisW) * (twRadius * 1.18f);
                            overlayOut.Line(twCenter, twTip, twCol);
                            DrawCross(overlayOut, twTip, 0.013f, twCol);
                        }
                    }
                }
            }
        }
    }
} // namespace RAnimation
