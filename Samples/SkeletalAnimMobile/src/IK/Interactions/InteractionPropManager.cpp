#include <IK/Interactions/InteractionPropManager.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include <glm/gtc/constants.hpp>

#include <Collision/CollisionSystem.h>
#include <IK/IKMath.h>
#include <IK/Interactions/InteractionCommon.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    namespace
    {
        using namespace InteractionCommon;

        glm::quat EulerXYZDegToQuat(const glm::vec3& deg)
        {
            const glm::quat qx = glm::angleAxis(glm::radians(deg.x), glm::vec3(1.0f, 0.0f, 0.0f));
            const glm::quat qy = glm::angleAxis(glm::radians(deg.y), glm::vec3(0.0f, 1.0f, 0.0f));
            const glm::quat qz = glm::angleAxis(glm::radians(deg.z), glm::vec3(0.0f, 0.0f, 1.0f));
            return glm::normalize(qx * qy * qz);
        }

        glm::quat ExtractUprightYawQuat(const glm::quat& rot, const glm::quat& fallback)
        {
            const glm::vec3 xAxis = rot * glm::vec3(1.0f, 0.0f, 0.0f);
            const glm::vec2 xXZ(xAxis.x, xAxis.z);
            if (glm::length(xXZ) > 1e-3f)
            {
                return glm::angleAxis(std::atan2(-xXZ.y, xXZ.x), glm::vec3(0.0f, 1.0f, 0.0f));
            }
            const glm::vec3 zAxis = rot * glm::vec3(0.0f, 0.0f, 1.0f);
            const glm::vec2 zXZ(zAxis.x, zAxis.z);
            if (glm::length(zXZ) > 1e-3f)
            {
                return glm::angleAxis(std::atan2(zXZ.x, zXZ.y), glm::vec3(0.0f, 1.0f, 0.0f));
            }
            return fallback;
        }

        GraspArchetype ParseGraspArchetype(const std::string& archetypeStr, const std::string& kind)
        {
            if (archetypeStr == "CylinderWrap" || (archetypeStr.empty() && kind == "Tumbler"))
            {
                return GraspArchetype::CylinderWrap;
            }
            if (archetypeStr == "TopPinch" || (archetypeStr.empty() && kind == "TeaBowl"))
            {
                return GraspArchetype::TopPinch;
            }
            return GraspArchetype::HandleGrip;
        }

        CaseGraspArchetype ParseCaseGraspArchetype(const std::string& archetypeStr, const std::string& kind)
        {
            if (archetypeStr == "SideHandlesUnderhand" || (archetypeStr.empty() && kind == "AmmoCrate"))
            {
                return CaseGraspArchetype::SideHandlesUnderhand;
            }
            if (archetypeStr == "BottomEdgeCradle" || (archetypeStr.empty() && kind == "WoodenCrate"))
            {
                return CaseGraspArchetype::BottomEdgeCradle;
            }
            if (archetypeStr == "TopHandleSingle" || (archetypeStr.empty() && kind == "ToolBox"))
            {
                return CaseGraspArchetype::TopHandleSingle;
            }
            if (archetypeStr == "SideClamp")
            {
                return CaseGraspArchetype::SideClamp;
            }
            return CaseGraspArchetype::SideHandlesOverhand;
        }

        void ApplyCupAutoGraspConfig(InteractiveProp& p, const Model* model, float instanceScale)
        {
            const float scale = std::max(1e-3f, instanceScale);
            bool hasBounds = false;
            glm::vec3 bMin(0.0f);
            glm::vec3 bMax(0.0f);
            if (model != nullptr && model->GetLocalBounds().valid)
            {
                hasBounds = true;
                bMin = model->GetLocalBounds().aabbMin * scale;
                bMax = model->GetLocalBounds().aabbMax * scale;
                const glm::vec3 ext = glm::max(bMax - bMin, glm::vec3(0.02f));
                p.autoBoundsRadius = std::clamp(0.5f * std::max(ext.x, ext.z), 0.015f, 0.12f);
                p.autoBoundsHeight = std::clamp(ext.y, 0.02f, 0.35f);
                p.halfExtents = 0.5f * ext;
            }
            else if (p.graspArchetype == GraspArchetype::CylinderWrap)
            {
                p.autoBoundsRadius = 0.0395f * scale;
                p.autoBoundsHeight = 0.135f * scale;
                p.halfExtents = glm::vec3(p.autoBoundsRadius, 0.5f * p.autoBoundsHeight, p.autoBoundsRadius);
            }
            else if (p.graspArchetype == GraspArchetype::TopPinch)
            {
                p.autoBoundsRadius = 0.052f * scale;
                p.autoBoundsHeight = 0.058f * scale;
                p.halfExtents = glm::vec3(p.autoBoundsRadius, 0.5f * p.autoBoundsHeight, p.autoBoundsRadius);
            }
            else
            {
                p.autoBoundsRadius = 0.045f * scale;
                p.autoBoundsHeight = 0.10f * scale;
                p.halfExtents = glm::vec3(0.055f, 0.05f, 0.045f) * scale;
            }

            if (p.graspArchetype == GraspArchetype::CylinderWrap)
            {
                p.targetFingerClosure = std::clamp(0.45f - (p.autoBoundsRadius - 0.030f) * 12.0f, 0.25f, 0.65f);
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f)
                {
                    const float midY = hasBounds ? (0.5f * (bMin.y + bMax.y)) : (0.5f * p.autoBoundsHeight);
                    p.gripOffsetLocalR = glm::vec3(0.0f, midY, 0.0f);
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-(0.0315f + p.autoBoundsRadius), 0.129f, -0.010f);
                    p.gripRotationLocalR = EulerXYZDegToQuat(glm::vec3(90.0f, 0.0f, 0.0f));
                    p.hasHandGripPoseR = true;
                }
            }
            else if (p.graspArchetype == GraspArchetype::TopPinch)
            {
                p.targetFingerClosure = std::clamp(0.56f - (p.autoBoundsRadius - 0.040f) * 8.5f, 0.28f, 0.65f);
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f)
                {
                    const float topY = hasBounds ? bMax.y : p.autoBoundsHeight;
                    p.gripOffsetLocalR = glm::vec3(0.0f, topY, 0.0f);
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.035f, 0.0975f, -0.010f);
                    p.gripRotationLocalR = EulerXYZDegToQuat(glm::vec3(0.0f, 0.0f, -90.0f));
                    p.hasHandGripPoseR = true;
                }
            }
            else
            {
                p.targetFingerClosure = 1.0f;
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.042f, 0.125f, -0.008f);
                    p.gripRotationLocalR = EulerXYZDegToQuat(glm::vec3(90.0f, -15.0f, 0.0f));
                    p.hasHandGripPoseR = true;
                }
            }
        }

        void ApplyCaseAutoGraspConfig(InteractiveProp& p, const Model* model, float instanceScale)
        {
            const float scale = std::max(1e-3f, instanceScale);
            bool hasBounds = false;
            glm::vec3 bMin(0.0f);
            glm::vec3 bMax(0.0f);
            if (model != nullptr && model->GetLocalBounds().valid)
            {
                hasBounds = true;
                bMin = model->GetLocalBounds().aabbMin * scale;
                bMax = model->GetLocalBounds().aabbMax * scale;
                p.autoBoundsHalfExtents = glm::max(0.5f * (bMax - bMin), glm::vec3(0.05f));
                p.localBottomOffsetY = bMin.y;
            }
            else if (p.caseArchetype == CaseGraspArchetype::SideHandlesUnderhand)
            {
                p.autoBoundsHalfExtents = glm::vec3(0.268f, 0.140f, 0.150f) * scale;
                p.localBottomOffsetY = 0.0f;
            }
            else if (p.caseArchetype == CaseGraspArchetype::BottomEdgeCradle)
            {
                p.autoBoundsHalfExtents = glm::vec3(0.22f, 0.17f, 0.18f) * scale;
                p.localBottomOffsetY = 0.0f;
            }
            else if (p.caseArchetype == CaseGraspArchetype::TopHandleSingle)
            {
                p.autoBoundsHalfExtents = glm::vec3(0.10f, 0.125f, 0.21f) * scale;
                p.localBottomOffsetY = 0.0f;
            }
            else
            {
                p.autoBoundsHalfExtents = glm::vec3(0.33f, 0.19f, 0.19f) * scale;
                p.localBottomOffsetY = -p.autoBoundsHalfExtents.y;
            }
            p.halfExtents = p.autoBoundsHalfExtents;

            if (p.caseArchetype == CaseGraspArchetype::TopHandleSingle)
            {
                p.twoHanded = false;
                p.targetFingerClosure = 1.0f;
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f)
                {
                    const float topY = hasBounds ? bMax.y : (0.245f * scale);
                    p.gripOffsetLocalR = glm::vec3(0.0f, topY, 0.0f);
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.028f, 0.112f, 0.008f);
                    p.hasHandGripPoseR = true;
                }
                return;
            }

            p.twoHanded = true;
            if (p.caseArchetype == CaseGraspArchetype::BottomEdgeCradle)
            {
                p.targetFingerClosure = 0.85f;
                if (glm::length(p.gripOffsetLocalL) <= 1e-5f || glm::length(p.gripOffsetLocalR) <= 1e-5f)
                {
                    const float minX = hasBounds ? bMin.x : -p.autoBoundsHalfExtents.x;
                    const float maxX = hasBounds ? bMax.x : +p.autoBoundsHalfExtents.x;
                    const float minY = hasBounds ? bMin.y : 0.0f;
                    const float midZ = hasBounds ? (0.5f * (bMin.z + bMax.z)) : 0.0f;
                    p.gripOffsetLocalL = glm::vec3(minX - 0.016f * scale, minY - 0.006f * scale, midZ + 0.02f * scale);
                    p.gripOffsetLocalR = glm::vec3(maxX + 0.016f * scale, minY - 0.006f * scale, midZ + 0.02f * scale);
                }
                if (!p.hasHandGripPoseL)
                {
                    p.handGripOffsetLocalL = glm::vec3(0.026f, 0.095f, 0.0f);
                    p.hasHandGripPoseL = true;
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.026f, 0.095f, 0.0f);
                    p.hasHandGripPoseR = true;
                }
            }
            else if (p.caseArchetype == CaseGraspArchetype::SideHandlesUnderhand)
            {
                p.targetFingerClosure = 0.96f;
                if (glm::length(p.gripOffsetLocalL) <= 1e-5f) p.gripOffsetLocalL = glm::vec3(-0.268f, 0.195f, 0.0f) * scale;
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f) p.gripOffsetLocalR = glm::vec3(0.268f, 0.195f, 0.0f) * scale;
                if (!p.hasHandGripPoseL)
                {
                    p.handGripOffsetLocalL = glm::vec3(0.032f, 0.104f, 0.004f);
                    p.hasHandGripPoseL = true;
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.032f, 0.104f, 0.004f);
                    p.hasHandGripPoseR = true;
                }
            }
            else
            {
                p.targetFingerClosure = (p.caseArchetype == CaseGraspArchetype::SideClamp) ? 0.45f : 1.0f;
                if (glm::length(p.gripOffsetLocalL) <= 1e-5f) p.gripOffsetLocalL = glm::vec3(-0.323f, 0.055f, 0.0f) * scale;
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f) p.gripOffsetLocalR = glm::vec3(0.323f, 0.055f, 0.0f) * scale;
                if (!p.hasHandGripPoseL)
                {
                    p.handGripOffsetLocalL = glm::vec3(0.028f, 0.115f, 0.0f);
                    p.hasHandGripPoseL = true;
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.028f, 0.112f, 0.008f);
                    p.hasHandGripPoseR = true;
                }
            }
        }
    } // namespace

    void InteractionPropManager::Reset(ModelAndInstanceData* scene, CollisionSystem* lastCollision)
    {
        if (scene != nullptr)
        {
            for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
            {
                if (inst && inst->HasRuntimeTransform())
                {
                    inst->ClearRuntimeTransform();
                }
            }
        }
        mProps.clear();
        mLastPropSignature = 0;
        mGazeCruiseTime = 0.0f;
        if (lastCollision != nullptr && lastCollision->IsInitialized())
        {
            lastCollision->SyncDynamicObstacles({});
        }
    }

    uint64_t InteractionPropManager::ComputeScenePropSignature(const ModelAndInstanceData& scene) const
    {
        uint64_t h = 14695981039346656037ULL;
        const auto mix = [&h](uint64_t v)
        {
            h ^= v;
            h *= 1099511628211ULL;
        };
        const auto mixStr = [&mix](const std::string& s)
        {
            mix(static_cast<uint64_t>(s.size()));
            for (unsigned char c : s) mix(static_cast<uint64_t>(c));
        };
        const auto mixFloat = [&mix](float f)
        {
            if (f == 0.0f) f = 0.0f;
            uint32_t bits = 0;
            std::memcpy(&bits, &f, sizeof(bits));
            mix(static_cast<uint64_t>(bits));
        };
        const auto mixVec3 = [&mixFloat](const glm::vec3& v)
        {
            mixFloat(v.x);
            mixFloat(v.y);
            mixFloat(v.z);
        };
        mix(static_cast<uint64_t>(scene.miStaticLayers.size()));
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            mix(static_cast<uint64_t>(layer.statics.ikStations.size()));
            mix(static_cast<uint64_t>(layer.statics.handrails.size()));
            mix(static_cast<uint64_t>(layer.statics.ladders.size()));
        }
        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->GetPropConfig().has_value()) continue;
            const PropConfig& cfg = *inst->GetPropConfig();
            mix(inst->GetEntityId());
            mixFloat(inst->GetScale());
            mix(cfg.parentEntity);
            mixStr(cfg.kind);
            mixStr(cfg.stationType);
            mixStr(cfg.gripArchetype);
            mix(static_cast<uint64_t>(cfg.twoHanded ? 1 : 0));
            mix(static_cast<uint64_t>(cfg.attachable ? 1 : 0));
            mixVec3(cfg.gripOffsetLocalR);
            mixVec3(cfg.gripOffsetLocalL);
            mixVec3(cfg.handGripOffsetLocalR);
            mixVec3(cfg.handGripOffsetLocalL);
            mixVec3(cfg.gripRotationEulerLocalR);
            mixVec3(cfg.gripRotationEulerLocalL);
            mixVec3(cfg.parentLocalOffset);
        }
        return h;
    }

    bool InteractionPropManager::HasSceneChanged(const ModelAndInstanceData& scene) const
    {
        return mLastPropSignature == 0 || ComputeScenePropSignature(scene) != mLastPropSignature;
    }

    bool InteractionPropManager::SyncFromScene(ModelAndInstanceData& scene, const std::vector<StaticIKStation>& stations)
    {
        const uint64_t sig = ComputeScenePropSignature(scene);
        if (mLastPropSignature != 0 && sig == mLastPropSignature)
        {
            return false;
        }
        mProps.clear();

        // 1) Bind real ModelInstance props authored in the level (customData ranim:prop).
        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->GetPropConfig().has_value()) continue;
            const PropConfig& cfg = *inst->GetPropConfig();
            const float instScale = std::max(1e-3f, inst->GetScale());
            InteractiveProp p;
            p.name = cfg.kind.empty() ? "Prop" : cfg.kind;
            p.stationType = cfg.stationType;
            p.propEntityId = inst->GetEntityId();
            p.parentPropEntityId = cfg.parentEntity;
            p.parentLocalOffset = cfg.parentLocalOffset * instScale;
            p.restPosition = inst->GetAuthoredTranslation();
            p.restRotation = inst->GetAuthoredRotationQuat();
            p.position = p.restPosition;
            p.rotation = p.restRotation;
            p.gripOffsetLocalR = cfg.gripOffsetLocalR * instScale;
            p.gripOffsetLocalL = cfg.gripOffsetLocalL * instScale;
            p.handGripOffsetLocalR = cfg.handGripOffsetLocalR;
            p.handGripOffsetLocalL = cfg.handGripOffsetLocalL;
            p.gripRotationLocalR = EulerXYZDegToQuat(cfg.gripRotationEulerLocalR);
            p.gripRotationLocalL = EulerXYZDegToQuat(cfg.gripRotationEulerLocalL);
            p.hasHandGripPoseR = (glm::length(cfg.handGripOffsetLocalR) > 1e-5f ||
                                  glm::length(cfg.gripRotationEulerLocalR) > 1e-5f);
            p.hasHandGripPoseL = (glm::length(cfg.handGripOffsetLocalL) > 1e-5f ||
                                  glm::length(cfg.gripRotationEulerLocalL) > 1e-5f);
            p.twoHanded = cfg.twoHanded;
            p.attachable = cfg.attachable;
            const Model* propModel = inst->GetModel().get();
            if (propModel != nullptr && propModel->GetLocalBounds().valid)
            {
                p.localBottomOffsetY = propModel->GetLocalBounds().aabbMin.y * instScale;
            }
            if (cfg.kind == "Cup" || cfg.kind == "Tumbler" || cfg.kind == "TeaBowl")
            {
                p.kind = InteractivePropKind::Cup;
                p.graspArchetype = ParseGraspArchetype(cfg.gripArchetype, cfg.kind);
                ApplyCupAutoGraspConfig(p, propModel, instScale);
            }
            else if (cfg.kind == "DoorLeaf")
            {
                p.kind = InteractivePropKind::DoorLeaf;
                p.halfExtents = glm::vec3(0.49f, 1.045f, 0.032f) * instScale;
            }
            else if (cfg.kind == "DoorLever" || cfg.kind == "DoorHandle")
            {
                p.kind = InteractivePropKind::DoorHandle;
                p.halfExtents = glm::vec3(0.07f, 0.015f, 0.04f) * instScale;
                if (glm::length(p.gripOffsetLocalR) <= 1e-5f)
                {
                    p.gripOffsetLocalR = glm::vec3(-0.068f, 0.0f, 0.065f) * instScale;
                }
                if (!p.hasHandGripPoseR)
                {
                    p.handGripOffsetLocalR = glm::vec3(-0.032f, 0.095f, -0.006f);
                    p.hasHandGripPoseR = true;
                }
            }
            else if (cfg.kind == "CarryCase" || cfg.kind == "Case" ||
                     cfg.kind == "AmmoCrate" || cfg.kind == "WoodenCrate" || cfg.kind == "ToolBox")
            {
                p.kind = InteractivePropKind::Case;
                p.caseArchetype = ParseCaseGraspArchetype(cfg.gripArchetype, cfg.kind);
                ApplyCaseAutoGraspConfig(p, propModel, instScale);
            }
            else if (cfg.kind == "GazeTarget")
            {
                p.kind = InteractivePropKind::GazeTarget;
                p.halfExtents = glm::vec3(0.12f, 0.12f, 0.12f) * instScale;
            }
            mProps.push_back(std::move(p));
        }

        for (InteractiveProp& p : mProps)
        {
            if (p.parentPropEntityId == kInvalidEntityId) continue;
            for (size_t i = 0; i < mProps.size(); ++i)
            {
                if (mProps[i].propEntityId == p.parentPropEntityId)
                {
                    p.pairedDoorLeafIndex = static_cast<int>(i);
                    p.restLocalRelRot = glm::normalize(glm::inverse(mProps[i].restRotation) * p.restRotation);
                    break;
                }
            }
        }

        // 2) Fallback synthetic placeholders for headless unit tests lacking authored prop ModelInstances
        for (const StaticIKStation& st : stations)
        {
            if (st.stationType == "HandIK_Cup" && FindPropForStation(st.stationType) < 0)
            {
                InteractiveProp p;
                p.name = "Cup";
                p.stationType = st.stationType;
                p.kind = InteractivePropKind::Cup;
                p.restPosition = st.position;
                p.position = p.restPosition;
                p.halfExtents = glm::vec3(0.045f, 0.05f, 0.045f);
                p.gripOffsetLocalR = glm::vec3(0.0611f, 0.055f, 0.0f);
                p.handGripOffsetLocalR = glm::vec3(-0.042f, 0.125f, -0.008f);
                p.gripRotationLocalR = EulerXYZDegToQuat(glm::vec3(90.0f, -15.0f, 0.0f));
                p.hasHandGripPoseR = true;
                p.attachable = true;
                mProps.push_back(std::move(p));
            }
            else if (st.stationType == "HandIK_DoorHandle" && FindPropForStation(st.stationType) < 0)
            {
                InteractiveProp p;
                p.name = "DoorLever";
                p.stationType = st.stationType;
                p.kind = InteractivePropKind::DoorHandle;
                p.restPosition = st.position;
                p.position = p.restPosition;
                p.halfExtents = glm::vec3(0.07f, 0.015f, 0.04f);
                p.gripOffsetLocalR = glm::vec3(-0.068f, 0.0f, 0.065f);
                p.handGripOffsetLocalR = glm::vec3(-0.032f, 0.095f, -0.006f);
                p.hasHandGripPoseR = true;
                p.attachable = false;
                mProps.push_back(std::move(p));
            }
            else if (st.stationType == "TwoHandIK_Case" && FindPropForStation(st.stationType) < 0)
            {
                InteractiveProp p;
                p.name = "CarryCase";
                p.stationType = st.stationType;
                p.kind = InteractivePropKind::Case;
                p.restPosition = st.position;
                p.position = p.restPosition;
                p.halfExtents = glm::vec3(0.33f, 0.19f, 0.19f);
                p.gripOffsetLocalL = glm::vec3(-0.323f, 0.055f, 0.0f);
                p.gripOffsetLocalR = glm::vec3(0.323f, 0.055f, 0.0f);
                p.handGripOffsetLocalL = glm::vec3(0.032f, 0.095f, -0.006f);
                p.handGripOffsetLocalR = glm::vec3(-0.032f, 0.095f, -0.006f);
                p.hasHandGripPoseL = true;
                p.hasHandGripPoseR = true;
                p.twoHanded = true;
                p.attachable = true;
                mProps.push_back(std::move(p));
            }
        }
        UpdateArticulatedDoorProps();
        mLastPropSignature = sig;
        return true;
    }

    void InteractionPropManager::RefreshRestPosesFromScene(const ModelAndInstanceData& scene)
    {
        for (InteractiveProp& p : mProps)
        {
            if (p.propEntityId == kInvalidEntityId) continue;
            for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
            {
                if (inst && inst->GetEntityId() == p.propEntityId)
                {
                    if (!inst->HasRuntimeTransform())
                    {
                        p.restPosition = inst->GetAuthoredTranslation();
                        p.restRotation = inst->GetAuthoredRotationQuat();
                        p.position = p.restPosition;
                        p.rotation = p.restRotation;
                    }
                    break;
                }
            }
        }
        for (InteractiveProp& p : mProps)
        {
            if (p.pairedDoorLeafIndex >= 0 && static_cast<size_t>(p.pairedDoorLeafIndex) < mProps.size())
            {
                const InteractiveProp& leaf = mProps[static_cast<size_t>(p.pairedDoorLeafIndex)];
                p.restLocalRelRot = glm::normalize(glm::inverse(leaf.restRotation) * p.restRotation);
            }
        }
    }

    void InteractionPropManager::ResetProps(ModelAndInstanceData* scene, CollisionSystem* lastCollision)
    {
        for (InteractiveProp& p : mProps)
        {
            p.position = p.restPosition;
            p.rotation = p.restRotation;
            p.attached = false;
            p.attachedEntity = kInvalidEntityId;
            p.occupiedEntity = kInvalidEntityId;
            p.settling = false;
            p.leverAngleDeg = 0.0f;
            p.doorOpenAngleDeg = 0.0f;
            p.doorTargetAngleDeg = 0.0f;
            p.doorAngularVelDeg = 0.0f;
            p.doorIsOpen = false;
            p.doorHandDriven = false;
        }
        mGazeCruiseTime = 0.0f;
        UpdateArticulatedDoorProps();
        if (lastCollision != nullptr && lastCollision->IsInitialized())
        {
            SyncDoorColliders(*lastCollision);
        }
        if (scene != nullptr)
        {
            for (const InteractiveProp& p : mProps)
            {
                if (p.propEntityId == kInvalidEntityId) continue;
                for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
                {
                    if (inst && inst->GetEntityId() == p.propEntityId)
                    {
                        inst->ClearRuntimeTransform();
                        break;
                    }
                }
            }
        }
    }

    void InteractionPropManager::ApplyManualPropEdits(ModelAndInstanceData& scene)
    {
        UpdateArticulatedDoorProps();
        PushPropsToScene(scene);
    }

    void InteractionPropManager::UpdateArticulatedAndSyncColliders(CollisionSystem& collision)
    {
        UpdateArticulatedDoorProps();
        SyncDoorColliders(collision);
    }

    void InteractionPropManager::UpdateRuntime(float dt,
                                               bool animateGazeTarget,
                                               float gazeTargetSpeed,
                                               ModelAndInstanceData& scene,
                                               CollisionSystem& collision)
    {
        if (animateGazeTarget)
        {
            mGazeCruiseTime += dt * std::max(0.0f, gazeTargetSpeed);
            for (InteractiveProp& p : mProps)
            {
                if (p.kind != InteractivePropKind::GazeTarget) continue;
                const glm::vec3 offset(std::sin(mGazeCruiseTime) * 1.10f,
                                       std::sin(2.0f * mGazeCruiseTime) * 0.30f,
                                       std::cos(mGazeCruiseTime) * 0.30f);
                p.position = p.restPosition + offset;
                p.rotation = glm::normalize(p.restRotation * glm::angleAxis(mGazeCruiseTime * 1.2f, glm::vec3(0.0f, 1.0f, 0.0f)));
            }
        }
        for (InteractiveProp& p : mProps)
        {
            if (!p.settling || p.attached) continue;
            p.settleElapsedSec += dt;
            const float u = p.settleDurationSec > 1e-4f
                                    ? std::clamp(p.settleElapsedSec / p.settleDurationSec, 0.0f, 1.0f)
                                    : 1.0f;
            const float eased = 1.0f - (1.0f - u) * (1.0f - u) * (1.0f - u);
            p.position = glm::mix(p.settleFromPos, p.settleToPos, eased);
            p.rotation = glm::normalize(glm::slerp(p.settleFromRot, p.settleToRot, eased));
            if (u >= 1.0f)
            {
                p.position = p.settleToPos;
                p.rotation = p.settleToRot;
                p.settling = false;
            }
        }
        UpdateDoorPhysics(dt);
        UpdateArticulatedDoorProps();
        SyncDoorColliders(collision);
        PushPropsToScene(scene);
    }

    void InteractionPropManager::UpdateDoorPhysics(float dt)
    {
        if (dt <= 1e-6f) return;
        constexpr float kOmega = 7.5f;
        constexpr float kZeta = 1.05f;
        for (InteractiveProp& p : mProps)
        {
            if (p.kind == InteractivePropKind::DoorLeaf)
            {
                if (p.doorHandDriven) continue;
                const float err = p.doorOpenAngleDeg - p.doorTargetAngleDeg;
                if (std::fabs(err) < 0.08f && std::fabs(p.doorAngularVelDeg) < 0.5f)
                {
                    p.doorOpenAngleDeg = p.doorTargetAngleDeg;
                    p.doorAngularVelDeg = 0.0f;
                    continue;
                }
                const int steps = std::max(1, static_cast<int>(std::ceil(dt / (1.0f / 60.0f))));
                const float h = dt / static_cast<float>(steps);
                for (int s = 0; s < steps; ++s)
                {
                    const float e = p.doorOpenAngleDeg - p.doorTargetAngleDeg;
                    const float acc = -(kOmega * kOmega) * e - (2.0f * kZeta * kOmega) * p.doorAngularVelDeg;
                    p.doorAngularVelDeg += acc * h;
                    p.doorOpenAngleDeg += p.doorAngularVelDeg * h;
                    if (p.doorOpenAngleDeg < 0.0f)
                    {
                        p.doorOpenAngleDeg = 0.0f;
                        p.doorAngularVelDeg = 0.0f;
                    }
                    else if (p.doorOpenAngleDeg > 85.0f)
                    {
                        p.doorOpenAngleDeg = 85.0f;
                        p.doorAngularVelDeg = 0.0f;
                    }
                }
            }
            else if (p.kind == InteractivePropKind::DoorHandle)
            {
                if (p.occupiedEntity == kInvalidEntityId && std::fabs(p.leverAngleDeg) > 0.05f)
                {
                    p.leverAngleDeg = DampFloat(p.leverAngleDeg, 0.0f, 0.05f, dt);
                    if (std::fabs(p.leverAngleDeg) < 0.05f) p.leverAngleDeg = 0.0f;
                }
            }
        }
    }

    void InteractionPropManager::SyncDoorColliders(CollisionSystem& collision) const
    {
        if (!collision.IsInitialized()) return;
        std::vector<StaticBoxDesc> boxes;
        boxes.reserve(2);
        for (const InteractiveProp& p : mProps)
        {
            if (p.kind != InteractivePropKind::DoorLeaf) continue;
            const glm::vec3 halfExt(std::max(0.10f, p.halfExtents.x),
                                    std::max(0.20f, p.halfExtents.y),
                                    std::clamp(p.halfExtents.z, 0.025f, 0.045f));
            const glm::vec3 localCenter(halfExt.x + 0.01f, halfExt.y + 0.01f, 0.0f);
            StaticBoxDesc box;
            box.center = p.position + p.rotation * localCenter;
            box.rotation = p.rotation;
            box.halfExtents = halfExt;
            box.isRamp = false;
            boxes.push_back(box);
        }
        collision.SyncDynamicObstacles(boxes);
    }

    void InteractionPropManager::UpdateArticulatedDoorProps()
    {
        for (InteractiveProp& leaf : mProps)
        {
            if (leaf.kind != InteractivePropKind::DoorLeaf) continue;
            leaf.rotation = glm::normalize(
                    leaf.restRotation * glm::angleAxis(glm::radians(leaf.doorOpenAngleDeg), glm::vec3(0.0f, 1.0f, 0.0f)));
        }
        for (InteractiveProp& lever : mProps)
        {
            if (lever.kind != InteractivePropKind::DoorHandle) continue;
            const glm::quat localSpin = glm::angleAxis(glm::radians(lever.leverAngleDeg), glm::vec3(0.0f, 0.0f, 1.0f));
            if (lever.pairedDoorLeafIndex >= 0 && static_cast<size_t>(lever.pairedDoorLeafIndex) < mProps.size())
            {
                const InteractiveProp& leaf = mProps[static_cast<size_t>(lever.pairedDoorLeafIndex)];
                lever.position = leaf.position + leaf.rotation * lever.parentLocalOffset;
                lever.rotation = glm::normalize(leaf.rotation * lever.restLocalRelRot * localSpin);
            }
            else
            {
                lever.rotation = glm::normalize(lever.restRotation * localSpin);
            }
        }
    }

    void InteractionPropManager::PushPropsToScene(ModelAndInstanceData& scene)
    {
        if (mProps.empty()) return;
        for (const InteractiveProp& p : mProps)
        {
            if (p.propEntityId == kInvalidEntityId) continue;
            for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
            {
                if (inst && inst->GetEntityId() == p.propEntityId)
                {
                    const bool atRest = glm::length(p.position - p.restPosition) < 1e-5f &&
                                        std::fabs(glm::dot(p.rotation, p.restRotation)) > 1.0f - 1e-6f;
                    if (atRest) inst->ClearRuntimeTransform();
                    else inst->SetRuntimeTransform(p.position, p.rotation);
                    break;
                }
            }
        }
    }

    int InteractionPropManager::FindPropForStation(const std::string& stationType) const
    {
        if (stationType == "HandIK_DoorHandle")
        {
            for (size_t i = 0; i < mProps.size(); ++i)
            {
                if (mProps[i].kind == InteractivePropKind::DoorHandle) return static_cast<int>(i);
            }
        }
        for (size_t i = 0; i < mProps.size(); ++i)
        {
            if (mProps[i].stationType == stationType) return static_cast<int>(i);
        }
        return -1;
    }

    int InteractionPropManager::FindNearestPropForStation(const std::string& stationType,
                                                          const glm::vec3& worldPos,
                                                          EntityId requester) const
    {
        if (stationType == "HandIK_DoorHandle")
        {
            for (size_t i = 0; i < mProps.size(); ++i)
            {
                const InteractiveProp& p = mProps[i];
                if (p.kind == InteractivePropKind::DoorHandle && p.IsAvailableFor(requester))
                {
                    return static_cast<int>(i);
                }
            }
            return -1;
        }
        int bestIdx = -1;
        float bestDist = std::numeric_limits<float>::max();
        for (size_t i = 0; i < mProps.size(); ++i)
        {
            const InteractiveProp& p = mProps[i];
            if (p.stationType != stationType || !p.IsAvailableFor(requester)) continue;
            const float d = glm::length(glm::vec2(p.position.x - worldPos.x, p.position.z - worldPos.z));
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = static_cast<int>(i);
            }
        }
        return bestIdx;
    }

    bool InteractionPropManager::CanReachProp(const glm::vec3& charPos,
                                              const InteractiveProp& prop,
                                              float maxWarpDist,
                                              CollisionSystem* collision,
                                              CollisionSystem* fallbackCollision) const
    {
        CollisionSystem* activeCol = collision != nullptr ? collision : fallbackCollision;
        if (activeCol == nullptr || !activeCol->IsInitialized() || !activeCol->HasTerrainMeshes())
        {
            return true;
        }
        glm::vec3 dirToChar(charPos.x - prop.position.x, 0.0f, charPos.z - prop.position.z);
        const float dLen = glm::length(dirToChar);
        dirToChar = (dLen > 1e-4f) ? (dirToChar / dLen) : glm::vec3(0.0f, 0.0f, 1.0f);

        const glm::vec3 desiredPos(prop.position.x + dirToChar.x * 0.55f,
                                   charPos.y,
                                   prop.position.z + dirToChar.z * 0.55f);
        glm::vec3 deltaXZ(desiredPos.x - charPos.x, 0.0f, desiredPos.z - charPos.z);
        const float deltaLen = glm::length(deltaXZ);
        const float capDist = std::max(0.0f, maxWarpDist);
        if (deltaLen > capDist && deltaLen > 1e-5f) deltaXZ *= (capDist / deltaLen);

        glm::vec3 sweptFootPos = charPos;
        if (glm::length(deltaXZ) > 1e-4f)
        {
            CapsuleSweepResult sweep;
            activeCol->CapsuleSweepMove(charPos,
                                        deltaXZ,
                                        0.28f,
                                        1.75f,
                                        activeCol->GetSettings().maxStepHeight,
                                        activeCol->GetSettings().maxSlopeAngleDeg,
                                        true,
                                        sweep);
            sweptFootPos = sweep.endFootPos;
        }

        const bool isGroundProp = (prop.position.y < sweptFootPos.y + 0.50f);
        const float maxReachXZ = prop.twoHanded ? 0.92f : (isGroundProp ? 0.78f : 0.74f);
        const float finalDistXZ = glm::length(glm::vec2(prop.position.x - sweptFootPos.x,
                                                        prop.position.z - sweptFootPos.z));
        if (finalDistXZ > maxReachXZ) return false;

        const glm::vec3 chestFrom = sweptFootPos + glm::vec3(0.0f, 1.25f, 0.0f);
        const glm::vec3 cupAim = prop.position + glm::vec3(0.0f, 0.06f, 0.0f);
        const glm::vec3 seg = cupAim - chestFrom;
        const float segLen = glm::length(seg);
        if (segLen > 0.12f)
        {
            TerrainRayHit wallHit;
            const glm::vec3 rayEnd = chestFrom + seg * ((segLen - 0.06f) / segLen);
            if (activeCol->RayCastTerrain(chestFrom, rayEnd, wallHit, false) && wallHit.hit && wallHit.fraction < 0.90f)
            {
                return false;
            }
        }
        return true;
    }

    void InteractionPropManager::DetachPropsForEntity(EntityId id,
                                                      CollisionSystem* collision,
                                                      CollisionSystem* fallbackCollision,
                                                      bool smoothSettle)
    {
        CollisionSystem* activeCol = collision != nullptr ? collision : fallbackCollision;
        const bool hasTerrain = (activeCol != nullptr && activeCol->IsInitialized() && activeCol->HasTerrainMeshes());

        for (InteractiveProp& p : mProps)
        {
            if (p.attached && p.attachedEntity == id)
            {
                p.attached = false;
                p.attachedEntity = kInvalidEntityId;

                if (p.attachable)
                {
                    const glm::quat uprightRot = ExtractUprightYawQuat(p.rotation, p.restRotation);
                    const float distToRestXZ = glm::length(glm::vec2(p.position.x - p.restPosition.x,
                                                                     p.position.z - p.restPosition.z));

                    auto isClearOfOtherCups = [&](const glm::vec2& candXZ) -> bool
                    {
                        if (p.kind != InteractivePropKind::Cup) return true;
                        for (const InteractiveProp& other : mProps)
                        {
                            if (&other == &p || other.attached || other.kind != InteractivePropKind::Cup) continue;
                            const float minClear = p.autoBoundsRadius + other.autoBoundsRadius + 0.035f;
                            if (glm::length(glm::vec2(candXZ.x - other.position.x, candXZ.y - other.position.z)) < minClear)
                            {
                                return false;
                            }
                        }
                        return true;
                    };

                    auto tryTabletopAt = [&](const glm::vec2& candXZ, glm::vec3& outPos) -> bool
                    {
                        if (!hasTerrain || !isClearOfOtherCups(candXZ)) return false;
                        TerrainRayHit h;
                        if (!activeCol->RayCastTerrain(
                                    glm::vec3(candXZ.x, p.restPosition.y + 0.40f, candXZ.y),
                                    glm::vec3(candXZ.x, p.restPosition.y - 0.35f, candXZ.y),
                                    h,
                                    false) ||
                            !h.hit || h.normal.y < 0.7f)
                        {
                            return false;
                        }
                        const float ly = h.point.y - p.localBottomOffsetY;
                        if (ly >= p.restPosition.y - 0.15f && ly <= p.restPosition.y + 0.25f)
                        {
                            outPos = glm::vec3(candXZ.x, ly, candXZ.y);
                            return true;
                        }
                        return false;
                    };

                    auto isClearOfOtherBoxes = [&](const glm::vec2& candXZ) -> bool
                    {
                        if (p.kind != InteractivePropKind::Case) return true;
                        const float myR = std::max(p.autoBoundsHalfExtents.x, p.autoBoundsHalfExtents.z);
                        for (const InteractiveProp& other : mProps)
                        {
                            if (&other == &p || other.attached || other.kind != InteractivePropKind::Case) continue;
                            const float oR = std::max(other.autoBoundsHalfExtents.x, other.autoBoundsHalfExtents.z);
                            if (glm::length(glm::vec2(candXZ.x - other.position.x, candXZ.y - other.position.z)) < myR + oR + 0.04f)
                            {
                                return false;
                            }
                        }
                        return true;
                    };

                    auto tryFivePointBoxSupport = [&](const glm::vec2& candXZ,
                                                      const glm::quat& candRot,
                                                      float rayTopY,
                                                      float rayBotY,
                                                      float minAcceptY,
                                                      float maxAcceptY,
                                                      glm::vec3& outPos) -> bool
                    {
                        if (!hasTerrain || !isClearOfOtherBoxes(candXZ)) return false;
                        const float hx = std::max(0.06f, p.autoBoundsHalfExtents.x);
                        const float hz = std::max(0.06f, p.autoBoundsHalfExtents.z);
                        const float hy = std::max(0.08f, p.autoBoundsHalfExtents.y);
                        const glm::vec3 rX = candRot * glm::vec3(1.0f, 0.0f, 0.0f);
                        const glm::vec3 rZ = candRot * glm::vec3(0.0f, 0.0f, 1.0f);
                        const glm::vec2 axX(rX.x, rX.z);
                        const glm::vec2 axZ(rZ.x, rZ.z);
                        const float sx = 0.88f * hx;
                        const float sz = 0.88f * hz;
                        const glm::vec2 pts[5] = {
                                candXZ,
                                candXZ + axX * sx + axZ * sz,
                                candXZ - axX * sx + axZ * sz,
                                candXZ + axX * sx - axZ * sz,
                                candXZ - axX * sx - axZ * sz,
                        };
                        float minHitY = std::numeric_limits<float>::max();
                        float maxHitY = -std::numeric_limits<float>::max();
                        for (const glm::vec2& pt : pts)
                        {
                            TerrainRayHit h;
                            if (!activeCol->RayCastTerrain(
                                        glm::vec3(pt.x, rayTopY, pt.y),
                                        glm::vec3(pt.x, rayBotY, pt.y),
                                        h,
                                        false) ||
                                !h.hit || h.normal.y < 0.80f)
                            {
                                return false;
                            }
                            minHitY = std::min(minHitY, h.point.y);
                            maxHitY = std::max(maxHitY, h.point.y);
                        }
                        if (maxHitY - minHitY > 0.035f) return false;
                        const float ly = maxHitY - p.localBottomOffsetY;
                        if (ly < minAcceptY || ly > maxAcceptY) return false;

                        const glm::vec3 midCenter(candXZ.x, maxHitY + hy, candXZ.y);
                        const glm::vec3 cardDirs[4] = {rX, -rX, rZ, -rZ};
                        const float cardLens[4] = {hx + 0.025f, hx + 0.025f, hz + 0.025f, hz + 0.025f};
                        for (int ci = 0; ci < 4; ++ci)
                        {
                            TerrainRayHit wh;
                            if (activeCol->RayCastTerrain(midCenter, midCenter + cardDirs[ci] * cardLens[ci], wh, false) &&
                                wh.hit && wh.normal.y < 0.50f)
                            {
                                return false;
                            }
                        }
                        outPos = glm::vec3(candXZ.x, ly, candXZ.y);
                        return true;
                    };

                    glm::vec3 dropPos = p.restPosition;
                    glm::quat dropRot = p.restRotation;
                    bool foundDrop = false;

                    if (p.kind == InteractivePropKind::Case && hasTerrain)
                    {
                        const glm::vec2 handXZ(p.position.x, p.position.z);
                        const glm::vec2 restXZ(p.restPosition.x, p.restPosition.z);
                        const glm::vec2 toRest = restXZ - handXZ;
                        const float toRestLen = glm::length(toRest);
                        const glm::vec2 dirToRest = (toRestLen > 1e-4f) ? (toRest / toRestLen) : glm::vec2(0.0f, -1.0f);
                        const glm::vec2 lateral(-dirToRest.y, dirToRest.x);

                        if (distToRestXZ <= 1.35f)
                        {
                            const glm::vec2 restCands[] = {
                                    handXZ,
                                    handXZ + dirToRest * std::min(0.18f, toRestLen),
                                    handXZ + dirToRest * std::min(0.32f, toRestLen),
                                    handXZ + dirToRest * std::min(0.25f, toRestLen) + lateral * 0.22f,
                                    handXZ + dirToRest * std::min(0.25f, toRestLen) - lateral * 0.22f,
                                    restXZ,
                            };
                            for (const glm::vec2& c : restCands)
                            {
                                if (tryFivePointBoxSupport(c, uprightRot,
                                                           p.restPosition.y + 0.55f, p.restPosition.y - 0.35f,
                                                           p.restPosition.y - 0.18f, p.restPosition.y + 0.25f,
                                                           dropPos))
                                {
                                    dropRot = uprightRot;
                                    foundDrop = true;
                                    break;
                                }
                            }
                        }
                        if (!foundDrop)
                        {
                            const glm::vec2 floorCands[] = {
                                    handXZ,
                                    handXZ + glm::vec2(0.26f, 0.0f),
                                    handXZ + glm::vec2(-0.26f, 0.0f),
                                    handXZ + glm::vec2(0.0f, 0.26f),
                                    handXZ + glm::vec2(0.0f, -0.26f),
                                    handXZ + glm::vec2(0.48f, 0.0f),
                                    handXZ + glm::vec2(-0.48f, 0.0f),
                                    handXZ + glm::vec2(0.0f, 0.48f),
                                    handXZ + glm::vec2(0.0f, -0.48f),
                            };
                            for (const glm::vec2& c : floorCands)
                            {
                                if (tryFivePointBoxSupport(c, uprightRot,
                                                           p.position.y + 0.45f, p.position.y - 3.0f,
                                                           -2.5f, p.position.y + 0.50f,
                                                           dropPos))
                                {
                                    dropRot = uprightRot;
                                    foundDrop = true;
                                    break;
                                }
                            }
                        }
                    }
                    else if (distToRestXZ <= 1.25f && hasTerrain)
                    {
                        const glm::vec2 handXZ(p.position.x, p.position.z);
                        const glm::vec2 restXZ(p.restPosition.x, p.restPosition.z);
                        const glm::vec2 toRest = restXZ - handXZ;
                        const float toRestLen = glm::length(toRest);
                        const glm::vec2 dirToRest = (toRestLen > 1e-4f) ? (toRest / toRestLen) : glm::vec2(0.0f, -1.0f);
                        const glm::vec2 lateral(-dirToRest.y, dirToRest.x);
                        const glm::vec2 candidates[] = {
                                handXZ,
                                handXZ + dirToRest * std::min(0.15f, toRestLen),
                                handXZ + dirToRest * std::min(0.20f, toRestLen),
                                handXZ + dirToRest * std::min(0.25f, toRestLen),
                                handXZ + dirToRest * std::min(0.35f, toRestLen),
                                handXZ + dirToRest * std::min(0.25f, toRestLen) + lateral * 0.14f,
                                handXZ + dirToRest * std::min(0.25f, toRestLen) - lateral * 0.14f,
                                handXZ + dirToRest * std::min(0.25f, toRestLen) + lateral * 0.26f,
                                handXZ + dirToRest * std::min(0.25f, toRestLen) - lateral * 0.26f,
                                restXZ,
                        };
                        for (const glm::vec2& c : candidates)
                        {
                            if (tryTabletopAt(c, dropPos))
                            {
                                dropRot = uprightRot;
                                foundDrop = true;
                                break;
                            }
                        }
                    }

                    if (!foundDrop && hasTerrain && (p.kind != InteractivePropKind::Case || distToRestXZ > 1.35f))
                    {
                        TerrainRayHit hit;
                        const bool rayHit = activeCol->RayCastTerrain(
                                                    glm::vec3(p.position.x, p.position.y + 0.35f, p.position.z),
                                                    glm::vec3(p.position.x, p.position.y - 3.0f, p.position.z),
                                                    hit,
                                                    false) &&
                                            hit.hit &&
                                            hit.normal.y >= 0.7f;
                        const float minRestDist = (p.kind == InteractivePropKind::Case) ? 1.35f : 1.25f;
                        if (rayHit && distToRestXZ > minRestDist)
                        {
                            dropPos = glm::vec3(p.position.x, hit.point.y - p.localBottomOffsetY, p.position.z);
                            dropRot = uprightRot;
                        }
                    }

                    if (smoothSettle && glm::length(dropPos - p.position) > 0.02f)
                    {
                        p.settling = true;
                        p.settleFromPos = p.position;
                        p.settleFromRot = p.rotation;
                        p.settleToPos = dropPos;
                        p.settleToRot = dropRot;
                        p.settleElapsedSec = 0.0f;
                        p.settleDurationSec = 0.22f;
                    }
                    else
                    {
                        p.settling = false;
                        p.position = dropPos;
                        p.rotation = dropRot;
                    }
                }
            }
            if (p.occupiedEntity == id)
            {
                p.occupiedEntity = kInvalidEntityId;
                if (p.kind == InteractivePropKind::DoorHandle &&
                    p.pairedDoorLeafIndex >= 0 &&
                    static_cast<size_t>(p.pairedDoorLeafIndex) < mProps.size())
                {
                    mProps[static_cast<size_t>(p.pairedDoorLeafIndex)].doorHandDriven = false;
                }
            }
        }
        UpdateArticulatedDoorProps();
    }

    void InteractionPropManager::UpdateAttachedProps(ModelAndInstanceData& scene)
    {
        std::vector<glm::mat4> globals;
        for (InteractiveProp& prop : mProps)
        {
            if (!prop.attached || prop.attachedEntity == kInvalidEntityId) continue;
            for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
            {
                if (!inst || inst->GetEntityId() != prop.attachedEntity || !inst->IsCpuAuthoritative() || !inst->HasCleanCpuPose())
                {
                    continue;
                }
                std::shared_ptr<Model> model = inst->GetModel();
                if (!model || !model->HasIKRig()) continue;

                const auto& poseVec = inst->MutableCpuPose();
                Pose pView{const_cast<Transform*>(poseVec.data()), static_cast<uint32_t>(poseVec.size())};
                ComputeModelSpaceGlobals(model->GetNodeParentIndices(), model->GetBindPose(), pView, globals);
                const glm::mat4 world = inst->GetLocalTransformMatrix();
                const float charScale = std::max(1e-4f, inst->GetScale());

                const int32_t handR = model->GetIKRig().FindSemanticNode("hand_r");
                const int32_t handL = model->GetIKRig().FindSemanticNode("hand_l");
                if (prop.twoHanded && handL >= 0 && handR >= 0 &&
                    static_cast<size_t>(handL) < globals.size() && static_cast<size_t>(handR) < globals.size())
                {
                    auto extractPalmWorld = [&](int32_t handIdx, bool hasOff, const glm::vec3& localOff) -> glm::vec3
                    {
                        const glm::mat4 handW = world * globals[static_cast<size_t>(handIdx)];
                        const glm::vec3 pWrist = glm::vec3(handW[3]);
                        if (!hasOff) return pWrist;
                        glm::mat3 basis(handW);
                        for (int c = 0; c < 3; ++c)
                        {
                            const float len = glm::length(basis[c]);
                            if (len > 1e-6f) basis[c] /= len;
                        }
                        const glm::quat qHand = glm::normalize(glm::quat_cast(basis));
                        return pWrist + qHand * (localOff * charScale);
                    };
                    const glm::vec3 palmL = extractPalmWorld(handL, prop.hasHandGripPoseL, prop.handGripOffsetLocalL);
                    const glm::vec3 palmR = extractPalmWorld(handR, prop.hasHandGripPoseR, prop.handGripOffsetLocalR);
                    glm::vec3 spanXZ(palmR.x - palmL.x, 0.0f, palmR.z - palmL.z);
                    const float spanLen = glm::length(spanXZ);
                    if (spanLen > 0.15f)
                    {
                        spanXZ /= spanLen;
                        prop.rotation = glm::angleAxis(std::atan2(-spanXZ.z, spanXZ.x), glm::vec3(0.0f, 1.0f, 0.0f));
                    }
                    else
                    {
                        prop.rotation = glm::angleAxis(glm::radians(inst->GetRotation().y), glm::vec3(0.0f, 1.0f, 0.0f));
                    }
                    const glm::vec3 midLocalGrip = 0.5f * (prop.gripOffsetLocalL + prop.gripOffsetLocalR);
                    prop.position = 0.5f * (palmL + palmR) - prop.rotation * midLocalGrip;
                }
                else if (handR >= 0 && static_cast<size_t>(handR) < globals.size())
                {
                    const glm::mat4 handW = world * globals[static_cast<size_t>(handR)];
                    glm::mat3 handBasis(handW);
                    for (int c = 0; c < 3; ++c)
                    {
                        const float len = glm::length(handBasis[c]);
                        if (len > 1e-6f) handBasis[c] /= len;
                    }
                    const glm::vec3 pR = glm::vec3(handW[3]);
                    const glm::quat handWorldRot = glm::normalize(glm::quat_cast(handBasis));
                    if (prop.kind == InteractivePropKind::Case && prop.caseArchetype == CaseGraspArchetype::TopHandleSingle)
                    {
                        glm::vec3 thumbFwd = handWorldRot * glm::vec3(0.0f, 0.0f, 1.0f);
                        thumbFwd.y = 0.0f;
                        const float fwdLen = glm::length(thumbFwd);
                        if (fwdLen > 1e-3f)
                        {
                            thumbFwd /= fwdLen;
                            prop.rotation = glm::angleAxis(std::atan2(-thumbFwd.x, -thumbFwd.z), glm::vec3(0.0f, 1.0f, 0.0f));
                        }
                        else
                        {
                            prop.rotation = glm::angleAxis(glm::radians(inst->GetRotation().y), glm::vec3(0.0f, 1.0f, 0.0f));
                        }
                        const glm::vec3 palmGripWorld = pR + (prop.hasHandGripPoseR ? (handWorldRot * (prop.handGripOffsetLocalR * charScale)) : glm::vec3(0.0f));
                        prop.position = palmGripWorld - prop.rotation * prop.gripOffsetLocalR;
                    }
                    else if (prop.hasHandGripPoseR)
                    {
                        prop.rotation = glm::normalize(handWorldRot * prop.gripRotationLocalR);
                        const glm::vec3 palmGripWorld = pR + handWorldRot * (prop.handGripOffsetLocalR * charScale);
                        prop.position = palmGripWorld - prop.rotation * prop.gripOffsetLocalR;
                    }
                    else
                    {
                        prop.rotation = handWorldRot;
                        prop.position = pR - prop.rotation * prop.gripOffsetLocalR;
                    }
                }
                break;
            }
        }
        PushPropsToScene(scene);
    }

    void InteractionPropManager::BuildDebugLines(DebugLineList& out) const
    {
        for (const InteractiveProp& p : mProps)
        {
            glm::vec3 col = glm::vec3(1.0f, 0.85f, 0.15f);
            if (p.attached) col = glm::vec3(0.2f, 1.0f, 0.35f);
            else if (p.kind == InteractivePropKind::DoorHandle || p.kind == InteractivePropKind::DoorLeaf) col = glm::vec3(0.2f, 0.9f, 1.0f);
            else if (p.kind == InteractivePropKind::Case) col = glm::vec3(1.0f, 0.55f, 0.15f);

            if (p.propEntityId == kInvalidEntityId)
            {
                DrawWireBox(out, p.position, p.rotation, p.halfExtents, col);
            }
            if (p.kind != InteractivePropKind::DoorLeaf)
            {
                DrawCross3(out, p.GripWorldR(), 0.04f, glm::vec3(1.0f, 0.25f, 0.25f));
                if (p.twoHanded)
                {
                    DrawCross3(out, p.GripWorldL(), 0.04f, glm::vec3(0.25f, 0.55f, 1.0f));
                }
            }
        }
    }
} // namespace RAnimation
