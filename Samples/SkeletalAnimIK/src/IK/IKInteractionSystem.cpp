#include <IK/IKInteractionSystem.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <AnimGraph/AnimationSystem.h>
#include <Model/ClipSampling.h>
#include <Collision/CollisionSystem.h>
#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    namespace
    {
        void DrawWireBox(DebugLineList& out,
                         const glm::vec3& center,
                         const glm::quat& rot,
                         const glm::vec3& halfExt,
                         const glm::vec3& color)
        {
            glm::vec3 c[8];
            for (int i = 0; i < 8; ++i)
            {
                const glm::vec3 local(
                        (i & 1) ? halfExt.x : -halfExt.x,
                        (i & 2) ? halfExt.y : -halfExt.y,
                        (i & 4) ? halfExt.z : -halfExt.z);
                c[i] = center + rot * local;
            }
            constexpr int edges[12][2] = {
                    {0, 1}, {2, 3}, {4, 5}, {6, 7},
                    {0, 2}, {1, 3}, {4, 6}, {5, 7},
                    {0, 4}, {1, 5}, {2, 6}, {3, 7},
            };
            for (const auto& e : edges)
            {
                out.Line(c[e[0]], c[e[1]], color);
            }
        }

        void DrawRingXZ(DebugLineList& out, const glm::vec3& center, float radius, const glm::vec3& color, int segs = 20)
        {
            glm::vec3 prev = center + glm::vec3(radius, 0.0f, 0.0f);
            for (int i = 1; i <= segs; ++i)
            {
                const float a = (static_cast<float>(i) / static_cast<float>(segs)) * glm::two_pi<float>();
                const glm::vec3 cur = center + glm::vec3(std::cos(a) * radius, 0.0f, std::sin(a) * radius);
                out.Line(prev, cur, color);
                prev = cur;
            }
        }

        void DrawCross3(DebugLineList& out, const glm::vec3& p, float s, const glm::vec3& color)
        {
            out.Line(p - glm::vec3(s, 0, 0), p + glm::vec3(s, 0, 0), color);
            out.Line(p - glm::vec3(0, s, 0), p + glm::vec3(0, s, 0), color);
            out.Line(p - glm::vec3(0, 0, s), p + glm::vec3(0, 0, s), color);
        }

        float ComputeApproachYawRad(const glm::vec3& fromPos, const glm::vec3& toPos)
        {
            const glm::vec3 d = toPos - fromPos;
            if (glm::length(glm::vec2(d.x, d.z)) < 1e-4f)
            {
                return 0.0f;
            }
            // Canonical engine forward is -Z = (-sin(yaw), 0, -cos(yaw)).
            return std::atan2(-d.x, -d.z);
        }

        int FindClipBySubstring(const Model& model, const std::string& sub)
        {
            const auto& clips = model.GetAnimClips();
            for (size_t i = 0; i < clips.size(); ++i)
            {
                if (clips[i] && clips[i]->GetClipName() == sub)
                {
                    return static_cast<int>(i);
                }
            }
            for (size_t i = 0; i < clips.size(); ++i)
            {
                if (clips[i] && clips[i]->GetClipName().find(sub) != std::string::npos)
                {
                    return static_cast<int>(i);
                }
            }
            return -1;
        }

        bool IsIter2InteractiveStation(const std::string& stationType)
        {
            return stationType == "HandIK_Cup" ||
                   stationType == "HandIK_Wall" ||
                   stationType == "HandIK_DoorHandle" ||
                   stationType == "TwoHandIK_Case" ||
                   stationType == "HandIK_Handrail" ||
                   stationType == "ClimbIK_Ladder" ||
                   stationType == "HandIK_Vault" ||
                   stationType == "FullBodyIK_Seat" ||
                   stationType == "ClimbIK_RockFace";
        }
    } // namespace

    void IKInteractionSystem::Reset(ModelAndInstanceData* scene)
    {
        // Stop any active holdLastFrame / looping slots and clear transient prop runtime transforms (#4).
        if (scene != nullptr)
        {
            for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
            {
                if (!inst) continue;
                const uint64_t key = InstanceKey(*inst);
                if (mActive.find(key) != mActive.end() || mOwnedUpperBody.find(key) != mOwnedUpperBody.end())
                {
                    StopSlotsForInstance(*inst, 0.0f);
                    SetLocalLayerAlpha(*inst, "RightArmLayer", 0.0f);
                    SetLocalLayerAlpha(*inst, "RightHandFingersLayer", 0.0f);
                    if (mOwnedUpperBody.find(key) != mOwnedUpperBody.end())
                    {
                        SetLocalLayerAlpha(*inst, "UpperBodyLayer", 0.0f);
                    }
                }
                if (inst->GetPropConfig().has_value())
                {
                    inst->ClearRuntimeTransform();
                }
            }
        }
        mActive.clear();
        mOwnedUpperBody.clear();
        mStations.clear();
        mProps.clear();
        mLastPropSignature = 0;
        mGazeCruiseTime = 0.0f;
        mStationsSynced = false;
    }

    uint64_t IKInteractionSystem::InstanceKey(const ModelInstance& inst) const
    {
        const EntityId id = inst.GetEntityId();
        if (id != kInvalidEntityId)
        {
            return (static_cast<uint64_t>(id) << 1) | 1ULL;
        }
        return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&inst)) & ~1ULL;
    }

    int IKInteractionSystem::FindPropForStation(const std::string& stationType) const
    {
        // For HandIK_DoorHandle, prefer the DoorHandle (lever) prop over the paired DoorLeaf.
        if (stationType == "HandIK_DoorHandle")
        {
            for (size_t i = 0; i < mProps.size(); ++i)
            {
                if (mProps[i].kind == InteractivePropKind::DoorHandle)
                {
                    return static_cast<int>(i);
                }
            }
        }
        for (size_t i = 0; i < mProps.size(); ++i)
        {
            if (mProps[i].stationType == stationType)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void IKInteractionSystem::DetachPropsForEntity(EntityId id)
    {
        for (InteractiveProp& p : mProps)
        {
            if (p.attached && p.attachedEntity == id)
            {
                p.attached = false;
                p.attachedEntity = kInvalidEntityId;
            }
            if (p.kind == InteractivePropKind::DoorHandle && p.occupiedEntity == id)
            {
                p.leverAngleDeg = 0.0f;
                p.occupiedEntity = kInvalidEntityId;
                if (p.pairedDoorLeafIndex >= 0 && static_cast<size_t>(p.pairedDoorLeafIndex) < mProps.size())
                {
                    mProps[static_cast<size_t>(p.pairedDoorLeafIndex)].doorOpenAngleDeg = 0.0f;
                }
            }
        }
        UpdateArticulatedDoorProps();
    }

    void IKInteractionSystem::ResetProps(ModelAndInstanceData* scene)
    {
        // Stop any active prop-driving interaction first so the next frame does not immediately
        // re-attach the prop or re-open the door after clearing occupiedEntity (#1).
        for (auto it = mActive.begin(); it != mActive.end(); )
        {
            if (it->second.propIndex >= 0)
            {
                if (scene != nullptr)
                {
                    for (const std::shared_ptr<ModelInstance>& inst : scene->miModelInstances)
                    {
                        if (inst && InstanceKey(*inst) == it->first)
                        {
                            StopSlotsForInstance(*inst, 0.18f);
                            break;
                        }
                    }
                }
                it = mActive.erase(it);
            }
            else
            {
                ++it;
            }
        }

        for (InteractiveProp& p : mProps)
        {
            p.position = p.restPosition;
            p.rotation = p.restRotation;
            p.attached = false;
            p.attachedEntity = kInvalidEntityId;
            p.occupiedEntity = kInvalidEntityId;
            p.leverAngleDeg = 0.0f;
            p.doorOpenAngleDeg = 0.0f;
        }
        mGazeCruiseTime = 0.0f;
        UpdateArticulatedDoorProps();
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

    void IKInteractionSystem::ApplyManualPropEdits(ModelAndInstanceData& scene)
    {
        UpdateArticulatedDoorProps();
        PushPropsToScene(scene);
    }

    void IKInteractionSystem::UpdateArticulatedDoorProps()
    {
        for (InteractiveProp& leaf : mProps)
        {
            if (leaf.kind != InteractivePropKind::DoorLeaf) continue;
            // Positive +Y rotation swings the +X door leaf away into -Z (open).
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
                // Preserve any authored relative rest rotation between DoorLever and DoorLeaf (#11).
                lever.rotation = glm::normalize(leaf.rotation * lever.restLocalRelRot * localSpin);
            }
            else
            {
                lever.rotation = glm::normalize(lever.restRotation * localSpin);
            }
        }
    }

    void IKInteractionSystem::PushPropsToScene(ModelAndInstanceData& scene)
    {
        if (mProps.empty()) return;
        for (const InteractiveProp& p : mProps)
        {
            if (p.propEntityId == kInvalidEntityId) continue;
            for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
            {
                if (inst && inst->GetEntityId() == p.propEntityId)
                {
                    // Runtime override preserves authored rest pose in InstanceSettings for USD export / checkpoints (#2).
                    const bool atRest = glm::length(p.position - p.restPosition) < 1e-5f &&
                                        std::fabs(glm::dot(p.rotation, p.restRotation)) > 1.0f - 1e-6f;
                    if (atRest)
                    {
                        inst->ClearRuntimeTransform();
                    }
                    else
                    {
                        inst->SetRuntimeTransform(p.position, p.rotation);
                    }
                    break;
                }
            }
        }
    }

    void IKInteractionSystem::RefreshRestPosesFromScene(const ModelAndInstanceData& scene)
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

    uint64_t IKInteractionSystem::ComputeScenePropSignature(const ModelAndInstanceData& scene) const
    {
        uint64_t h = 14695981039346656037ULL;
        const auto mix = [&h](uint64_t v)
        {
            h ^= v;
            h *= 1099511628211ULL;
        };
        mix(static_cast<uint64_t>(scene.miStaticLayers.size()));
        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            mix(static_cast<uint64_t>(layer.statics.ikStations.size()));
        }
        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->GetPropConfig().has_value()) continue;
            const PropConfig& cfg = *inst->GetPropConfig();
            mix(inst->GetEntityId());
            mix(cfg.parentEntity);
            mix(static_cast<uint64_t>(cfg.kind.size()));
        }
        return h;
    }

    void IKInteractionSystem::SyncStationsFromScene(ModelAndInstanceData& scene)
    {
        const uint64_t sig = ComputeScenePropSignature(scene);
        if (mStationsSynced && sig == mLastPropSignature)
        {
            return;
        }
        // If scene props changed (added / deleted / cloned in editor), stop active prop-driving slots
        // and clear prop bindings cleanly so instances do not stay stuck in holdLastFrame/looping slots.
        if (mStationsSynced)
        {
            for (auto it = mActive.begin(); it != mActive.end(); )
            {
                if (it->second.propIndex >= 0)
                {
                    for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
                    {
                        if (inst && InstanceKey(*inst) == it->first)
                        {
                            StopSlotsForInstance(*inst, 0.18f);
                            break;
                        }
                    }
                    it = mActive.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
        mStations.clear();
        mProps.clear();

        for (const StaticLayer& layer : scene.miStaticLayers)
        {
            for (const StaticIKStation& st : layer.statics.ikStations)
            {
                mStations.push_back(st);
            }
        }

        // 1) Bind real ModelInstance props authored in the level (customData ranim:prop).
        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->GetPropConfig().has_value()) continue;
            const PropConfig& cfg = *inst->GetPropConfig();
            InteractiveProp p;
            p.name = cfg.kind.empty() ? "Prop" : cfg.kind;
            p.stationType = cfg.stationType;
            p.propEntityId = inst->GetEntityId();
            p.parentPropEntityId = cfg.parentEntity;
            p.parentLocalOffset = cfg.parentLocalOffset;
            p.restPosition = inst->GetAuthoredTranslation();
            p.restRotation = inst->GetAuthoredRotationQuat();
            p.position = p.restPosition;
            p.rotation = p.restRotation;
            p.gripOffsetLocalR = cfg.gripOffsetLocalR;
            p.gripOffsetLocalL = cfg.gripOffsetLocalL;
            p.twoHanded = cfg.twoHanded;
            p.attachable = cfg.attachable;
            if (cfg.kind == "Cup")
            {
                p.kind = InteractivePropKind::Cup;
                p.halfExtents = glm::vec3(0.055f, 0.05f, 0.045f);
            }
            else if (cfg.kind == "DoorLeaf")
            {
                p.kind = InteractivePropKind::DoorLeaf;
                p.halfExtents = glm::vec3(0.49f, 1.05f, 0.04f);
            }
            else if (cfg.kind == "DoorLever" || cfg.kind == "DoorHandle")
            {
                p.kind = InteractivePropKind::DoorHandle;
                p.halfExtents = glm::vec3(0.07f, 0.015f, 0.04f);
            }
            else if (cfg.kind == "CarryCase" || cfg.kind == "Case")
            {
                p.kind = InteractivePropKind::Case;
                p.halfExtents = glm::vec3(0.33f, 0.19f, 0.19f);
            }
            else if (cfg.kind == "GazeTarget")
            {
                p.kind = InteractivePropKind::GazeTarget;
                p.halfExtents = glm::vec3(0.12f, 0.12f, 0.12f);
            }
            mProps.push_back(std::move(p));
        }

        // Link DoorHandle -> DoorLeaf via parentEntityId and record authored relative rest rotation (#11).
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

        // 2) Fallback: if a scene has ikStations without authored prop ModelInstances (e.g. headless tests),
        // synthesize minimal placeholder props only for missing station types.
        for (const StaticIKStation& st : mStations)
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
                p.gripOffsetLocalR = glm::vec3(-0.0582f, 0.0f, 0.0382f);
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
                p.gripOffsetLocalL = glm::vec3(-0.2992f, 0.055f, 0.0f);
                p.gripOffsetLocalR = glm::vec3(0.2992f, 0.055f, 0.0f);
                p.twoHanded = true;
                p.attachable = true;
                mProps.push_back(std::move(p));
            }
        }
        UpdateArticulatedDoorProps();
        mLastPropSignature = sig;
        mStationsSynced = true;
    }

    void IKInteractionSystem::SetLocalLayerAlpha(ModelInstance& inst, const char* layerName, float alpha)
    {
        AnimGraphInstance* graph = inst.GetGraph();
        if (graph == nullptr) return;
        if (auto* lb = graph->FindNode<LayeredBlend>(layerName))
        {
            lb->Alpha = std::clamp(alpha, 0.0f, 1.0f);
        }
    }

    int IKInteractionSystem::PlayClipOnSlot(ModelInstance& inst,
                                            const char* slotName,
                                            const std::string& clipSubstr,
                                            bool loop,
                                            float blendIn,
                                            float blendOut,
                                            bool consumeRootMotion,
                                            bool holdLastFrame)
    {
        AnimGraphInstance* graph = inst.GetGraph();
        std::shared_ptr<Model> model = inst.GetModel();
        if (graph == nullptr || !model)
        {
            return -1;
        }
        const int clipIdx = FindClipBySubstring(*model, clipSubstr);
        if (clipIdx < 0)
        {
            return -1;
        }
        auto* slot = graph->FindNode<AnimSlot>(slotName);
        if (slot == nullptr)
        {
            return -1;
        }
        MontageDesc desc;
        desc.clipIndex = clipIdx;
        desc.clipName = model->GetAnimClips()[static_cast<size_t>(clipIdx)]->GetClipName();
        desc.blendInSec = blendIn;
        desc.blendOutSec = blendOut;
        desc.loop = loop;
        desc.holdLastFrame = holdLastFrame;
        desc.consumeRootMotion = consumeRootMotion;
        desc.priority = 30;
        if (!slot->Play(desc, *model))
        {
            return -1;
        }
        return clipIdx;
    }

    void IKInteractionSystem::SyncLocalLayerAlphas(ModelInstance& inst, uint64_t key, bool hasCharacterController)
    {
        AnimGraphInstance* graph = inst.GetGraph();
        if (graph == nullptr) return;

        if (auto* rightArmLayer = graph->FindNode<LayeredBlend>("RightArmLayer"))
        {
            const auto* slot = graph->FindSlot("RightArm");
            rightArmLayer->Alpha = slot != nullptr ? slot->MontageWeight() : 0.0f;
        }
        if (auto* rightHandLayer = graph->FindNode<LayeredBlend>("RightHandFingersLayer"))
        {
            const auto* slot = graph->FindSlot("RightHandFingers");
            rightHandLayer->Alpha = slot != nullptr ? slot->MontageWeight() : 0.0f;
        }

        if (auto it = mOwnedUpperBody.find(key); it != mOwnedUpperBody.end())
        {
            // When the instance has a CharacterController, ApplyVisuals already drives UpperBodyLayer->Alpha
            // via max(mEasedAlpha, upperBodySlot->MontageWeight()); never overwrite it (fixes armed 1-frame flicker, #8).
            if (hasCharacterController)
            {
                mOwnedUpperBody.erase(it);
                return;
            }
            auto* ubLayer = graph->FindNode<LayeredBlend>("UpperBodyLayer");
            const auto* ubSlot = graph->FindSlot("UpperBody");
            if (ubLayer != nullptr && ubSlot != nullptr)
            {
                ubLayer->Alpha = ubSlot->MontageWeight();
                if (ubSlot->IsIdle())
                {
                    ubLayer->Alpha = 0.0f;
                    mOwnedUpperBody.erase(it);
                }
            }
            else
            {
                mOwnedUpperBody.erase(it);
            }
        }
    }

    void IKInteractionSystem::StopSlotsForInstance(ModelInstance& inst, float blendOutSec)
    {
        AnimGraphInstance* graph = inst.GetGraph();
        if (graph == nullptr) return;
        for (const char* s : {"RightArm", "RightHandFingers", "UpperBody", "FullBody"})
        {
            if (auto* slot = graph->FindNode<AnimSlot>(s))
            {
                slot->Stop(blendOutSec);
            }
        }
        // Do not hard-zero RightArmLayer / RightHandFingersLayer here: SyncLocalLayerAlphas smoothly
        // tracks MontageWeight() as the slots fade out over blendOutSec.
    }

    bool IKInteractionSystem::TeleportToStation(ModelInstance& inst, int stationIndex, CollisionSystem* collision)
    {
        if (stationIndex < 0 || static_cast<size_t>(stationIndex) >= mStations.size())
        {
            return false;
        }
        StopInteraction(inst);

        const StaticIKStation& st = mStations[static_cast<size_t>(stationIndex)];
        glm::vec3 approachOffset(0.0f, 0.0f, 0.85f);
        if (st.stationType == "HandIK_Wall" || st.stationType == "HandIK_Handrail")
        {
            approachOffset = glm::vec3(-0.55f, 0.0f, 0.55f);
        }
        else if (st.stationType == "HandIK_Vault")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.15f);
        }
        else if (st.stationType == "ClimbIK_Ladder")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 0.75f);
        }
        else if (st.stationType == "ClimbIK_RockFace")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.35f);
        }
        else if (st.stationType == "LookAt_GazeCenter")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.55f);
        }
        else if (st.stationType == "FootIK_Stairs" || st.stationType == "FootIK_Incline" || st.stationType == "FootIK_Terrain")
        {
            approachOffset = glm::vec3(0.0f, 0.0f, 1.0f);
        }

        glm::vec3 targetPos = glm::vec3(st.position.x + approachOffset.x, 0.0f, st.position.z + approachOffset.z);
        if (collision != nullptr && collision->IsInitialized() && collision->HasTerrainMeshes())
        {
            TerrainRayHit hit;
            if (collision->RayCastTerrain(glm::vec3(targetPos.x, st.position.y + 1.5f, targetPos.z),
                                          glm::vec3(targetPos.x, -2.0f, targetPos.z),
                                          hit,
                                          false) && hit.hit)
            {
                targetPos.y = hit.point.y;
            }
        }

        const float yawRad = ComputeApproachYawRad(targetPos, st.position);
        inst.SetTranslation(targetPos);
        glm::vec3 rot = inst.GetRotation();
        rot.y = glm::degrees(yawRad);
        inst.SetRotation(rot);
        return true;
    }

    bool IKInteractionSystem::StartStation(ModelInstance& inst, int stationIndex, bool autoTriggered)
    {
        if (!mSettings.enabled || stationIndex < 0 || static_cast<size_t>(stationIndex) >= mStations.size())
        {
            return false;
        }
        std::shared_ptr<Model> model = inst.GetModel();
        if (!model || !model->HasIKRig())
        {
            return false;
        }
        // Decision 3A: Interactions & Root Motion only run on CPU-authoritative A-tier instances.
        if (!inst.IsCpuAuthoritative())
        {
            return false;
        }

        const StaticIKStation& st = mStations[static_cast<size_t>(stationIndex)];
        if (!IsIter2InteractiveStation(st.stationType))
        {
            return false;
        }

        StopInteraction(inst);

        ActiveInteractionState state;
        state.entityId = inst.GetEntityId();
        state.stationName = st.name;
        state.stationType = st.stationType;
        state.phase = InteractionPhase::Enter;
        state.autoTriggered = autoTriggered;
        state.propIndex = FindPropForStation(st.stationType);
        state.anchorWorld = st.position;
        state.surfaceNormalWorld = glm::vec3(0.0f, 0.0f, 1.0f);

        const uint64_t instKey = InstanceKey(inst);
        const auto markUpperBodyOwned = [&]()
        {
            mOwnedUpperBody.insert(instKey);
        };

        const glm::vec3 curPos = inst.GetWorldPosition();
        const float curYawRad = glm::radians(inst.GetRotation().y);
        const float charScale = std::max(1e-4f, inst.GetScale());
        const int32_t rootNode = model->GetIKRig().FindSemanticNode("root");

        // Configure per-station clips, local BoneMask layers, Root Motion & Motion Warping
        MotionWarpTarget warpTgt;
        warpTgt.maxTranslationWarp = mSettings.maxTranslationWarp;
        warpTgt.maxRotationWarpDeg = mSettings.maxRotationWarpDeg;
        bool wantWarp = mSettings.enableMotionWarping;

        if (st.stationType == "HandIK_Cup")
        {
            const glm::vec3 propPos = (state.propIndex >= 0) ? mProps[static_cast<size_t>(state.propIndex)].position : st.position;
            state.anchorWorld = propPos;
            state.targetYawRad = ComputeApproachYawRad(curPos, propPos);
            const glm::vec3 dirToChar = glm::normalize(glm::vec3(curPos.x - propPos.x, 0.0f, curPos.z - propPos.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
            warpTgt.worldPosition = glm::vec3(propPos.x, curPos.y, propPos.z) + dirToChar * 0.55f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.45f;
            // Hold final finger curl pose until StopInteraction releases the cup.
            state.primarySlotName = "RightHandFingers";
            state.activeClipIndex = PlayClipOnSlot(inst, "RightHandFingers", "Grip_CupHandle_R", false, 0.15f, 0.2f, false, true);
            PlayClipOnSlot(inst, "UpperBody", "PickUp_Table_R", false, 0.15f, 0.25f, false, false);
            markUpperBodyOwned();
            state.rightHandLayerAlpha = 1.0f;
        }
        else if (st.stationType == "HandIK_DoorHandle")
        {
            const glm::vec3 propPos = (state.propIndex >= 0) ? mProps[static_cast<size_t>(state.propIndex)].position : st.position;
            if (state.propIndex >= 0)
            {
                mProps[static_cast<size_t>(state.propIndex)].occupiedEntity = inst.GetEntityId();
            }
            state.anchorWorld = propPos;
            state.targetYawRad = ComputeApproachYawRad(curPos, propPos);
            const glm::vec3 dirToChar = glm::normalize(glm::vec3(curPos.x - propPos.x, 0.0f, curPos.z - propPos.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
            warpTgt.worldPosition = glm::vec3(propPos.x, curPos.y, propPos.z) + dirToChar * 0.58f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.45f;
            state.primarySlotName = "RightHandFingers";
            state.activeClipIndex = PlayClipOnSlot(inst, "RightHandFingers", "Grip_DoorLever_R", false, 0.15f, 0.2f, false, true);
            PlayClipOnSlot(inst, "UpperBody", "Interact_R", false, 0.15f, 0.25f, false, false);
            markUpperBodyOwned();
            state.rightHandLayerAlpha = 1.0f;
        }
        else if (st.stationType == "TwoHandIK_Case")
        {
            const glm::vec3 propPos = (state.propIndex >= 0) ? mProps[static_cast<size_t>(state.propIndex)].position : st.position;
            state.anchorWorld = propPos;
            state.targetYawRad = ComputeApproachYawRad(curPos, propPos);
            const glm::vec3 dirToChar = glm::normalize(glm::vec3(curPos.x - propPos.x, 0.0f, curPos.z - propPos.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
            warpTgt.worldPosition = glm::vec3(propPos.x, curPos.y, propPos.z) + dirToChar * 0.58f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.45f;
            state.primarySlotName = "UpperBody";
            state.activeClipIndex = PlayClipOnSlot(inst, "UpperBody", "PickUp_Table_R", false, 0.15f, 0.25f, false, false);
            markUpperBodyOwned();
        }
        else if (st.stationType == "HandIK_Wall")
        {
            wantWarp = false;
            state.primarySlotName = "RightArm";
            state.activeClipIndex = PlayClipOnSlot(inst, "RightArm", "WallTouch_R_Enter", false, 0.12f, 0.12f, false, false);
            state.rightArmLayerAlpha = 1.0f;
        }
        else if (st.stationType == "HandIK_Handrail")
        {
            wantWarp = false;
            state.primarySlotName = "RightArm";
            state.activeClipIndex = PlayClipOnSlot(inst, "RightArm", "Handrail_Slide_R_Enter", false, 0.12f, 0.12f, false, false);
            state.rightArmLayerAlpha = 1.0f;
        }
        else if (st.stationType == "ClimbIK_Ladder")
        {
            state.targetYawRad = ComputeApproachYawRad(curPos, st.position);
            const glm::vec3 dirToChar = glm::normalize(glm::vec3(curPos.x - st.position.x, 0.0f, curPos.z - st.position.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
            warpTgt.worldPosition = glm::vec3(st.position.x, curPos.y, st.position.z) + dirToChar * 0.42f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.35f;
            state.primarySlotName = "FullBody";
            state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Ladder_Up_Loop", true, 0.15f, 0.2f, mSettings.enableRootMotion, false);
            state.usingRootMotion = mSettings.enableRootMotion;
            state.rootControlled = true;
        }
        else if (st.stationType == "HandIK_Vault")
        {
            state.targetYawRad = ComputeApproachYawRad(curPos, st.position);
            // Canonical engine forward is -Z = (-sin(yaw), 0, -cos(yaw)).
            const glm::vec3 fwd(-std::sin(state.targetYawRad), 0.0f, -std::cos(state.targetYawRad));
            // Align landing/clearance point across the vault wall using Root Motion + Motion Warping
            warpTgt.worldPosition = glm::vec3(st.position.x, curPos.y, st.position.z) + fwd * 1.15f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.65f;
            warpTgt.warpVertical = false;
            state.primarySlotName = "FullBody";
            state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "SafetyVault_RM", false, 0.10f, 0.18f, mSettings.enableRootMotion, false);
            state.usingRootMotion = mSettings.enableRootMotion;
            state.rootControlled = true;
        }
        else if (st.stationType == "FullBodyIK_Seat")
        {
            state.targetYawRad = ComputeApproachYawRad(st.position, curPos); // face outward from seat
            warpTgt.worldPosition = glm::vec3(st.position.x, curPos.y, st.position.z);
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.50f;
            state.rootControlled = true;
        }
        else if (st.stationType == "ClimbIK_RockFace")
        {
            // Iter 3 (Decision 2A): Mount Sandstone_outcrop rock face facing -Z, WASD 4-way climb + Full-Body IK.
            state.targetYawRad = ComputeApproachYawRad(curPos, st.position);
            state.climbBaseAnchor = st.position;
            state.surfaceNormalWorld = glm::vec3(0.0f, 0.0f, 1.0f);
            const glm::vec3 dirToChar = glm::normalize(glm::vec3(curPos.x - st.position.x, 0.0f, curPos.z - st.position.z) + glm::vec3(0.0f, 0.0f, 1e-4f));
            warpTgt.worldPosition = glm::vec3(st.position.x, std::max(curPos.y, 0.25f), st.position.z) + dirToChar * 0.78f;
            warpTgt.worldYawRad = state.targetYawRad;
            warpTgt.warpStartSec = 0.0f;
            warpTgt.warpEndSec = 0.35f;
            state.primarySlotName = "FullBody";
            state.climbDirMode = 0;
            state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Ladder_Idle_Loop", true, 0.15f, 0.20f, true, false);
            if (state.activeClipIndex < 0)
            {
                state.activeClipIndex = PlayClipOnSlot(inst, "FullBody", "Climb_Up_Loop_RM", true, 0.15f, 0.20f, true, false);
            }
            state.usingRootMotion = false; // Driven by WASD tangent-plane control while consuming clip RM on skeleton
            state.rootControlled = true;
        }

        if (wantWarp)
        {
            glm::vec3 expectedModelDelta(0.0f);
            float expectedYaw = 0.0f;
            if (state.usingRootMotion && state.activeClipIndex >= 0 &&
                static_cast<size_t>(state.activeClipIndex) < model->GetAnimClips().size())
            {
                const AnimClip& clip = *model->GetAnimClips()[static_cast<size_t>(state.activeClipIndex)];
                const RootMotionDelta rm = ExtractRootMotionDelta(*model, clip, rootNode, 0.0f, warpTgt.warpEndSec, false);
                expectedModelDelta = rm.modelDeltaT;
                expectedYaw = rm.deltaYawRad;
            }
            if (state.warp.Begin(curPos, curYawRad, charScale, warpTgt, expectedModelDelta, expectedYaw))
            {
                state.rootControlled = true;
            }
        }

        mActive[InstanceKey(inst)] = std::move(state);
        return true;
    }

    bool IKInteractionSystem::TriggerNearestStation(ModelInstance& inst, float maxRange)
    {
        if (mStations.empty()) return false;
        const uint64_t key = InstanceKey(inst);
        if (auto it = mActive.find(key); it != mActive.end() && it->second.phase != InteractionPhase::None && !it->second.autoTriggered)
        {
            StopInteraction(inst);
            return true;
        }

        const float limit = maxRange > 0.0f ? maxRange : mSettings.interactRange;
        const glm::vec3 pos = inst.GetWorldPosition();
        int bestIdx = -1;
        float bestDist = limit;
        for (size_t i = 0; i < mStations.size(); ++i)
        {
            if (!IsIter2InteractiveStation(mStations[i].stationType)) continue;
            const float d = glm::length(glm::vec2(mStations[i].position.x - pos.x, mStations[i].position.z - pos.z));
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = static_cast<int>(i);
            }
        }
        if (bestIdx < 0) return false;
        return StartStation(inst, bestIdx, false);
    }

    void IKInteractionSystem::StopInteraction(ModelInstance& inst)
    {
        const uint64_t key = InstanceKey(inst);
        DetachPropsForEntity(inst.GetEntityId());
        StopSlotsForInstance(inst, 0.18f);
        mActive.erase(key);
    }

    bool IKInteractionSystem::IsControllingRoot(const ModelInstance& inst) const
    {
        auto it = mActive.find(InstanceKey(inst));
        return it != mActive.end() && it->second.phase != InteractionPhase::None &&
               (it->second.rootControlled || it->second.warp.IsActive());
    }

    const ActiveInteractionState* IKInteractionSystem::GetInteraction(const ModelInstance& inst) const
    {
        auto it = mActive.find(InstanceKey(inst));
        return it != mActive.end() ? &it->second : nullptr;
    }

    void IKInteractionSystem::UpdatePreAnimation(float deltaTime,
                                                 ModelAndInstanceData& scene,
                                                 CollisionSystem& collision,
                                                 bool paused,
                                                 const CharacterSystem* characters,
                                                 glm::vec2 playerMoveInput)
    {
        SyncStationsFromScene(scene);
        if (paused)
        {
            // Edit Mode: do not step interactions or overwrite editor gizmo edits; instead pull any
            // authored prop edits back into restPosition/restRotation (#6).
            RefreshRestPosesFromScene(scene);
            return;
        }
        if (!mSettings.enabled)
        {
            return;
        }
        const float dt = std::max(0.0f, deltaTime);
        const bool hasTerrain = collision.IsInitialized() && collision.HasTerrainMeshes();

        // Iter 3 (Decision 3A): Animate Station 14_Gaze cruising PBR target sphere.
        if (mSettings.animateGazeTarget)
        {
            mGazeCruiseTime += dt * std::max(0.0f, mSettings.gazeTargetSpeed);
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
        std::unordered_set<uint64_t> aliveKeys;

        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->IsCpuAuthoritative()) continue;
            std::shared_ptr<Model> model = inst->GetModel();
            if (!model || !model->HasIKRig() || scene.IsStaticLayerModel(model.get())) continue;

            const uint64_t key = InstanceKey(*inst);
            const bool hasController = (characters != nullptr && characters->FindByInstance(inst.get()) != nullptr);
            aliveKeys.insert(key);
            auto it = mActive.find(key);

            // Auto proximity trigger for 05_Wall & 09_Railway when walking nearby
            if (it == mActive.end() && mSettings.enableAutoWallHandrail && !mStations.empty())
            {
                const glm::vec3 pos = inst->GetWorldPosition();
                for (size_t si = 0; si < mStations.size(); ++si)
                {
                    const auto& st = mStations[si];
                    if (st.stationType != "HandIK_Wall" && st.stationType != "HandIK_Handrail") continue;
                    const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
                    if (d <= mSettings.autoSlideRange)
                    {
                        StartStation(*inst, static_cast<int>(si), true);
                        it = mActive.find(key);
                        break;
                    }
                }
            }

            if (it == mActive.end())
            {
                // Keep local layer alphas synced to AnimSlot::MontageWeight() during fade-out after StopInteraction.
                SyncLocalLayerAlphas(*inst, key, hasController);
                continue;
            }

            ActiveInteractionState& act = it->second;
            act.prevElapsedSec = act.elapsedSec;
            act.elapsedSec += dt;

            // Sync clip clock, weight & loop flag from the actual AnimSlot so RM sampling stays locked to AnimationSystem::Update (#11).
            float slotWeight = 1.0f;
            bool primarySlotIdle = false;
            bool hasMontageLoop = false;
            bool montageLoops = false;
            if (!act.primarySlotName.empty())
            {
                if (AnimGraphInstance* graph = inst->GetGraph())
                {
                    if (const AnimSlot* slot = graph->FindSlot(act.primarySlotName))
                    {
                        if (const MontagePlayback* cur = slot->Current())
                        {
                            act.prevClipTimeSec = cur->Time();
                            act.clipTimeSec = act.prevClipTimeSec + dt;
                            slotWeight = slot->MontageWeight();
                            hasMontageLoop = true;
                            montageLoops = cur->Desc().loop;
                        }
                        else
                        {
                            primarySlotIdle = true;
                            act.prevClipTimeSec = act.clipTimeSec;
                            act.clipTimeSec += dt;
                            slotWeight = 0.0f;
                        }
                    }
                }
            }
            else
            {
                act.prevClipTimeSec = act.clipTimeSec;
                act.clipTimeSec += dt;
            }

            const int32_t rootNode = model->GetIKRig().FindSemanticNode("root");
            const AnimClip* activeClip = (act.activeClipIndex >= 0 &&
                                          static_cast<size_t>(act.activeClipIndex) < model->GetAnimClips().size())
                                                 ? model->GetAnimClips()[static_cast<size_t>(act.activeClipIndex)].get()
                                                 : nullptr;
            const float clipDur = activeClip != nullptr ? ClipDurationSeconds(*activeClip) : 1.5f;

            // 1) Root Motion extraction (Decision 3A: A-tier runtime delta)
            glm::vec3 worldDeltaPos(0.0f);
            float worldDeltaYaw = 0.0f;
            const bool warpActiveAtStart = act.warp.IsActive();
            if (act.usingRootMotion && mSettings.enableRootMotion && activeClip != nullptr && activeClip->HasRootMotion())
            {
                const bool looped = hasMontageLoop ? montageLoops : activeClip->GetClipLoop();
                float sampleCurr = act.clipTimeSec;
                if (looped && clipDur > 1e-4f)
                {
                    sampleCurr = std::fmod(act.clipTimeSec, clipDur);
                }
                else
                {
                    sampleCurr = std::min(act.clipTimeSec, clipDur);
                }
                const float samplePrev = looped && clipDur > 1e-4f ? std::fmod(act.prevClipTimeSec, clipDur) : std::min(act.prevClipTimeSec, clipDur);
                const RootMotionDelta rm = ExtractRootMotionDelta(*model, *activeClip, rootNode, samplePrev, sampleCurr, looped);
                // While MotionWarping is active, rotate RM by the fixed startWorldYawRad so RM + Warp
                // sum exactly to target.worldPosition with zero Yaw/RM coupling drift.
                const float rmYawRad = warpActiveAtStart
                                               ? act.warp.State().startWorldYawRad
                                               : glm::radians(inst->GetRotation().y);
                const float rmScale = warpActiveAtStart ? 1.0f : slotWeight;
                worldDeltaPos += RootMotionModelToWorld(rm.modelDeltaT, rmYawRad, inst->GetScale()) * rmScale;
                worldDeltaYaw += rm.deltaYawRad * rmScale;
            }

            // 2) Motion Warping residual step (uses monotonic elapsedSec)
            if (act.warp.IsActive())
            {
                glm::vec3 warpDPos(0.0f);
                float warpDYaw = 0.0f;
                act.warp.Step(act.prevElapsedSec, act.elapsedSec, warpDPos, warpDYaw);
                worldDeltaPos += warpDPos;
                worldDeltaYaw += warpDYaw;
            }

            if (glm::length(worldDeltaPos) > 1e-6f || std::fabs(worldDeltaYaw) > 1e-6f)
            {
                inst->SetTranslation(inst->GetWorldPosition() + worldDeltaPos);
                glm::vec3 rot = inst->GetRotation();
                rot.y += glm::degrees(worldDeltaYaw);
                inst->SetRotation(rot);
            }

            // 3) Per-station phase transitions, marker-driven weights & surface probes
            bool stopped = false;
            if (act.stationType == "HandIK_Wall" || act.stationType == "HandIK_Handrail")
            {
                const bool isWall = (act.stationType == "HandIK_Wall");
                const glm::vec3 pos = inst->GetWorldPosition();
                const float distToStation = glm::length(glm::vec2(act.anchorWorld.x - pos.x, act.anchorWorld.z - pos.z));

                // Right-side surface ray probe (fallback to station anchor)
                const float yawRad = glm::radians(inst->GetRotation().y);
                const glm::vec3 rightDir(std::cos(yawRad), 0.0f, -std::sin(yawRad));
                const float probeY = isWall ? 1.25f : 0.95f;
                if (hasTerrain)
                {
                    TerrainRayHit hit;
                    const glm::vec3 rayFrom = pos + glm::vec3(0.0f, probeY, 0.0f);
                    const glm::vec3 rayTo = rayFrom + rightDir * 0.95f;
                    if (collision.RayCastTerrain(rayFrom, rayTo, hit, false) && hit.hit)
                    {
                        act.anchorWorld = hit.point;
                        act.surfaceNormalWorld = hit.normal;
                    }
                }

                if (act.phase == InteractionPhase::Enter)
                {
                    act.handWeight = EvaluateContactWindowWeight(act.clipTimeSec, 0.35f, 100.0f, 0.35f, 0.1f);
                    if (primarySlotIdle || act.clipTimeSec >= std::max(0.55f, clipDur - 0.05f))
                    {
                        act.phase = InteractionPhase::Hold;
                        act.clipTimeSec = 0.0f;
                        act.activeClipIndex = PlayClipOnSlot(*inst,
                                                             "RightArm",
                                                             isWall ? "WallTouch_R_Hold_Loop" : "Handrail_Slide_R_Hold_Loop",
                                                             true,
                                                             0.08f,
                                                             0.15f,
                                                             false,
                                                             false);
                    }
                }
                else if (act.phase == InteractionPhase::Hold)
                {
                    act.handWeight = 1.0f;
                    if (act.autoTriggered && distToStation > mSettings.autoSlideRange * 1.35f)
                    {
                        act.phase = InteractionPhase::Exit;
                        act.clipTimeSec = 0.0f;
                        act.activeClipIndex = PlayClipOnSlot(*inst,
                                                             "RightArm",
                                                             isWall ? "WallTouch_R_Exit" : "Handrail_Slide_R_Exit",
                                                             false,
                                                             0.08f,
                                                             0.15f,
                                                             false,
                                                             false);
                    }
                }
                else if (act.phase == InteractionPhase::Exit)
                {
                    act.handWeight = std::clamp(1.0f - act.clipTimeSec / std::max(0.25f, clipDur), 0.0f, 1.0f);
                    if (primarySlotIdle || act.clipTimeSec >= std::max(0.45f, clipDur))
                    {
                        StopInteraction(*inst);
                        stopped = true;
                    }
                }
            }
            else if (act.stationType == "HandIK_Cup")
            {
                const float rawContact = activeClip ? activeClip->FindMarkerTimeSec("contact") : -1.0f;
                const float contactT = rawContact >= 0.0f ? rawContact : 0.8f;
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.25f, 100.0f, 0.25f, 0.15f);
                if (act.propIndex >= 0 && act.elapsedSec >= contactT)
                {
                    InteractiveProp& cup = mProps[static_cast<size_t>(act.propIndex)];
                    cup.attached = true;
                    cup.attachedEntity = inst->GetEntityId();
                    act.phase = InteractionPhase::Hold;
                }
            }
            else if (act.stationType == "HandIK_DoorHandle")
            {
                const float rawContact = activeClip ? activeClip->FindMarkerTimeSec("contact") : -1.0f;
                const float contactT = rawContact >= 0.0f ? rawContact : 0.8f;
                // Hand stays on lever while pressing down & initiating door push, then smoothly releases
                // as the door swings open to 65 deg so the arm never over-stretches (Decision 2A).
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.25f, contactT + 0.85f, 0.25f, 0.30f);
                if (act.propIndex >= 0)
                {
                    InteractiveProp& handle = mProps[static_cast<size_t>(act.propIndex)];
                    // Positive +Z rotation pushes the -X lever arm downward (+35 deg).
                    const float press = EvaluateContactWindowWeight(act.elapsedSec, contactT, contactT + 0.65f, 0.20f, 0.25f);
                    handle.leverAngleDeg = 35.0f * press;
                    if (handle.pairedDoorLeafIndex >= 0 &&
                        static_cast<size_t>(handle.pairedDoorLeafIndex) < mProps.size())
                    {
                        InteractiveProp& leaf = mProps[static_cast<size_t>(handle.pairedDoorLeafIndex)];
                        // Door leaf smoothly swings open to +65 deg after lever unlatches, holds, then closes.
                        const float open = EvaluateContactWindowWeight(
                                act.elapsedSec, contactT + 0.25f, contactT + 1.85f, 0.55f, 0.65f);
                        leaf.doorOpenAngleDeg = 65.0f * open;
                    }
                }
                if (act.elapsedSec >= contactT + 2.65f)
                {
                    StopInteraction(*inst);
                    stopped = true;
                }
            }
            else if (act.stationType == "TwoHandIK_Case")
            {
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.25f, 100.0f, 0.25f, 0.15f);
                if (act.propIndex >= 0 && act.elapsedSec >= 0.65f)
                {
                    InteractiveProp& box = mProps[static_cast<size_t>(act.propIndex)];
                    box.attached = true;
                    box.attachedEntity = inst->GetEntityId();
                    act.phase = InteractionPhase::Hold;
                }
            }
            else if (act.stationType == "HandIK_Vault")
            {
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.15f, 0.45f, 0.12f, 0.15f);
                if (primarySlotIdle || act.elapsedSec >= std::max(0.75f, clipDur))
                {
                    StopInteraction(*inst);
                    stopped = true;
                }
            }
            else if (act.stationType == "ClimbIK_Ladder")
            {
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.15f, 100.0f, 0.15f, 0.15f);
                const float charY = inst->GetWorldPosition().y;
                const float rawRungL = std::floor((charY + 1.45f) / 0.30f) * 0.30f;
                const float rawRungR = std::floor((charY + 1.65f) / 0.30f) * 0.30f;
                if (!act.rungInitialized)
                {
                    act.smoothRungL = rawRungL;
                    act.smoothRungR = rawRungR;
                    act.rungInitialized = true;
                }
                else
                {
                    const float smoothAlpha = 1.0f - std::exp(-12.0f * dt);
                    act.smoothRungL += (rawRungL - act.smoothRungL) * smoothAlpha;
                    act.smoothRungR += (rawRungR - act.smoothRungR) * smoothAlpha;
                }
                // Auto-stop at top of 2.6m ladder
                if (charY > act.anchorWorld.y + 1.8f || act.elapsedSec > 5.0f)
                {
                    StopInteraction(*inst);
                    stopped = true;
                }
            }
            else if (act.stationType == "FullBodyIK_Seat")
            {
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.20f, 100.0f, 0.25f, 0.20f);
                act.phase = InteractionPhase::Hold;
            }
            else if (act.stationType == "ClimbIK_RockFace")
            {
                // Iter 3 (Decision 2A): WASD 4-way climbing on Sandstone_outcrop with 4-limb surface probes & Full-Body IK.
                act.handWeight = EvaluateContactWindowWeight(act.elapsedSec, 0.12f, 100.0f, 0.15f, 0.15f);
                act.phase = InteractionPhase::Hold;

                const bool isPossessedPlayer =
                        (characters != nullptr && characters->Possessed() != kInvalidEntityId &&
                         inst->GetEntityId() == characters->Possessed());
                const glm::vec2 moveIn = isPossessedPlayer ? playerMoveInput : glm::vec2(0.0f);

                // Select matching 4-way climbing clip (smooth crossfade, consuming RM on skeleton)
                int desiredMode = 0;
                const char* desiredClip = "Ladder_Idle_Loop";
                if (std::fabs(moveIn.y) >= std::fabs(moveIn.x) && std::fabs(moveIn.y) > 0.2f)
                {
                    desiredMode = moveIn.y > 0.0f ? 1 : 2;
                    desiredClip = moveIn.y > 0.0f ? "Climb_Up_Loop_RM" : "Climb_Down_Loop_RM";
                }
                else if (std::fabs(moveIn.x) > 0.2f)
                {
                    desiredMode = moveIn.x < 0.0f ? 3 : 4;
                    desiredClip = moveIn.x < 0.0f ? "Climb_Left_Loop_RM" : "Climb_Right_Loop_RM";
                }
                if (desiredMode != act.climbDirMode)
                {
                    const int played = PlayClipOnSlot(*inst, "FullBody", desiredClip, true, 0.18f, 0.18f, true, false);
                    if (played >= 0)
                    {
                        act.activeClipIndex = played;
                        act.climbDirMode = desiredMode;
                    }
                }

                // Tangent-plane movement along the rock wall + surface adherence probe
                glm::vec3 charPos = inst->GetWorldPosition();
                const float yawRad = glm::radians(inst->GetRotation().y);
                const glm::vec3 charFwd(-std::sin(yawRad), 0.0f, -std::cos(yawRad));
                const glm::vec3 charRight(std::cos(yawRad), 0.0f, -std::sin(yawRad));

                if (!act.warp.IsActive())
                {
                    charPos += charRight * (moveIn.x * 0.65f * dt);
                    charPos.y += moveIn.y * 0.75f * dt;
                    charPos.x = std::clamp(charPos.x, act.climbBaseAnchor.x - 1.65f, act.climbBaseAnchor.x + 1.65f);
                    charPos.y = std::clamp(charPos.y, 0.05f, 2.85f);

                    // Adhere character root smoothly to 0.42 m off the rock face along the facing depth axis ONLY
                    // (projecting onto -charFwd avoids lateral ghost drift from noisy rock surface normals).
                    if (hasTerrain)
                    {
                        TerrainRayHit centerHit;
                        const glm::vec3 cFrom = charPos + glm::vec3(0.0f, 1.15f, 0.0f) - charFwd * 0.55f;
                        const glm::vec3 cTo = charPos + glm::vec3(0.0f, 1.15f, 0.0f) + charFwd * 1.45f;
                        if (collision.RayCastTerrain(cFrom, cTo, centerHit, false) && centerHit.hit)
                        {
                            act.anchorWorld = centerHit.point;
                            act.surfaceNormalWorld = centerHit.normal;
                            const glm::vec3 desiredPosOnRay = centerHit.point - charFwd * 0.42f;
                            const float depthDelta = glm::dot(desiredPosOnRay - charPos, -charFwd);
                            const float alpha = 1.0f - std::exp(-10.0f * dt);
                            charPos += (-charFwd) * (depthDelta * alpha);
                            charPos.x = std::clamp(charPos.x, act.climbBaseAnchor.x - 1.65f, act.climbBaseAnchor.x + 1.65f);
                        }
                    }
                    inst->SetTranslation(charPos);
                }

                // 4-limb surface probes onto Sandstone_outcrop (0=HandL, 1=HandR, 2=FootL, 3=FootR)
                const glm::vec3 limbOffsets[4] = {
                        glm::vec3(0.0f, 1.48f, 0.0f) - charRight * 0.24f,
                        glm::vec3(0.0f, 1.48f, 0.0f) + charRight * 0.24f,
                        glm::vec3(0.0f, 0.36f, 0.0f) - charRight * 0.18f,
                        glm::vec3(0.0f, 0.36f, 0.0f) + charRight * 0.18f,
                };
                const float holdAlpha = 1.0f - std::exp(-14.0f * dt);
                for (int li = 0; li < 4; ++li)
                {
                    glm::vec3 probeHit = charPos + limbOffsets[li] + charFwd * 0.38f;
                    glm::vec3 probeNrm = act.surfaceNormalWorld;
                    if (hasTerrain)
                    {
                        TerrainRayHit h;
                        const glm::vec3 rFrom = charPos + limbOffsets[li] - charFwd * 0.45f;
                        const glm::vec3 rTo = charPos + limbOffsets[li] + charFwd * 1.45f;
                        if (collision.RayCastTerrain(rFrom, rTo, h, false) && h.hit)
                        {
                            probeHit = h.point + h.normal * mSettings.handNormalOffset;
                            probeNrm = h.normal;
                        }
                    }
                    if (!act.climbHoldValid[li])
                    {
                        act.climbHoldPos[li] = probeHit;
                        act.climbHoldNormal[li] = probeNrm;
                        act.climbHoldValid[li] = true;
                    }
                    else
                    {
                        act.climbHoldPos[li] = glm::mix(act.climbHoldPos[li], probeHit, holdAlpha);
                        act.climbHoldNormal[li] = glm::normalize(glm::mix(act.climbHoldNormal[li], probeNrm, holdAlpha));
                    }
                }

                // Auto-dismount only when climbing down to the floor; at the top clamp (y = 2.85 m) stay safely
                // held on the rock face so the player can climb back down or press U to dismount cleanly.
                if (!act.warp.IsActive() && charPos.y <= 0.08f && moveIn.y < -0.25f)
                {
                    StopInteraction(*inst);
                    stopped = true;
                }
            }

            SyncLocalLayerAlphas(*inst, key, hasController);
            if (stopped)
            {
                continue;
            }
        }

        // Cleanup stale interactions for instances that were removed or downgraded out of A-tier (M1).
        for (auto it = mActive.begin(); it != mActive.end(); )
        {
            if (aliveKeys.find(it->first) == aliveKeys.end())
            {
                DetachPropsForEntity(it->second.entityId);
                it = mActive.erase(it);
            }
            else
            {
                ++it;
            }
        }
        for (auto it = mOwnedUpperBody.begin(); it != mOwnedUpperBody.end(); )
        {
            if (aliveKeys.find(*it) == aliveKeys.end())
            {
                it = mOwnedUpperBody.erase(it);
            }
            else
            {
                ++it;
            }
        }

        // Update DoorLeaf -> DoorLever articulation and sync non-attached prop transforms to scene ModelInstances.
        UpdateArticulatedDoorProps();
        PushPropsToScene(scene);
    }

    void IKInteractionSystem::ApplyTargetsPreEval(ModelAndInstanceData& scene)
    {
        if (!mSettings.enabled) return;

        for (const std::shared_ptr<ModelInstance>& inst : scene.miModelInstances)
        {
            if (!inst || !inst->IsCpuAuthoritative()) continue;
            AnimGraphInstance* graph = inst->GetGraph();
            if (graph == nullptr) continue;

            IKTargetContext& ctx = graph->IKTargets();
            ctx.clavicleFollowWeight = mSettings.clavicleFollowWeight;
            ctx.forcePelvisDrop = false;

            auto it = mActive.find(InstanceKey(*inst));
            if (it == mActive.end() || it->second.phase == InteractionPhase::None)
            {
                // Iter 3 (Decision 3A + A): When player approaches Station 14_Gaze, smoothly blend LookAt onto cruising GazeTarget prop.
                const glm::vec3 charPos = inst->GetWorldPosition();
                for (const InteractiveProp& p : mProps)
                {
                    if (p.kind != InteractivePropKind::GazeTarget) continue;
                    const float dist = glm::length(glm::vec2(p.position.x - charPos.x, p.position.z - charPos.z));
                    if (dist < 4.4f)
                    {
                        IKTarget gaze;
                        gaze.active = true;
                        gaze.position = p.position;
                        gaze.weight = std::clamp((4.4f - dist) / 1.2f, 0.0f, 1.0f);
                        ctx.targets["LookAt"] = gaze;
                        break;
                    }
                }
                continue;
            }
            const ActiveInteractionState& act = it->second;

            const glm::vec3 charPos = inst->GetWorldPosition();
            const float yawRad = glm::radians(inst->GetRotation().y);
            // Canonical engine forward is -Z = (-sin(yaw), 0, -cos(yaw)).
            const glm::vec3 charFwd(-std::sin(yawRad), 0.0f, -std::cos(yawRad));
            const glm::vec3 charRight(std::cos(yawRad), 0.0f, -std::sin(yawRad));
            const glm::vec3 poleR = charPos + glm::vec3(0.0f, 1.1f, 0.0f) + charRight * 0.45f - charFwd * 0.35f;
            const glm::vec3 poleL = charPos + glm::vec3(0.0f, 1.1f, 0.0f) - charRight * 0.45f - charFwd * 0.35f;

            if (act.stationType == "HandIK_Cup" && act.propIndex >= 0)
            {
                const InteractiveProp& cup = mProps[static_cast<size_t>(act.propIndex)];
                // When detached, HandR reaches directly to Cup grip; when attached, gently lift to chest hold
                const glm::vec3 goal = cup.attached
                                               ? (charPos + glm::vec3(0.0f, 1.18f, 0.0f) + charFwd * 0.34f + charRight * 0.16f)
                                               : cup.GripWorldR();
                ctx.targets["HandR"] = BuildPropGraspTarget(goal, cup.rotation, false, act.handWeight, poleR, true);
                IKTarget gaze;
                gaze.active = true;
                gaze.position = goal;
                gaze.weight = 0.85f * act.handWeight;
                ctx.targets["LookAt"] = gaze;
            }
            else if (act.stationType == "HandIK_DoorHandle" && act.propIndex >= 0)
            {
                const InteractiveProp& handle = mProps[static_cast<size_t>(act.propIndex)];
                const glm::vec3 grip = handle.GripWorldR();
                ctx.targets["HandR"] = BuildPropGraspTarget(grip, handle.rotation, false, act.handWeight, poleR, true);
                IKTarget gaze;
                gaze.active = true;
                gaze.position = grip;
                gaze.weight = 0.85f * act.handWeight;
                ctx.targets["LookAt"] = gaze;
            }
            else if (act.stationType == "TwoHandIK_Case" && act.propIndex >= 0)
            {
                const InteractiveProp& box = mProps[static_cast<size_t>(act.propIndex)];
                const glm::vec3 holdCenter = charPos + glm::vec3(0.0f, 1.02f, 0.0f) + charFwd * 0.38f;
                const float halfSpan = std::max(0.18f, std::fabs(box.gripOffsetLocalR.x));
                const glm::vec3 goalL = box.attached ? (holdCenter - charRight * halfSpan) : box.GripWorldL();
                const glm::vec3 goalR = box.attached ? (holdCenter + charRight * halfSpan) : box.GripWorldR();
                ctx.targets["HandL"] = BuildPropGraspTarget(goalL, box.rotation, false, act.handWeight, poleL, true);
                ctx.targets["HandR"] = BuildPropGraspTarget(goalR, box.rotation, false, act.handWeight, poleR, true);
            }
            else if (act.stationType == "HandIK_Wall" || act.stationType == "HandIK_Handrail")
            {
                ctx.targets["HandR"] = BuildSurfaceHandTarget(
                        act.anchorWorld,
                        act.surfaceNormalWorld,
                        glm::vec3(0.0f, 1.0f, 0.0f),
                        mSettings.handNormalOffset,
                        act.handWeight,
                        poleR,
                        true);
            }
            else if (act.stationType == "HandIK_Vault")
            {
                // Suppress ground FootIK while vaulting across the obstacle (H5).
                ctx.targets.erase("FootL");
                ctx.targets.erase("FootR");
                ctx.pelvisOffsetY = 0.0f;
                const glm::vec3 ledgePos = act.anchorWorld + glm::vec3(0.0f, mSettings.handNormalOffset, 0.0f);
                ctx.targets["HandR"] = BuildSurfaceHandTarget(
                        ledgePos, glm::vec3(0.0f, 1.0f, 0.0f), charFwd, 0.0f, act.handWeight, poleR, true);
            }
            else if (act.stationType == "ClimbIK_Ladder")
            {
                // Suppress ground FootIK while climbing and use damped rung heights (H5).
                ctx.targets.erase("FootL");
                ctx.targets.erase("FootR");
                ctx.pelvisOffsetY = 0.0f;
                const float rungL = act.rungInitialized ? act.smoothRungL : (std::floor((charPos.y + 1.45f) / 0.30f) * 0.30f);
                const float rungR = act.rungInitialized ? act.smoothRungR : (std::floor((charPos.y + 1.65f) / 0.30f) * 0.30f);
                const glm::vec3 ladderPlane(act.anchorWorld.x, 0.0f, act.anchorWorld.z);
                ctx.targets["HandL"] = BuildPropGraspTarget(
                        ladderPlane + glm::vec3(0.0f, rungL, 0.0f) - charRight * 0.20f, glm::quat(1, 0, 0, 0), false, act.handWeight, poleL, true);
                ctx.targets["HandR"] = BuildPropGraspTarget(
                        ladderPlane + glm::vec3(0.0f, rungR, 0.0f) + charRight * 0.20f, glm::quat(1, 0, 0, 0), false, act.handWeight, poleR, true);
            }
            else if (act.stationType == "FullBodyIK_Seat")
            {
                // Lower pelvis smoothly to seat height (even when FootIK is disabled / ungrounded, H5).
                const float seatDrop = -0.38f * act.handWeight;
                ctx.pelvisOffsetY = std::min(ctx.pelvisOffsetY, seatDrop);
                ctx.forcePelvisDrop = true;
                ctx.targets["HandL"] = BuildPropGraspTarget(
                        charPos + glm::vec3(0.0f, 0.62f, 0.0f) + charFwd * 0.22f - charRight * 0.20f, glm::quat(1, 0, 0, 0), false, 0.7f * act.handWeight, poleL, true);
                ctx.targets["HandR"] = BuildPropGraspTarget(
                        charPos + glm::vec3(0.0f, 0.62f, 0.0f) + charFwd * 0.22f + charRight * 0.20f, glm::quat(1, 0, 0, 0), false, 0.7f * act.handWeight, poleR, true);
            }
            else if (act.stationType == "ClimbIK_RockFace")
            {
                // Iter 3 (Decisions 1A + 2A): 4-limb sandstone holds + CoM wall balance + Full-Body Multi-Effector IK.
                ctx.pelvisOffsetY = 0.0f;
                ctx.enableFullBodySolver = true;
                // Knees bend forward (+charFwd) & outward (frog stance) toward the rock wall, never backwards.
                const glm::vec3 kneePoleL = charPos + glm::vec3(0.0f, 0.65f, 0.0f) - charRight * 0.35f + charFwd * 0.25f;
                const glm::vec3 kneePoleR = charPos + glm::vec3(0.0f, 0.65f, 0.0f) + charRight * 0.35f + charFwd * 0.25f;

                if (act.climbHoldValid[0])
                {
                    ctx.targets["HandL"] = BuildSurfaceHandTarget(
                            act.climbHoldPos[0], act.climbHoldNormal[0], glm::vec3(0, 1, 0), 0.0f, act.handWeight, poleL, true);
                }
                if (act.climbHoldValid[1])
                {
                    ctx.targets["HandR"] = BuildSurfaceHandTarget(
                            act.climbHoldPos[1], act.climbHoldNormal[1], glm::vec3(0, 1, 0), 0.0f, act.handWeight, poleR, true);
                }
                if (act.climbHoldValid[2])
                {
                    IKTarget fL = BuildPropGraspTarget(act.climbHoldPos[2], glm::quat(1, 0, 0, 0), false, act.handWeight, kneePoleL, true);
                    fL.additiveTerrainDelta = false;
                    fL.hasGroundNormal = true;
                    fL.groundNormal = act.climbHoldNormal[2];
                    ctx.targets["FootL"] = fL;
                }
                if (act.climbHoldValid[3])
                {
                    IKTarget fR = BuildPropGraspTarget(act.climbHoldPos[3], glm::quat(1, 0, 0, 0), false, act.handWeight, kneePoleR, true);
                    fR.additiveTerrainDelta = false;
                    fR.hasGroundNormal = true;
                    fR.groundNormal = act.climbHoldNormal[3];
                    ctx.targets["FootR"] = fR;
                }
                // Balance CoM projection: gently pull pelvis toward the midpoint of the 4 sandstone holds
                if (act.climbHoldValid[0] && act.climbHoldValid[1] && act.climbHoldValid[2] && act.climbHoldValid[3])
                {
                    const glm::vec3 holdCentroid =
                            0.25f * (act.climbHoldPos[0] + act.climbHoldPos[1] + act.climbHoldPos[2] + act.climbHoldPos[3]);
                    const glm::vec3 desiredWorldPelvis = holdCentroid + act.surfaceNormalWorld * 0.34f;
                    const glm::vec3 nominalWorldPelvis = charPos + glm::vec3(0.0f, 0.92f, 0.0f);
                    glm::vec3 deltaW = desiredWorldPelvis - nominalWorldPelvis;
                    const float dl = glm::length(deltaW);
                    if (dl > 0.14f) deltaW *= (0.14f / dl);
                    ctx.comDesiredOffsetModel = glm::vec3(ctx.instanceWorldInv * glm::vec4(deltaW, 0.0f)) * act.handWeight;
                }
                IKTarget gaze;
                gaze.active = true;
                gaze.position = charPos + glm::vec3(0.0f, 1.75f, 0.0f) + charFwd * 0.55f;
                gaze.weight = 0.7f * act.handWeight;
                ctx.targets["LookAt"] = gaze;
            }
        }
    }

    void IKInteractionSystem::UpdateAttachedProps(ModelAndInstanceData& scene)
    {
        if (mProps.empty()) return;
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

                const int32_t handR = model->GetIKRig().FindSemanticNode("hand_r");
                const int32_t handL = model->GetIKRig().FindSemanticNode("hand_l");
                if (prop.twoHanded && handL >= 0 && handR >= 0 &&
                    static_cast<size_t>(handL) < globals.size() && static_cast<size_t>(handR) < globals.size())
                {
                    const glm::vec3 pL = glm::vec3(world * globals[static_cast<size_t>(handL)][3]);
                    const glm::vec3 pR = glm::vec3(world * globals[static_cast<size_t>(handR)][3]);
                    const float yawRad = glm::radians(inst->GetRotation().y);
                    prop.rotation = glm::angleAxis(yawRad, glm::vec3(0.0f, 1.0f, 0.0f));
                    const glm::vec3 midLocalGrip = 0.5f * (prop.gripOffsetLocalL + prop.gripOffsetLocalR);
                    prop.position = 0.5f * (pL + pR) - prop.rotation * midLocalGrip;
                }
                else if (handR >= 0 && static_cast<size_t>(handR) < globals.size())
                {
                    const glm::mat4 handW = world * globals[static_cast<size_t>(handR)];
                    // Orthonormalize basis before quat_cast so non-unit character scale does not corrupt rotation (H1).
                    glm::mat3 handBasis(handW);
                    for (int c = 0; c < 3; ++c)
                    {
                        const float len = glm::length(handBasis[c]);
                        if (len > 1e-6f) handBasis[c] /= len;
                    }
                    const glm::vec3 pR = glm::vec3(handW[3]);
                    prop.rotation = glm::normalize(glm::quat_cast(handBasis));
                    prop.position = pR - prop.rotation * prop.gripOffsetLocalR;
                }
                break;
            }
        }
        // Push freshly attached prop transforms to their real StaticMeshDrawPass ModelInstances.
        PushPropsToScene(scene);
    }

    void IKInteractionSystem::BuildDebugLines(DebugLineList& out, const ModelAndInstanceData& scene) const
    {
        if (!mSettings.enabled || !mSettings.showStationsAndProps) return;

        // 1) Station rings
        for (const StaticIKStation& st : mStations)
        {
            const bool isIter2 = IsIter2InteractiveStation(st.stationType);
            const glm::vec3 col = isIter2 ? glm::vec3(0.25f, 0.85f, 1.0f) : glm::vec3(0.55f, 0.55f, 0.65f);
            DrawRingXZ(out, glm::vec3(st.position.x, 0.03f, st.position.z), 0.35f, col, 16);
            DrawCross3(out, st.position, 0.08f, col);
        }

        // 2) Interactive prop grip anchors (plus fallback wire box ONLY if unbound to a real ModelInstance)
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
            }
            if (p.twoHanded)
            {
                DrawCross3(out, p.GripWorldL(), 0.04f, glm::vec3(0.25f, 0.55f, 1.0f));
            }
        }

        // 3) Active Motion Warp target marker
        for (const auto& [key, act] : mActive)
        {
            if (act.warp.IsActive())
            {
                const glm::vec3 wp = act.warp.State().target.worldPosition;
                DrawRingXZ(out, wp + glm::vec3(0.0f, 0.05f, 0.0f), 0.25f, glm::vec3(1.0f, 0.2f, 1.0f), 16);
            }
        }
        (void)scene;
    }
} // namespace RAnimation
