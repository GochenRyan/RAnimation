#include <IK/Interactions/InteractionCommon.h>
#include <IK/Interactions/IInteractionHandler.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include <Agent/CharacterSystem.h>
#include <AnimGraph/AnimGraphInstance.h>
#include <AnimGraph/AnimNode.h>
#include <Collision/CollisionSystem.h>
#include <Controls/CharacterController.h>
#include <Model/ClipSampling.h>
#include <Model/Model.h>
#include <Model/ModelInstance.h>

namespace RAnimation
{
    bool IInteractionHandler::EvaluateProximityTrigger(ModelInstance& inst,
                                                       const StaticIKStation& st,
                                                       float maxRange,
                                                       const InteractionContext& ctx,
                                                       int& outPropIndex,
                                                       float& outDist) const
    {
        (void)ctx;
        const glm::vec3 pos = inst.GetWorldPosition();
        const float d = glm::length(glm::vec2(st.position.x - pos.x, st.position.z - pos.z));
        if (d < maxRange)
        {
            outPropIndex = -1;
            outDist = d;
            return true;
        }
        return false;
    }

    namespace InteractionCommon
    {
        float SmoothStep01(float x)
        {
            const float c = std::clamp(x, 0.0f, 1.0f);
            return c * c * (3.0f - 2.0f * c);
        }

        float YawFromForward(const glm::vec3& fwdXZ)
        {
            if (glm::length(glm::vec2(fwdXZ.x, fwdXZ.z)) < 1e-4f)
            {
                return 0.0f;
            }
            return std::atan2(-fwdXZ.x, -fwdXZ.z);
        }

        glm::vec3 ForwardFromYaw(float yawRad)
        {
            return glm::vec3(-std::sin(yawRad), 0.0f, -std::cos(yawRad));
        }

        glm::vec3 RightFromYaw(float yawRad)
        {
            return glm::vec3(std::cos(yawRad), 0.0f, -std::sin(yawRad));
        }

        float ComputeApproachYawRad(const glm::vec3& from, const glm::vec3& to)
        {
            return YawFromForward(to - from);
        }

        void TurnYawToward(ModelInstance& inst, float targetYawRad, float maxDegPerSec, float dt)
        {
            float curDeg = inst.GetRotation().y;
            const float tgtDeg = glm::degrees(targetYawRad);
            float diff = tgtDeg - curDeg;
            while (diff > 180.0f) diff -= 360.0f;
            while (diff < -180.0f) diff += 360.0f;
            const float maxStep = maxDegPerSec * dt;
            curDeg += std::clamp(diff, -maxStep, maxStep);
            inst.SetRotation(glm::vec3(0.0f, curDeg, 0.0f));
        }

        void MoveCapsuleXZ(ModelInstance& inst,
                           const glm::vec3& deltaXZ,
                           float scale,
                           CollisionSystem* collision,
                           bool hasTerrain)
        {
            const glm::vec3 dXZ(deltaXZ.x, 0.0f, deltaXZ.z);
            if (glm::length(dXZ) <= 1e-6f) return;
            const glm::vec3 curW = inst.GetWorldPosition();
            if (hasTerrain && collision != nullptr)
            {
                CapsuleSweepResult sw;
                collision->CapsuleSweepMove(curW,
                                            dXZ,
                                            0.28f * scale,
                                            1.75f * scale,
                                            collision->GetSettings().maxStepHeight,
                                            collision->GetSettings().maxSlopeAngleDeg,
                                            true,
                                            sw);
                inst.SetTranslation(sw.endFootPos);
            }
            else
            {
                inst.SetTranslation(curW + dXZ);
            }
        }

        glm::quat BuildCalibratedHandRotWorld(bool isRightHand,
                                              const glm::vec3& palmOutWorld,
                                              const glm::vec3& fingersDirWorld)
        {
            // UAL_Mannequin hand bone local frame:
            //   hand_r: local -X = palmar (palmOutWorld), local +X = dorsal (-palmOutWorld), local +Y = fingers
            //   hand_l: local +X = palmar (palmOutWorld), local -X = dorsal (-palmOutWorld), local +Y = fingers
            const glm::vec3 palm = (glm::length(palmOutWorld) > 1e-4f)
                                           ? glm::normalize(palmOutWorld)
                                           : glm::vec3(0.0f, -1.0f, 0.0f);
            const glm::vec3 bx = isRightHand ? -palm : palm;
            glm::vec3 by = fingersDirWorld - bx * glm::dot(fingersDirWorld, bx);
            by = (glm::length(by) > 1e-4f) ? glm::normalize(by) : glm::vec3(0.0f, 0.0f, -1.0f);
            const glm::vec3 bz = glm::normalize(glm::cross(bx, by));
            return glm::normalize(glm::quat_cast(glm::mat3(bx, by, bz)));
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
            const std::string pipeSuffix = "|" + sub;
            for (size_t i = 0; i < clips.size(); ++i)
            {
                if (!clips[i]) continue;
                const std::string nm = clips[i]->GetClipName();
                if (nm.size() >= pipeSuffix.size() &&
                    nm.compare(nm.size() - pipeSuffix.size(), pipeSuffix.size(), pipeSuffix) == 0)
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

        void SetLocalLayerAlpha(ModelInstance& inst, const char* layerName, float alpha)
        {
            AnimGraphInstance* graph = inst.GetGraph();
            if (graph == nullptr) return;
            if (auto* lb = graph->FindNode<LayeredBlend>(layerName))
            {
                lb->Alpha = std::clamp(alpha, 0.0f, 1.0f);
            }
        }

        int PlayClipOnSlot(ModelInstance& inst,
                           const char* slotName,
                           const std::string& clipSubstr,
                           bool loop,
                           float blendIn,
                           float blendOut,
                           bool consumeRootMotion,
                           bool holdLastFrame,
                           float playRate)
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
            desc.playRate = playRate;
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

        void StopSlotsForInstance(ModelInstance& inst, float blendOutSec)
        {
            AnimGraphInstance* graph = inst.GetGraph();
            if (graph == nullptr) return;
            for (const char* s : {"RightArm", "RightHandFingers", "LeftHandFingers", "UpperBody", "FullBody"})
            {
                if (auto* slot = graph->FindNode<AnimSlot>(s))
                {
                    slot->Stop(blendOutSec);
                }
            }
        }

        void ScrubHandFingersClosure(ModelInstance& inst, const char* slotName, int expectedClipIndex, float normalizedClosure)
        {
            if (expectedClipIndex < 0 || slotName == nullptr) return;
            AnimGraphInstance* graph = inst.GetGraph();
            if (graph == nullptr) return;
            auto* slot = graph->FindNode<AnimSlot>(slotName);
            if (slot == nullptr || slot->Playing.empty()) return;
            MontagePlayback& cur = slot->Playing.back();
            if (cur.Finished() || cur.BlendingOut() || cur.Desc().clipIndex != expectedClipIndex)
            {
                return;
            }
            const float dur = cur.Desc().durationSec;
            if (dur > 1e-5f)
            {
                cur.SetTime(std::clamp(normalizedClosure, 0.0f, 1.0f) * dur);
            }
        }

        void ScrubRightHandFingersClosure(ModelInstance& inst, int expectedClipIndex, float normalizedClosure)
        {
            ScrubHandFingersClosure(inst, "RightHandFingers", expectedClipIndex, normalizedClosure);
        }

        bool IsPossessedPlayer(const ModelInstance& inst, const CharacterSystem* characters)
        {
            if (characters == nullptr) return true;
            return characters->Possessed() != kInvalidEntityId &&
                   inst.GetEntityId() == characters->Possessed();
        }

        void QueryArmedAimState(const ModelInstance& inst,
                                const CharacterSystem* characters,
                                bool& outIsArmed,
                                bool& outIsAiming,
                                float& outSpeed)
        {
            outIsArmed = false;
            outIsAiming = false;
            outSpeed = 0.0f;
            if (characters == nullptr) return;
            const Agent* ag = characters->FindByInstance(&inst);
            if (ag == nullptr || ag->controller == nullptr) return;
            outIsArmed = ag->controller->Armed();
            outIsAiming = (outIsArmed && ag->controller->Anim().upperBodyAlphaTarget > 0.1f);
            outSpeed = ag->controller->Motion().speed;
        }

        void DrawCross3(DebugLineList& out, const glm::vec3& p, float s, const glm::vec3& color)
        {
            out.Line(p - glm::vec3(s, 0, 0), p + glm::vec3(s, 0, 0), color);
            out.Line(p - glm::vec3(0, s, 0), p + glm::vec3(0, s, 0), color);
            out.Line(p - glm::vec3(0, 0, s), p + glm::vec3(0, 0, s), color);
        }

        void DrawRingXZ(DebugLineList& out, const glm::vec3& center, float radius, const glm::vec3& color, int segs)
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
    } // namespace InteractionCommon
} // namespace RAnimation
