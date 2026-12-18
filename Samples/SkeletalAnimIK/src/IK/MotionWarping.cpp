#include <IK/MotionWarping.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <Model/AnimClip.h>
#include <Model/ClipSampling.h>
#include <Model/Model.h>
#include <TrsTexture/TwistBakeHelper.h>

namespace RAnimation
{
    namespace
    {
        float Smooth01(float x)
        {
            const float t = std::clamp(x, 0.0f, 1.0f);
            return t * t * (3.0f - 2.0f * t);
        }

        glm::quat ExtractOrthonormalQuat(const glm::mat4& m)
        {
            glm::vec3 c0(m[0]);
            glm::vec3 c1(m[1]);
            glm::vec3 c2(m[2]);
            const float l0 = glm::length(c0);
            const float l1 = glm::length(c1);
            const float l2 = glm::length(c2);
            if (l0 > 1e-6f) c0 /= l0;
            if (l1 > 1e-6f) c1 /= l1;
            if (l2 > 1e-6f) c2 /= l2;
            return glm::normalize(glm::quat_cast(glm::mat3(c0, c1, c2)));
        }

        glm::mat4 ComputeParentGlobal(const Model& model, int32_t nodeIdx)
        {
            const auto& parents = model.GetNodeParentIndices();
            const auto& bind = model.GetBindPose();
            if (nodeIdx < 0 || static_cast<size_t>(nodeIdx) >= parents.size())
            {
                return glm::mat4(1.0f);
            }
            int32_t cur = parents[static_cast<size_t>(nodeIdx)];
            std::vector<int32_t> chain;
            int guard = 0;
            while (cur >= 0 && static_cast<size_t>(cur) < bind.size() && guard++ < 64)
            {
                chain.push_back(cur);
                cur = parents[static_cast<size_t>(cur)];
            }
            glm::mat4 mat(1.0f);
            for (auto it = chain.rbegin(); it != chain.rend(); ++it)
            {
                const Transform& tr = bind[static_cast<size_t>(*it)];
                mat = mat * (glm::translate(glm::mat4(1.0f), tr.T) *
                             glm::mat4_cast(glm::normalize(tr.R)) *
                             glm::scale(glm::mat4(1.0f), tr.S));
            }
            return mat;
        }

        bool SampleRootAt(const Model& model,
                          const AnimClip& clip,
                          int32_t rootNode,
                          float timeSec,
                          glm::vec3& outLocalT,
                          glm::quat& outLocalR)
        {
            const auto& bind = model.GetBindPose();
            if (rootNode < 0 || static_cast<size_t>(rootNode) >= bind.size())
            {
                return false;
            }
            outLocalT = bind[static_cast<size_t>(rootNode)].T;
            outLocalR = bind[static_cast<size_t>(rootNode)].R;

            const std::string& rootName = model.GetNodeList()[static_cast<size_t>(rootNode)]->GetNodeName();
            const float frame = ClipSecondsToFrames(clip, std::max(0.0f, timeSec));
            for (const std::shared_ptr<AnimChannel>& ch : clip.GetChannels())
            {
                if (ch && ch->GetTargetNodeName() == rootName)
                {
                    outLocalT = ch->GetTranslation(frame);
                    outLocalR = glm::normalize(ch->GetRotation(frame));
                    return true;
                }
            }
            return false;
        }
    } // namespace

    float EvaluateContactWindowWeight(float timeSec,
                                      float windowStartSec,
                                      float windowEndSec,
                                      float fadeInSec,
                                      float fadeOutSec)
    {
        if (windowEndSec < windowStartSec)
        {
            std::swap(windowStartSec, windowEndSec);
        }
        const float inStart = windowStartSec - std::max(0.0f, fadeInSec);
        const float outEnd = windowEndSec + std::max(0.0f, fadeOutSec);
        if (timeSec <= inStart || timeSec >= outEnd)
        {
            return 0.0f;
        }
        if (timeSec < windowStartSec && fadeInSec > 1e-5f)
        {
            return Smooth01((timeSec - inStart) / fadeInSec);
        }
        if (timeSec > windowEndSec && fadeOutSec > 1e-5f)
        {
            return 1.0f - Smooth01((timeSec - windowEndSec) / fadeOutSec);
        }
        return 1.0f;
    }

    float EvaluateClipMarkerWindow(const AnimClip& clip,
                                   float timeSec,
                                   std::string_view startMarker,
                                   std::string_view endMarker,
                                   float fadeInSec,
                                   float fadeOutSec)
    {
        const float dur = ClipDurationSeconds(clip);
        if (dur <= 1e-5f)
        {
            return 0.0f;
        }
        float tStart = clip.FindMarkerTimeSec(startMarker);
        float tEnd = clip.FindMarkerTimeSec(endMarker);
        if (tStart < 0.0f) tStart = dur * 0.25f;
        if (tEnd < 0.0f) tEnd = dur * 0.85f;
        return EvaluateContactWindowWeight(timeSec, tStart, tEnd, fadeInSec, fadeOutSec);
    }

    float ExtractCanonicalYawDeltaRad(const glm::quat& parentRot, const glm::quat& r0, const glm::quat& r1)
    {
        const glm::quat p = glm::normalize(parentRot);
        const glm::quat q0 = glm::normalize(p * glm::normalize(r0));
        const glm::quat q1 = glm::normalize(p * glm::normalize(r1));
        const glm::quat dq = glm::normalize(q1 * glm::inverse(q0));
        return ExtractAxialTwistAngleRad(glm::quat(1.0f, 0.0f, 0.0f, 0.0f), dq, glm::vec3(0.0f, 1.0f, 0.0f));
    }

    RootMotionDelta ExtractRootMotionDelta(const Model& model,
                                           const AnimClip& clip,
                                           int32_t rootNode,
                                           float prevTimeSec,
                                           float currTimeSec,
                                           bool looped)
    {
        RootMotionDelta delta;
        const float dur = ClipDurationSeconds(clip);
        if (dur <= 1e-5f || rootNode < 0 || static_cast<size_t>(rootNode) >= model.GetNodeList().size())
        {
            return delta;
        }

        const glm::mat4 parentMat = ComputeParentGlobal(model, rootNode);
        const glm::mat3 parentLin(parentMat);
        const glm::quat parentRot = ExtractOrthonormalQuat(parentMat);

        auto segmentDelta = [&](float tA, float tB) -> RootMotionDelta
        {
            RootMotionDelta seg;
            glm::vec3 t0, t1;
            glm::quat r0, r1;
            if (!SampleRootAt(model, clip, rootNode, tA, t0, r0) ||
                !SampleRootAt(model, clip, rootNode, tB, t1, r1))
            {
                return seg;
            }
            seg.modelDeltaT = parentLin * (t1 - t0);
            seg.deltaYawRad = ExtractCanonicalYawDeltaRad(parentRot, r0, r1);
            return seg;
        };

        if (looped && currTimeSec < prevTimeSec)
        {
            const RootMotionDelta a = segmentDelta(prevTimeSec, dur);
            const RootMotionDelta b = segmentDelta(0.0f, currTimeSec);
            delta.modelDeltaT = a.modelDeltaT + b.modelDeltaT;
            delta.deltaYawRad = a.deltaYawRad + b.deltaYawRad;
        }
        else
        {
            delta = segmentDelta(prevTimeSec, currTimeSec);
        }
        return delta;
    }

    glm::vec3 RootMotionModelToWorld(const glm::vec3& modelDeltaT, float characterYawRad, float characterScale)
    {
        const float c = std::cos(characterYawRad);
        const float s = std::sin(characterYawRad);
        const glm::vec3 rotated(
                c * modelDeltaT.x + s * modelDeltaT.z,
                modelDeltaT.y,
                -s * modelDeltaT.x + c * modelDeltaT.z);
        return rotated * characterScale;
    }

    float MotionWarpingController::SmoothStep01(float x)
    {
        return Smooth01(x);
    }

    float MotionWarpingController::WrapAngleRad(float rad)
    {
        while (rad > glm::pi<float>()) rad -= glm::two_pi<float>();
        while (rad < -glm::pi<float>()) rad += glm::two_pi<float>();
        return rad;
    }

    bool MotionWarpingController::Begin(const glm::vec3& startWorldPos,
                                        float startWorldYawRad,
                                        float characterScale,
                                        const MotionWarpTarget& target,
                                        const glm::vec3& expectedUnwarpedModelDelta,
                                        float expectedUnwarpedYawRad)
    {
        mState = MotionWarpState{};
        mState.target = target;
        mState.startWorldYawRad = startWorldYawRad;
        if (mState.target.warpEndSec <= mState.target.warpStartSec + 1e-4f)
        {
            mState.target.warpEndSec = mState.target.warpStartSec + 0.1f;
        }

        const glm::vec3 unwarpedEndPos =
                startWorldPos + RootMotionModelToWorld(expectedUnwarpedModelDelta, startWorldYawRad, characterScale);
        const float unwarpedEndYaw = WrapAngleRad(startWorldYawRad + expectedUnwarpedYawRad);

        glm::vec3 residualPos = target.worldPosition - unwarpedEndPos;
        if (!target.warpVertical)
        {
            residualPos.y = 0.0f;
        }
        const float residualYaw = WrapAngleRad(target.worldYawRad - unwarpedEndYaw);

        const float dist = glm::length(residualPos);
        const float maxYawRad = glm::radians(std::max(1.0f, target.maxRotationWarpDeg));
        if (dist > target.maxTranslationWarp * 2.0f || std::fabs(residualYaw) > maxYawRad * 2.0f)
        {
            mState.rejected = true;
            mState.active = false;
            return false;
        }

        if (dist > target.maxTranslationWarp && dist > 1e-5f)
        {
            residualPos = (residualPos / dist) * target.maxTranslationWarp;
            mState.clamped = true;
        }
        if (std::fabs(residualYaw) > maxYawRad)
        {
            mState.totalResidualYawRad = std::clamp(residualYaw, -maxYawRad, maxYawRad);
            mState.clamped = true;
        }
        else
        {
            mState.totalResidualYawRad = residualYaw;
        }

        mState.totalResidualPos = residualPos;
        mState.active = true;
        return true;
    }

    void MotionWarpingController::Step(float prevTimeSec, float currTimeSec, glm::vec3& outDeltaWorldPos, float& outDeltaYawRad)
    {
        outDeltaWorldPos = glm::vec3(0.0f);
        outDeltaYawRad = 0.0f;
        if (!mState.active)
        {
            return;
        }
        const float span = std::max(1e-4f, mState.target.warpEndSec - mState.target.warpStartSec);
        const float u0 = SmoothStep01((prevTimeSec - mState.target.warpStartSec) / span);
        const float u1 = SmoothStep01((currTimeSec - mState.target.warpStartSec) / span);
        const float du = std::max(0.0f, u1 - u0);
        if (currTimeSec >= mState.target.warpEndSec)
        {
            mState.active = false;
        }
        if (du <= 0.0f)
        {
            return;
        }
        outDeltaWorldPos = mState.totalResidualPos * du;
        outDeltaYawRad = mState.totalResidualYawRad * du;
        mState.appliedPos += outDeltaWorldPos;
        mState.appliedYawRad += outDeltaYawRad;
    }
} // namespace RAnimation
