#include <IK/HandReach.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/quaternion.hpp>

#include <IK/IKMath.h>
#include <IK/IKRigAsset.h>
#include <Model/Model.h>

namespace RAnimation
{
    namespace
    {
        glm::quat ExtractGlobalRot(const glm::mat4& m)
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
    } // namespace

    void ApplyClavicleFollow(const Model& model,
                             const IKRigAsset& rig,
                             bool isRightArm,
                             const IKTarget& target,
                             const glm::mat4& instanceWorldInv,
                             float followWeight,
                             float maxAngleDeg,
                             Pose& inoutPose)
    {
        const float w = std::clamp(followWeight * target.weight, 0.0f, 0.5f);
        if (!target.active || w <= 1e-4f || inoutPose.bones == nullptr)
        {
            return;
        }

        const int32_t clavNode = rig.FindSemanticNode(isRightArm ? "clavicle_r" : "clavicle_l");
        const int32_t upperNode = rig.FindSemanticNode(isRightArm ? "upperarm_r" : "upperarm_l");
        const int32_t handNode = rig.FindSemanticNode(isRightArm ? "hand_r" : "hand_l");
        const uint32_t n = inoutPose.count;
        if (clavNode < 0 || upperNode < 0 || handNode < 0 ||
            static_cast<uint32_t>(clavNode) >= n ||
            static_cast<uint32_t>(upperNode) >= n ||
            static_cast<uint32_t>(handNode) >= n)
        {
            return;
        }

        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, globals);

        const glm::vec3 pClav = glm::vec3(globals[static_cast<size_t>(clavNode)][3]);
        const glm::vec3 pHand = glm::vec3(globals[static_cast<size_t>(handNode)][3]);
        const glm::vec3 targetModel = glm::vec3(instanceWorldInv * glm::vec4(target.position, 1.0f));

        const glm::vec3 curDirRaw = pHand - pClav;
        const glm::vec3 desDirRaw = targetModel - pClav;
        if (glm::length(curDirRaw) < 1e-4f || glm::length(desDirRaw) < 1e-4f)
        {
            return;
        }
        const glm::vec3 curDir = glm::normalize(curDirRaw);
        const glm::vec3 desDir = glm::normalize(desDirRaw);

        const float ang = std::acos(std::clamp(glm::dot(curDir, desDir), -1.0f, 1.0f));
        const float maxRad = glm::radians(std::max(1.0f, maxAngleDeg));
        const float effAng = std::min(ang * w, maxRad);
        if (effAng <= 1e-4f)
        {
            return;
        }

        const glm::vec3 rotAxisRaw = glm::cross(curDir, desDir);
        if (glm::length(rotAxisRaw) < 1e-5f)
        {
            return;
        }
        const glm::quat dq = glm::angleAxis(effAng, glm::normalize(rotAxisRaw));
        const glm::quat qClav = ExtractGlobalRot(globals[static_cast<size_t>(clavNode)]);
        const glm::quat qNew = glm::normalize(dq * qClav);

        const int32_t parentIdx = parents[static_cast<size_t>(clavNode)];
        const glm::quat qParent = (parentIdx >= 0 && static_cast<size_t>(parentIdx) < globals.size())
                                          ? ExtractGlobalRot(globals[static_cast<size_t>(parentIdx)])
                                          : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::quat localNew = glm::normalize(glm::inverse(qParent) * qNew);
        if (const IKJointLimit* lim = rig.FindLimitForNode(clavNode))
        {
            localNew = ClampJointRotation(bindPose[static_cast<size_t>(clavNode)].R, localNew, *lim);
        }
        inoutPose.bones[clavNode].R = localNew;
    }

    IKTarget BuildSurfaceHandTarget(const glm::vec3& hitPointWorld,
                                    const glm::vec3& surfaceNormalWorld,
                                    const glm::vec3& referenceUpWorld,
                                    float handNormalOffset,
                                    float weight,
                                    const glm::vec3& poleWorld,
                                    bool hasPole,
                                    bool alignPalmRotation,
                                    bool isRightHand,
                                    float palmCenterAlongFingers)
    {
        IKTarget tgt;
        tgt.active = weight > 1e-4f;
        const glm::vec3 n = glm::length(surfaceNormalWorld) > 1e-5f ? glm::normalize(surfaceNormalWorld) : glm::vec3(0.0f, 1.0f, 0.0f);
        tgt.weight = std::clamp(weight, 0.0f, 1.0f);
        tgt.hasPole = hasPole;
        tgt.polePosition = poleWorld;

        // Project referenceUpWorld onto the surface tangent plane to get the finger direction (+Y).
        glm::vec3 upRef = glm::length(referenceUpWorld) > 1e-5f ? glm::normalize(referenceUpWorld) : glm::vec3(0.0f, 1.0f, 0.0f);
        if (std::fabs(glm::dot(upRef, n)) > 0.95f)
        {
            upRef = (std::fabs(n.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
        }
        const glm::vec3 fingersDir = glm::normalize(upRef - n * glm::dot(upRef, n));

        // UAL_Mannequin hand bone local axes:
        //   hand_r: +X = back of hand (+n), +Y = fingers (fingersDir), +Z = thumb = cross(+X, +Y)
        //   hand_l: +X = palm (-n),         +Y = fingers (fingersDir), +Z = thumb = cross(+X, +Y)
        const glm::vec3 handX = isRightHand ? n : -n;
        const glm::vec3 handY = fingersDir;
        const glm::vec3 handZ = glm::normalize(glm::cross(handX, handY));
        tgt.rotation = glm::normalize(glm::quat_cast(glm::mat3(handX, handY, handZ)));
        tgt.hasRotation = alignPalmRotation;

        // Offset outward by palm thickness and shift wrist back along -fingersDir so palm center lands on hitPointWorld.
        tgt.position = hitPointWorld + n * handNormalOffset - fingersDir * palmCenterAlongFingers;
        return tgt;
    }

    IKTarget BuildPropGraspTarget(const glm::vec3& gripPointWorld,
                                  const glm::quat& gripRotWorld,
                                  bool alignRotation,
                                  float weight,
                                  const glm::vec3& poleWorld,
                                  bool hasPole)
    {
        IKTarget tgt;
        tgt.active = weight > 1e-4f;
        tgt.position = gripPointWorld;
        tgt.rotation = glm::normalize(gripRotWorld);
        tgt.hasRotation = alignRotation;
        tgt.weight = std::clamp(weight, 0.0f, 1.0f);
        tgt.hasPole = hasPole;
        tgt.polePosition = poleWorld;
        return tgt;
    }
} // namespace RAnimation
