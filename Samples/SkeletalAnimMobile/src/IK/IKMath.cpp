#include <IK/IKMath.h>

#include <algorithm>
#include <cmath>
#include <unordered_map>

#include <glm/gtc/matrix_transform.hpp>

#include <IK/IKRigAsset.h>
#include <Model/Model.h>
#include <Model/Node.h>
#include <TrsTexture/TwistBakeHelper.h>

namespace RAnimation
{
    namespace
    {
        glm::mat4 ComposeLocalTrs(const Transform& t)
        {
            return glm::translate(glm::mat4(1.0f), t.T) * glm::mat4_cast(glm::normalize(t.R)) * glm::scale(glm::mat4(1.0f), t.S);
        }

        glm::quat ExtractGlobalRot(const glm::mat4& m)
        {
            glm::vec3 x(m[0]);
            glm::vec3 y(m[1]);
            glm::vec3 z(m[2]);
            const float lx = glm::length(x);
            const float ly = glm::length(y);
            const float lz = glm::length(z);
            if (lx > 1e-6f) x /= lx;
            if (ly > 1e-6f) y /= ly;
            if (lz > 1e-6f) z /= lz;
            return glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
        }

        float SoftCompressExtension(float dist, float maxLen, float softStart)
        {
            if (maxLen <= 1e-4f || softStart >= 0.999f || softStart <= 0.5f)
            {
                return std::min(dist, maxLen);
            }
            const float softLen = softStart * maxLen;
            if (dist <= softLen)
            {
                return dist;
            }
            const float span = std::max(1e-4f, maxLen - softLen);
            return softLen + span * std::tanh((dist - softLen) / span);
        }
        float SoftClampAngleRange(float v, float lo, float hi, float softness)
        {
            if (hi <= lo + 1e-5f) return lo;
            const float s = std::clamp(softness, 0.0f, kMaxJointLimitSoftness);
            if (s <= 1e-4f)
            {
                return std::clamp(v, lo, hi);
            }
            const float margin = s * 0.5f * (hi - lo);
            // Only apply soft cushion on the non-zero side of each bound so rest pose (0) is never pushed.
            if (hi > 1e-3f)
            {
                const float softStart = std::max(0.0f, hi - margin);
                const float m = hi - softStart;
                if (v > softStart && m > 1e-4f)
                {
                    return softStart + m * std::tanh((v - softStart) / m);
                }
            }
            if (lo < -1e-3f)
            {
                const float softStart = std::min(0.0f, lo + margin);
                const float m = softStart - lo;
                if (v < softStart && m > 1e-4f)
                {
                    return softStart - m * std::tanh((softStart - v) / m);
                }
            }
            return std::clamp(v, lo, hi);
        }
    } // namespace

    glm::quat ComputeClampedFootTilt(const glm::vec3& curFootUp,
                                     const glm::vec3& curFootFwd,
                                     const glm::vec3& targetNormal,
                                     float maxPitchRad,
                                     float maxRollRad,
                                     bool& outHitLimit)
    {
        glm::quat dqFoot = RotationBetweenVectors(curFootUp, targetNormal);
        if (dqFoot.w < 0.0f) dqFoot = -dqFoot;
        const glm::vec3 v(dqFoot.x, dqFoot.y, dqFoot.z);
        const float sinHalf = glm::length(v);
        if (sinHalf < 1e-5f)
        {
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        const float ang = 2.0f * std::atan2(sinHalf, dqFoot.w);
        const glm::vec3 aa = (v / sinHalf) * ang;

        const glm::vec3 u = glm::normalize(curFootUp);
        glm::vec3 f = curFootFwd - u * glm::dot(curFootFwd, u);
        if (glm::length(f) < 1e-4f)
        {
            const glm::vec3 ref = (std::fabs(u.z) < 0.9f) ? glm::vec3(0, 0, -1) : glm::vec3(1, 0, 0);
            f = ref - u * glm::dot(ref, u);
        }
        f = glm::normalize(f);
        const glm::vec3 r = glm::normalize(glm::cross(f, u)); // lateral axis -> Pitch; forward axis f -> Roll

        const float mp = std::max(1e-3f, maxPitchRad);
        const float mr = std::max(1e-3f, maxRollRad > 0.0f ? maxRollRad : maxPitchRad);
        float pitch = glm::dot(aa, r);
        float roll = glm::dot(aa, f);
        const float ell = (pitch * pitch) / (mp * mp) + (roll * roll) / (mr * mr);
        if (ell > 1.0f)
        {
            const float invS = 1.0f / std::sqrt(ell);
            pitch *= invS;
            roll *= invS;
            outHitLimit = true;
        }
        const glm::vec3 clampedAa = r * pitch + f * roll;
        const float clampedAng = glm::length(clampedAa);
        return clampedAng > 1e-5f ? glm::angleAxis(clampedAng, clampedAa / clampedAng) : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    }

    void ComputeModelSpaceGlobals(const std::vector<int32_t>& parentIndices,
                                  const std::vector<Transform>& bindPose,
                                  const Pose& pose,
                                  std::vector<glm::mat4>& outGlobals)
    {
        const size_t n = parentIndices.size();
        outGlobals.resize(n);
        for (size_t i = 0; i < n; ++i)
        {
            const Transform& t = (pose.bones != nullptr && i < pose.count) ? pose.bones[i] : bindPose[i];
            const glm::mat4 local = ComposeLocalTrs(t);
            const int32_t p = parentIndices[i];
            outGlobals[i] = (p >= 0 && static_cast<size_t>(p) < i) ? (outGlobals[static_cast<size_t>(p)] * local) : local;
        }
    }

    void RecomputeSubtreeGlobals(const std::vector<int32_t>& parentIndices,
                                 const std::vector<Transform>& bindPose,
                                 const Pose& pose,
                                 std::vector<glm::mat4>& inoutGlobals)
    {
        ComputeModelSpaceGlobals(parentIndices, bindPose, pose, inoutGlobals);
    }

    void DecomposeSwingTwist(const glm::quat& qIn,
                             const glm::vec3& unitAxis,
                             glm::quat& outSwing,
                             glm::quat& outTwist,
                             float& outTwistAngleRad)
    {
        glm::quat q = glm::normalize(qIn);
        if (q.w < 0.0f)
        {
            q = -q;
        }
        const glm::vec3 u = glm::normalize(unitAxis);
        const float proj = q.x * u.x + q.y * u.y + q.z * u.z;
        glm::quat qt(q.w, proj * u.x, proj * u.y, proj * u.z);
        const float len = glm::length(qt);
        if (len < 1e-6f)
        {
            qt = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            outTwistAngleRad = 0.0f;
        }
        else
        {
            qt /= len;
            if (qt.w < 0.0f)
            {
                qt = -qt;
            }
            const float sinHalf = qt.x * u.x + qt.y * u.y + qt.z * u.z;
            outTwistAngleRad = 2.0f * std::atan2(sinHalf, qt.w);
        }
        outTwist = qt;
        outSwing = glm::normalize(q * glm::inverse(qt));
        if (outSwing.w < 0.0f)
        {
            outSwing = -outSwing;
        }
    }

    glm::quat ClampJointRotation(const glm::quat& restRot,
                                 const glm::quat& localRot,
                                 const IKJointLimit& limit,
                                 bool* outHitLimit)
    {
        if (outHitLimit != nullptr) *outHitLimit = false;
        if (limit.type == IKLimitType::None)
        {
            return glm::normalize(localRot);
        }

        const glm::quat qRest = glm::normalize(restRot);
        glm::quat qDelta = glm::normalize(glm::inverse(qRest) * glm::normalize(localRot));
        if (qDelta.w < 0.0f)
        {
            qDelta = -qDelta;
        }

        if (limit.type == IKLimitType::Hinge)
        {
            const glm::vec3 ax = glm::length(limit.hingeAxis) > 1e-5f ? glm::normalize(limit.hingeAxis) : glm::vec3(1.0f, 0.0f, 0.0f);
            glm::quat qSwing, qTwist;
            float angleRad = 0.0f;
            DecomposeSwingTwist(qDelta, ax, qSwing, qTwist, angleRad);

            float minRad = glm::radians(limit.minAngleDeg);
            float maxRad = glm::radians(limit.maxAngleDeg);
            if (minRad > maxRad)
            {
                std::swap(minRad, maxRad);
            }
            const float clamped = SoftClampAngleRange(angleRad, minRad, maxRad, limit.softness);
            const float offAxisAngle = 2.0f * std::acos(std::clamp(qSwing.w, -1.0f, 1.0f));
            if (outHitLimit != nullptr && (angleRad < minRad - 1e-4f || angleRad > maxRad + 1e-4f || offAxisAngle > 1e-3f))
            {
                *outHitLimit = true;
            }
            return glm::normalize(qRest * glm::angleAxis(clamped, ax));
        }

        // Asymmetric 4-quadrant elliptical Swing-Twist limit around twistAxis (with C1 softness cushion)
        const glm::vec3 tAxis = glm::length(limit.twistAxis) > 1e-5f ? glm::normalize(limit.twistAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
        glm::quat qSwing, qTwist;
        float twistRad = 0.0f;
        DecomposeSwingTwist(qDelta, tAxis, qSwing, qTwist, twistRad);

        float tMin = glm::radians(limit.twistMinDeg);
        float tMax = glm::radians(limit.twistMaxDeg);
        if (tMin > tMax)
        {
            std::swap(tMin, tMax);
        }
        const float clampedTwist = SoftClampAngleRange(twistRad, tMin, tMax, limit.softness);
        bool hit = (twistRad < tMin - 1e-4f || twistRad > tMax + 1e-4f);

        // Orthonormal right-handed swing basis (xAxis, tAxis=y, zAxis) perpendicular to tAxis.
        // For canonical UAL bones where tAxis == (0,1,0), xAxis=(1,0,0) and zAxis=cross(xAxis,tAxis)=(0,0,+1),
        // matching calibrate_ik_json_from_usd.py (+X / +Z swing calibration).
        const glm::vec3 refX = (std::fabs(tAxis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
        const glm::vec3 xAxis = glm::normalize(refX - tAxis * glm::dot(refX, tAxis));
        const glm::vec3 zAxis = glm::normalize(glm::cross(xAxis, tAxis));

        // Nearest-point projection of (x0, z0) onto axis-aligned ellipse (x/a)^2 + (z/b)^2 = 1 via Newton's method.
        // Reduces identically to radial scaling on circles (a == b), while preserving primary flexion on highly
        // eccentric hinge-like limits (e.g. knee SwingTwist 145 deg vs 12 deg) instead of crushing flexion by 1/r.
        auto projectToEllipse = [](float x0, float z0, float a, float b, float& outX, float& outZ)
        {
            const float ax = std::fabs(x0);
            const float az = std::fabs(z0);
            if ((ax * ax) / (a * a) + (az * az) / (b * b) <= 1.0f)
            {
                outX = x0;
                outZ = z0;
                return;
            }
            const float a2 = a * a;
            const float b2 = b * b;
            float t = std::max({0.0f, a * ax - a2, b * az - b2});
            for (int iter = 0; iter < 8; ++iter)
            {
                const float da = a2 + t;
                const float db = b2 + t;
                const float rx = (a * ax) / da;
                const float rz = (b * az) / db;
                const float g = rx * rx + rz * rz - 1.0f;
                if (std::fabs(g) < 1e-6f)
                {
                    break;
                }
                const float dg = -2.0f * ((rx * rx) / da + (rz * rz) / db);
                if (dg >= -1e-12f)
                {
                    break;
                }
                t = std::max(0.0f, t - g / dg);
            }
            const float nx = (a2 * ax) / (a2 + t);
            const float nz = (b2 * az) / (b2 + t);
            outX = std::copysign(nx, x0);
            outZ = std::copysign(nz, z0);
        };

        const glm::vec3 sv(qSwing.x, qSwing.y, qSwing.z);
        const float sinHalf = glm::length(sv);
        glm::quat clampedSwing = qSwing;
        if (sinHalf > 1e-6f)
        {
            const float swingAngle = 2.0f * std::atan2(sinHalf, qSwing.w);
            const glm::vec3 swingDir = sv / sinHalf;
            float sx = swingAngle * glm::dot(swingDir, xAxis);
            float sz = swingAngle * glm::dot(swingDir, zAxis);

            const float limX = std::max(glm::radians(1.0f), glm::radians(sx >= 0.0f ? limit.swingPosXDeg : limit.swingNegXDeg));
            const float limZ = std::max(glm::radians(1.0f), glm::radians(sz >= 0.0f ? limit.swingPosZDeg : limit.swingNegZDeg));
            const float ell = (sx * sx) / (limX * limX) + (sz * sz) / (limZ * limZ);
            const float r = std::sqrt(std::max(0.0f, ell));
            const float soft = std::clamp(limit.softness, 0.0f, kMaxJointLimitSoftness);
            const float rStart = 1.0f - soft;
            if (r > rStart && (soft > 1e-4f || r > 1.0f))
            {
                if (soft <= 1e-4f)
                {
                    projectToEllipse(sx, sz, limX, limZ, sx, sz);
                }
                else
                {
                    const float ai = rStart * limX;
                    const float bi = rStart * limZ;
                    float xi = sx, zi = sz;
                    projectToEllipse(sx, sz, ai, bi, xi, zi);
                    const float dx = sx - xi;
                    const float dz = sz - zi;
                    const float d = std::hypot(dx, dz);
                    if (d > 1e-7f)
                    {
                        const float nx = dx / d;
                        const float nz = dz / d;
                        // Distance h along outward normal from inner ellipse (xi, zi) to outer hard ellipse (limX, limZ).
                        const float A = (nx * nx) / (limX * limX) + (nz * nz) / (limZ * limZ);
                        const float B = 2.0f * ((xi * nx) / (limX * limX) + (zi * nz) / (limZ * limZ));
                        const float C = (xi * xi) / (limX * limX) + (zi * zi) / (limZ * limZ) - 1.0f;
                        const float disc = std::max(0.0f, B * B - 4.0f * A * C);
                        const float h = (A > 1e-12f) ? std::max(1e-6f, (-B + std::sqrt(disc)) / (2.0f * A)) : 1e-6f;
                        const float dEff = h * std::tanh(d / h);
                        sx = xi + nx * dEff;
                        sz = zi + nz * dEff;
                    }
                }
                const glm::vec3 newVec = xAxis * sx + zAxis * sz;
                const float newAng = glm::length(newVec);
                clampedSwing = newAng > 1e-6f ? glm::angleAxis(newAng, newVec / newAng) : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                if (r > 1.0f - 1e-4f)
                {
                    hit = true;
                }
            }
        }

        if (outHitLimit != nullptr) *outHitLimit = hit;
        const glm::quat qFinalTwist = glm::angleAxis(clampedTwist, tAxis);
        return glm::normalize(qRest * clampedSwing * qFinalTwist);
    }

    glm::quat RotationBetweenVectors(const glm::vec3& fromIn, const glm::vec3& toIn)
    {
        const float lf = glm::length(fromIn);
        const float lt = glm::length(toIn);
        if (lf < 1e-6f || lt < 1e-6f)
        {
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        const glm::vec3 from = fromIn / lf;
        const glm::vec3 to = toIn / lt;
        const float d = glm::dot(from, to);
        if (d >= 1.0f - 1e-6f)
        {
            return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        }
        if (d <= -1.0f + 1e-6f)
        {
            glm::vec3 ortho = std::fabs(from.x) < 0.9f ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
            ortho = glm::normalize(glm::cross(from, ortho));
            return glm::angleAxis(glm::pi<float>(), ortho);
        }
        const glm::vec3 c = glm::cross(from, to);
        return glm::normalize(glm::quat(1.0f + d, c.x, c.y, c.z));
    }

    float DampFloat(float current, float target, float halfLifeSec, float dt, float maxSpeed)
    {
        if (dt <= 0.0f) return current;
        float next = target;
        if (halfLifeSec > 1e-5f)
        {
            const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
            next = current + (target - current) * alpha;
        }
        if (maxSpeed > 0.0f)
        {
            const float maxStep = maxSpeed * dt;
            next = current + std::clamp(next - current, -maxStep, maxStep);
        }
        return next;
    }

    glm::vec3 DampVec3(const glm::vec3& current, const glm::vec3& target, float halfLifeSec, float dt, float maxSpeed)
    {
        if (dt <= 0.0f) return current;
        glm::vec3 next = target;
        if (halfLifeSec > 1e-5f)
        {
            const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
            next = glm::mix(current, target, alpha);
        }
        if (maxSpeed > 0.0f)
        {
            const glm::vec3 delta = next - current;
            const float len = glm::length(delta);
            const float maxStep = maxSpeed * dt;
            if (len > maxStep && len > 1e-6f)
            {
                next = current + delta * (maxStep / len);
            }
        }
        return next;
    }

    glm::quat DampQuat(const glm::quat& current, const glm::quat& target, float halfLifeSec, float dt)
    {
        if (dt <= 0.0f) return glm::normalize(current);
        if (halfLifeSec <= 1e-5f) return glm::normalize(target);
        const float alpha = 1.0f - std::exp2(-dt / halfLifeSec);
        return glm::normalize(glm::slerp(glm::normalize(current), glm::normalize(target), alpha));
    }

    void ApplyProceduralTwist(const Model& model, const IKRigAsset& rig, Pose& pose, float weight)
    {
        if (weight <= 1e-4f || pose.bones == nullptr || pose.count == 0)
        {
            return;
        }
        const std::vector<Transform>& bind = model.GetBindPose();
        const float w = std::clamp(weight, 0.0f, 1.0f);
        for (const IKTwistDriver& d : rig.TwistDrivers())
        {
            if (d.drivenNode < 0 || d.sourceNode < 0 ||
                static_cast<uint32_t>(d.drivenNode) >= pose.count ||
                static_cast<uint32_t>(d.sourceNode) >= pose.count ||
                static_cast<size_t>(d.drivenNode) >= bind.size() ||
                static_cast<size_t>(d.sourceNode) >= bind.size())
            {
                continue;
            }
            const float twistRad = ExtractAxialTwistAngleRad(bind[static_cast<size_t>(d.sourceNode)].R,
                                                             pose.bones[d.sourceNode].R,
                                                             d.twistAxis);
            const glm::quat targetRot =
                    glm::normalize(bind[static_cast<size_t>(d.drivenNode)].R * glm::angleAxis(twistRad * d.ratio, d.twistAxis));
            pose.bones[d.drivenNode].R =
                    (w >= 0.999f) ? targetRot : glm::normalize(glm::slerp(pose.bones[d.drivenNode].R, targetRot, w));
        }
    }

    void ApplyPoseMirrorX(const Model& model, Pose& inoutPose, float alpha)
    {
        const float w = std::clamp(alpha, 0.0f, 1.0f);
        if (w <= 1e-4f || inoutPose.bones == nullptr || inoutPose.count == 0)
        {
            return;
        }
        const auto& nodes = model.GetNodeList();
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const size_t n = std::min({static_cast<size_t>(inoutPose.count), nodes.size(), parents.size(), bindPose.size()});
        if (n == 0)
        {
            return;
        }

        // Use precomputed IKRigAsset mirror cache when available (zero per-frame heap allocations);
        // fall back to on-the-fly build for rigs without an IKRigAsset.
        std::vector<size_t> fallbackMirrorIdx;
        std::vector<glm::mat4> fallbackBindGlobals;
        std::vector<glm::quat> fallbackBindRots;
        const std::vector<size_t>* mirrorIdxPtr = nullptr;
        const std::vector<glm::mat4>* bindGlobalsPtr = nullptr;
        const std::vector<glm::quat>* bindRotPtr = nullptr;
        int32_t pelvisIdx = -1;

        if (model.HasIKRig())
        {
            const IKRigAsset::MirrorPoseCache& mc = model.GetIKRig().MirrorCache();
            if (mc.valid && mc.mirrorIdx.size() == n && mc.bindGlobals.size() == n && mc.bindRots.size() == n)
            {
                mirrorIdxPtr = &mc.mirrorIdx;
                bindGlobalsPtr = &mc.bindGlobals;
                bindRotPtr = &mc.bindRots;
                pelvisIdx = mc.pelvisNode;
            }
        }
        if (mirrorIdxPtr == nullptr)
        {
            std::unordered_map<std::string, size_t> nameToIdx;
            nameToIdx.reserve(n);
            for (size_t i = 0; i < n; ++i)
            {
                if (nodes[i])
                {
                    nameToIdx[nodes[i]->GetNodeName()] = i;
                }
            }
            fallbackMirrorIdx.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                fallbackMirrorIdx[i] = i;
                if (!nodes[i]) continue;
                const std::string& nm = nodes[i]->GetNodeName();
                std::string partner;
                if (nm.size() >= 2 && nm.compare(nm.size() - 2, 2, "_l") == 0)
                    partner = nm.substr(0, nm.size() - 2) + "_r";
                else if (nm.size() >= 2 && nm.compare(nm.size() - 2, 2, "_r") == 0)
                    partner = nm.substr(0, nm.size() - 2) + "_l";
                else if (nm.size() >= 2 && nm.compare(nm.size() - 2, 2, "_L") == 0)
                    partner = nm.substr(0, nm.size() - 2) + "_R";
                else if (nm.size() >= 2 && nm.compare(nm.size() - 2, 2, "_R") == 0)
                    partner = nm.substr(0, nm.size() - 2) + "_L";
                if (!partner.empty())
                {
                    if (auto it = nameToIdx.find(partner); it != nameToIdx.end())
                    {
                        fallbackMirrorIdx[i] = it->second;
                    }
                }
            }
            if (auto itPel = nameToIdx.find("pelvis"); itPel != nameToIdx.end())
            {
                pelvisIdx = static_cast<int32_t>(itPel->second);
            }
            Pose bindView{const_cast<Transform*>(bindPose.data()), static_cast<uint32_t>(bindPose.size())};
            ComputeModelSpaceGlobals(parents, bindPose, bindView, fallbackBindGlobals);
            fallbackBindRots.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                fallbackBindRots[i] = ExtractGlobalRot(fallbackBindGlobals[i]);
            }
            mirrorIdxPtr = &fallbackMirrorIdx;
            bindGlobalsPtr = &fallbackBindGlobals;
            bindRotPtr = &fallbackBindRots;
        }

        const std::vector<size_t>& mirrorIdx = *mirrorIdxPtr;
        const std::vector<glm::mat4>& bindGlobals = *bindGlobalsPtr;
        const std::vector<glm::quat>& bindRot = *bindRotPtr;

        // Compute model-space original global rotations.
        std::vector<glm::mat4> origGlobals;
        ComputeModelSpaceGlobals(parents, bindPose, inoutPose, origGlobals);

        std::vector<glm::quat> origRot(n), mirGlobalRot(n);
        auto mirrorQuatX = [](const glm::quat& q) -> glm::quat
        {
            return glm::normalize(glm::quat(q.w, q.x, -q.y, -q.z));
        };
        for (size_t i = 0; i < n; ++i)
        {
            origRot[i] = ExtractGlobalRot(origGlobals[i]);
        }
        // Delta-from-bind in canonical model space is invariant to DCC bone-roll differences between L and R.
        for (size_t i = 0; i < n; ++i)
        {
            const size_t partner = mirrorIdx[i];
            const glm::quat dG = glm::normalize(origRot[partner] * glm::inverse(bindRot[partner]));
            mirGlobalRot[i] = glm::normalize(mirrorQuatX(dG) * bindRot[i]);
        }

        // Convert mirrored global rotations back to local space and blend with original local rotations.
        std::vector<glm::quat> origLocalR(n);
        for (size_t i = 0; i < n; ++i)
        {
            origLocalR[i] = inoutPose.bones[i].R;
        }
        for (size_t i = 0; i < n; ++i)
        {
            const int32_t p = parents[i];
            const glm::quat qPar = (p >= 0 && static_cast<size_t>(p) < n) ? mirGlobalRot[static_cast<size_t>(p)] : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            const glm::quat localMir = glm::normalize(glm::inverse(qPar) * mirGlobalRot[i]);
            inoutPose.bones[i].R = glm::normalize(glm::slerp(origLocalR[i], localMir, w));
        }

        // Mirror pelvis root translation X offset across YZ plane using the actual post-mirror parent transform.
        if (pelvisIdx >= 0 && static_cast<size_t>(pelvisIdx) < n)
        {
            const size_t pel = static_cast<size_t>(pelvisIdx);
            const glm::vec3 origPos = glm::vec3(origGlobals[pel][3]);
            const glm::vec3 bindPos = glm::vec3(bindGlobals[pel][3]);
            const glm::vec3 deltaModel = origPos - bindPos;
            const glm::vec3 mirDeltaModel(-deltaModel.x, deltaModel.y, deltaModel.z);
            const glm::vec3 diffModel = (mirDeltaModel - deltaModel) * w;
            // Reconstruct the post-mirror parent chain matrix (typically 1..2 ancestors) so localShift matches
            // the blended parent orientation even when root/pelvis parent has non-zero rotation.
            int32_t chain[32];
            int depth = 0;
            for (int32_t cur = parents[pel]; cur >= 0 && static_cast<size_t>(cur) < n && depth < 32; cur = parents[static_cast<size_t>(cur)])
            {
                chain[depth++] = cur;
            }
            glm::mat4 pMat(1.0f);
            for (int k = depth - 1; k >= 0; --k)
            {
                const Transform& tr = inoutPose.bones[static_cast<size_t>(chain[k])];
                pMat = pMat * glm::translate(glm::mat4(1.0f), tr.T) * glm::mat4_cast(tr.R) * glm::scale(glm::mat4(1.0f), tr.S);
            }
            const glm::vec3 localShift = glm::vec3(glm::inverse(pMat) * glm::vec4(diffModel, 0.0f));
            inoutPose.bones[pel].T += localShift;
        }
    }

    IKTarget ResolveIKTargetToWorld(const Model& model,
                                    const IKRigAsset& rig,
                                    const Pose& pose,
                                    const IKTargetContext& ctx,
                                    const IKTarget& target)
    {
        if (target.space == IKTargetSpace::World || pose.bones == nullptr || pose.count == 0)
        {
            return target;
        }

        int32_t refNode = !target.referenceBone.empty() ? rig.FindSemanticNode(target.referenceBone) : -1;
        if (refNode < 0)
        {
            refNode = rig.FindSemanticNode("spine_03");
        }
        if (refNode < 0)
        {
            refNode = rig.FindSemanticNode("pelvis");
        }
        if (refNode < 0 || static_cast<uint32_t>(refNode) >= pose.count)
        {
            IKTarget fallback = target;
            fallback.space = IKTargetSpace::World;
            return fallback;
        }

        std::vector<glm::mat4> globals;
        ComputeModelSpaceGlobals(model.GetNodeParentIndices(), model.GetBindPose(), pose, globals);
        if (static_cast<size_t>(refNode) >= globals.size())
        {
            IKTarget fallback = target;
            fallback.space = IKTargetSpace::World;
            return fallback;
        }

        const float scale = std::max(1e-4f, ctx.instanceScale);
        const glm::mat4 refWorld = ctx.instanceWorld * globals[static_cast<size_t>(refNode)];
        const glm::vec3 refWorldPos = glm::vec3(refWorld[3]);

        glm::quat frameRot(1.0f, 0.0f, 0.0f, 0.0f);
        if (target.space == IKTargetSpace::BoneYawAligned)
        {
            // Upright yaw-aligned character frame (+X right, +Y up, +Z back / -Z canonical forward).
            glm::vec3 worldRight(ctx.instanceWorld[0].x, 0.0f, ctx.instanceWorld[0].z);
            if (glm::length(worldRight) > 1e-5f)
            {
                worldRight = glm::normalize(worldRight);
            }
            else
            {
                worldRight = glm::vec3(1.0f, 0.0f, 0.0f);
            }
            const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);
            const glm::vec3 worldBack = glm::normalize(glm::cross(worldRight, worldUp));
            frameRot = glm::normalize(glm::quat_cast(glm::mat3(worldRight, worldUp, worldBack)));
        }
        else // IKTargetSpace::BoneLocal
        {
            glm::mat3 basis(refWorld);
            for (int c = 0; c < 3; ++c)
            {
                const float len = glm::length(basis[c]);
                if (len > 1e-6f)
                {
                    basis[c] /= len;
                }
            }
            frameRot = glm::normalize(glm::quat_cast(basis));
        }

        IKTarget out = target;
        out.space = IKTargetSpace::World;
        out.position = refWorldPos + frameRot * (target.position * scale);
        if (target.hasRotation)
        {
            out.rotation = glm::normalize(frameRot * target.rotation);
        }
        if (target.hasPole)
        {
            out.polePosition = refWorldPos + frameRot * (target.polePosition * scale);
        }
        return out;
    }

    void ApplyOpenPalmFingers(const Model& model,
                              const IKRigAsset& rig,
                              bool isRightHand,
                              float alpha,
                              Pose& inoutPose)
    {
        const float w = std::clamp(alpha, 0.0f, 1.0f);
        if (w <= 1e-4f || inoutPose.bones == nullptr || inoutPose.count == 0)
        {
            return;
        }
        const int32_t handNode = rig.FindSemanticNode(isRightHand ? "hand_r" : "hand_l");
        if (handNode < 0 || static_cast<uint32_t>(handNode) >= inoutPose.count)
        {
            return;
        }
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        const size_t n = std::min({static_cast<size_t>(inoutPose.count), parents.size(), bindPose.size()});
        const int32_t thumb01Node = model.FindNodeIndex(isRightHand ? "thumb_01_r" : "thumb_01_l");
        const glm::quat thumbFlatten = glm::angleAxis(glm::radians(isRightHand ? 30.0f : -30.0f), glm::vec3(0.0f, 0.0f, 1.0f));

        for (size_t i = 0; i < n; ++i)
        {
            int32_t cur = parents[i];
            bool underHand = false;
            int guard = 0;
            while (cur >= 0 && static_cast<size_t>(cur) < n && guard++ < 16)
            {
                if (cur == handNode)
                {
                    underHand = true;
                    break;
                }
                cur = parents[static_cast<size_t>(cur)];
            }
            if (!underHand)
            {
                continue;
            }
            glm::quat qTarget = bindPose[i].R;
            if (static_cast<int32_t>(i) == thumb01Node)
            {
                qTarget = glm::normalize(qTarget * thumbFlatten);
            }
            inoutPose.bones[i].R = glm::normalize(glm::slerp(inoutPose.bones[i].R, qTarget, w));
        }
    }

    void EvaluateGpuIKWorkCpuMirror(const std::vector<int32_t>& parentIndices,
                                    const std::vector<Transform>& bindPose,
                                    const GpuIKInstanceWork& work,
                                    Transform* inoutLocalPose)
    {
        if (inoutLocalPose == nullptr || work.nodeCount == 0)
        {
            return;
        }
        const size_t n = std::min<size_t>(work.nodeCount, parentIndices.size());
        Pose pose{inoutLocalPose, static_cast<uint32_t>(n)};
        std::vector<glm::mat4> globals;

        // 1. Optional pelvis offset in model space (projected into pelvis parent local space)
        float appliedPelvisDy = 0.0f;
        if (work.pelvisOffsetModelAndFlags.w > 0.5f && work.pelvisNode < n)
        {
            ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
            const int32_t pIdx = parentIndices[work.pelvisNode];
            const glm::mat4 parentMat = (pIdx >= 0 && static_cast<size_t>(pIdx) < n) ? globals[static_cast<size_t>(pIdx)] : glm::mat4(1.0f);
            const glm::vec3 localDelta = glm::vec3(glm::inverse(parentMat) * glm::vec4(glm::vec3(work.pelvisOffsetModelAndFlags), 0.0f));
            inoutLocalPose[work.pelvisNode].T += localDelta;
            appliedPelvisDy = work.pelvisOffsetModelAndFlags.y;
        }

        // 2. Two-Bone IK commands (e.g. LeftLeg, RightLeg)
        for (uint32_t k = 0; k < kGpuIkMaxTwoBone; ++k)
        {
            const GpuIKTwoBoneCmd& cmd = work.twoBone[k];
            const float w = std::clamp(cmd.targetModelAndWeight.w, 0.0f, 1.0f);
            if ((cmd.flags & 1u) == 0u || w <= 1e-4f || cmd.rootNode >= n || cmd.midNode >= n || cmd.endNode >= n)
            {
                continue;
            }
            ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);

            const glm::vec3 pA = glm::vec3(globals[cmd.rootNode][3]);
            const glm::vec3 pB = glm::vec3(globals[cmd.midNode][3]);
            const glm::vec3 pC = glm::vec3(globals[cmd.endNode][3]);
            const float L1 = glm::length(pB - pA);
            const float L2 = glm::length(pC - pB);
            if (L1 < 1e-4f || L2 < 1e-4f) continue;

            glm::vec3 target = glm::vec3(cmd.targetModelAndWeight);
            if ((cmd.flags & 4u) != 0u)
            {
                // Additive terrain delta mode: pC was already shifted by appliedPelvisDy, so recover un-shifted anim foot + terrainDelta.
                target = pC + glm::vec3(0.0f, cmd.targetModelAndWeight.y - appliedPelvisDy, 0.0f);
            }
            const glm::vec3 toTarget = target - pA;
            const float rawDist = glm::length(toTarget);
            if (rawDist < 1e-5f) continue;

            float effW = w;
            if ((cmd.flags & 4u) != 0u)
            {
                const float posDelta = glm::length(target - pC);
                const float tPosRaw = std::clamp((posDelta - 0.001f) / 0.007f, 0.0f, 1.0f);
                const float tPos = tPosRaw * tPosRaw * (3.0f - 2.0f * tPosRaw);
                const float gNy = ((cmd.flags & 2u) != 0u) ? std::clamp(cmd.groundNormalModelAndMaxPitch.y, -1.0f, 1.0f) : 1.0f;
                const float tNormRaw = std::clamp((0.9995f - gNy) / 0.0035f, 0.0f, 1.0f);
                const float tNorm = tNormRaw * tNormRaw * (3.0f - 2.0f * tNormRaw);
                effW = w * std::max(tPos, tNorm);
                if (effW <= 1e-4f) continue;
            }

            const float maxLen = (L1 + L2) * 0.999f;
            const float minLen = std::min(std::fabs(L1 - L2) + 1e-3f, maxLen * 0.999f);
            const float curDist = glm::length(pC - pA);
            const float effSoftStart = std::max(cmd.poleModelAndSoftExt.w, std::min(0.999f, curDist / std::max(maxLen, 1e-4f)));
            const float effDist = std::clamp(SoftCompressExtension(rawDist, maxLen, effSoftStart), minLen, maxLen);
            const glm::vec3 dir = toTarget / rawDist;

            const float cosAlpha = std::clamp((L1 * L1 + effDist * effDist - L2 * L2) / (2.0f * L1 * effDist), -1.0f, 1.0f);
            const float sinAlpha = std::sqrt(std::max(0.0f, 1.0f - cosAlpha * cosAlpha));

            // Bend direction perpendicular to dir: when no explicit pole position is given (flags bit3 == 0),
            // preserve the animation's natural bend plane if the limb is already bent on the valid side of defaultPole.
            const bool hasExplicitPole = ((cmd.flags & 8u) != 0u);
            const glm::vec3 poleDir = hasExplicitPole
                                              ? (glm::vec3(cmd.poleModelAndSoftExt) - pA)
                                              : glm::vec3(cmd.poleModelAndSoftExt);
            glm::vec3 bendDir = poleDir - dir * glm::dot(poleDir, dir);
            const glm::vec3 curBend = (pB - pA) - dir * glm::dot(pB - pA, dir);
            const float curBendLen = glm::length(curBend);
            if (!hasExplicitPole && curBendLen > 0.05f * L1 && glm::length(bendDir) > 1e-4f)
            {
                const glm::vec3 curN = curBend / curBendLen;
                const glm::vec3 defN = glm::normalize(bendDir);
                const float alignDot = glm::dot(curN, defN);
                if (alignDot > 0.15f)
                {
                    const float tLen = std::clamp((curBendLen / L1 - 0.05f) / 0.10f, 0.0f, 1.0f);
                    const float tAlign = std::clamp((alignDot - 0.15f) / 0.35f, 0.0f, 1.0f);
                    const float blend = (tLen * tLen * (3.0f - 2.0f * tLen)) * (tAlign * tAlign * (3.0f - 2.0f * tAlign));
                    const glm::vec3 mixed = glm::mix(defN, curN, blend);
                    if (glm::length(mixed) > 1e-4f) bendDir = mixed;
                }
            }
            if (glm::length(bendDir) < 1e-4f)
            {
                if (curBendLen > 1e-4f)
                {
                    bendDir = curBend;
                }
                else
                {
                    const glm::vec3 orthoRef = (std::fabs(dir.z) < 0.9f) ? glm::vec3(0.0f, 0.0f, -1.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
                    bendDir = orthoRef - dir * glm::dot(orthoRef, dir);
                }
            }
            bendDir = glm::normalize(bendDir);

            const glm::vec3 pBNew = pA + dir * (L1 * cosAlpha) + bendDir * (L1 * sinAlpha);
            const glm::vec3 pCNew = pA + dir * effDist;

            const glm::quat qA = ExtractGlobalRot(globals[cmd.rootNode]);
            const glm::quat qB = ExtractGlobalRot(globals[cmd.midNode]);
            const glm::quat qC = ExtractGlobalRot(globals[cmd.endNode]);
            const int32_t parentA = parentIndices[cmd.rootNode];
            const glm::quat qParentA = (parentA >= 0 && static_cast<size_t>(parentA) < n)
                                               ? ExtractGlobalRot(globals[static_cast<size_t>(parentA)])
                                               : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

            const glm::vec3 vABOld = (pB - pA) / L1;
            const glm::vec3 vABNew = glm::normalize(pBNew - pA);
            const glm::quat dqA = RotationBetweenVectors(vABOld, vABNew);
            const glm::quat qANew = glm::normalize(dqA * qA);
            const glm::quat localANew = glm::normalize(glm::inverse(qParentA) * qANew);

            const glm::vec3 vBCAfterA = dqA * ((pC - pB) / L2);
            const glm::vec3 vBCNew = glm::normalize(pCNew - pBNew);
            const glm::quat dqB = RotationBetweenVectors(vBCAfterA, vBCNew);
            const glm::quat qBNew = glm::normalize(dqB * dqA * qB);
            const glm::quat localBNew = glm::normalize(glm::inverse(qANew) * qBNew);

            inoutLocalPose[cmd.rootNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.rootNode].R, localANew, effW));
            inoutLocalPose[cmd.midNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.midNode].R, localBNew, effW));

            if ((cmd.flags & 2u) != 0u)
            {
                const float liftThresh = std::max(0.01f, cmd.liftThresholdAndPad.x);
                float normalFade = 1.0f;
                if ((cmd.flags & 4u) != 0u)
                {
                    const float footLift = std::max(0.0f, (pC.y - appliedPelvisDy) - cmd.footUpLocalAndFootHeight.w);
                    const float liftLo = 0.25f * liftThresh;
                    const float tLift = std::clamp((footLift - liftLo) / std::max(1e-4f, liftThresh - liftLo), 0.0f, 1.0f);
                    normalFade = 1.0f - tLift * tLift * (3.0f - 2.0f * tLift);
                }
                const float normW = effW * normalFade;
                const glm::vec3 footUpLocalRaw = glm::vec3(cmd.footUpLocalAndFootHeight);
                const glm::vec3 footFwdLocalRaw = glm::vec3(cmd.footFwdLocalAndMaxRoll);
                const glm::vec3 targetNormalRaw = glm::vec3(cmd.groundNormalModelAndMaxPitch);
                if (normW > 1e-4f && glm::length(footUpLocalRaw) > 1e-5f && glm::length(targetNormalRaw) > 1e-5f)
                {
                    const glm::quat qCAfterAB = glm::normalize(dqB * dqA * qC);
                    const glm::vec3 curFootUp = glm::normalize(qCAfterAB * glm::normalize(footUpLocalRaw));
                    const glm::vec3 curFootFwd =
                            glm::length(footFwdLocalRaw) > 1e-5f
                                    ? glm::normalize(qCAfterAB * glm::normalize(footFwdLocalRaw))
                                    : glm::vec3(0.0f, 0.0f, -1.0f);
                    const glm::vec3 targetNormal = glm::normalize(targetNormalRaw);
                    bool unusedHit = false;
                    const glm::quat dqFoot = ComputeClampedFootTilt(
                            curFootUp, curFootFwd, targetNormal, cmd.groundNormalModelAndMaxPitch.w, cmd.footFwdLocalAndMaxRoll.w, unusedHit);
                    const glm::quat qCNew = glm::normalize(dqFoot * qCAfterAB);
                    const glm::quat localCNew = glm::normalize(glm::inverse(qBNew) * qCNew);
                    inoutLocalPose[cmd.endNode].R = glm::normalize(glm::slerp(inoutLocalPose[cmd.endNode].R, localCNew, normW));
                }
            }
        }

        // 3. Aim / Look-At command (1..4 chain nodes, unified Head forward direction + upAxis roll stabilization)
        if (work.aim.nodeCount > 0u && work.aim.targetModelAndWeight.w > 1e-4f)
        {
            const uint32_t cnt = std::min(work.aim.nodeCount, kGpuIkMaxAimNodes);
            const glm::vec3 targetPos = glm::vec3(work.aim.targetModelAndWeight);
            const float overallW = std::clamp(work.aim.targetModelAndWeight.w, 0.0f, 1.0f);
            const glm::vec3 aimAxisRaw = glm::vec3(work.aim.aimAxisAndClampRad);
            const glm::vec3 aimLocal = glm::length(aimAxisRaw) > 1e-5f ? glm::normalize(aimAxisRaw) : glm::vec3(0.0f, 0.0325f, 0.9995f);
            const glm::vec3 upAxisRaw = glm::vec3(work.aim.upAxisAndDeadZoneRad);
            const glm::vec3 upLocal = glm::length(upAxisRaw) > 1e-5f ? glm::normalize(upAxisRaw) : glm::vec3(0.0f, 0.9995f, -0.0325f);
            const float clampRad = work.aim.aimAxisAndClampRad.w;
            const float deadZoneRad = work.aim.upAxisAndDeadZoneRad.w;
            const float fadeOutRad = std::max(clampRad + 0.087266f, work.aim.fadeOutRad);

            float fadeWeight = overallW;
            float rollWeight = 0.0f;
            glm::vec3 curHeadAim0(0.0f, 0.0f, -1.0f);
            float goalFrac = 0.0f;
            const uint32_t lastNode = work.aim.nodes[static_cast<int>(cnt - 1u)];
            if (lastNode < n)
            {
                ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
                const glm::vec3 headPos = glm::vec3(globals[lastNode][3]);
                const glm::vec3 toHead = targetPos - headPos;
                if (glm::length(toHead) < 1e-4f)
                {
                    fadeWeight = 0.0f;
                }
                else
                {
                    const glm::quat qHead = ExtractGlobalRot(globals[lastNode]);
                    curHeadAim0 = glm::normalize(qHead * aimLocal);
                    const float headAng = std::acos(std::clamp(glm::dot(curHeadAim0, glm::normalize(toHead)), -1.0f, 1.0f));
                    if (headAng <= deadZoneRad || headAng >= fadeOutRad)
                    {
                        fadeWeight = 0.0f;
                    }
                    else
                    {
                        if (headAng > clampRad)
                        {
                            fadeWeight *= 1.0f - (headAng - clampRad) / std::max(1e-4f, fadeOutRad - clampRad);
                        }
                        const float maxTurn = std::max(0.0f, clampRad - deadZoneRad);
                        goalFrac = std::clamp((std::min(headAng - deadZoneRad, maxTurn) / headAng) * fadeWeight, 0.0f, 1.0f);
                        const float dzRamp = (deadZoneRad > 1e-4f)
                                                     ? std::clamp((headAng - deadZoneRad) / deadZoneRad, 0.0f, 1.0f)
                                                     : 1.0f;
                        rollWeight = fadeWeight * dzRamp;
                    }
                }
            }

            if (goalFrac > 1e-5f && fadeWeight > 1e-4f && lastNode < n)
            {
                float remWeight[4] = {0.0f, 0.0f, 0.0f, 0.0f};
                float acc = 0.0f;
                for (int i = static_cast<int>(cnt) - 1; i >= 0; --i)
                {
                    const uint32_t node = work.aim.nodes[i];
                    const float rw = (node < n) ? std::max(0.0f, work.aim.weights[i]) : 0.0f;
                    acc += rw;
                    remWeight[i] = acc;
                }

                for (uint32_t i = 0; i < cnt; ++i)
                {
                    const uint32_t node = work.aim.nodes[static_cast<int>(i)];
                    const float rw = std::max(0.0f, work.aim.weights[static_cast<int>(i)]);
                    if (node >= n || rw <= 1e-4f || remWeight[i] <= 1e-4f) continue;
                    const float share = std::clamp(rw / remWeight[i], 0.0f, 1.0f);

                    ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
                    const glm::vec3 headPos = glm::vec3(globals[lastNode][3]);
                    const glm::vec3 toTarget = targetPos - headPos;
                    if (glm::length(toTarget) < 1e-4f) continue;
                    const glm::vec3 desiredDir = glm::normalize(toTarget);

                    glm::vec3 goalDir = desiredDir;
                    if (goalFrac < 0.9999f)
                    {
                        const float fullAng = std::acos(std::clamp(glm::dot(curHeadAim0, desiredDir), -1.0f, 1.0f));
                        glm::vec3 gAxis = glm::cross(curHeadAim0, desiredDir);
                        if (glm::length(gAxis) > 1e-5f)
                        {
                            goalDir = glm::normalize(glm::angleAxis(fullAng * goalFrac, glm::normalize(gAxis)) * curHeadAim0);
                        }
                    }

                    const glm::quat qHead = ExtractGlobalRot(globals[lastNode]);
                    const glm::vec3 curHeadAim = glm::normalize(qHead * aimLocal);
                    const float remAng = std::acos(std::clamp(glm::dot(curHeadAim, goalDir), -1.0f, 1.0f));
                    const float effAng = remAng * share;
                    if (effAng <= 1e-5f) continue;
                    glm::vec3 rotAxis = glm::cross(curHeadAim, goalDir);
                    if (glm::length(rotAxis) < 1e-5f) continue;
                    rotAxis = glm::normalize(rotAxis);

                    const glm::quat qGlob = ExtractGlobalRot(globals[node]);
                    const glm::quat dq = glm::angleAxis(effAng, rotAxis);
                    const glm::quat qNew = glm::normalize(dq * qGlob);
                    const int32_t p = parentIndices[node];
                    const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < n)
                                                      ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                      : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                    inoutLocalPose[node].R = glm::normalize(glm::inverse(qParent) * qNew);
                }

                // Stabilize Head roll around curHeadAim so head up stays aligned with model +Y
                ComputeModelSpaceGlobals(parentIndices, bindPose, pose, globals);
                const glm::quat qHead = ExtractGlobalRot(globals[lastNode]);
                const glm::vec3 headFwd = glm::normalize(qHead * aimLocal);
                const glm::vec3 curUp = glm::normalize(qHead * upLocal);
                const glm::vec3 desUpRaw = glm::vec3(0.0f, 1.0f, 0.0f) - headFwd * headFwd.y;
                const glm::vec3 curUpProjRaw = curUp - headFwd * glm::dot(curUp, headFwd);
                if (glm::length(desUpRaw) > 0.15f && glm::length(curUpProjRaw) > 1e-4f)
                {
                    const glm::vec3 desUp = glm::normalize(desUpRaw);
                    const glm::vec3 curUpProj = glm::normalize(curUpProjRaw);
                    const float rollRad = std::atan2(glm::dot(glm::cross(curUpProj, desUp), headFwd), glm::dot(curUpProj, desUp));
                    if (std::fabs(rollRad) > 1e-4f && rollWeight > 1e-4f)
                    {
                        const glm::quat qNew = glm::normalize(glm::angleAxis(rollRad * rollWeight, headFwd) * qHead);
                        const int32_t p = parentIndices[lastNode];
                        const glm::quat qParent = (p >= 0 && static_cast<size_t>(p) < n)
                                                          ? ExtractGlobalRot(globals[static_cast<size_t>(p)])
                                                          : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                        inoutLocalPose[lastNode].R = glm::normalize(glm::inverse(qParent) * qNew);
                    }
                }
            }
        }

        // 4. Procedural Twist commands
        for (uint32_t t = 0; t < kGpuIkMaxTwist; ++t)
        {
            const GpuIKTwistCmd& tc = work.twist[t];
            if (tc.active == 0u || tc.drivenNode >= n || tc.sourceNode >= n) continue;
            const float twAlpha = std::clamp(tc.twistAxisAndAlpha.w, 0.0f, 1.0f);
            if (twAlpha <= 1e-4f) continue;
            const glm::quat restSrc(tc.restSourceRot.w, tc.restSourceRot.x, tc.restSourceRot.y, tc.restSourceRot.z);
            const glm::quat restDrv(tc.restDrivenRot.w, tc.restDrivenRot.x, tc.restDrivenRot.y, tc.restDrivenRot.z);
            const glm::vec3 axRaw = glm::vec3(tc.twistAxisAndAlpha);
            const glm::vec3 axis = glm::length(axRaw) > 1e-5f ? glm::normalize(axRaw) : glm::vec3(0.0f, 1.0f, 0.0f);
            const float twistRad = ExtractAxialTwistAngleRad(restSrc, inoutLocalPose[tc.sourceNode].R, axis);
            const glm::quat targetRot = glm::normalize(restDrv * glm::angleAxis(twistRad * tc.ratio, axis));
            inoutLocalPose[tc.drivenNode].R =
                    (twAlpha >= 0.999f) ? targetRot : glm::normalize(glm::slerp(inoutLocalPose[tc.drivenNode].R, targetRot, twAlpha));
        }
    }
} // namespace RAnimation
