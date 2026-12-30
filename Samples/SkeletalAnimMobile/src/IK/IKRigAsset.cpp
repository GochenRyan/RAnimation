#include <IK/IKRigAsset.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Model/Node.h>
#include <Platform/AssetVFS.h>

namespace RAnimation
{
    namespace
    {
        using Json = nlohmann::json;

        float ReadFloat(const Json& obj, const char* key, float fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->is_number()) return fallback;
            return it->get<float>();
        }

        int ReadInt(const Json& obj, const char* key, int fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->is_number()) return fallback;
            return it->get<int>();
        }

        bool ReadBool(const Json& obj, const char* key, bool fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->is_boolean() ? it->get<bool>() : fallback;
        }

        std::string ReadString(const Json& obj, const char* key, const std::string& fallback = "")
        {
            auto it = obj.find(key);
            return it != obj.end() && it->is_string() ? it->get<std::string>() : fallback;
        }

        glm::vec3 ReadVec3(const Json& obj, const char* key, const glm::vec3& fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->is_array() || it->size() < 3) return fallback;
            auto at = [&](size_t i) -> float
            {
                return (*it)[i].is_number() ? (*it)[i].get<float>() : fallback[static_cast<int>(i)];
            };
            return glm::vec3(at(0), at(1), at(2));
        }

        Json Vec3ToJson(const glm::vec3& v)
        {
            return Json::array({static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)});
        }
    } // namespace

    std::string IKRigAsset::DefaultPathForModel(const std::string& modelUsdPath)
    {
        const std::filesystem::path asset(modelUsdPath);
        std::string stem = asset.filename().generic_string();
        for (const char* suffix : {".asset.usda", ".asset.usd", ".asset.usdc", ".rmodel", ".usda", ".usd", ".usdc"})
        {
            const std::string s = suffix;
            if (stem.size() > s.size() && stem.compare(stem.size() - s.size(), s.size(), s) == 0)
            {
                stem.erase(stem.size() - s.size());
                break;
            }
        }
        return (asset.parent_path() / (stem + ".ik.json")).generic_string();
    }

    bool IKRigAsset::LoadFromFile(const std::string& path, std::string& outError)
    {
        mValid = false;
        mPath = path;
        mSemanticMap.clear();
        mSemanticNodes.clear();
        mTwistDrivers.clear();
        mJointLimits.clear();
        mLimitIndexByNode.clear();
        mChains.clear();

        std::string text;
        if (!AssetVFS::Get().ReadFileText(path, text, outError))
        {
            outError = fmt::format("cannot open '{}' ({})", path, outError);
            return false;
        }

        Json root;
        try
        {
            root = Json::parse(text);
        }
        catch (const std::exception& e)
        {
            outError = fmt::format("JSON parse error in '{}': {}", path, e.what());
            return false;
        }
        if (!root.is_object())
        {
            outError = fmt::format("JSON root in '{}' is not an object", path);
            return false;
        }

        mVersion = ReadInt(root, "version", 1);
        mSkeletonName = ReadString(root, "skeleton", "Unknown");

        if (auto it = root.find("metrics"); it != root.end() && it->is_object())
        {
            const Json& m = *it;
            auto safeNorm = [](const glm::vec3& v, const glm::vec3& fallback) -> glm::vec3
            {
                const float len = glm::length(v);
                return len > 1e-5f ? (v / len) : fallback;
            };
            mMetrics.footHeightOffset = ReadFloat(m, "footHeightOffset", mMetrics.footHeightOffset);
            mMetrics.handNormalOffset = ReadFloat(m, "handNormalOffset", mMetrics.handNormalOffset);
            mMetrics.pelvisRestHeight = ReadFloat(m, "pelvisRestHeight", mMetrics.pelvisRestHeight);
            mMetrics.headAimAxis = safeNorm(ReadVec3(m, "headAimAxis", mMetrics.headAimAxis), mMetrics.headAimAxis);
            mMetrics.headUpAxis = safeNorm(ReadVec3(m, "headUpAxis", mMetrics.headUpAxis), mMetrics.headUpAxis);
            mMetrics.footUpAxis = safeNorm(ReadVec3(m, "footUpAxis", mMetrics.footUpAxis), mMetrics.footUpAxis);
            mMetrics.footForwardAxis = safeNorm(ReadVec3(m, "footForwardAxis", mMetrics.footForwardAxis), mMetrics.footForwardAxis);
        }

        if (auto it = root.find("semanticMap"); it != root.end() && it->is_object())
        {
            for (auto sit = it->begin(); sit != it->end(); ++sit)
            {
                if (sit.value().is_string())
                {
                    mSemanticMap[sit.key()] = sit.value().get<std::string>();
                }
            }
        }

        if (auto it = root.find("twistDrivers"); it != root.end() && it->is_array())
        {
            for (const Json& o : *it)
            {
                if (!o.is_object()) continue;
                IKTwistDriver d;
                d.drivenBone = ReadString(o, "drivenBone");
                d.parentBone = ReadString(o, "parentBone");
                d.sourceBone = ReadString(o, "sourceBone");
                const std::string modeStr = ReadString(o, "mode", "distalChild");
                d.mode = (modeStr == "proximalSelf" || modeStr == "ProximalSelf")
                                 ? TwistDriverMode::ProximalSelf
                                 : TwistDriverMode::DistalChild;
                const glm::vec3 ax = ReadVec3(o, "twistAxis", glm::vec3(0.0f, 1.0f, 0.0f));
                d.twistAxis = glm::length(ax) > 1e-5f ? glm::normalize(ax) : glm::vec3(0.0f, 1.0f, 0.0f);
                d.ratio = ReadFloat(o, "ratio", 0.5f);
                if (!d.drivenBone.empty() && !d.sourceBone.empty())
                {
                    mTwistDrivers.push_back(std::move(d));
                }
            }
        }

        if (auto it = root.find("jointLimits"); it != root.end() && it->is_array())
        {
            for (const Json& o : *it)
            {
                if (!o.is_object()) continue;
                IKJointLimit lim;
                lim.bone = ReadString(o, "bone");
                const std::string typeStr = ReadString(o, "type", "SwingTwist");
                if (typeStr == "Hinge")
                {
                    lim.type = IKLimitType::Hinge;
                }
                else if (typeStr == "SwingTwist")
                {
                    lim.type = IKLimitType::SwingTwist;
                }
                else
                {
                    lim.type = IKLimitType::None;
                }
                const glm::vec3 hAx = ReadVec3(o, "hingeAxis", lim.hingeAxis);
                lim.hingeAxis = glm::length(hAx) > 1e-5f ? glm::normalize(hAx) : glm::vec3(1.0f, 0.0f, 0.0f);
                lim.minAngleDeg = ReadFloat(o, "minAngleDeg", lim.minAngleDeg);
                lim.maxAngleDeg = ReadFloat(o, "maxAngleDeg", lim.maxAngleDeg);

                const glm::vec3 tAx = ReadVec3(o, "twistAxis", lim.twistAxis);
                lim.twistAxis = glm::length(tAx) > 1e-5f ? glm::normalize(tAx) : glm::vec3(0.0f, 1.0f, 0.0f);
                lim.swingPosXDeg = ReadFloat(o, "swingPosXDeg", lim.swingPosXDeg);
                lim.swingNegXDeg = ReadFloat(o, "swingNegXDeg", lim.swingNegXDeg);
                lim.swingPosZDeg = ReadFloat(o, "swingPosZDeg", lim.swingPosZDeg);
                lim.swingNegZDeg = ReadFloat(o, "swingNegZDeg", lim.swingNegZDeg);
                lim.twistMinDeg = ReadFloat(o, "twistMinDeg", lim.twistMinDeg);
                lim.twistMaxDeg = ReadFloat(o, "twistMaxDeg", lim.twistMaxDeg);
                lim.stiffness = ReadFloat(o, "stiffness", lim.stiffness);
                lim.softness = ReadFloat(o, "softness", lim.softness);

                if (!lim.bone.empty())
                {
                    mJointLimits.push_back(std::move(lim));
                }
            }
        }

        if (auto it = root.find("chains"); it != root.end() && it->is_array())
        {
            for (const Json& o : *it)
            {
                if (!o.is_object()) continue;
                IKChainDesc c;
                c.name = ReadString(o, "name");
                c.solver = ParseIKSolverType(ReadString(o, "solver", "TwoBone"));
                c.targetName = ReadString(o, "targetName", c.name);
                if (auto bi = o.find("bones"); bi != o.end() && bi->is_array())
                {
                    for (const Json& bv : *bi)
                    {
                        if (bv.is_string()) c.bones.push_back(bv.get<std::string>());
                    }
                }
                if (auto wi = o.find("boneWeights"); wi != o.end() && wi->is_array())
                {
                    for (const Json& wv : *wi)
                    {
                        if (wv.is_number()) c.boneWeights.push_back(wv.get<float>());
                    }
                }
                c.defaultPoleLocal = ReadVec3(o, "defaultPoleLocal", c.defaultPoleLocal);
                c.weight = ReadFloat(o, "weight", c.weight);
                c.softExtensionStart = ReadFloat(o, "softExtensionStart", c.softExtensionStart);
                c.allowStretch = ReadBool(o, "allowStretch", c.allowStretch);
                c.maxStretchRatio = ReadFloat(o, "maxStretchRatio", c.maxStretchRatio);
                c.aimAxis = ReadVec3(o, "aimAxis", mMetrics.headAimAxis);
                c.upAxis = ReadVec3(o, "upAxis", mMetrics.headUpAxis);
                c.clampAngleDeg = ReadFloat(o, "clampAngleDeg", c.clampAngleDeg);
                c.deadZoneDeg = ReadFloat(o, "deadZoneDeg", c.deadZoneDeg);
                c.fadeOutAngleDeg = ReadFloat(o, "fadeOutAngleDeg", c.fadeOutAngleDeg);
                c.maxIterations = ReadInt(o, "maxIterations", c.maxIterations);
                c.tolerance = ReadFloat(o, "tolerance", c.tolerance);
                c.dampingLambda = ReadFloat(o, "dampingLambda", c.dampingLambda);
                c.splineTangentScale = ReadFloat(o, "splineTangentScale", c.splineTangentScale);
                c.splineTwistDistribution = ReadFloat(o, "splineTwistDistribution", c.splineTwistDistribution);
                c.splinePreserveLength = ReadBool(o, "splinePreserveLength", c.splinePreserveLength);
                c.jacobianNullSpaceWeight = ReadFloat(o, "jacobianNullSpaceWeight", c.jacobianNullSpaceWeight);
                c.jacobianStepScale = ReadFloat(o, "jacobianStepScale", c.jacobianStepScale);
                c.pbikPelvisStiffness = ReadFloat(o, "pbikPelvisStiffness", c.pbikPelvisStiffness);
                c.pbikComPullWeight = ReadFloat(o, "pbikComPullWeight", c.pbikComPullWeight);
                c.pbikLockRoot = ReadBool(o, "pbikLockRoot", c.pbikLockRoot);
                c.enabled = ReadBool(o, "enabled", true);
                if (!c.name.empty())
                {
                    mChains.push_back(std::move(c));
                }
            }
        }

        mValid = true;
        return true;
    }

    bool IKRigAsset::SaveToFile(const std::string& path, std::string& outError) const
    {
        Json root = Json::object();
        root["version"] = mVersion;
        root["skeleton"] = mSkeletonName;
        root["units"] = "m";

        Json metrics = Json::object();
        metrics["footHeightOffset"] = static_cast<double>(mMetrics.footHeightOffset);
        metrics["handNormalOffset"] = static_cast<double>(mMetrics.handNormalOffset);
        metrics["pelvisRestHeight"] = static_cast<double>(mMetrics.pelvisRestHeight);
        metrics["headAimAxis"] = Vec3ToJson(mMetrics.headAimAxis);
        metrics["headUpAxis"] = Vec3ToJson(mMetrics.headUpAxis);
        metrics["footUpAxis"] = Vec3ToJson(mMetrics.footUpAxis);
        metrics["footForwardAxis"] = Vec3ToJson(mMetrics.footForwardAxis);
        root["metrics"] = std::move(metrics);

        Json sem = Json::object();
        for (const auto& [k, v] : mSemanticMap)
        {
            sem[k] = v;
        }
        root["semanticMap"] = std::move(sem);

        Json twists = Json::array();
        for (const IKTwistDriver& d : mTwistDrivers)
        {
            Json o = Json::object();
            o["drivenBone"] = d.drivenBone;
            o["parentBone"] = d.parentBone;
            o["sourceBone"] = d.sourceBone;
            o["mode"] = d.mode == TwistDriverMode::ProximalSelf ? "proximalSelf" : "distalChild";
            o["twistAxis"] = Vec3ToJson(d.twistAxis);
            o["ratio"] = static_cast<double>(d.ratio);
            twists.push_back(std::move(o));
        }
        root["twistDrivers"] = std::move(twists);

        Json limits = Json::array();
        for (const IKJointLimit& l : mJointLimits)
        {
            Json o = Json::object();
            o["bone"] = l.bone;
            o["type"] = l.type == IKLimitType::Hinge ? "Hinge"
                      : (l.type == IKLimitType::SwingTwist ? "SwingTwist" : "None");
            if (l.type == IKLimitType::Hinge)
            {
                o["hingeAxis"] = Vec3ToJson(l.hingeAxis);
                o["minAngleDeg"] = static_cast<double>(l.minAngleDeg);
                o["maxAngleDeg"] = static_cast<double>(l.maxAngleDeg);
            }
            else if (l.type == IKLimitType::SwingTwist)
            {
                o["twistAxis"] = Vec3ToJson(l.twistAxis);
                o["swingPosXDeg"] = static_cast<double>(l.swingPosXDeg);
                o["swingNegXDeg"] = static_cast<double>(l.swingNegXDeg);
                o["swingPosZDeg"] = static_cast<double>(l.swingPosZDeg);
                o["swingNegZDeg"] = static_cast<double>(l.swingNegZDeg);
                o["twistMinDeg"] = static_cast<double>(l.twistMinDeg);
                o["twistMaxDeg"] = static_cast<double>(l.twistMaxDeg);
            }
            o["stiffness"] = static_cast<double>(l.stiffness);
            o["softness"] = static_cast<double>(l.softness);
            limits.push_back(std::move(o));
        }
        root["jointLimits"] = std::move(limits);

        Json chains = Json::array();
        for (const IKChainDesc& c : mChains)
        {
            Json o = Json::object();
            o["name"] = c.name;
            o["solver"] = IKSolverTypeName(c.solver);
            o["targetName"] = c.targetName;
            o["bones"] = c.bones;
            if (!c.boneWeights.empty())
            {
                o["boneWeights"] = c.boneWeights;
            }
            o["defaultPoleLocal"] = Vec3ToJson(c.defaultPoleLocal);
            o["weight"] = static_cast<double>(c.weight);
            o["softExtensionStart"] = static_cast<double>(c.softExtensionStart);
            o["allowStretch"] = c.allowStretch;
            o["maxStretchRatio"] = static_cast<double>(c.maxStretchRatio);
            o["aimAxis"] = Vec3ToJson(c.aimAxis);
            o["upAxis"] = Vec3ToJson(c.upAxis);
            o["clampAngleDeg"] = static_cast<double>(c.clampAngleDeg);
            o["deadZoneDeg"] = static_cast<double>(c.deadZoneDeg);
            o["fadeOutAngleDeg"] = static_cast<double>(c.fadeOutAngleDeg);
            o["maxIterations"] = c.maxIterations;
            o["tolerance"] = static_cast<double>(c.tolerance);
            o["dampingLambda"] = static_cast<double>(c.dampingLambda);
            o["splineTangentScale"] = static_cast<double>(c.splineTangentScale);
            o["splineTwistDistribution"] = static_cast<double>(c.splineTwistDistribution);
            o["splinePreserveLength"] = c.splinePreserveLength;
            o["jacobianNullSpaceWeight"] = static_cast<double>(c.jacobianNullSpaceWeight);
            o["jacobianStepScale"] = static_cast<double>(c.jacobianStepScale);
            o["pbikPelvisStiffness"] = static_cast<double>(c.pbikPelvisStiffness);
            o["pbikComPullWeight"] = static_cast<double>(c.pbikComPullWeight);
            o["pbikLockRoot"] = c.pbikLockRoot;
            o["enabled"] = c.enabled;
            chains.push_back(std::move(o));
        }
        root["chains"] = std::move(chains);

        std::filesystem::path writePath(path);
        if (!writePath.is_absolute())
        {
            const std::string resolved = AssetVFS::Get().ResolveWritablePath(path);
            if (!resolved.empty())
            {
                writePath = std::filesystem::path(resolved);
            }
        }
        std::error_code ec;
        if (writePath.has_parent_path())
        {
            std::filesystem::create_directories(writePath.parent_path(), ec);
            if (ec)
            {
                outError = fmt::format("cannot create directory '{}': {}",
                                       writePath.parent_path().generic_string(),
                                       ec.message());
                return false;
            }
        }
        std::ofstream out(writePath, std::ios::out | std::ios::trunc);
        if (!out.is_open())
        {
            outError = fmt::format("cannot write '{}'", writePath.generic_string());
            return false;
        }
        out << root.dump(2) << "\n";
        return out.good();
    }

    void IKRigAsset::Resolve(const Model& model)
    {
        const size_t nodeCount = model.GetNodeList().size();
        mSemanticNodes.clear();
        for (const auto& [sem, boneName] : mSemanticMap)
        {
            if (!boneName.empty())
            {
                const int32_t idx = model.FindNodeIndex(boneName);
                if (idx >= 0)
                {
                    mSemanticNodes[sem] = idx;
                }
            }
        }

        for (IKTwistDriver& d : mTwistDrivers)
        {
            d.drivenNode = model.FindNodeIndex(d.drivenBone);
            d.parentNode = model.FindNodeIndex(d.parentBone);
            d.sourceNode = model.FindNodeIndex(d.sourceBone);
        }

        mLimitIndexByNode.assign(nodeCount, -1);
        for (size_t i = 0; i < mJointLimits.size(); ++i)
        {
            mJointLimits[i].nodeIndex = model.FindNodeIndex(mJointLimits[i].bone);
            if (mJointLimits[i].nodeIndex >= 0 && static_cast<size_t>(mJointLimits[i].nodeIndex) < nodeCount)
            {
                mLimitIndexByNode[static_cast<size_t>(mJointLimits[i].nodeIndex)] = static_cast<int32_t>(i);
            }
        }

        for (IKChainDesc& c : mChains)
        {
            c.nodeIndices.clear();
            c.nodeIndices.reserve(c.bones.size());
            for (const std::string& b : c.bones)
            {
                c.nodeIndices.push_back(model.FindNodeIndex(b));
            }
        }

        // Precompute YZ-plane mirror lookup table & bind-pose globals once per Resolve() (zero per-frame heap allocs).
        mMirrorCache = MirrorPoseCache{};
        const auto& nodes = model.GetNodeList();
        const auto& parents = model.GetNodeParentIndices();
        const auto& bindPose = model.GetBindPose();
        if (!nodes.empty() && parents.size() == nodes.size() && bindPose.size() == nodes.size())
        {
            const size_t n = nodes.size();
            std::unordered_map<std::string, size_t> nameToIdx;
            nameToIdx.reserve(n);
            for (size_t i = 0; i < n; ++i)
            {
                if (nodes[i])
                {
                    nameToIdx[nodes[i]->GetNodeName()] = i;
                }
            }
            mMirrorCache.mirrorIdx.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                mMirrorCache.mirrorIdx[i] = i;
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
                        mMirrorCache.mirrorIdx[i] = it->second;
                    }
                }
            }
            if (auto itPel = nameToIdx.find("pelvis"); itPel != nameToIdx.end())
            {
                mMirrorCache.pelvisNode = static_cast<int32_t>(itPel->second);
            }
            else
            {
                mMirrorCache.pelvisNode = FindSemanticNode("pelvis");
            }
            Pose bindView{const_cast<Transform*>(bindPose.data()), static_cast<uint32_t>(n)};
            ComputeModelSpaceGlobals(parents, bindPose, bindView, mMirrorCache.bindGlobals);
            mMirrorCache.bindRots.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                const glm::mat4& m = mMirrorCache.bindGlobals[i];
                glm::vec3 x(m[0]), y(m[1]), z(m[2]);
                const float lx = glm::length(x), ly = glm::length(y), lz = glm::length(z);
                glm::mat3 rot(1.0f);
                if (lx > 1e-6f && ly > 1e-6f && lz > 1e-6f)
                {
                    rot[0] = x / lx;
                    rot[1] = y / ly;
                    rot[2] = z / lz;
                }
                mMirrorCache.bindRots[i] = glm::normalize(glm::quat_cast(rot));
            }
            mMirrorCache.valid = true;
        }
        ++mRevision;
    }

    int32_t IKRigAsset::FindSemanticNode(std::string_view semanticName) const
    {
        auto it = mSemanticNodes.find(std::string(semanticName));
        return it != mSemanticNodes.end() ? it->second : -1;
    }

    const IKJointLimit* IKRigAsset::FindLimitForNode(int32_t nodeIndex) const
    {
        if (nodeIndex < 0 || static_cast<size_t>(nodeIndex) >= mLimitIndexByNode.size())
        {
            return nullptr;
        }
        const int32_t idx = mLimitIndexByNode[static_cast<size_t>(nodeIndex)];
        return (idx >= 0 && static_cast<size_t>(idx) < mJointLimits.size()) ? &mJointLimits[static_cast<size_t>(idx)] : nullptr;
    }

    IKChainDesc* IKRigAsset::FindChain(std::string_view name)
    {
        for (IKChainDesc& c : mChains)
        {
            if (c.name == name) return &c;
        }
        return nullptr;
    }

    const IKChainDesc* IKRigAsset::FindChain(std::string_view name) const
    {
        for (const IKChainDesc& c : mChains)
        {
            if (c.name == name) return &c;
        }
        return nullptr;
    }

    void IKRigAsset::RebuildDefaultChainsFromSemantics()
    {
        mChains.clear();
        auto sem = [&](const char* k) -> std::string
        {
            auto it = mSemanticMap.find(k);
            return it != mSemanticMap.end() ? it->second : std::string();
        };

        auto add3 = [&](const char* name, const char* target, const char* b0, const char* b1, const char* b2,
                        const glm::vec3& pole, float weight)
        {
            const std::string s0 = sem(b0), s1 = sem(b1), s2 = sem(b2);
            if (s0.empty() || s1.empty() || s2.empty()) return;
            IKChainDesc c;
            c.name = name;
            c.solver = IKSolverType::TwoBone;
            c.targetName = target;
            c.bones = {s0, s1, s2};
            c.defaultPoleLocal = pole;
            c.weight = weight;
            c.enabled = true;
            mChains.push_back(std::move(c));
        };

        // Canonical -Z forward: knees bend forward (-Z), elbows bend backward (+Z).
        add3("LeftLeg", "FootL", "thigh_l", "calf_l", "foot_l", glm::vec3(0.0f, 0.0f, -1.0f), 1.0f);
        add3("RightLeg", "FootR", "thigh_r", "calf_r", "foot_r", glm::vec3(0.0f, 0.0f, -1.0f), 1.0f);
        add3("LeftArm", "HandL", "upperarm_l", "lowerarm_l", "hand_l", glm::vec3(0.0f, 0.0f, 1.0f), 1.0f);
        add3("RightArm", "HandR", "upperarm_r", "lowerarm_r", "hand_r", glm::vec3(0.0f, 0.0f, 1.0f), 1.0f);

        {
            IKChainDesc look;
            look.name = "LookAt";
            look.solver = IKSolverType::Aim;
            look.targetName = "LookAt";
            for (const char* k : {"spine_02", "spine_03", "neck", "head"})
            {
                const std::string s = sem(k);
                if (!s.empty()) look.bones.push_back(s);
            }
            if (!look.bones.empty())
            {
                look.boneWeights = {0.10f, 0.15f, 0.25f, 0.50f};
                look.boneWeights.resize(look.bones.size(), 1.0f / static_cast<float>(look.bones.size()));
                look.aimAxis = mMetrics.headAimAxis;
                look.upAxis = mMetrics.headUpAxis;
                look.weight = 1.0f;
                look.enabled = true;
                mChains.push_back(std::move(look));
            }
        }

        {
            IKChainDesc spine;
            spine.name = "Spine";
            spine.solver = IKSolverType::FABRIK;
            spine.targetName = "Chest";
            for (const char* k : {"spine_01", "spine_02", "spine_03", "neck"})
            {
                const std::string s = sem(k);
                if (!s.empty()) spine.bones.push_back(s);
            }
            if (spine.bones.size() >= 2)
            {
                spine.weight = 0.0f;
                spine.maxIterations = 12;
                spine.tolerance = 0.003f;
                spine.enabled = true;
                mChains.push_back(std::move(spine));
            }
        }
    }
} // namespace RAnimation
