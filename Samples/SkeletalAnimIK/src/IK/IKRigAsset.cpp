#include <IK/IKRigAsset.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fmt/format.h>
#include <pxr/base/js/json.h>

#include <IK/IKMath.h>
#include <Model/Model.h>
#include <Model/Node.h>

PXR_NAMESPACE_USING_DIRECTIVE

namespace RAnimation
{
    namespace
    {
        float ReadFloat(const JsObject& obj, const char* key, float fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end()) return fallback;
            if (it->second.IsReal()) return static_cast<float>(it->second.GetReal());
            if (it->second.IsInt()) return static_cast<float>(it->second.GetInt());
            return fallback;
        }

        int ReadInt(const JsObject& obj, const char* key, int fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end()) return fallback;
            if (it->second.IsInt()) return static_cast<int>(it->second.GetInt());
            if (it->second.IsReal()) return static_cast<int>(it->second.GetReal());
            return fallback;
        }

        bool ReadBool(const JsObject& obj, const char* key, bool fallback)
        {
            auto it = obj.find(key);
            return it != obj.end() && it->second.IsBool() ? it->second.GetBool() : fallback;
        }

        std::string ReadString(const JsObject& obj, const char* key, const std::string& fallback = "")
        {
            auto it = obj.find(key);
            return it != obj.end() && it->second.IsString() ? it->second.GetString() : fallback;
        }

        glm::vec3 ReadVec3(const JsObject& obj, const char* key, const glm::vec3& fallback)
        {
            auto it = obj.find(key);
            if (it == obj.end() || !it->second.IsArray()) return fallback;
            const JsArray& arr = it->second.GetJsArray();
            if (arr.size() < 3) return fallback;
            auto at = [&](size_t i) -> float
            {
                if (arr[i].IsReal()) return static_cast<float>(arr[i].GetReal());
                if (arr[i].IsInt()) return static_cast<float>(arr[i].GetInt());
                return fallback[static_cast<int>(i)];
            };
            return glm::vec3(at(0), at(1), at(2));
        }

        JsArray Vec3ToJs(const glm::vec3& v)
        {
            return JsArray{JsValue(static_cast<double>(v.x)),
                           JsValue(static_cast<double>(v.y)),
                           JsValue(static_cast<double>(v.z))};
        }
    } // namespace

    std::string IKRigAsset::DefaultPathForModel(const std::string& modelUsdPath)
    {
        const std::filesystem::path asset(modelUsdPath);
        std::string stem = asset.filename().generic_string();
        for (const char* suffix : {".asset.usda", ".asset.usd", ".asset.usdc", ".usda", ".usd", ".usdc"})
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

        std::ifstream file(path);
        if (!file.is_open())
        {
            outError = fmt::format("cannot open '{}'", path);
            return false;
        }

        JsParseError parseErr;
        const JsValue rootVal = JsParseStream(file, &parseErr);
        if (rootVal.IsNull() || !rootVal.IsObject())
        {
            outError = fmt::format("JSON parse error in '{}' at line {}:{}: {}",
                                   path, parseErr.line, parseErr.column, parseErr.reason);
            return false;
        }

        const JsObject& root = rootVal.GetJsObject();
        mVersion = ReadInt(root, "version", 1);
        mSkeletonName = ReadString(root, "skeleton", "Unknown");

        if (auto it = root.find("metrics"); it != root.end() && it->second.IsObject())
        {
            const JsObject& m = it->second.GetJsObject();
            mMetrics.footHeightOffset = ReadFloat(m, "footHeightOffset", mMetrics.footHeightOffset);
            mMetrics.handNormalOffset = ReadFloat(m, "handNormalOffset", mMetrics.handNormalOffset);
            mMetrics.pelvisRestHeight = ReadFloat(m, "pelvisRestHeight", mMetrics.pelvisRestHeight);
            mMetrics.headAimAxis = glm::normalize(ReadVec3(m, "headAimAxis", mMetrics.headAimAxis));
            mMetrics.headUpAxis = glm::normalize(ReadVec3(m, "headUpAxis", mMetrics.headUpAxis));
            mMetrics.footUpAxis = glm::normalize(ReadVec3(m, "footUpAxis", mMetrics.footUpAxis));
            mMetrics.footForwardAxis = glm::normalize(ReadVec3(m, "footForwardAxis", mMetrics.footForwardAxis));
        }

        if (auto it = root.find("semanticMap"); it != root.end() && it->second.IsObject())
        {
            for (const auto& [k, v] : it->second.GetJsObject())
            {
                if (v.IsString())
                {
                    mSemanticMap[k] = v.GetString();
                }
            }
        }

        if (auto it = root.find("twistDrivers"); it != root.end() && it->second.IsArray())
        {
            for (const JsValue& elem : it->second.GetJsArray())
            {
                if (!elem.IsObject()) continue;
                const JsObject& o = elem.GetJsObject();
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

        if (auto it = root.find("jointLimits"); it != root.end() && it->second.IsArray())
        {
            for (const JsValue& elem : it->second.GetJsArray())
            {
                if (!elem.IsObject()) continue;
                const JsObject& o = elem.GetJsObject();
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

        if (auto it = root.find("chains"); it != root.end() && it->second.IsArray())
        {
            for (const JsValue& elem : it->second.GetJsArray())
            {
                if (!elem.IsObject()) continue;
                const JsObject& o = elem.GetJsObject();
                IKChainDesc c;
                c.name = ReadString(o, "name");
                c.solver = ParseIKSolverType(ReadString(o, "solver", "TwoBone"));
                c.targetName = ReadString(o, "targetName", c.name);
                if (auto bi = o.find("bones"); bi != o.end() && bi->second.IsArray())
                {
                    for (const JsValue& bv : bi->second.GetJsArray())
                    {
                        if (bv.IsString()) c.bones.push_back(bv.GetString());
                    }
                }
                if (auto wi = o.find("boneWeights"); wi != o.end() && wi->second.IsArray())
                {
                    for (const JsValue& wv : wi->second.GetJsArray())
                    {
                        if (wv.IsReal()) c.boneWeights.push_back(static_cast<float>(wv.GetReal()));
                        else if (wv.IsInt()) c.boneWeights.push_back(static_cast<float>(wv.GetInt()));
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
        JsObject root;
        root["version"] = JsValue(mVersion);
        root["skeleton"] = JsValue(mSkeletonName);
        root["units"] = JsValue(std::string("m"));

        JsObject metrics;
        metrics["footHeightOffset"] = JsValue(static_cast<double>(mMetrics.footHeightOffset));
        metrics["handNormalOffset"] = JsValue(static_cast<double>(mMetrics.handNormalOffset));
        metrics["pelvisRestHeight"] = JsValue(static_cast<double>(mMetrics.pelvisRestHeight));
        metrics["headAimAxis"] = JsValue(Vec3ToJs(mMetrics.headAimAxis));
        metrics["headUpAxis"] = JsValue(Vec3ToJs(mMetrics.headUpAxis));
        metrics["footUpAxis"] = JsValue(Vec3ToJs(mMetrics.footUpAxis));
        metrics["footForwardAxis"] = JsValue(Vec3ToJs(mMetrics.footForwardAxis));
        root["metrics"] = JsValue(metrics);

        JsObject sem;
        for (const auto& [k, v] : mSemanticMap)
        {
            sem[k] = JsValue(v);
        }
        root["semanticMap"] = JsValue(sem);

        JsArray twists;
        for (const IKTwistDriver& d : mTwistDrivers)
        {
            JsObject o;
            o["drivenBone"] = JsValue(d.drivenBone);
            o["parentBone"] = JsValue(d.parentBone);
            o["sourceBone"] = JsValue(d.sourceBone);
            o["mode"] = JsValue(std::string(d.mode == TwistDriverMode::ProximalSelf ? "proximalSelf" : "distalChild"));
            o["twistAxis"] = JsValue(Vec3ToJs(d.twistAxis));
            o["ratio"] = JsValue(static_cast<double>(d.ratio));
            twists.push_back(JsValue(o));
        }
        root["twistDrivers"] = JsValue(twists);

        JsArray limits;
        for (const IKJointLimit& l : mJointLimits)
        {
            JsObject o;
            o["bone"] = JsValue(l.bone);
            o["type"] = JsValue(std::string(l.type == IKLimitType::Hinge ? "Hinge"
                                            : (l.type == IKLimitType::SwingTwist ? "SwingTwist" : "None")));
            if (l.type == IKLimitType::Hinge)
            {
                o["hingeAxis"] = JsValue(Vec3ToJs(l.hingeAxis));
                o["minAngleDeg"] = JsValue(static_cast<double>(l.minAngleDeg));
                o["maxAngleDeg"] = JsValue(static_cast<double>(l.maxAngleDeg));
            }
            else if (l.type == IKLimitType::SwingTwist)
            {
                o["twistAxis"] = JsValue(Vec3ToJs(l.twistAxis));
                o["swingPosXDeg"] = JsValue(static_cast<double>(l.swingPosXDeg));
                o["swingNegXDeg"] = JsValue(static_cast<double>(l.swingNegXDeg));
                o["swingPosZDeg"] = JsValue(static_cast<double>(l.swingPosZDeg));
                o["swingNegZDeg"] = JsValue(static_cast<double>(l.swingNegZDeg));
                o["twistMinDeg"] = JsValue(static_cast<double>(l.twistMinDeg));
                o["twistMaxDeg"] = JsValue(static_cast<double>(l.twistMaxDeg));
            }
            o["stiffness"] = JsValue(static_cast<double>(l.stiffness));
            o["softness"] = JsValue(static_cast<double>(l.softness));
            limits.push_back(JsValue(o));
        }
        root["jointLimits"] = JsValue(limits);

        JsArray chains;
        for (const IKChainDesc& c : mChains)
        {
            JsObject o;
            o["name"] = JsValue(c.name);
            o["solver"] = JsValue(std::string(IKSolverTypeName(c.solver)));
            o["targetName"] = JsValue(c.targetName);
            JsArray bones;
            for (const std::string& b : c.bones) bones.push_back(JsValue(b));
            o["bones"] = JsValue(bones);
            if (!c.boneWeights.empty())
            {
                JsArray ws;
                for (float w : c.boneWeights) ws.push_back(JsValue(static_cast<double>(w)));
                o["boneWeights"] = JsValue(ws);
            }
            o["defaultPoleLocal"] = JsValue(Vec3ToJs(c.defaultPoleLocal));
            o["weight"] = JsValue(static_cast<double>(c.weight));
            o["softExtensionStart"] = JsValue(static_cast<double>(c.softExtensionStart));
            o["allowStretch"] = JsValue(c.allowStretch);
            o["maxStretchRatio"] = JsValue(static_cast<double>(c.maxStretchRatio));
            o["aimAxis"] = JsValue(Vec3ToJs(c.aimAxis));
            o["upAxis"] = JsValue(Vec3ToJs(c.upAxis));
            o["clampAngleDeg"] = JsValue(static_cast<double>(c.clampAngleDeg));
            o["deadZoneDeg"] = JsValue(static_cast<double>(c.deadZoneDeg));
            o["fadeOutAngleDeg"] = JsValue(static_cast<double>(c.fadeOutAngleDeg));
            o["maxIterations"] = JsValue(c.maxIterations);
            o["tolerance"] = JsValue(static_cast<double>(c.tolerance));
            o["dampingLambda"] = JsValue(static_cast<double>(c.dampingLambda));
            o["splineTangentScale"] = JsValue(static_cast<double>(c.splineTangentScale));
            o["splineTwistDistribution"] = JsValue(static_cast<double>(c.splineTwistDistribution));
            o["splinePreserveLength"] = JsValue(c.splinePreserveLength);
            o["jacobianNullSpaceWeight"] = JsValue(static_cast<double>(c.jacobianNullSpaceWeight));
            o["jacobianStepScale"] = JsValue(static_cast<double>(c.jacobianStepScale));
            o["pbikPelvisStiffness"] = JsValue(static_cast<double>(c.pbikPelvisStiffness));
            o["pbikComPullWeight"] = JsValue(static_cast<double>(c.pbikComPullWeight));
            o["pbikLockRoot"] = JsValue(c.pbikLockRoot);
            o["enabled"] = JsValue(c.enabled);
            chains.push_back(JsValue(o));
        }
        root["chains"] = JsValue(chains);

        std::ofstream out(path, std::ios::out | std::ios::trunc);
        if (!out.is_open())
        {
            outError = fmt::format("cannot write '{}'", path);
            return false;
        }
        JsWriteToStream(JsValue(root), out);
        out << "\n";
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
