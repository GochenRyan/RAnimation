#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <IK/IKTypes.h>

namespace RAnimation
{
    class Model;

    // Model-level IK rig asset loaded from <AssetStem>.ik.json (sibling of <AssetStem>.asset.usda).
    // Stores semantic bone mapping, calibrated joint limits, twist drivers, metrics, and user-editable chains.
    class IKRigAsset
    {
    public:
        struct MirrorPoseCache
        {
            bool valid = false;
            int32_t pelvisNode = -1;
            std::vector<size_t> mirrorIdx;
            std::vector<glm::mat4> bindGlobals;
            std::vector<glm::quat> bindRots;
        };

        bool LoadFromFile(const std::string& path, std::string& outError);
        bool SaveToFile(const std::string& path, std::string& outError) const;

        // Resolves bone names to Model node indices. Safe to call repeatedly after UI edits.
        void Resolve(const Model& model);

        bool IsValid() const { return mValid; }
        uint64_t Revision() const { return mRevision; }
        const MirrorPoseCache& MirrorCache() const { return mMirrorCache; }
        const std::string& Path() const { return mPath; }
        const std::string& SkeletonName() const { return mSkeletonName; }

        IKMetrics& Metrics() { return mMetrics; }
        const IKMetrics& Metrics() const { return mMetrics; }

        std::unordered_map<std::string, std::string>& SemanticMap() { return mSemanticMap; }
        const std::unordered_map<std::string, std::string>& SemanticMap() const { return mSemanticMap; }
        int32_t FindSemanticNode(std::string_view semanticName) const;

        std::vector<IKTwistDriver>& TwistDrivers() { return mTwistDrivers; }
        const std::vector<IKTwistDriver>& TwistDrivers() const { return mTwistDrivers; }

        std::vector<IKJointLimit>& JointLimits() { return mJointLimits; }
        const std::vector<IKJointLimit>& JointLimits() const { return mJointLimits; }
        const IKJointLimit* FindLimitForNode(int32_t nodeIndex) const;

        std::vector<IKChainDesc>& Chains() { return mChains; }
        const std::vector<IKChainDesc>& Chains() const { return mChains; }
        IKChainDesc* FindChain(std::string_view name);
        const IKChainDesc* FindChain(std::string_view name) const;

        // Rebuilds default humanoid chains from semanticMap (LeftLeg/RightLeg/LeftArm/RightArm/LookAt/Spine).
        void RebuildDefaultChainsFromSemantics();

        static std::string DefaultPathForModel(const std::string& modelUsdPath);

    private:
        bool mValid = false;
        uint64_t mRevision = 1;
        std::string mPath;
        std::string mSkeletonName;
        int mVersion = 1;
        IKMetrics mMetrics;
        std::unordered_map<std::string, std::string> mSemanticMap;
        std::unordered_map<std::string, int32_t> mSemanticNodes;
        std::vector<IKTwistDriver> mTwistDrivers;
        std::vector<IKJointLimit> mJointLimits;
        std::vector<int32_t> mLimitIndexByNode; // nodeIndex -> index in mJointLimits (-1 if none)
        std::vector<IKChainDesc> mChains;
        MirrorPoseCache mMirrorCache;
    };
} // namespace RAnimation
