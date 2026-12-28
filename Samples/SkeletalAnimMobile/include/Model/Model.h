#pragma once
#include <string_view>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <AnimGraph/Pose.h>
#include <IK/IKRigAsset.h>
#include <Model/AnimClip.h>
#include <Model/ClipSampling.h>
#include <Model/Bone.h>
#include <Model/Node.h>
#include <Model/RenderData.h>
#include <RHIWrap/NRIInterface.h>
#include <Renderer/NRITrsTexture.h>
#include <TrsTexture/TrsTexture.h>

namespace RAnimation
{
    struct UsdLoadedModel;

    struct ModelLocalBounds
    {
        glm::vec3 aabbMin = glm::vec3(-0.5f, 0.0f, -0.5f);
        glm::vec3 aabbMax = glm::vec3(0.5f, 1.8f, 0.5f);
        glm::vec3 sphereCenter = glm::vec3(0.0f, 0.9f, 0.0f);
        float sphereRadius = 1.1f; // conservative bounding sphere in canonical Y-up metres (padded for animation reach)
        bool valid = false;
    };

    class Model
    {
    public:
        bool LoadModel(RRenderData& renderData, std::string modelFilename, unsigned int extraImportFlags = 0);
        glm::mat4 GetRootTranformationMatrix();

        void Draw(RRenderData& renderData);
        void DrawInstanced(RRenderData& renderData, uint32_t instanceCount);
        // Binds vertex & index buffers only (no material descriptor set), used by custom passes like GhostDrawPass.
        void DrawGeometryOnly(RRenderData& renderData, uint32_t instanceCount = 1, uint32_t baseInstance = 0) const;
        unsigned int GetTriangleCount() const;
        // CPU copy of the uploaded meshes (model space; static models have their prim transforms baked in).
        const std::vector<RMesh>& GetMeshes() const { return mModelMeshes; }

        std::string GetModelFileName() const;
        std::string GetModelFileNamePath() const;
        // Name of the asset directory ("animated_woman", "ual_mannequin"): the skeleton family the model
        // belongs to. AnimGraphs are authored per family under animgraph/<family>/ (clip and bone names
        // are the contract, so a graph is only meaningful for models of the same family).
        std::string GetAssetFamily() const;

        bool HasAnimations() const;
        const std::vector<std::shared_ptr<AnimClip>>& GetAnimClips() const;

        const std::vector<std::shared_ptr<Node>>& GetNodeList() const;
        const std::unordered_map<std::string, std::shared_ptr<Node>>& GetNodeMap() const;

        const std::vector<std::shared_ptr<Bone>>& GetBoneList() const;
        const std::unordered_map<std::string, glm::mat4>& GetInverseBindMatrices() const;

        const std::shared_ptr<Node> GetRootNode();

        // Node-order tables shared by the AnimGraph runtime, the camera pose and the TRS texture path.
        const std::vector<Transform>& GetBindPose() const { return mBindPose; }
        const std::unordered_map<std::string, int32_t>& GetNodeIndexByName() const { return mNodeIndexByName; }
        const std::vector<int32_t>& GetNodeParentIndices() const { return mNodeParentIndex; }
        // Headless unit-test helper: populates node name/parent/bind tables without GPU upload.
        void InitSyntheticSkeletonForTest(const std::vector<std::string>& names,
                                          const std::vector<int32_t>& parents,
                                          const std::vector<Transform>& bindPose)
        {
            mNodeList.clear();
            mNodeIndexByName.clear();
            for (size_t i = 0; i < names.size(); ++i)
            {
                mNodeList.push_back(std::make_shared<Node>(names[i]));
                mNodeIndexByName[names[i]] = static_cast<int32_t>(i);
            }
            mNodeParentIndex = parents;
            mBindPose = bindPose;
        }
        void AddSyntheticClipForTest(const std::string& clipName,
                                     float durationSec = 1.0f,
                                     const std::vector<Transform>* constantPose = nullptr)
        {
            auto clip = std::make_shared<AnimClip>();
            clip->SetClipName(clipName);
            clip->SetClipTicksPerSecond(24.0f);
            const float durTicks = std::max(0.01f, durationSec) * 24.0f;
            clip->SetClipDuration(durTicks);
            std::vector<int32_t> chMap;
            if (constantPose != nullptr)
            {
                const size_t cnt = std::min(constantPose->size(), mNodeList.size());
                for (size_t i = 0; i < cnt; ++i)
                {
                    if (!mNodeList[i]) continue;
                    auto ch = std::make_shared<AnimChannel>();
                    const Transform& tr = (*constantPose)[i];
                    ch->SetChannelData(mNodeList[i]->GetNodeName(),
                                       {0.0f, durTicks},
                                       {tr.T, tr.T},
                                       {0.0f, durTicks},
                                       {tr.R, tr.R},
                                       {0.0f, durTicks},
                                       {tr.S, tr.S});
                    clip->AddChannel(std::move(ch));
                    chMap.push_back(static_cast<int32_t>(i));
                }
            }
            mAnimClips.push_back(std::move(clip));
            mChannelToNode.push_back(std::move(chMap));
        }
        void SetLocalBoundsForTest(const glm::vec3& aabbMin, const glm::vec3& aabbMax)
        {
            mLocalBounds.aabbMin = aabbMin;
            mLocalBounds.aabbMax = aabbMax;
            mLocalBounds.sphereCenter = 0.5f * (aabbMin + aabbMax);
            mLocalBounds.sphereRadius = 0.5f * glm::length(aabbMax - aabbMin);
            mLocalBounds.valid = true;
        }
        void SetModelFileNamePathForTest(std::string path)
        {
            mModelFilenamePath = std::move(path);
            mModelFilename = mModelFilenamePath;
        }
        const ChannelToNodeTable& GetChannelToNodeTable(size_t clipIndex) const { return mChannelToNode.at(clipIndex); }
        // Global matrices (instanceLocal * node0 * ... * node) for a pose, in node order. Replaces reading
        // the shared Node tree after UpdateAnimation(0).
        void ComputeNodeGlobals(const Pose& pose, const glm::mat4& instanceLocal, std::vector<glm::mat4>& out) const;
        int32_t FindNodeIndex(const std::string& name) const;
        // Clip lookup by name: the full clip name ("Armature|Jump") or the part after the last '|'
        // ("Jump"). Full names win; -1 when unknown. Graph assets and state machine definitions refer
        // to clips this way so they survive re-exports and apply to other models with the same clip set.
        int32_t FindClipIndex(std::string_view name) const { return FindClipIndexIn(mAnimClips, name); }
        static int32_t FindClipIndexIn(const std::vector<std::shared_ptr<AnimClip>>& clips, std::string_view name);

        // Canonical Y-up local bounds computed once at load from bind-pose skinned vertices (or baked static mesh).
        const ModelLocalBounds& GetLocalBounds() const { return mLocalBounds; }

        // Optional sibling IK rig asset (<AssetStem>.ik.json), loaded automatically when present.
        bool HasIKRig() const { return mIKRig.IsValid(); }
        const IKRigAsset& GetIKRig() const { return mIKRig; }
        IKRigAsset& MutableIKRig() { return mIKRig; }
        bool ReloadIKRig(std::string& outError);
        bool SaveIKRig(std::string& outError) const;

        // Baked TRS texture, CPU side (header + clip table + texels). The GPU objects are created by the
        // renderer (Phase 3). Not ready => the GPU evaluation tiers fall back to the CPU tier for this model.
        bool IsTrsTexReady() const { return mTrsTexReady; }
        const BoneTrsTexture& GetTrsTexCpu() const { return mTrsTexCpu; }
        const std::string& GetTrsTexPath() const { return mTrsTexPath; }
        const std::string& GetTrsTexStatus() const { return mTrsTexStatus; }
        void SetTrsTexStatus(std::string status) { mTrsTexStatus = std::move(status); }
        TrsTextureGpu& TrsTexGpu() { return mTrsTexGpu; }
        const TrsTextureGpu& TrsTexGpu() const { return mTrsTexGpu; }

        void Cleanup(RRenderData& renderData);

    private:
        unsigned int mTriangleCount = 0;
        unsigned int mVertexCount = 0;

        /* store the root node for direct access */
        std::shared_ptr<Node> mRootNode = nullptr;
        /* a map to find the node by name */
        std::unordered_map<std::string, std::shared_ptr<Node>> mNodeMap{};
        /* and a 'flat' map to keep the order of insertation  */
        std::vector<std::shared_ptr<Node>> mNodeList{};

        std::vector<std::shared_ptr<Bone>> mBoneList;
        std::unordered_map<std::string, glm::mat4> mInverseBindMatrices{};

        std::vector<std::shared_ptr<AnimClip>> mAnimClips{};

        std::vector<RMesh> mModelMeshes{};
        std::vector<nri::Buffer*> mVertexBuffers{};
        std::vector<nri::Buffer*> mIndexBuffers{};
        std::vector<nri::Memory*> mBufferMemories{};

        // map textures to external or internal texture names
        std::unordered_map<std::string, RTextureData> mTextures{};
        RTextureData mPlaceholderTexture{};
        RTextureData mWhiteTexture{};

        glm::mat4 mRootTransformMatrix = glm::mat4(1.0f);

        std::vector<Transform> mBindPose{};
        std::unordered_map<std::string, int32_t> mNodeIndexByName{};
        std::vector<int32_t> mNodeParentIndex{};
        std::vector<ChannelToNodeTable> mChannelToNode{};

        BoneTrsTexture mTrsTexCpu{};
        bool mTrsTexReady = false;
        std::string mTrsTexPath;
        std::string mTrsTexStatus = "not loaded";
        TrsTextureGpu mTrsTexGpu{};
        void loadTrsTextureCpu(const UsdLoadedModel& loaded, const std::string& assetPath);
        void computeLocalBounds();

        ModelLocalBounds mLocalBounds{};
        IKRigAsset mIKRig{};

        std::string mModelFilenamePath;
        std::string mModelFilename;
    };
} // namespace RAnimation
