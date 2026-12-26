#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <unordered_map>
#include <utility>

#include <fmt/base.h>
#include <fmt/color.h>

#include <Model/Model.h>
#include <Model/TrsSource.h>
#include <Model/UsdModelLoader.h>
#include <Renderer/NRITexture.h>
#include <Renderer/NRITrsTexture.h>
#include <RHIWrap/Helper.h>

using namespace RAnimation;

bool Model::LoadModel(RRenderData& renderData, std::string modelFilename, unsigned int extraImportFlags)
{
    (void)extraImportFlags; // retained for API compatibility; USD loading takes no assimp post-process flags
    fmt::print("{}: loading USD model from file '{}'\n", __FUNCTION__, modelFilename);

    UsdLoadedModel loaded;
    if (!LoadUsdModel(modelFilename, loaded))
    {
        fmt::print(stderr,
                   fg(fmt::color::red),
                   "{} error: could not load USD asset '{}'\n",
                   __FUNCTION__,
                   modelFilename);
        return false;
    }

    /* add a white texture in case there is no diffuse tex but colors */
    std::string whiteTexName = ASSETS_SRC_DIR "/SkeletalAnimation/textures/white.png";
    if (!utils::LoadTexture(whiteTexName, mWhiteTexture.texture))
    {
        fmt::print(stderr,
                   fg(fmt::color::red),
                   "{} error: could not load white default texture '{}'\n",
                   __FUNCTION__,
                   whiteTexName);
        return false;
    }

    if (!NRITexture::LoadTexture(renderData, mWhiteTexture))
    {
        return false;
    }

    /* add a placeholder texture in case there is no diffuse tex */
    std::string placeholderTexName = ASSETS_SRC_DIR "/SkeletalAnimation/textures/missing_tex.png";
    if (!utils::LoadTexture(placeholderTexName, mPlaceholderTexture.texture))
    {
        fmt::print(stderr,
                   fg(fmt::color::red),
                   "{} error: could not load placeholder texture '{}'\n",
                   __FUNCTION__,
                   placeholderTexName);
        return false;
    }

    if (!NRITexture::LoadTexture(renderData, mPlaceholderTexture))
    {
        return false;
    }

    /* material textures referenced by the asset */
    for (const auto& texRef : loaded.textures)
    {
        auto [it, inserted] = mTextures.try_emplace(texRef.name);
        if (!inserted)
        {
            continue;
        }

        RTextureData& texData = it->second;
        if (!utils::LoadTexture(texRef.absolutePath, texData.texture))
        {
            fmt::print(stderr,
                       fg(fmt::color::red),
                       "{} error: could not load texture file '{}', skipping\n",
                       __FUNCTION__,
                       texRef.absolutePath);
            mTextures.erase(it);
            continue;
        }

        if (!NRITexture::LoadTexture(renderData, texData))
        {
            return false;
        }
    }

    /* nodes: the loader emits joints in parent-before-child order, so a single walk rebuilds the tree */
    std::vector<std::shared_ptr<Node>> nodeByIndex(loaded.nodes.size());
    for (size_t i = 0; i < loaded.nodes.size(); ++i)
    {
        const UsdNodeData& nodeData = loaded.nodes.at(i);

        std::shared_ptr<Node> node;
        if (nodeData.parentIndex < 0)
        {
            node = Node::CreateNode(nodeData.name);
            mRootNode = node;
        }
        else
        {
            node = nodeByIndex.at(static_cast<size_t>(nodeData.parentIndex))->AddChild(nodeData.name);
        }

        node->SetLocalTransform(nodeData.localTransform);
        nodeByIndex.at(i) = node;
        mNodeMap.insert({nodeData.name, node});
        mNodeList.emplace_back(node);
    }

    /* bones: bone id == index, offset matrix == inverse bind matrix */
    for (size_t i = 0; i < loaded.bones.size(); ++i)
    {
        const UsdBoneData& boneData = loaded.bones.at(i);
        mBoneList.emplace_back(
                std::make_shared<Bone>(static_cast<unsigned int>(i), boneData.name, boneData.inverseBindMatrix));
        mInverseBindMatrices.insert({boneData.name, boneData.inverseBindMatrix});
    }

    /* meshes + triangle/vertex stats */
    mModelMeshes = std::move(loaded.meshes);
    for (const auto& mesh : mModelMeshes)
    {
        mVertexCount += static_cast<unsigned int>(mesh.vertices.size());
        mTriangleCount += static_cast<unsigned int>(mesh.indices.size() / 3);
    }

    /* animation clips */
    for (const auto& clipData : loaded.animClips)
    {
        std::shared_ptr<AnimClip> animClip = std::make_shared<AnimClip>();
        animClip->SetClipName(clipData.name);
        animClip->SetClipDuration(clipData.duration);
        animClip->SetClipTicksPerSecond(clipData.ticksPerSecond);

        for (const auto& channelData : clipData.channels)
        {
            std::shared_ptr<AnimChannel> channel = std::make_shared<AnimChannel>();
            channel->SetChannelData(channelData.nodeName,
                                    channelData.translationTimings,
                                    channelData.translations,
                                    channelData.rotationTimings,
                                    channelData.rotations,
                                    channelData.scaleTimings,
                                    channelData.scalings,
                                    channelData.preState,
                                    channelData.postState);
            animClip->AddChannel(channel);
        }

        mAnimClips.emplace_back(animClip);
    }

    /* node-order tables shared with the AnimGraph runtime and the TRS texture path */
    for (size_t i = 0; i < mNodeList.size(); ++i)
    {
        mNodeIndexByName[mNodeList[i]->GetNodeName()] = static_cast<int32_t>(i);
        mBindPose.emplace_back(mNodeList[i]->GetBindTransform());
        mNodeParentIndex.emplace_back(loaded.nodes.at(i).parentIndex);
    }
    for (size_t c = 0; c < mAnimClips.size(); ++c)
    {
        mChannelToNode.emplace_back(BuildChannelToNodeTable(*mAnimClips[c], mNodeIndexByName));
        const UsdAnimClipData& srcClip = loaded.animClips.at(c);
        mAnimClips[c]->SetClipLoop(srcClip.loop);
        mAnimClips[c]->SetHasRootMotion(srcClip.hasRootMotion);
        mAnimClips[c]->SetOverlayMask(srcClip.overlayMask);
        if (!srcClip.markers.empty())
        {
            std::vector<AnimClipMarker> markers;
            markers.reserve(srcClip.markers.size());
            for (const UsdAnimClipMarkerData& m : srcClip.markers)
            {
                markers.push_back({m.frame, m.timeSec, m.name});
            }
            mAnimClips[c]->SetMarkers(std::move(markers));
        }
    }

    loadTrsTextureCpu(loaded, modelFilename);
    if (mTrsTexReady)
    {
        NRITrsTexture::Load(renderData, *this);
    }

    mRootTransformMatrix = loaded.rootTransform;
    computeLocalBounds();

    /* create vertex buffers for the meshes */
    std::vector<nri::Buffer*> uploadBuffers;
    std::vector<nri::BufferUploadDesc> uploadDescs;
    for (const auto& mesh : mModelMeshes)
    {
        nri::Buffer* vertexBuffer = nullptr;
        nri::BufferDesc vertexBufferDesc = {};
        vertexBufferDesc.size = mesh.vertices.size() * sizeof(RVertex);
        vertexBufferDesc.usage = nri::BufferUsageBits::VERTEX_BUFFER;
        NRI_ABORT_ON_FAILURE(renderData.NRI.CreateBuffer(*renderData.rdDevice, vertexBufferDesc, vertexBuffer));
        mVertexBuffers.emplace_back(vertexBuffer);
        uploadBuffers.emplace_back(vertexBuffer);
        uploadDescs.push_back({mesh.vertices.data(), vertexBuffer, {nri::AccessBits::VERTEX_BUFFER, nri::StageBits::ALL}});

        nri::Buffer* indexBuffer = nullptr;
        nri::BufferDesc indexBufferDesc = {};
        indexBufferDesc.size = mesh.indices.size() * sizeof(uint32_t);
        indexBufferDesc.usage = nri::BufferUsageBits::INDEX_BUFFER;
        NRI_ABORT_ON_FAILURE(renderData.NRI.CreateBuffer(*renderData.rdDevice, indexBufferDesc, indexBuffer));
        mIndexBuffers.emplace_back(indexBuffer);
        uploadBuffers.emplace_back(indexBuffer);
        uploadDescs.push_back({mesh.indices.data(), indexBuffer, {nri::AccessBits::INDEX_BUFFER, nri::StageBits::ALL}});
    }

    if (!uploadBuffers.empty())
    {
        nri::ResourceGroupDesc resourceGroupDesc = {};
        resourceGroupDesc.memoryLocation = nri::MemoryLocation::DEVICE;
        resourceGroupDesc.buffers = uploadBuffers.data();
        resourceGroupDesc.bufferNum = static_cast<uint32_t>(uploadBuffers.size());

        const uint32_t allocationNum = renderData.NRI.CalculateAllocationNumber(*renderData.rdDevice, resourceGroupDesc);
        mBufferMemories.resize(allocationNum, nullptr);
        NRI_ABORT_ON_FAILURE(
                renderData.NRI.AllocateAndBindMemory(*renderData.rdDevice, resourceGroupDesc, mBufferMemories.data()));

        NRI_ABORT_ON_FAILURE(renderData.NRI.UploadData(
                *renderData.rdGraphicsQueue, nullptr, 0, uploadDescs.data(), static_cast<uint32_t>(uploadDescs.size())));
    }

    mModelFilenamePath = modelFilename;
    mModelFilename = std::filesystem::path(modelFilename).filename().generic_string();

    {
        const std::string ikPath = IKRigAsset::DefaultPathForModel(modelFilename);
        if (!ikPath.empty() && std::filesystem::exists(ikPath))
        {
            std::string ikErr;
            if (mIKRig.LoadFromFile(ikPath, ikErr))
            {
                mIKRig.Resolve(*this);
                fmt::print("{}: - loaded IK rig '{}' ({} chains, {} limits, {} twist drivers)\n",
                           __FUNCTION__,
                           ikPath,
                           mIKRig.Chains().size(),
                           mIKRig.JointLimits().size(),
                           mIKRig.TwistDrivers().size());
            }
            else
            {
                fmt::print(stderr, fg(fmt::color::yellow), "{}: warning: failed to load IK rig '{}': {}\n", __FUNCTION__, ikPath, ikErr);
            }
        }
    }

    fmt::print("{}: - model has a total of {} texture{}\n",
               __FUNCTION__,
               mTextures.size(),
               mTextures.size() == 1 ? "" : "s");
    fmt::print(
            "{}: - model has a total of {} bone{}\n", __FUNCTION__, mBoneList.size(), mBoneList.size() == 1 ? "" : "s");
    fmt::print("{}: - model has a total of {} animation{}\n",
               __FUNCTION__,
               mAnimClips.size(),
               mAnimClips.size() == 1 ? "" : "s");

    fmt::print("{}: successfully loaded model '{}' ({})\n", __FUNCTION__, modelFilename, mModelFilename);
    return true;
}

void Model::computeLocalBounds()
{
    mLocalBounds = ModelLocalBounds{};
    if (mModelMeshes.empty())
    {
        return;
    }

    // For skinned characters, evaluate bind-pose skinning matrices once so the bounds live in exact
    // canonical Y-up metres regardless of pre-skinning USD extent orientation or root-joint rest rotation.
    std::vector<glm::mat4> skinMatrices;
    const bool skinned = !mBoneList.empty() && !mBindPose.empty();
    if (skinned)
    {
        Pose bindView;
        bindView.bones = mBindPose.data();
        bindView.count = static_cast<uint32_t>(mBindPose.size());
        std::vector<glm::mat4> globals;
        ComputeNodeGlobals(bindView, glm::mat4(1.0f), globals);

        uint32_t maxBoneId = 0;
        for (const std::shared_ptr<Bone>& bone : mBoneList)
        {
            maxBoneId = std::max(maxBoneId, bone->GetBoneId());
        }
        skinMatrices.assign(static_cast<size_t>(maxBoneId) + 1, glm::mat4(1.0f));
        for (const std::shared_ptr<Bone>& bone : mBoneList)
        {
            const int32_t nodeIdx = FindNodeIndex(bone->GetBoneName());
            if (nodeIdx >= 0 && static_cast<size_t>(nodeIdx) < globals.size())
            {
                skinMatrices[bone->GetBoneId()] = globals[static_cast<size_t>(nodeIdx)] * bone->GetOffsetMatrix();
            }
        }
    }

    auto evalVertexPos = [&](const RVertex& v) -> glm::vec3
    {
        if (!skinned)
        {
            return v.position;
        }
        const float wSum = v.boneWeight.x + v.boneWeight.y + v.boneWeight.z + v.boneWeight.w;
        if (wSum <= 1e-6f)
        {
            return v.position;
        }
        const float invW = 1.0f / wSum;
        glm::mat4 m(0.0f);
        for (int k = 0; k < 4; ++k)
        {
            const float w = v.boneWeight[k];
            const uint32_t b = v.boneNumber[k];
            if (w > 0.0f && b < skinMatrices.size())
            {
                m += skinMatrices[b] * (w * invW);
            }
        }
        return glm::vec3(m * glm::vec4(v.position, 1.0f));
    };

    size_t totalVerts = 0;
    for (const RMesh& mesh : mModelMeshes)
    {
        totalVerts += mesh.vertices.size();
    }
    std::vector<glm::vec3> evaluatedPositions;
    evaluatedPositions.reserve(totalVerts);

    glm::vec3 bmin(std::numeric_limits<float>::max());
    glm::vec3 bmax(std::numeric_limits<float>::lowest());
    for (const RMesh& mesh : mModelMeshes)
    {
        for (const RVertex& v : mesh.vertices)
        {
            const glm::vec3 p = evalVertexPos(v);
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            {
                continue;
            }
            bmin = glm::min(bmin, p);
            bmax = glm::max(bmax, p);
            evaluatedPositions.push_back(p);
        }
    }
    if (evaluatedPositions.empty())
    {
        return;
    }

    const glm::vec3 center = 0.5f * (bmin + bmax);
    float maxDistSq = 0.0f;
    for (const glm::vec3& p : evaluatedPositions)
    {
        const glm::vec3 d = p - center;
        maxDistSq = std::max(maxDistSq, glm::dot(d, d));
    }

    // Pad tight bind-pose sphere radius by 5% to give conservative reach headroom for running / swinging limbs.
    constexpr float kAnimReachPadding = 1.05f;
    const float tightRadius = std::sqrt(maxDistSq);
    mLocalBounds.aabbMin = bmin;
    mLocalBounds.aabbMax = bmax;
    mLocalBounds.sphereCenter = center;
    mLocalBounds.sphereRadius = std::max(0.05f, tightRadius * kAnimReachPadding);
    mLocalBounds.valid = true;

    fmt::print("{}: - canonical bounds AABB=({:.2f},{:.2f},{:.2f})..({:.2f},{:.2f},{:.2f}) sphere center=({:.2f},{:.2f},{:.2f}) r={:.2f} m\n",
               __FUNCTION__,
               bmin.x, bmin.y, bmin.z,
               bmax.x, bmax.y, bmax.z,
               center.x, center.y, center.z,
               mLocalBounds.sphereRadius);
}

glm::mat4 Model::GetRootTranformationMatrix()
{
    return mRootTransformMatrix;
}

void Model::Draw(RRenderData& renderData)
{
    nri::CommandBuffer& commandBuffer = *renderData.GetCurrentQueueFrame().commandBuffer;
    for (unsigned int i = 0; i < mModelMeshes.size(); ++i)
    {
        RMesh& mesh = mModelMeshes.at(i);
        // find diffuse texture by name
        RTextureData* diffuseTex = nullptr;
        auto diffuseTexName = mesh.textures.find(TextureType::Diffuse);
        if (diffuseTexName != mesh.textures.end())
        {
            auto diffuseTexture = mTextures.find(diffuseTexName->second);
            if (diffuseTexture != mTextures.end())
            {
                diffuseTex = &diffuseTexture->second;
            }
        }

        nri::DescriptorSet* materialDescriptorSet = diffuseTex != nullptr ? diffuseTex->descriptorSet : nullptr;
        if (materialDescriptorSet == nullptr)
        {
            materialDescriptorSet = mesh.usesPBRColors ? mWhiteTexture.descriptorSet : mPlaceholderTexture.descriptorSet;
        }

        if (materialDescriptorSet != nullptr)
        {
            nri::SetDescriptorSetDesc materialSet = {0, materialDescriptorSet, nri::BindPoint::GRAPHICS};
            renderData.NRI.CmdSetDescriptorSet(commandBuffer, materialSet);
        }

        nri::VertexBufferDesc vertexBufferDesc = {};
        vertexBufferDesc.buffer = mVertexBuffers.at(i);
        vertexBufferDesc.offset = 0;
        vertexBufferDesc.stride = sizeof(RVertex);
        renderData.NRI.CmdSetVertexBuffers(commandBuffer, 0, &vertexBufferDesc, 1);
        renderData.NRI.CmdSetIndexBuffer(commandBuffer, *mIndexBuffers.at(i), 0, nri::IndexType::UINT32);
        renderData.NRI.CmdDrawIndexed(commandBuffer, {static_cast<uint32_t>(mesh.indices.size()), 1, 0, 0, 0});
    }
}

void Model::DrawGeometryOnly(RRenderData& renderData, uint32_t instanceCount, uint32_t baseInstance) const
{
    if (instanceCount == 0)
    {
        return;
    }
    nri::CommandBuffer& commandBuffer = *renderData.GetCurrentQueueFrame().commandBuffer;
    for (unsigned int i = 0; i < mModelMeshes.size(); ++i)
    {
        const RMesh& mesh = mModelMeshes.at(i);
        nri::VertexBufferDesc vertexBufferDesc = {};
        vertexBufferDesc.buffer = mVertexBuffers.at(i);
        vertexBufferDesc.offset = 0;
        vertexBufferDesc.stride = sizeof(RVertex);
        renderData.NRI.CmdSetVertexBuffers(commandBuffer, 0, &vertexBufferDesc, 1);
        renderData.NRI.CmdSetIndexBuffer(commandBuffer, *mIndexBuffers.at(i), 0, nri::IndexType::UINT32);
        renderData.NRI.CmdDrawIndexed(
                commandBuffer, {static_cast<uint32_t>(mesh.indices.size()), instanceCount, 0, 0, baseInstance});
    }
}

void Model::DrawInstanced(RRenderData& renderData, uint32_t instanceCount)
{
    nri::CommandBuffer& commandBuffer = *renderData.GetCurrentQueueFrame().commandBuffer;
    for (unsigned int i = 0; i < mModelMeshes.size(); ++i)
    {
        RMesh& mesh = mModelMeshes.at(i);
        // find diffuse texture by name
        RTextureData* diffuseTex = nullptr;
        auto diffuseTexName = mesh.textures.find(TextureType::Diffuse);
        if (diffuseTexName != mesh.textures.end())
        {
            auto diffuseTexture = mTextures.find(diffuseTexName->second);
            if (diffuseTexture != mTextures.end())
            {
                diffuseTex = &diffuseTexture->second;
            }
        }

        nri::DescriptorSet* materialDescriptorSet = diffuseTex != nullptr ? diffuseTex->descriptorSet : nullptr;
        if (materialDescriptorSet == nullptr)
        {
            materialDescriptorSet = mesh.usesPBRColors ? mWhiteTexture.descriptorSet : mPlaceholderTexture.descriptorSet;
        }

        if (materialDescriptorSet != nullptr)
        {
            nri::SetDescriptorSetDesc materialSet = {0, materialDescriptorSet, nri::BindPoint::GRAPHICS};
            renderData.NRI.CmdSetDescriptorSet(commandBuffer, materialSet);
        }

        if (HasAnimations())
        {
            uint32_t maxBoneIndex = 0;
            for (const RVertex& vertex : mesh.vertices)
            {
                maxBoneIndex = std::max(maxBoneIndex, vertex.boneNumber.x);
                maxBoneIndex = std::max(maxBoneIndex, vertex.boneNumber.y);
                maxBoneIndex = std::max(maxBoneIndex, vertex.boneNumber.z);
                maxBoneIndex = std::max(maxBoneIndex, vertex.boneNumber.w);
            }

            if (maxBoneIndex >= mBoneList.size())
            {
                fmt::print(stderr,
                           fg(fmt::color::red),
                           "{} error: mesh {} in model '{}' references bone index {}, but model only has {} bones\n",
                           __FUNCTION__,
                           i,
                           mModelFilename,
                           maxBoneIndex,
                           mBoneList.size());
            }
        }

        nri::VertexBufferDesc vertexBufferDesc = {};
        vertexBufferDesc.buffer = mVertexBuffers.at(i);
        vertexBufferDesc.offset = 0;
        vertexBufferDesc.stride = sizeof(RVertex);
        renderData.NRI.CmdSetVertexBuffers(commandBuffer, 0, &vertexBufferDesc, 1);
        renderData.NRI.CmdSetIndexBuffer(commandBuffer, *mIndexBuffers.at(i), 0, nri::IndexType::UINT32);
        renderData.NRI.CmdDrawIndexed(commandBuffer,
                                      {static_cast<uint32_t>(mesh.indices.size()), instanceCount, 0, 0, 0});
    }
}

unsigned int Model::GetTriangleCount() const
{
    return mTriangleCount;
}

std::string Model::GetModelFileName() const
{
    return mModelFilename;
}

std::string Model::GetModelFileNamePath() const
{
    return mModelFilenamePath;
}

std::string Model::GetAssetFamily() const
{
    return std::filesystem::path(mModelFilenamePath).parent_path().filename().generic_string();
}

bool Model::HasAnimations() const
{
    return !mAnimClips.empty();
}

const std::vector<std::shared_ptr<AnimClip>>& Model::GetAnimClips() const
{
    return mAnimClips;
}

int32_t Model::FindClipIndexIn(const std::vector<std::shared_ptr<AnimClip>>& clips, std::string_view name)
{
    if (name.empty())
    {
        return -1;
    }
    for (size_t i = 0; i < clips.size(); ++i)
    {
        if (clips[i] && clips[i]->GetClipName() == name)
        {
            return static_cast<int32_t>(i);
        }
    }
    for (size_t i = 0; i < clips.size(); ++i)
    {
        if (!clips[i])
        {
            continue;
        }
        const std::string full = clips[i]->GetClipName();
        const size_t bar = full.rfind('|');
        const std::string_view shortName = bar == std::string::npos ? std::string_view(full) : std::string_view(full).substr(bar + 1);
        if (shortName == name)
        {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

const std::vector<std::shared_ptr<Node>>& Model::GetNodeList() const
{
    return mNodeList;
}

const std::unordered_map<std::string, std::shared_ptr<Node>>& Model::GetNodeMap() const
{
    return mNodeMap;
}

const std::vector<std::shared_ptr<Bone>>& Model::GetBoneList() const
{
    return mBoneList;
}

const std::unordered_map<std::string, glm::mat4>& Model::GetInverseBindMatrices() const
{
    return mInverseBindMatrices;
}

const std::shared_ptr<Node> Model::GetRootNode()
{
    return mRootNode;
}

bool Model::ReloadIKRig(std::string& outError)
{
    const std::string ikPath = mIKRig.Path().empty() ? IKRigAsset::DefaultPathForModel(mModelFilenamePath) : mIKRig.Path();
    if (ikPath.empty())
    {
        outError = "No IK rig path available for this model.";
        return false;
    }
    IKRigAsset reloaded;
    if (!reloaded.LoadFromFile(ikPath, outError))
    {
        return false;
    }
    reloaded.Resolve(*this);
    mIKRig = std::move(reloaded);
    return true;
}

bool Model::SaveIKRig(std::string& outError) const
{
    const std::string ikPath = mIKRig.Path().empty() ? IKRigAsset::DefaultPathForModel(mModelFilenamePath) : mIKRig.Path();
    if (ikPath.empty())
    {
        outError = "No IK rig path available for this model.";
        return false;
    }
    return mIKRig.SaveToFile(ikPath, outError);
}

void Model::Cleanup(RRenderData& renderData)
{
    NRITrsTexture::Release(renderData, mTrsTexGpu);

    for (auto& [name, textureData] : mTextures)
    {
        if (textureData.nriTexture != nullptr)
        {
            NRITexture::Cleanup(renderData, textureData);
        }
    }

    if (mWhiteTexture.nriTexture != nullptr)
    {
        NRITexture::Cleanup(renderData, mWhiteTexture);
    }

    if (mPlaceholderTexture.nriTexture != nullptr)
    {
        NRITexture::Cleanup(renderData, mPlaceholderTexture);
    }

    for (nri::Buffer* buffer : mVertexBuffers)
    {
        renderData.NRI.DestroyBuffer(buffer);
    }

    for (nri::Buffer* buffer : mIndexBuffers)
    {
        renderData.NRI.DestroyBuffer(buffer);
    }

    for (nri::Memory* memory : mBufferMemories)
    {
        renderData.NRI.FreeMemory(memory);
    }
}
