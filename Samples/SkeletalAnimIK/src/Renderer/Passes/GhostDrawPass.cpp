#include <Renderer/Passes/GhostDrawPass.h>

#include <algorithm>
#include <cstddef>
#include <cstring>

#include <Model/Model.h>
#include <Model/ModelAndInstanceData.h>
#include <Model/RenderData.h>
#include <Renderer/RenderResourceRegistry.h>
#include <Renderer/SceneBufferDescs.h>
#include <Renderer/SceneFrameData.h>
#include <Renderer/SceneResourceNames.h>
#include <RHIWrap/Helper.h>

namespace RAnimation
{
    namespace
    {
        nri::Pipeline* CreateGhostPipeline(RenderContext& context,
                                           nri::PipelineLayout* layout,
                                           const char* fragmentShader,
                                           nri::FillMode fillMode,
                                           nri::CullMode cullMode,
                                           nri::DepthBiasDesc depthBias = {})
        {
            nri::VertexStreamDesc vertexStreamDesc = {};
            vertexStreamDesc.bindingSlot = 0;

            nri::VertexAttributeDesc vertexAttributeDesc[6] = {};
            vertexAttributeDesc[0].format = nri::Format::RGB32_SFLOAT;
            vertexAttributeDesc[0].offset = offsetof(RVertex, position);
            vertexAttributeDesc[0].d3d = {"POSITION", 0};
            vertexAttributeDesc[0].vk = {0};
            vertexAttributeDesc[1].format = nri::Format::RGBA32_SFLOAT;
            vertexAttributeDesc[1].offset = offsetof(RVertex, color);
            vertexAttributeDesc[1].d3d = {"COLOR", 0};
            vertexAttributeDesc[1].vk = {1};
            vertexAttributeDesc[2].format = nri::Format::RGB32_SFLOAT;
            vertexAttributeDesc[2].offset = offsetof(RVertex, normal);
            vertexAttributeDesc[2].d3d = {"NORMAL", 0};
            vertexAttributeDesc[2].vk = {2};
            vertexAttributeDesc[3].format = nri::Format::RG32_SFLOAT;
            vertexAttributeDesc[3].offset = offsetof(RVertex, uv);
            vertexAttributeDesc[3].d3d = {"TEXCOORD", 0};
            vertexAttributeDesc[3].vk = {3};
            vertexAttributeDesc[4].format = nri::Format::RGBA32_UINT;
            vertexAttributeDesc[4].offset = offsetof(RVertex, boneNumber);
            vertexAttributeDesc[4].d3d = {"BLENDINDICES", 0};
            vertexAttributeDesc[4].vk = {4};
            vertexAttributeDesc[5].format = nri::Format::RGBA32_SFLOAT;
            vertexAttributeDesc[5].offset = offsetof(RVertex, boneWeight);
            vertexAttributeDesc[5].d3d = {"BLENDWEIGHT", 0};
            vertexAttributeDesc[5].vk = {5};

            nri::VertexInputDesc vertexInputDesc = {};
            vertexInputDesc.attributes = vertexAttributeDesc;
            vertexInputDesc.attributeNum = static_cast<uint8_t>(helper::GetCountOf(vertexAttributeDesc));
            vertexInputDesc.streams = &vertexStreamDesc;
            vertexInputDesc.streamNum = 1;

            nri::InputAssemblyDesc inputAssemblyDesc = {};
            inputAssemblyDesc.topology = nri::Topology::TRIANGLE_LIST;

            nri::RasterizationDesc rasterizationDesc = {};
            rasterizationDesc.fillMode = fillMode;
            rasterizationDesc.cullMode = cullMode;
            rasterizationDesc.frontCounterClockwise = true;
            rasterizationDesc.depthBias = depthBias;
            rasterizationDesc.shadingRate = false;

            nri::MultisampleDesc multisampleDesc = {};
            multisampleDesc.sampleNum = 1;

            nri::ColorAttachmentDesc colorAttachmentDescs[2] = {};
            colorAttachmentDescs[0].format = context.swapChainFormat;
            colorAttachmentDescs[0].colorWriteMask = nri::ColorWriteBits::RGBA;
            colorAttachmentDescs[0].blendEnabled = true;
            colorAttachmentDescs[0].colorBlend = {nri::BlendFactor::SRC_ALPHA,
                                                  nri::BlendFactor::ONE_MINUS_SRC_ALPHA,
                                                  nri::BlendOp::ADD};
            colorAttachmentDescs[0].alphaBlend = {nri::BlendFactor::ONE,
                                                  nri::BlendFactor::ZERO,
                                                  nri::BlendOp::ADD};

            // Never write to the pick-ID target so ghosts do not trigger OutlinePass or steal clicks.
            colorAttachmentDescs[1].format = nri::Format::R32_UINT;
            colorAttachmentDescs[1].colorWriteMask = nri::ColorWriteBits::NONE;
            colorAttachmentDescs[1].blendEnabled = false;

            nri::DepthAttachmentDesc depthAttachmentDesc = {};
            depthAttachmentDesc.compareOp = nri::CompareOp::GREATER_EQUAL; // reversed-Z
            depthAttachmentDesc.write = false;
            depthAttachmentDesc.boundsTest = false;

            nri::StencilAttachmentDesc stencilAttachmentDesc = {};
            stencilAttachmentDesc.front.compareOp = nri::CompareOp::NONE;
            stencilAttachmentDesc.back.compareOp = nri::CompareOp::NONE;

            nri::OutputMergerDesc outputMergerDesc = {};
            outputMergerDesc.colors = colorAttachmentDescs;
            outputMergerDesc.colorNum = helper::GetCountOf(colorAttachmentDescs);
            outputMergerDesc.depthStencilFormat = context.depthFormat;
            outputMergerDesc.depth = depthAttachmentDesc;
            outputMergerDesc.stencil = stencilAttachmentDesc;

            const nri::DeviceDesc& deviceDesc = context.NRI.GetDeviceDesc(context.device);
            utils::ShaderCodeStorage shaderCodeStorage;
            nri::ShaderDesc shaderStages[] = {
                    utils::LoadShader(deviceDesc.graphicsAPI,
                                      SHADER_SRC_DIR "/SkeletalAnimIK/ghost_skinning.vs",
                                      shaderCodeStorage),
                    utils::LoadShader(deviceDesc.graphicsAPI, fragmentShader, shaderCodeStorage),
            };

            nri::GraphicsPipelineDesc desc = {};
            desc.pipelineLayout = layout;
            desc.vertexInput = &vertexInputDesc;
            desc.inputAssembly = inputAssemblyDesc;
            desc.rasterization = rasterizationDesc;
            desc.multisample = &multisampleDesc;
            desc.outputMerger = outputMergerDesc;
            desc.shaders = shaderStages;
            desc.shaderNum = helper::GetCountOf(shaderStages);

            nri::Pipeline* pipeline = nullptr;
            NRI_ABORT_ON_FAILURE(context.NRI.CreateGraphicsPipeline(context.device, desc, pipeline));
            return pipeline;
        }
    } // namespace

    bool GhostDrawPass::DeclareResources(ResourceContext& context)
    {
        mCameraBuffer = context.registry.RegisterSharedBuffer(SceneResourceNames::kCameraBuffer,
                                                              SceneBufferDescs::Camera());
        mCameraView = context.registry.RegisterSharedView(SceneResourceNames::kCameraBufferView,
                                                          mCameraBuffer,
                                                          nri::BufferViewType::CONSTANT);

        BufferDesc boneDesc = {};
        boneDesc.name = "GhostBoneMatrixBuffer";
        boneDesc.elementSize = sizeof(glm::mat4);
        boneDesc.elementCount = kMaxGhostMatrices;
        boneDesc.structureStride = sizeof(glm::mat4);
        boneDesc.usage = nri::BufferUsageBits::SHADER_RESOURCE;
        boneDesc.memoryLocation = nri::MemoryLocation::HOST_UPLOAD;
        boneDesc.perQueuedFrame = true;
        mGhostBoneBuffer = context.registry.RegisterBuffer(boneDesc);
        mGhostBoneView = context.registry.RegisterView(mGhostBoneBuffer, nri::BufferViewType::SHADER_RESOURCE);

        BufferDesc metaDesc = {};
        metaDesc.name = "GhostMetaBuffer";
        metaDesc.elementSize = sizeof(GhostMetaGpu);
        metaDesc.elementCount = kMaxGhosts;
        metaDesc.structureStride = sizeof(GhostMetaGpu);
        metaDesc.usage = nri::BufferUsageBits::SHADER_RESOURCE;
        metaDesc.memoryLocation = nri::MemoryLocation::HOST_UPLOAD;
        metaDesc.perQueuedFrame = true;
        mGhostMetaBuffer = context.registry.RegisterBuffer(metaDesc);
        mGhostMetaView = context.registry.RegisterView(mGhostMetaBuffer, nri::BufferViewType::SHADER_RESOURCE);

        return mCameraBuffer.IsValid() && mCameraView.IsValid() &&
               mGhostBoneBuffer.IsValid() && mGhostBoneView.IsValid() &&
               mGhostMetaBuffer.IsValid() && mGhostMetaView.IsValid();
    }

    bool GhostDrawPass::CreatePipeline(RenderContext& context)
    {
        mDescriptorRanges = {
                {0, 1, nri::DescriptorType::CONSTANT_BUFFER, nri::StageBits::VERTEX_SHADER},
                {1, 1, nri::DescriptorType::STRUCTURED_BUFFER, nri::StageBits::VERTEX_SHADER},
                {2, 1, nri::DescriptorType::STRUCTURED_BUFFER, nri::StageBits::VERTEX_SHADER},
        };

        nri::DescriptorSetDesc setDescs[] = {
                {0, mDescriptorRanges.data(), static_cast<uint32_t>(mDescriptorRanges.size())},
        };

        nri::PipelineLayoutDesc layoutDesc = {};
        layoutDesc.descriptorSetNum = helper::GetCountOf(setDescs);
        layoutDesc.descriptorSets = setDescs;
        layoutDesc.shaderStages = nri::StageBits::VERTEX_SHADER | nri::StageBits::FRAGMENT_SHADER;

        NRI_ABORT_ON_FAILURE(context.NRI.CreatePipelineLayout(context.device, layoutDesc, mPipelineLayout));

        mRimPipeline = CreateGhostPipeline(context,
                                           mPipelineLayout,
                                           SHADER_SRC_DIR "/SkeletalAnimIK/ghost_rim.fs",
                                           nri::FillMode::SOLID,
                                           nri::CullMode::BACK);

        nri::DepthBiasDesc wireBias = {};
        wireBias.constant = 1.0f;
        wireBias.slope = 1.0f;
        mWirePipeline = CreateGhostPipeline(context,
                                            mPipelineLayout,
                                            SHADER_SRC_DIR "/SkeletalAnimIK/ghost_wire.fs",
                                            nri::FillMode::WIREFRAME,
                                            nri::CullMode::NONE,
                                            wireBias);

        return mRimPipeline != nullptr && mWirePipeline != nullptr;
    }

    DescriptorPoolRequirements GhostDrawPass::GetDescriptorPoolRequirements(uint32_t queuedFrameNum) const
    {
        DescriptorPoolRequirements req = {};
        req.descriptorSetMaxNum = queuedFrameNum;
        req.constantBufferMaxNum = queuedFrameNum;
        req.structuredBufferMaxNum = queuedFrameNum * 2;
        return req;
    }

    bool GhostDrawPass::CreateDescriptors(FrameContext& context)
    {
        mDescriptorSets.resize(context.queuedFrameNum, nullptr);
        for (uint32_t frameIndex = 0; frameIndex < context.queuedFrameNum; ++frameIndex)
        {
            NRI_ABORT_ON_FAILURE(context.NRI.AllocateDescriptorSets(context.descriptorPool,
                                                                    *mPipelineLayout,
                                                                    0,
                                                                    &mDescriptorSets[frameIndex],
                                                                    1,
                                                                    0));

            nri::Descriptor* cameraView = context.registry.GetView(mCameraView, frameIndex);
            nri::Descriptor* boneView = context.registry.GetView(mGhostBoneView, frameIndex);
            nri::Descriptor* metaView = context.registry.GetView(mGhostMetaView, frameIndex);

            nri::UpdateDescriptorRangeDesc ranges[] = {
                    {mDescriptorSets[frameIndex], 0, 0, &cameraView, 1},
                    {mDescriptorSets[frameIndex], 1, 0, &boneView, 1},
                    {mDescriptorSets[frameIndex], 2, 0, &metaView, 1},
            };
            context.NRI.UpdateDescriptorRanges(ranges, helper::GetCountOf(ranges));
        }
        return true;
    }

    void GhostDrawPass::Upload(FrameContext& context)
    {
        mUploadedModel = nullptr;
        mUploadedGhostCount = 0;

        if (context.sceneFrame == nullptr || context.sceneFrame->modelInstData == nullptr)
        {
            return;
        }
        const GhostRenderList& list = context.sceneFrame->modelInstData->miGhostRenderList;
        if (list.Empty())
        {
            return;
        }

        const Model* batchModel = nullptr;
        for (const GhostDrawItem& item : list.items)
        {
            if (item.model != nullptr && !item.skinMatrices.empty())
            {
                batchModel = item.model;
                break;
            }
        }
        if (batchModel == nullptr)
        {
            return;
        }

        const uint32_t frameIndex = context.renderData.queuedFrameIndex;
        nri::Buffer* boneBuf = context.registry.GetBuffer(mGhostBoneBuffer);
        nri::Buffer* metaBuf = context.registry.GetBuffer(mGhostMetaBuffer);
        if (boneBuf == nullptr || metaBuf == nullptr)
        {
            return;
        }

        const uint64_t boneOffset = context.registry.GetOffsetForFrame(mGhostBoneBuffer, frameIndex);
        const uint64_t metaOffset = context.registry.GetOffsetForFrame(mGhostMetaBuffer, frameIndex);
        auto* boneDst = static_cast<glm::mat4*>(
                context.NRI.MapBuffer(*boneBuf, boneOffset, kMaxGhostMatrices * sizeof(glm::mat4)));
        auto* metaDst = static_cast<GhostMetaGpu*>(
                context.NRI.MapBuffer(*metaBuf, metaOffset, kMaxGhosts * sizeof(GhostMetaGpu)));

        uint32_t ghostIdx = 0;
        uint32_t matrixCursor = 0;
        if (boneDst != nullptr && metaDst != nullptr)
        {
            for (const GhostDrawItem& item : list.items)
            {
                if (item.model != batchModel || item.skinMatrices.empty())
                {
                    continue;
                }
                const uint32_t nBones = static_cast<uint32_t>(
                        std::min<size_t>(item.skinMatrices.size(), kMaxBonesPerGhost));
                if (ghostIdx >= kMaxGhosts || matrixCursor + nBones > kMaxGhostMatrices)
                {
                    break;
                }
                std::memcpy(boneDst + matrixCursor, item.skinMatrices.data(), nBones * sizeof(glm::mat4));

                GhostMetaGpu meta{};
                meta.boneOffset = matrixCursor;
                meta.color = item.color;
                meta.rimParams = glm::vec4(item.rimPower, item.fillAlpha, 0.0f, 0.0f);
                metaDst[ghostIdx] = meta;

                matrixCursor += nBones;
                ++ghostIdx;
            }
        }

        if (boneDst != nullptr)
        {
            context.NRI.UnmapBuffer(*boneBuf);
        }
        if (metaDst != nullptr)
        {
            context.NRI.UnmapBuffer(*metaBuf);
        }

        mUploadedModel = batchModel;
        mUploadedGhostCount = ghostIdx;
        mUploadedStyle = list.style;
    }

    void GhostDrawPass::Record(CommandContext& context)
    {
        if (mUploadedModel == nullptr || mUploadedGhostCount == 0)
        {
            return;
        }

        context.NRI.CmdSetPipelineLayout(context.commandBuffer, nri::BindPoint::GRAPHICS, *mPipelineLayout);
        context.NRI.CmdSetDescriptorSet(
                context.commandBuffer, {0, mDescriptorSets[context.frameIndex], nri::BindPoint::GRAPHICS});

        if (mUploadedStyle == GhostStyle::Rim || mUploadedStyle == GhostStyle::RimAndWireframe)
        {
            context.NRI.CmdSetPipeline(context.commandBuffer, *mRimPipeline);
            mUploadedModel->DrawGeometryOnly(context.renderData, mUploadedGhostCount, 0);
        }
        if (mUploadedStyle == GhostStyle::Wireframe || mUploadedStyle == GhostStyle::RimAndWireframe)
        {
            context.NRI.CmdSetPipeline(context.commandBuffer, *mWirePipeline);
            mUploadedModel->DrawGeometryOnly(context.renderData, mUploadedGhostCount, 0);
        }
    }

    void GhostDrawPass::Cleanup(RRenderData& renderData)
    {
        if (mRimPipeline != nullptr)
        {
            renderData.NRI.DestroyPipeline(mRimPipeline);
            mRimPipeline = nullptr;
        }
        if (mWirePipeline != nullptr)
        {
            renderData.NRI.DestroyPipeline(mWirePipeline);
            mWirePipeline = nullptr;
        }
        if (mPipelineLayout != nullptr)
        {
            renderData.NRI.DestroyPipelineLayout(mPipelineLayout);
            mPipelineLayout = nullptr;
        }
        mDescriptorSets.clear();
        mDescriptorRanges.clear();
        mUploadedModel = nullptr;
        mUploadedGhostCount = 0;
    }
} // namespace RAnimation
