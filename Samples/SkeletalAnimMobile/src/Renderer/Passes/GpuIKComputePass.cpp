#include <Renderer/Passes/GpuIKComputePass.h>

#include <cstring>

#include <AnimGraph/AnimGraphInstance.h>
#include <Model/ModelInstance.h>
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
        constexpr uint32_t kGpuIkThreadGroupSize = 32;
    }

    bool GpuIKComputePass::DeclareResources(ResourceContext& context)
    {
        mGpuIkWorkBuffer = context.registry.RegisterSharedBuffer(SceneResourceNames::kGpuIKWorkBuffer,
                                                                 SceneBufferDescs::GpuIKWork(context.budget));
        mNodeParentIndexBuffer = context.registry.RegisterSharedBuffer(SceneResourceNames::kNodeParentIndexBuffer,
                                                                       SceneBufferDescs::NodeParentIndex(context.budget));
        mTRSMatrixBuffer = context.registry.RegisterSharedBuffer(SceneResourceNames::kTRSMatrixBuffer,
                                                                 SceneBufferDescs::TRSMatrix(context.budget));

        mGpuIkWorkView = context.registry.RegisterSharedView(SceneResourceNames::kGpuIKWorkBufferView,
                                                             mGpuIkWorkBuffer,
                                                             nri::BufferViewType::SHADER_RESOURCE);
        mNodeParentIndexView = context.registry.RegisterSharedView(SceneResourceNames::kNodeParentIndexBufferView,
                                                                   mNodeParentIndexBuffer,
                                                                   nri::BufferViewType::SHADER_RESOURCE);
        mTRSMatrixStorageView = context.registry.RegisterSharedView(SceneResourceNames::kTRSMatrixStorageView,
                                                                    mTRSMatrixBuffer,
                                                                    nri::BufferViewType::SHADER_RESOURCE_STORAGE);

        return mGpuIkWorkBuffer.IsValid() && mNodeParentIndexBuffer.IsValid() && mTRSMatrixBuffer.IsValid() &&
               mGpuIkWorkView.IsValid() && mNodeParentIndexView.IsValid() && mTRSMatrixStorageView.IsValid();
    }

    bool GpuIKComputePass::CreatePipeline(RenderContext& context)
    {
        mDescriptorRanges0 = {
                {0, 1, nri::DescriptorType::STRUCTURED_BUFFER, nri::StageBits::COMPUTE_SHADER},         // g_IkWorks
                {1, 1, nri::DescriptorType::STRUCTURED_BUFFER, nri::StageBits::COMPUTE_SHADER},         // g_parentMatrixIndices
                {2, 1, nri::DescriptorType::STORAGE_STRUCTURED_BUFFER, nri::StageBits::COMPUTE_SHADER}, // g_localTrs
        };

        nri::DescriptorSetDesc setDescs[] = {
                {0, mDescriptorRanges0.data(), static_cast<uint32_t>(mDescriptorRanges0.size())},
        };

        nri::RootConstantDesc rootConstantDesc = {};
        rootConstantDesc.registerIndex = 0;
        rootConstantDesc.shaderStages = nri::StageBits::COMPUTE_SHADER;
        rootConstantDesc.size = sizeof(PushConstants);

        nri::PipelineLayoutDesc layoutDesc = {};
        layoutDesc.rootConstantNum = 1;
        layoutDesc.rootConstants = &rootConstantDesc;
        layoutDesc.rootRegisterSpace = 2;
        layoutDesc.descriptorSetNum = helper::GetCountOf(setDescs);
        layoutDesc.descriptorSets = setDescs;
        layoutDesc.shaderStages = nri::StageBits::COMPUTE_SHADER;
        NRI_ABORT_ON_FAILURE(context.NRI.CreatePipelineLayout(context.device, layoutDesc, mPipelineLayout));

        const nri::DeviceDesc& deviceDesc = context.NRI.GetDeviceDesc(context.device);
        utils::ShaderCodeStorage shaderCodeStorage;
        nri::ShaderDesc shader = utils::LoadShader(deviceDesc.graphicsAPI,
                                                   SHADER_SRC_DIR "/SkeletalAnimIK/gpu_ik.cs",
                                                   shaderCodeStorage);

        nri::ComputePipelineDesc pipelineDesc = {};
        pipelineDesc.pipelineLayout = mPipelineLayout;
        pipelineDesc.shader = shader;
        NRI_ABORT_ON_FAILURE(context.NRI.CreateComputePipeline(context.device, pipelineDesc, mPipeline));
        return true;
    }

    DescriptorPoolRequirements GpuIKComputePass::GetDescriptorPoolRequirements(uint32_t queuedFrameNum) const
    {
        DescriptorPoolRequirements req = {};
        req.descriptorSetMaxNum = queuedFrameNum;
        req.structuredBufferMaxNum = queuedFrameNum * 2;
        req.storageStructuredBufferMaxNum = queuedFrameNum;
        return req;
    }

    bool GpuIKComputePass::CreateDescriptors(FrameContext& context)
    {
        mDescriptorSets.assign(context.queuedFrameNum, nullptr);
        for (uint32_t frameIndex = 0; frameIndex < context.queuedFrameNum; ++frameIndex)
        {
            NRI_ABORT_ON_FAILURE(context.NRI.AllocateDescriptorSets(
                    context.descriptorPool, *mPipelineLayout, 0, &mDescriptorSets[frameIndex], 1, 0));

            nri::Descriptor* descriptors[] = {
                    context.registry.GetView(mGpuIkWorkView, frameIndex),
                    context.registry.GetView(mNodeParentIndexView, frameIndex),
                    context.registry.GetView(mTRSMatrixStorageView, frameIndex),
            };
            nri::UpdateDescriptorRangeDesc ranges[] = {
                    {mDescriptorSets[frameIndex], 0, 0, &descriptors[0], 1},
                    {mDescriptorSets[frameIndex], 1, 0, &descriptors[1], 1},
                    {mDescriptorSets[frameIndex], 2, 0, &descriptors[2], 1},
            };
            context.NRI.UpdateDescriptorRanges(ranges, helper::GetCountOf(ranges));
        }
        return true;
    }

    void GpuIKComputePass::DeclareAccess(RegistryAccessBuilder& builder) const
    {
        builder.Use(mTRSMatrixBuffer, nri::AccessBits::SHADER_RESOURCE_STORAGE, nri::StageBits::COMPUTE_SHADER);
    }

    void GpuIKComputePass::Upload(FrameContext& context)
    {
        mIkWorks.clear();
        if (context.sceneFrame == nullptr || context.sceneFrame->animatedGroups == nullptr)
        {
            return;
        }

        const uint64_t maxWorks = context.renderData.rdResourceBudget.maxWorldMatrices;
        for (const AnimatedGroup& group : *context.sceneFrame->animatedGroups)
        {
            if (group.isTracks)
            {
                continue;
            }
            const uint32_t count = static_cast<uint32_t>(group.instances.size());
            for (uint32_t u = 0; u < count; ++u)
            {
                const std::shared_ptr<ModelInstance>& inst = group.instances[u];
                if (!inst || inst->IsCpuAuthoritative())
                {
                    continue;
                }
                AnimGraphInstance* graph = inst->GetGraph();
                if (graph == nullptr || !graph->Usable() || !graph->Work().hasGpuIk)
                {
                    continue;
                }
                if (mIkWorks.size() >= maxWorks)
                {
                    break;
                }
                GpuIKInstanceWork w = graph->Work().gpuIk;
                w.outputBase = group.gpu.nodeTransformOffset + u * group.gpu.numberOfNodes;
                w.nodeCount = group.gpu.numberOfNodes;
                w.nodeParentOffset = group.gpu.nodeParentOffset;
                mIkWorks.push_back(w);
            }
        }

        if (mIkWorks.empty())
        {
            return;
        }

        const uint32_t frameIndex = context.renderData.queuedFrameIndex;
        const size_t bytes = mIkWorks.size() * sizeof(GpuIKInstanceWork);
        nri::Buffer* buffer = context.registry.GetBuffer(mGpuIkWorkBuffer);
        const uint64_t offset = context.registry.GetOffsetForFrame(mGpuIkWorkBuffer, frameIndex);
        void* dst = context.NRI.MapBuffer(*buffer, offset, bytes);
        std::memcpy(dst, mIkWorks.data(), bytes);
        context.NRI.UnmapBuffer(*buffer);
        context.renderData.rdResourceBudgetUsage.uploadBytes += bytes;
    }

    void GpuIKComputePass::Record(CommandContext& context)
    {
        if (mIkWorks.empty())
        {
            return;
        }
        context.NRI.CmdSetPipelineLayout(context.commandBuffer, nri::BindPoint::COMPUTE, *mPipelineLayout);
        context.NRI.CmdSetPipeline(context.commandBuffer, *mPipeline);
        context.NRI.CmdSetDescriptorSet(context.commandBuffer, {0, mDescriptorSets[context.frameIndex], nri::BindPoint::COMPUTE});

        PushConstants push = {};
        push.workCount = static_cast<uint32_t>(mIkWorks.size());
        context.NRI.CmdSetRootConstants(context.commandBuffer, {0, &push, sizeof(push), 0, nri::BindPoint::COMPUTE});

        const uint32_t groups = (push.workCount + kGpuIkThreadGroupSize - 1u) / kGpuIkThreadGroupSize;
        context.NRI.CmdDispatch(context.commandBuffer, {groups, 1, 1});
    }

    void GpuIKComputePass::Cleanup(RRenderData& renderData)
    {
        if (mPipeline != nullptr)
        {
            renderData.NRI.DestroyPipeline(mPipeline);
            mPipeline = nullptr;
        }
        if (mPipelineLayout != nullptr)
        {
            renderData.NRI.DestroyPipelineLayout(mPipelineLayout);
            mPipelineLayout = nullptr;
        }
        mDescriptorSets.clear();
    }
} // namespace RAnimation
