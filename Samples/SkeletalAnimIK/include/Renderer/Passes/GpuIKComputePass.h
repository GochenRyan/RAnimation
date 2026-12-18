#pragma once

#include <vector>

#include <IK/IKTypes.h>
#include <Renderer/IRenderPass.h>

namespace RAnimation
{
    // Post-blend GPU IK compute pass for B-tier instances (Decisions 1A, 3A, 6A).
    // Runs right between HybridEvalComputePass and BoneMatrixComputePass, modifying g_localTrs in place
    // for B-tier instances that have active TwoBone / Aim / Twist commands while keeping illegalCpuPose == 0.
    class GpuIKComputePass : public IRenderPass
    {
    public:
        const char* GetName() const override { return "GpuIKComputePass"; }
        RenderPassPhase GetPhase() const override { return RenderPassPhase::Compute; }

        bool DeclareResources(ResourceContext& context) override;
        bool CreatePipeline(RenderContext& context) override;
        DescriptorPoolRequirements GetDescriptorPoolRequirements(uint32_t queuedFrameNum) const override;
        bool CreateDescriptors(FrameContext& context) override;
        void DeclareAccess(RegistryAccessBuilder& builder) const override;
        void Upload(FrameContext& context) override;
        void Record(CommandContext& context) override;
        void Cleanup(RRenderData& renderData) override;

    private:
        struct PushConstants
        {
            uint32_t workCount = 0;
            uint32_t _pad0 = 0;
            uint32_t _pad1 = 0;
            uint32_t _pad2 = 0;
        };

        nri::PipelineLayout* mPipelineLayout = nullptr;
        nri::Pipeline* mPipeline = nullptr;
        std::vector<nri::DescriptorRangeDesc> mDescriptorRanges0;
        std::vector<nri::DescriptorSet*> mDescriptorSets;

        BufferHandle mGpuIkWorkBuffer{};
        BufferHandle mNodeParentIndexBuffer{};
        BufferHandle mTRSMatrixBuffer{};

        BufferViewHandle mGpuIkWorkView{};
        BufferViewHandle mNodeParentIndexView{};
        BufferViewHandle mTRSMatrixStorageView{};

        std::vector<GpuIKInstanceWork> mIkWorks;
    };
} // namespace RAnimation
