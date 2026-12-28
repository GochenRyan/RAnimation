#pragma once

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include <Renderer/IRenderPass.h>
#include <Tools/GhostReplayTypes.h>

namespace RAnimation
{
    class Model;

    // Draws multi-frame character ghosts (Fresnel Rim translucent mesh and/or colored wireframe)
    // inside RenderPassPhase::Scene, after opaque skinned meshes and before gizmos/outlines.
    // Depth-tested (reversed-Z GREATER_EQUAL) without depth writes; SV_Target1 (pick ID) write mask
    // is disabled so ghosts never alter viewport picking or trigger OutlinePass seams.
    class GhostDrawPass : public IRenderPass
    {
    public:
        const char* GetName() const override { return "GhostDrawPass"; }
        RenderPassPhase GetPhase() const override { return RenderPassPhase::Scene; }

        bool DeclareResources(ResourceContext& context) override;
        bool CreatePipeline(RenderContext& context) override;
        DescriptorPoolRequirements GetDescriptorPoolRequirements(uint32_t queuedFrameNum) const override;
        bool CreateDescriptors(FrameContext& context) override;
        void Upload(FrameContext& context) override;
        void Record(CommandContext& context) override;
        void Cleanup(RRenderData& renderData) override;

    private:
        struct GhostMetaGpu
        {
            uint32_t boneOffset = 0;
            uint32_t _pad0 = 0;
            uint32_t _pad1 = 0;
            uint32_t _pad2 = 0;
            glm::vec4 color = glm::vec4(0.2f, 0.8f, 1.0f, 0.5f);
            glm::vec4 rimParams = glm::vec4(2.2f, 0.16f, 0.0f, 0.0f);
        };
        static_assert(sizeof(GhostMetaGpu) == 48, "GhostMetaGpu must match HLSL GhostMeta");

        static constexpr uint32_t kMaxGhosts = GhostRenderList::kMaxGhosts;
        static constexpr uint32_t kMaxBonesPerGhost = GhostRenderList::kMaxBonesPerGhost;
        static constexpr uint32_t kMaxGhostMatrices = kMaxGhosts * kMaxBonesPerGhost;

        nri::PipelineLayout* mPipelineLayout = nullptr;
        nri::Pipeline* mRimPipeline = nullptr;
        nri::Pipeline* mWirePipeline = nullptr;
        std::vector<nri::DescriptorRangeDesc> mDescriptorRanges;
        std::vector<nri::DescriptorSet*> mDescriptorSets;

        BufferHandle mCameraBuffer{};
        BufferViewHandle mCameraView{};
        BufferHandle mGhostBoneBuffer{};
        BufferViewHandle mGhostBoneView{};
        BufferHandle mGhostMetaBuffer{};
        BufferViewHandle mGhostMetaView{};

        const Model* mUploadedModel = nullptr;
        uint32_t mUploadedGhostCount = 0;
        GhostStyle mUploadedStyle = GhostStyle::Rim;
    };
} // namespace RAnimation
