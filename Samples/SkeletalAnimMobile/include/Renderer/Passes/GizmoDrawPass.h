#pragma once

#include <vector>

#include <glm/glm.hpp>

#include <Renderer/IRenderPass.h>

namespace RAnimation
{
    // Draws a small X/Y/Z axis gizmo (line list) and scene/X-Ray debug lines inside the scene MRT pass.
    // Depth-tested (or ALWAYS for X-Ray) without depth writes; SV_Target1 (pick ID) write mask is disabled
    // so debug/X-Ray lines never overwrite a selected character's pick ID or trigger OutlinePass seams.
    class GizmoDrawPass : public IRenderPass
    {
    public:
        const char* GetName() const override { return "GizmoDrawPass"; }
        RenderPassPhase GetPhase() const override { return RenderPassPhase::Scene; }

        bool DeclareResources(ResourceContext& context) override;
        bool CreatePipeline(RenderContext& context) override;
        DescriptorPoolRequirements GetDescriptorPoolRequirements(uint32_t queuedFrameNum) const override;
        bool CreateDescriptors(FrameContext& context) override;
        void Upload(FrameContext& context) override;
        void Record(CommandContext& context) override;
        void Cleanup(RRenderData& renderData) override;

    private:
        struct GizmoVertex
        {
            glm::vec3 position = glm::vec3(0.0f);
            glm::vec3 color = glm::vec3(1.0f);
        };

        static constexpr uint32_t kVerticesPerGizmo = 6; // 3 axis lines
        // Axis gizmo + the scene's per-frame DebugLineList (collision shapes / bounds), plus dedicated
        // X-Ray headroom so dense collision debug lines never starve 3D skeleton / joint-limit overlays.
        static constexpr uint32_t kMaxDepthTestedVertices = (1u << 17) + kVerticesPerGizmo;
        static constexpr uint32_t kMaxXRayVertices = (1u << 14);
        static constexpr uint32_t kMaxVertices = kMaxDepthTestedVertices + kMaxXRayVertices;
        static constexpr float kAxisLength = 0.6f;

        nri::PipelineLayout* mPipelineLayout = nullptr;
        nri::Pipeline* mPipeline = nullptr;
        nri::Pipeline* mXRayPipeline = nullptr; // Depth-test ALWAYS (for 3D skeleton & Swing/Twist limits)
        std::vector<nri::DescriptorRangeDesc> mBufferRanges;
        std::vector<nri::DescriptorSet*> mDescriptorSets;

        BufferHandle mCameraBuffer{};
        BufferViewHandle mCameraView{};
        BufferHandle mVertexBuffer{};

        std::vector<GizmoVertex> mVertices;
        uint32_t mVertexCount = 0;
        uint32_t mXRayVertexCount = 0;
    };
} // namespace RAnimation
