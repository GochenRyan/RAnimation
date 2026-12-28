#pragma once
#include <string>
#include <vector>

#include <AnimGraph/GraphDesc.h>

namespace RAnimation
{
    class AnimGraphInstance;

    // Hybrid execution plan: splits a graph into a CPU half and a GPU half. Root is always on the GPU; the
    // GPU property propagates upstream along inputs and stops at nodes that cannot run on the GPU or carry
    // bForceCpu; such a node and its whole upstream run on the CPU. Every CPU -> GPU edge on the cut is an
    // upload slot (one slot per CPU producer, even with several consumers).
    enum class NodeSide
    {
        Cpu,
        Gpu
    };

    struct SeamEdge
    {
        int FromNodeId = 0; // CPU side (produces the pose)
        int ToNodeId = 0;   // GPU side (consumes it)
        std::string ToPin;
        int SlotIndex = 0;  // upload slot, local to the instance
    };

    struct ExecPlan
    {
        std::vector<NodeSide> Sides;  // per GraphDesc node
        std::vector<SeamEdge> Seams;  // sorted by SlotIndex
        std::vector<int> CpuNodeIds;
        std::vector<int> GpuNodeIds;
        std::vector<int> SlotSourceNodeIds; // slot s is produced by node SlotSourceNodeIds[s]
        int NumUploadSlots = 0;
        bool bAllCpu = false;
        bool bAllGpu = false;
        std::string Summary;

        int SlotOf(int cpuNodeId) const
        {
            for (size_t s = 0; s < SlotSourceNodeIds.size(); ++s)
            {
                if (SlotSourceNodeIds[s] == cpuNodeId)
                {
                    return static_cast<int>(s);
                }
            }
            return -1;
        }
    };

    ExecPlan AnalyzeExecPlan(const GraphDesc& desc);

    // One flattened GPU term: a CPU node on the cut becomes "slot s", a ClipPlayer becomes "clip c".
    struct HybridSample
    {
        bool bExternal = false; // true = upload slot (CPU result), false = TRS texture (Index == -1 => bind-pose ref slot)
        int Index = 0;          // slot index or clip index
        float Weight = 0.0f;
        float TimeSec = 0.0f;   // texture terms: wrapped/clamped clip time
        int MaskRow = -1;       // row of per-node factors in the mask table (-1 = none); see LayeredBlend
        uint8_t Channel = 0;    // 0 = Base, 1 = Additive, 2 = Additive Ref
    };

    class AnimNode;

    // IK node visited while flattening a B-tier GPU graph, with its accumulated branch weight (Decision 3A).
    struct GpuIKNodeVisit
    {
        const AnimNode* node = nullptr;
        float weight = 0.0f;
    };

    // Flattens the GPU half from Root using the baked nodes' current state (ClipPlayer::Time, blend
    // params). Root is always GPU, so an all-CPU graph flattens to the single term {slot 0, weight 1}.
    // LayeredBlend nodes add rows of per-node factors to outMaskRows (nodeCount floats each, products
    // along the path); terms under them reference their row.
    bool BuildHybridSamples(const AnimGraphInstance& instance,
                            std::vector<HybridSample>& out,
                            std::vector<float>& outMaskRows,
                            std::string& outError,
                            std::vector<GpuIKNodeVisit>* outIkVisits = nullptr);

    // Merge terms with the same source and mask row, drop zero weights. No normalisation: Flatten already
    // conserves weight (LayeredBlend splits the parent row into complementary rows, so every node sums to
    // the same total, 1). The kernel and the verify mirror still divide by the per-node sum as a safety net
    // for what Flatten drops (pruned branches, unconnected BlendSpace2D samples) and rounding.
    void NormalizeHybrid(std::vector<HybridSample>& samples);

    // The kernel's per-Work capacity is fixed (kMaxTermsPerWork, kMaxSlotsPerWork); graphs beyond it are
    // rejected with a message rather than silently truncated.
    bool CheckHybridLimits(const ExecPlan& plan,
                           const std::vector<HybridSample>& work,
                           int maxTerms,
                           int maxSlots,
                           std::string& outError,
                           int maskRowCount = 0,
                           int maxMaskRows = 0);
} // namespace RAnimation
