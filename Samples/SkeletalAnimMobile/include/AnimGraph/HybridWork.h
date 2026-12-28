#pragma once

#include <cstdint>
#include <vector>

#include <AnimGraph/Pose.h>
#include <IK/IKTypes.h>

namespace RAnimation
{
    // ---- GPU layouts (mirrored by hybrid_common.hlsli) ---------------------------------------------------

    // One blend term of a Work record. bit31 of kindAndIndex selects the source:
    //   0 -> baked TRS texture, low bits = clip index, timeSec = clip time (already wrapped/clamped by the CPU)
    //   1 -> upload slot, low bits = absolute element index of the slot's node 0 in the slot buffer
    //   maskRow: 0 = no mask; otherwise 1 + the absolute float offset of this term's per-node factor row in
    //   the mask buffer (nodeCount floats, multiplied into weight per node; the kernel renormalises per node)
    struct HybridTerm
    {
        uint32_t kindAndIndex = 0;
        float timeSec = 0.0f;
        float weight = 0.0f;
        uint32_t maskRow = 0;
    };
    static_assert(sizeof(HybridTerm) == 16, "HybridTerm must match the HLSL layout");

    // One thread group's worth of work: blend termCount terms and write nodeCount local matrices starting at
    // outputBase in the TRSMatrix buffer.
    struct HybridWork
    {
        uint32_t firstTerm = 0;
        uint32_t termCount = 0;
        uint32_t outputBase = 0;
        uint32_t _pad = 0;
    };
    static_assert(sizeof(HybridWork) == 16, "HybridWork must match the HLSL layout");

    constexpr uint32_t kHybridTermSlotBit = 0x80000000u;
    constexpr uint32_t kHybridTermAddBit  = 0x40000000u;
    constexpr uint32_t kHybridTermRefBit  = 0x20000000u;
    constexpr uint32_t kHybridTermIndexMask = 0x1FFFFFFFu;
    constexpr uint32_t kMaxTermsPerWork = 16;   // buffer capacity per Work; the editor refuses graphs beyond it
    constexpr uint32_t kMaxSlotsPerWork = 4;    // CPU->GPU seams per instance
    constexpr uint32_t kMaxMaskRowsPerWork = 8; // LayeredBlend factor rows per instance (2 per layered node on a path)

    // ---- CPU side ----------------------------------------------------------------------------------------

    struct HybridTermCpu
    {
        bool bSlot = false;   // true = upload slot (index is the LOCAL slot 0..slotCount-1), false = clip
        uint32_t index = 0;
        float timeSec = 0.0f;
        float weight = 0.0f;
        int maskRow = -1;     // LOCAL row in HybridWorkCpu::maskRows, -1 = none
        uint8_t channel = 0;  // 0 = Base, 1 = Additive, 2 = Additive Ref
    };

    // What one instance hands to the renderer each frame: the terms plus the CPU-evaluated slot poses
    // (slot i occupies [i * nodeCount, (i + 1) * nodeCount) of slotData). The renderer assigns the absolute
    // slot element bases when it packs the frame.
    struct HybridWorkCpu
    {
        std::vector<HybridTermCpu> terms;
        std::vector<Transform> slotData;
        std::vector<float> maskRows; // row r occupies [r * nodeCount, (r + 1) * nodeCount)
        uint32_t slotCount = 0;
        uint32_t maskRowCount = 0;
        uint32_t nodeCount = 0;
        bool hasGpuIk = false;
        GpuIKInstanceWork gpuIk{};

        void Clear()
        {
            terms.clear();
            slotData.clear();
            maskRows.clear();
            slotCount = 0;
            maskRowCount = 0;
            hasGpuIk = false;
            gpuIk = GpuIKInstanceWork{};
        }

        Transform* AllocateSlot()
        {
            const size_t base = slotData.size();
            slotData.resize(base + nodeCount);
            ++slotCount;
            return slotData.data() + base;
        }
    };
} // namespace RAnimation
