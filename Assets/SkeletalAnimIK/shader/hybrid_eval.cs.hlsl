#include "NRI.hlsl"
#include "hybrid_common.hlsli"

// The one pose-evaluation kernel shared by all tiers:
//   thread group = one Work record (a character, an NPC or an active crowd track), thread = node.
//   Each term is either a row-interpolated sample of the baked TRS texture or a CPU-uploaded slot pose;
//   terms are blended with a flattened weighted nlerp and written as local TRS (NodeTransformData) so
//   downstream GpuIKComputePass and BoneMatrixComputePass consume local TRS directly without matrix decomposition.

struct Constants
{
    uint workBase;  // first Work of this dispatch
    uint nodeCount; // nodes per instance of this model
    uint flags;     // HYBRID_FLAG_INTERPOLATE
    uint _pad;
};

NRI_ROOT_CONSTANTS(Constants, g_PushConstants, 0, 2);

NRI_RESOURCE(StructuredBuffer<HybridWork>, g_Works, t, 0, 0);
NRI_RESOURCE(StructuredBuffer<HybridTerm>, g_Terms, t, 1, 0);
NRI_RESOURCE(StructuredBuffer<NodeTransformData>, g_Slots, t, 2, 0);
NRI_RESOURCE(RWStructuredBuffer<NodeTransformData>, g_localTrs, u, 3, 0);
NRI_RESOURCE(StructuredBuffer<float>, g_Masks, t, 4, 0);

NRI_RESOURCE(Texture2D<float4>, g_TrsTex, t, 0, 1);
NRI_RESOURCE(StructuredBuffer<TrsClipRecord>, g_ClipTable, t, 1, 1);

float4 HybridQuatConj(float4 q)
{
    return float4(-q.xyz, q.w);
}

float4 HybridQuatMul(float4 a, float4 b)
{
    return float4(
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

float4 HybridQuatSlerp(float4 a, float4 b, float t)
{
    float d = dot(a, b);
    if (d < 0.0f) { b = -b; d = -d; }
    if (d > 0.9995f) return normalize(lerp(a, b, t));
    float theta = acos(clamp(d, -1.0f, 1.0f));
    float sinT = sin(theta);
    return normalize((sin((1.0f - t) * theta) * a + sin(t * theta) * b) / sinT);
}

[numthreads(64, 1, 1)]
void main(uint3 groupId : SV_GroupID, uint3 groupThreadId : SV_GroupThreadID)
{
    HybridWork work = g_Works[g_PushConstants.workBase + groupId.x];
    const bool interpolate = (g_PushConstants.flags & HYBRID_FLAG_INTERPOLATE) != 0u;

    for (uint node = groupThreadId.x; node < g_PushConstants.nodeCount; node += 64u)
    {
        float3 T = 0.0f;
        float4 R = 0.0f;
        float3 S = 0.0f;
        float4 reference = float4(0.0f, 0.0f, 0.0f, 1.0f);
        float wsum = 0.0f;
        bool first = true;

        float3 addT = 0.0f;
        float4 addR = 0.0f;
        float3 addS = 0.0f;
        float4 addRefQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        float wsumAdd = 0.0f;
        bool firstAdd = true;

        float3 refT = 0.0f;
        float4 refR = 0.0f;
        float3 refS = 0.0f;
        float4 refRefQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        float wsumRef = 0.0f;
        bool firstRef = true;

        for (uint i = 0; i < work.termCount; ++i)
        {
            HybridTerm term = g_Terms[work.firstTerm + i];
            Trs v;
            const uint idx = term.kindAndIndex & HYBRID_TERM_INDEX_MASK;
            if ((term.kindAndIndex & HYBRID_TERM_SLOT_BIT) != 0u)
            {
                v = LoadSlot(g_Slots, idx, node);
            }
            else
            {
                v = SampleTrs(g_TrsTex, g_ClipTable[idx], node, term.timeSec, interpolate);
            }

            float w = term.weight;
            if (term.maskRow != 0u)
            {
                w *= g_Masks[term.maskRow - 1u + node];
            }

            if ((term.kindAndIndex & HYBRID_TERM_ADD_BIT) != 0u)
            {
                if (firstAdd) { addRefQ = v.r; firstAdd = false; }
                addT += v.t * w;
                addS += v.s * w;
                addR += AlignHemisphere(addRefQ, v.r) * w;
                wsumAdd += w;
            }
            else if ((term.kindAndIndex & HYBRID_TERM_REF_BIT) != 0u)
            {
                if (firstRef) { refRefQ = v.r; firstRef = false; }
                refT += v.t * w;
                refS += v.s * w;
                refR += AlignHemisphere(refRefQ, v.r) * w;
                wsumRef += w;
            }
            else
            {
                if (first) { reference = v.r; first = false; }
                T += v.t * w;
                S += v.s * w;
                R += AlignHemisphere(reference, v.r) * w;
                wsum += w;
            }
        }

        if (first || wsum <= 0.0f)
        {
            // No terms (or every term masked out): identity so a broken Work is visible rather than garbage.
            T = 0.0f;
            S = 1.0f;
            R = float4(0.0f, 0.0f, 0.0f, 1.0f);
        }
        else
        {
            T /= wsum;
            S /= wsum;
            R = normalize(R);
        }

        // Local-space AdditiveBlend (Decision A): out = Base + Alpha * (Add - Ref)
        if (!firstAdd && wsumAdd > 1e-4f)
        {
            addT /= wsumAdd;
            addS /= wsumAdd;
            addR = normalize(addR);

            if (!firstRef && wsumRef > 1e-4f)
            {
                refT /= wsumRef;
                refS /= wsumRef;
                refR = normalize(refR);
            }
            else
            {
                refT = 0.0f;
                refS = 1.0f;
                refR = float4(0.0f, 0.0f, 0.0f, 1.0f);
            }

            float alpha = clamp(wsumAdd, 0.0f, 1.0f);
            T += (addT - refT) * alpha;
            S *= lerp(float3(1.0f, 1.0f, 1.0f), addS / max(refS, float3(1e-4f, 1e-4f, 1e-4f)), alpha);
            float4 deltaR = normalize(HybridQuatMul(HybridQuatConj(refR), addR));
            if (deltaR.w < 0.0f) deltaR = -deltaR;
            float4 scaledDelta = HybridQuatSlerp(float4(0.0f, 0.0f, 0.0f, 1.0f), deltaR, alpha);
            R = normalize(HybridQuatMul(R, scaledDelta));
        }

        NodeTransformData outTrs;
        outTrs.translation = float4(T, 0.0f);
        outTrs.scale = float4(S, 0.0f);
        outTrs.rotation = R;
        g_localTrs[work.outputBase + node] = outTrs;
    }
}
