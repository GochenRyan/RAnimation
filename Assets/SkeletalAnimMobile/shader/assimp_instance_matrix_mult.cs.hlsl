#include "NRI.hlsl"
#include "hybrid_common.hlsli"

struct Constants
{
    uint nodeTransformOffset;
    uint boneMatrixOffset;
    uint modelRootOffset;
    uint numberOfNodes;
    uint numberOfBones;
    uint instanceCount;
    uint nodeParentOffset;
    uint boneTableOffset;
};

NRI_ROOT_CONSTANTS(Constants, g_PushConstants, 0, 2);
NRI_RESOURCE(StructuredBuffer<NodeTransformData>, g_localTrs, t, 0, 0);
NRI_RESOURCE(RWStructuredBuffer<float4x4>, g_boneMatrices, u, 1, 0);
NRI_RESOURCE(StructuredBuffer<int>, g_parentMatrixIndices, t, 0, 1);
NRI_RESOURCE(StructuredBuffer<float4x4>, g_boneOffsets, t, 1, 1);
NRI_RESOURCE(StructuredBuffer<float4x4>, g_modelRootMatrices, t, 2, 1);
NRI_RESOURCE(StructuredBuffer<uint>, g_boneNodeIndices, t, 3, 1);

[numthreads(1, 32, 1)]
void main(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    uint bone = dispatchThreadID.x;
    uint instance = dispatchThreadID.y;

    if (bone >= g_PushConstants.numberOfBones || instance >= g_PushConstants.instanceCount)
    {
        return;
    }

    uint boneIndex = bone + g_PushConstants.numberOfBones * instance + g_PushConstants.boneMatrixOffset;
    uint localNode = g_boneNodeIndices[g_PushConstants.boneTableOffset + bone];
    uint instanceNodeBase = g_PushConstants.nodeTransformOffset + instance * g_PushConstants.numberOfNodes;

    NodeTransformData trs = g_localTrs[instanceNodeBase + localNode];
    float4x4 nodeMatrix = ComposeTRS(trs.translation.xyz, trs.rotation, trs.scale.xyz);

    int parentLocal = g_parentMatrixIndices[g_PushConstants.nodeParentOffset + localNode];
    while (parentLocal >= 0)
    {
        NodeTransformData parentTrs = g_localTrs[instanceNodeBase + (uint)parentLocal];
        nodeMatrix = mul(ComposeTRS(parentTrs.translation.xyz, parentTrs.rotation, parentTrs.scale.xyz), nodeMatrix);
        parentLocal = g_parentMatrixIndices[g_PushConstants.nodeParentOffset + (uint)parentLocal];
    }

    float4x4 modelRootMatrix = g_modelRootMatrices[g_PushConstants.modelRootOffset + instance];
    g_boneMatrices[boneIndex] = mul(mul(modelRootMatrix, nodeMatrix), g_boneOffsets[g_PushConstants.boneTableOffset + bone]);
}
