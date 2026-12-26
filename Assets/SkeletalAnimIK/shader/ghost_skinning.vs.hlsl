#include "NRI.hlsl"

struct CameraBuffer
{
    float4x4 view;
    float4x4 proj;
};

struct GhostMeta
{
    uint boneOffset;
    uint _pad0;
    uint _pad1;
    uint _pad2;
    float4 color;     // rgb + overall alpha
    float4 rimParams; // x = rimPower, y = fillAlpha, z = 0, w = 0
};

struct VSInput
{
    float3 position : POSITION;
    float4 color    : COLOR0;
    float3 normal   : NORMAL;
    float2 texCoord : TEXCOORD0;
    uint4 boneIDs   : BLENDINDICES;
    float4 weights  : BLENDWEIGHT;
};

struct VSOutput
{
    float4 position                : SV_Position;
    float3 viewPos                 : TEXCOORD0;
    float3 viewNormal              : TEXCOORD1;
    nointerpolation float4 color   : COLOR0;
    nointerpolation float4 rim     : TEXCOORD2;
};

NRI_RESOURCE(ConstantBuffer<CameraBuffer>, g_Camera, b, 0, 0);
NRI_RESOURCE(StructuredBuffer<float4x4>, g_GhostBoneMatrices, t, 1, 0);
NRI_RESOURCE(StructuredBuffer<GhostMeta>, g_GhostMetas, t, 2, 0);

VSOutput main(VSInput input, NRI_DECLARE_DRAW_PARAMETERS)
{
    VSOutput output;

    GhostMeta meta = g_GhostMetas[NRI_INSTANCE_ID];
    uint base = meta.boneOffset;

    float4x4 skinMat =
        input.weights.x * g_GhostBoneMatrices[base + input.boneIDs.x] +
        input.weights.y * g_GhostBoneMatrices[base + input.boneIDs.y] +
        input.weights.z * g_GhostBoneMatrices[base + input.boneIDs.z] +
        input.weights.w * g_GhostBoneMatrices[base + input.boneIDs.w];

    float4 worldPos = mul(skinMat, float4(input.position, 1.0f));
    float3 worldNorm = mul((float3x3)skinMat, input.normal);
    float4 vPos = mul(g_Camera.view, worldPos);

    output.position = mul(g_Camera.proj, vPos);
    output.viewPos = vPos.xyz;
    output.viewNormal = mul((float3x3)g_Camera.view, worldNorm);
    output.color = meta.color;
    output.rim = meta.rimParams;

    return output;
}
