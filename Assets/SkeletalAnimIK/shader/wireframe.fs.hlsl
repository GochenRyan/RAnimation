#include "NRI.hlsl"

struct Constants
{
    int modelStride;
    int worldPosOffset;
    int pickIDBase;
    int crowdInstanceBase;
    uint selectedPickID;
};

struct PSInput
{
    float3 normal   : TEXCOORD1;
    float2 texCoord : TEXCOORD0;
    nointerpolation uint pickID : TEXCOORD2;
};

struct PSOutput
{
    float4 color : SV_Target0;
    uint   id    : SV_Target1;
};

NRI_ROOT_CONSTANTS(Constants, g_PushConstants, 0, 2);

PSOutput main(PSInput input)
{
    PSOutput output;
    if (input.pickID == 0u)
    {
        // Static environment / terrain / props: muted gray-teal so character intersections stand out
        output.color = float4(0.46f, 0.56f, 0.54f, 1.0f);
    }
    else if (g_PushConstants.selectedPickID != 0u && input.pickID == g_PushConstants.selectedPickID)
    {
        // Selected character: high-contrast cyan wireframe
        output.color = float4(0.08f, 0.96f, 1.0f, 1.0f);
    }
    else
    {
        // Other animated characters: soft lavender-white
        output.color = float4(0.84f, 0.86f, 0.96f, 1.0f);
    }
    output.id = input.pickID;
    return output;
}
