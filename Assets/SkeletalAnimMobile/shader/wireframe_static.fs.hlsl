#include "NRI.hlsl"

struct PSInput
{
    float4 color    : COLOR0;
    float3 normal   : TEXCOORD1;
    float2 texCoord : TEXCOORD0;
    nointerpolation uint pickID : TEXCOORD2;
};

struct PSOutput
{
    float4 color : SV_Target0;
    uint   id    : SV_Target1;
};

PSOutput main(PSInput input)
{
    PSOutput output;
    // Static environment / terrain / props: muted gray-teal so character intersections stand out
    output.color = float4(0.46f, 0.56f, 0.54f, 1.0f);
    output.id = input.pickID;
    return output;
}
