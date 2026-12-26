struct PSInput
{
    float3 viewPos                 : TEXCOORD0;
    float3 viewNormal              : TEXCOORD1;
    nointerpolation float4 color   : COLOR0;
    nointerpolation float4 rim     : TEXCOORD2;
};

struct PSOutput
{
    float4 color : SV_Target0;
    uint   id    : SV_Target1;
};

PSOutput main(PSInput input)
{
    PSOutput output;
    float alpha = saturate(input.color.a * 1.15f);
    output.color = float4(input.color.rgb * 1.15f, alpha);
    output.id = 0u; // SV_Target1 write mask is NONE
    return output;
}
