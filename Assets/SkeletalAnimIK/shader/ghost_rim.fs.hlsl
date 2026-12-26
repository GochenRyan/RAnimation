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
    float3 N = normalize(input.viewNormal);
    float3 V = normalize(-input.viewPos);
    float ndotv = saturate(abs(dot(N, V)));
    float rimPow = max(0.5f, input.rim.x);
    float rim = pow(1.0f - ndotv, rimPow);
    float fill = saturate(input.rim.y);

    // Subtle view-space directional shading so limb volume & bends read clearly inside the silhouette.
    float3 lightDir = normalize(float3(0.42f, 0.68f, 0.60f));
    float lambert = 0.55f + 0.45f * saturate(dot(N, lightDir));

    float3 rgb = input.color.rgb * (lambert * 0.88f + rim * 1.40f) + (rim * rim) * 0.22f;
    float alpha = saturate(input.color.a * (fill + (1.0f - fill) * saturate(rim * 1.40f)));

    PSOutput output;
    output.color = float4(rgb, alpha);
    output.id = 0u; // SV_Target1 write mask is NONE
    return output;
}
