struct In {
    float4 pos : SV_POSITION;
    float4 uv : TEXCOORD0;
    float3 normalWS : TEXCOORD1;
    float3 positionWS : TEXCOORD3;
};
Texture2D<float4> eyeBlend : register(t0);
SamplerState eyeSampler : register(s0);
cbuffer Lighting : register(b2) {
    float3 lightDirectionWS;
    float attenuation;
};
// Inputs are interpolated vertex normals and linear RGB. RGB writes only.
float4 EyePlus(In i) : SV_Target {
    float4 t = eyeBlend.Sample(eyeSampler, i.uv.xy);
    float nl = saturate(dot(i.normalWS, lightDirectionWS));
    return float4(t.rgb * 2 * (0.2 + 0.8 * (nl * attenuation)), t.a);
}
float4 EyeShadow(In i) : SV_Target {
    return float4(eyeBlend.Sample(eyeSampler, i.uv.xy).rgb, 1);
}
#ifdef TEST
In Screen(uint id : SV_VertexID) {
    float2 uv = float2((id << 1) & 2, id & 2);
    In o;
    o.pos = float4(uv * float2(2,-2) + float2(-1,1), .5, 1);
    o.uv = float4(uv,0,0);
    o.normalWS = float3(0,0,1);
    o.positionWS = o.pos.xyz;
    return o;
}
#endif
