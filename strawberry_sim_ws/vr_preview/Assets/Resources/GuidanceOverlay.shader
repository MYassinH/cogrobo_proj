Shader "Strawberry/GuidanceOverlay"
{
    Properties { _Color ("Color", Color) = (0,1,1,1) }
    SubShader {
        Tags { "Queue"="Overlay" "RenderType"="Transparent" }
        Pass {
            Blend SrcAlpha OneMinusSrcAlpha
            ZWrite Off
            ZTest Always
            Cull Off
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #include "UnityCG.cginc"
            fixed4 _Color;
            struct output { float4 vertex : SV_POSITION; };
            output vert(float4 vertex : POSITION) { output o; o.vertex = UnityObjectToClipPos(vertex); return o; }
            fixed4 frag(output i) : SV_Target { return _Color; }
            ENDCG
        }
    }
}
