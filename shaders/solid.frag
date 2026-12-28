#version 450
#extension GL_ARB_separate_shader_objects : enable

layout(location = 0) in vec4 vColor;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in float vDist;

layout(location = 0) out vec4 outColor;

void main() {
    vec3 N = normalize(vNormal);
    vec3 L = normalize(vec3(0.45, 0.85, 0.35));   // key light
    vec3 V = normalize(vec3(0.30, 0.35, 1.0));    // approx view dir
    vec3 H = normalize(L + V);

    float diff = max(dot(N, L), 0.0);
    float fill = max(dot(N, normalize(vec3(-0.5, 0.2, -0.6))), 0.0) * 0.20;
    float spec = pow(max(dot(N, H), 0.0), 48.0) * 0.55;   // Blinn-Phong highlight
    float rim  = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.15;

    vec3 col = vColor.rgb * (0.28 + 0.72 * diff + fill) + vec3(spec) + vColor.rgb * rim;

    // distance fog toward the background color for depth
    float fog = clamp((vDist - 16.0) / 44.0, 0.0, 0.75);
    col = mix(col, vec3(0.10, 0.11, 0.14), fog);

    outColor = vec4(col, vColor.a);
}