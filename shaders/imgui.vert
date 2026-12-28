#version 450
#extension GL_ARB_separate_shader_objects : enable

layout(location = 0) in vec2 inPosition;
layout(location = 1) in vec2 inUV;
layout(location = 2) in vec4 inColor;

layout(location = 0) out vec2 vUV;
layout(location = 1) out vec4 vColor;

layout(set = 0, binding = 0) uniform Uniforms {
    mat4 mvp;
} u;

void main() {
    vUV = inUV;
    vColor = inColor;
    gl_Position = u.mvp * vec4(inPosition, 0.0, 1.0);
}
