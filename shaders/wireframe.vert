#version 450
#extension GL_ARB_separate_shader_objects : enable

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inColor;

layout(location = 0) out vec4 vColor;

layout(set = 0, binding = 0) uniform Uniforms {
    mat4 mvp;
} u;

void main() {
    gl_Position = u.mvp * vec4(inPosition, 1.0);
    vColor = inColor;
}