#include "PhysicsViewer/Camera.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include <cmath>

Camera::Camera() {
    m_target = glm::vec3(0.0f, 1.0f, 0.0f);
    m_distance = 10.0f;
    m_yaw = 0.7f;
    m_pitch = 0.5f;
    m_up = glm::vec3(0.0f, 1.0f, 0.0f);
    float r = m_distance;
    m_position = m_target + glm::vec3(r * std::cos(m_pitch) * std::sin(m_yaw),
                                     r * std::sin(m_pitch),
                                     r * std::cos(m_pitch) * std::cos(m_yaw));
}

void Camera::Update(float /*dt*/) {}

void Camera::HandleInput(float dx, float dy, float dz, bool fly) {
    if (fly) {
        FreeFly(dx, dy, dz);
    } else {
        if (dz != 0.0f) Zoom(dz);
        Orbit(dx, dy);
    }
}

void Camera::Orbit(float dx, float dy) {
    m_yaw += dx;
    m_pitch += dy;
    m_pitch = glm::clamp(m_pitch, -1.55f, 1.55f);

    float r = m_distance;
    m_position = m_target + glm::vec3(r * std::cos(m_pitch) * std::sin(m_yaw),
                                     r * std::sin(m_pitch),
                                     r * std::cos(m_pitch) * std::cos(m_yaw));
}

void Camera::FreeFly(float dx, float dy, float dz) {
    glm::vec3 fwd = glm::normalize(m_target - m_position);
    glm::vec3 right = glm::normalize(glm::cross(fwd, m_up));
    glm::vec3 up = m_up;
    glm::vec3 delta = fwd * dx + right * dy + up * dz;
    m_position += delta;
    m_target += delta;
}

void Camera::Focus(const glm::vec3 &target, float distance) {
    m_target = target;
    if (distance > 0.0f) m_distance = distance;
    Orbit(0.0f, 0.0f);
}

void Camera::Zoom(float dz) {
    m_distance = glm::clamp(m_distance - dz, 0.2f, 500.0f);
    Orbit(0.0f, 0.0f);
}

glm::mat4 Camera::ViewMatrix() const {
    return glm::lookAt(m_position, m_target, m_up);
}

glm::mat4 Camera::ProjectionMatrix(float aspect) const {
    glm::mat4 pm = glm::perspective(glm::radians(m_fov), aspect, m_near, m_far);
    // Vulkan's clip-space Y axis points down, opposite to OpenGL. glm::perspective
    // produces an OpenGL-style matrix, so flip Y or the whole scene renders upside
    // down (ground appears above, bodies appear to fall upward).
    pm[1][1] *= -1.0f;
    return pm;
}