#ifndef PV_CAMERA_H
#define PV_CAMERA_H

/*
 * Camera: orbit + free-fly modes with view/projection matrices.
 */

#include <glm/glm.hpp>

#include <cstdint>

enum class CameraMode {
    Orbit,
    FreeFly,
};

class Camera {
public:
    Camera();

    void Update(float dt);
    void HandleInput(float dx, float dy, float dz, bool fly);

    void Orbit(float dx, float dy);
    void FreeFly(float dx, float dy, float dz);
    void Focus(const glm::vec3 &target, float distance);
    void Zoom(float dz);

    glm::mat4 ViewMatrix() const;
    glm::mat4 ProjectionMatrix(float aspect) const;

    glm::vec3 Position() const { return m_position; }
    glm::vec3 Target() const { return m_target; }
    CameraMode mode() const { return m_mode; }
    void setMode(CameraMode mode) { m_mode = mode; }
    void setAspect(float aspect) { m_aspect = aspect; }
    void setFov(float fov) { m_fov = fov; }
    void setNearFar(float near_, float far_) {
        m_near = near_;
        m_far = far_;
    }

private:
    CameraMode m_mode = CameraMode::Orbit;
    glm::vec3 m_position = glm::vec3(0.0f, 0.0f, 5.0f);
    glm::vec3 m_target = glm::vec3(0.0f, 0.0f, 0.0f);
    glm::vec3 m_up = glm::vec3(0.0f, 1.0f, 0.0f);
    float m_yaw = 0.0f;
    float m_pitch = 0.0f;
    float m_distance = 5.0f;
    float m_fov = 45.0f;
    float m_aspect = 16.0f / 9.0f;
    float m_near = 0.1f;
    float m_far = 1000.0f;
    float m_speed = 5.0f;
};

#endif /* PV_CAMERA_H */
