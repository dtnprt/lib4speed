/* lib4speed: driving model of an NFS III car, driven by the data of its carp.txt (engine torque curve, gears, tires, brakes, weight) on the virtual road.
 * A planar bicycle model (two axles, slip angle tire forces inside a friction circle, weight transfer) integrated at 120 Hz; the car is glued to the road surface. */
#pragma once
#include "carspec.h"
#include "ground.h"
#include "road.h"

#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace lib4speed {

struct VehicleInput {
    float throttle = 0;     // 0..1
    float brake = 0;        // 0..1 (from standstill the brake pedal selects reverse)
    float steer = 0;        // -1 (right) .. +1 (left)
    float handbrake = 0;    // 0..1
    bool gearUp = false, gearDown = false;   // pressed since the last step (automatic: walks reverse - neutral - drive)
    bool reset = false;                      // the driver asks to be put back on the road
};

class Vehicle {
public:
    void init(const CarSpec& spec, const Road* road, const glm::vec3& groundPosition, const glm::vec3& forward, const Ground* ground = nullptr);
    /* puts the car back on the road at the nearest road point, standing still */
    void respawn();
    void step(float dt, const VehicleInput& input);

    /* car origin -> world (origin = 0.65 above the road, +x = left, +y = up, +z = front), includes the body pitch/roll for acceleration */
    glm::mat4 matrix() const;
    const glm::vec3& position() const { return m_pos; }     // road point under the car origin
    glm::vec3 forward() const { return m_forward; }
    glm::vec3 up() const { return m_up; }
    glm::vec3 left() const { return glm::normalize(glm::cross(m_up, m_forward)); }
    glm::vec3 velocity() const { return m_forward * m_vlong + left() * m_vlat; }
    float speed() const { return m_vlong; }                 // m/s along the car, negative in reverse
    float speedKmh() const { return std::fabs(m_vlong) * 3.6f; }
    float rpm() const { return m_rpm; }
    int gear() const { return m_reverse ? -1 : (std::fabs(m_vlong) < 0.3f && m_driveInput < 0.05f ? 0 : m_gear - 1); }   // -1 R, 0 N, 1.. forward
    float steerAngle() const { return m_steerAngle; }       // radians, positive = left
    float wheelOmega(bool front) const { return front ? m_omegaFront : m_omegaRear; }
    float lateralAccel() const { return m_ayVis; }
    float longitudinalAccel() const { return m_axVis; }
    const RoadSample& roadSample() const { return m_sample; }
    int lapIndexHint() const { return m_hint; }
    std::string debug() const;   // inner state for logs
    /* every value of the driving model for the F1 overlay (one line each; the model decides what is worth showing) */
    std::vector<std::string> overlayLines(const VehicleInput& input) const;

private:
    void substep(float dt, const VehicleInput& input);
    void alignToRoad(float dt);
    void collideWalls();

    CarSpec m_spec;
    const Road* m_road = nullptr;
    const Ground* m_ground = nullptr;   // the real surface (hills beside the road); the road plane is the fallback
    glm::vec3 m_pos{0}, m_forward{0, 0, 1}, m_up{0, 1, 0};
    float m_vlong = 0, m_vlat = 0, m_yawRate = 0;
    float m_steerNorm = 0, m_steerAngle = 0;
    int m_gear = 2;                   // index into the gear tables (2 = first forward gear)
    bool m_reverse = false;
    float m_shiftTimer = 0, m_rpm = 900, m_driveInput = 0;
    float m_omegaFront = 0, m_omegaRear = 0, m_spinExtra = 0;
    float m_ax = 0, m_ay = 0, m_axVis = 0, m_ayVis = 0;
    double m_cdA = 0.5, m_a = 1.3, m_b = 1.3, m_iz = 2500;
    float m_accumulator = 0;
    int m_hint = 0;
    RoadSample m_sample;
};

} // namespace lib4speed
