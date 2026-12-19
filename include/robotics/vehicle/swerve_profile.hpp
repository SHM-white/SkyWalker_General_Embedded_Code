#pragma once

#include <algorithm>
#include <robotics/vehicle/calibration.hpp>
#include <robotics/swerve/swerve_chassis.hpp>

namespace skywalker::robotics::vehicle {

// Pure profile shared by the single module, four wheels and vehicle runtime.
inline constexpr SwerveChassis::Config swerveConfig(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &chassis = cal.chassis;
    const auto &wheels = chassis.activeWheel();
    const auto &steering = chassis.activeSteer();
    SwerveChassis::Config c{};
    const float x = chassis.wheelbase_m * 0.5f, y = chassis.track_m * 0.5f;
    c.kinematics.locations = {ModuleLocation{x, y}, {x, -y}, {-x, y}, {-x, -y}};
    // Derive the linear speed ceiling from the slowest wheel shaft.
    float wheel_shaft_limit = wheels[0].velocity_limit_rad_s;
    for (const auto &w : wheels)
        wheel_shaft_limit = std::min(wheel_shaft_limit, w.velocity_limit_rad_s);
    c.kinematics.max_wheel_velocity_m_s = chassis.wheel_radius_m * wheel_shaft_limit;
    c.kinematics.stationary_epsilon_m_s = chassis.zero_speed_epsilon_m_s;
    c.kinematics.resume_velocity_m_s = chassis.resume_speed_m_s;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        auto &m = c.modules[i];
        m.wheel_radius_m = chassis.wheel_radius_m;
        m.drive.effort_abs_max = wheels[i].effort_limit;
        m.drive.requested_velocity_abs_max_rad_s = wheels[i].velocity_limit_rad_s;
        const float drive_limit = m.drive.effort_abs_max;
        const float drive_kp = chassis.drive_rotor_velocity_kp * wheels[i].gear_ratio;
        m.drive.regulator.feedback = {drive_kp, 0, 0, 0, 0, 0, -drive_limit, drive_limit, 0, .001f, .02f};
        m.drive.reference_slew = {chassis.drive_slew_rad_s2, chassis.drive_slew_rad_s2};
        m.steer.velocity.effort_abs_max = steering[i].effort_limit;
        m.steer.velocity.requested_velocity_abs_max_rad_s = steering[i].velocity_limit_rad_s;
        const float steer_limit = m.steer.velocity.effort_abs_max;
        const float steer_speed = std::min(chassis.steer_speed_rad_s, steering[i].velocity_limit_rad_s);
        m.steer.velocity.regulator.feedback = {chassis.steer_velocity_kp, 0,           0, 0,     0,   0,
                                               -steer_limit,               steer_limit, 0, .001f, .02f};
        m.steer.velocity.reference_slew = {chassis.steer_slew_rad_s2, chassis.steer_slew_rad_s2};
        m.steer.position = {chassis.steer_position_kp, 0, chassis.steer_position_kd, 0, 0, 0,
                            -steer_speed,              steer_speed, 0, .001f, .02f};
        m.steer_target_rate_rad_s = steer_speed;
        m.idle_behavior = SwerveModule::IdleBehavior::Hold;
    }
    return c;
}
static_assert(swerveConfig().kinematics.max_wheel_velocity_m_s > 0);

} // namespace skywalker::robotics::vehicle
