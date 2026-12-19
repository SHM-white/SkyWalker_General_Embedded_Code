#pragma once

#include <robotics/chassis/chassis_executor.hpp>
#include <robotics/vehicle/swerve_profile.hpp>

namespace skywalker::robotics::vehicle {
// Pure installed profiles. The application owns every motor and bus.
inline motor::dji::Config steerHardware(std::size_t index, const VehicleCalibration &cal = kActiveCalibration) {
    const auto &c = cal.chassis.activeSteer()[index];
    return motor::dji::gm6020({.id = c.id,
                               .current_limit_a = c.effort_limit,
                               .encoder_zero_ticks = c.encoder_zero_ticks,
                               .current_mode_confirmed = cal.confirmations.connections,
                               .timing = {.feedback_timeout_ms = 20,
                                          .command_timeout_ms = 20,
                                          .enable_timeout_ms = 100,
                                          .retry_interval_ms = 100}});
}
inline motor::dji::Config wheelHardware(std::size_t index, const VehicleCalibration &cal = kActiveCalibration) {
    const auto &c = cal.chassis.activeWheel()[index];
    return motor::dji::m3508({.id = c.id,
                              .current_limit_a = c.effort_limit,
                              .gear_ratio = c.gear_ratio,
                              .timing = {.feedback_timeout_ms = 20,
                                         .command_timeout_ms = 20,
                                         .enable_timeout_ms = 100,
                                         .retry_interval_ms = 100}});
}
inline SwerveHardware::Config swerveHardwareConfig(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &steering = cal.chassis.activeSteer();
    const auto &wheels = cal.chassis.activeWheel();
    SwerveHardware::Config c{};
    c.hardware_confirmed = cal.confirmations.connections;
    for (std::size_t i = 0; i < 4; ++i) {
        c.directions[i] = steering[i].direction;
        c.directions[i + 4] = wheels[i].direction;
    }
    return c;
}
inline constexpr ChassisExecutor::Config chassisExecutionConfig(const VehicleCalibration &cal = kActiveCalibration) {
    ChassisExecutor::Config c{};
    // Manual low-current operation; measured power remains a separate capability.
    c.require_power_budget = false;
    c.power_model_calibrated = cal.confirmations.power_model;
    c.allow_estimated_power = false;
    c.estimate_idle_power_w = cal.chassis.power_idle_w;
    c.estimate_w_per_abs_amp = cal.chassis.power_per_abs_amp_w;
    return c;
}
static_assert(chassisExecutionConfig().estimate_idle_power_w >= 0);
} // namespace skywalker::robotics::vehicle
