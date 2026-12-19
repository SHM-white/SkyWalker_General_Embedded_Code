#pragma once

#include <robotics/vehicle/vehicle_calibration.hpp>

namespace skywalker::robotics::vehicle::profiles {

// Clone this header, rename the constant, and select the kind (Infantry, Hero, etc.).
// Export an alias in your copy, e.g. inline constexpr auto &kCustomCalibration = kInfantryCalibration;
// Add the choice entry and a conditional default for SKYWALKER_VEHICLE_PROFILE_HEADER in lib/Kconfig.
// Replace every placeholder with measured data before confirming its subsystem.
inline constexpr VehicleCalibration kTemplateCalibration = [] {
    VehicleCalibration cal{};
    cal.identity = {"template", VehicleKind::Custom, "template-hardware", "template-unverified"};
    cal.confirmations = {.connections = false,
                         .imu_mounting = false,
                         .vision_execute = false,
                         .power_model = false,
                         .shooter_constraints = false};
    cal.gimbal = {
        .small_yaw = {7, 0, 1, 1, 0.5f, 2, 4096},
        .pitch = {1, 0, 1, 1, 0.5f, 2, 0},
        .big_yaw = {2, 0x12, 1, 1, 0.5f, 2, 0},
        .reference_big_yaw = {2, 0x12, 1, 1, 0.5f, 2, 0},
        .reference_big_yaw_forward_zero_rad = 0,
        .yaw_low_ticks = 3584,
        .yaw_high_ticks = 4608,
        .yaw_center_rad = 0,
        .pitch_min_rad = -0.2f,
        .pitch_max_rad = 0.2f,
        .vision_pitch_horizontal_rad = 0,
        .vision_capture_latency_s = 0,
        .pitch_gravity = {},
        .period_us = 1000,
        .command_timeout_ms = 100,
    };

    auto &chassis = cal.chassis;
    chassis.wheel_gear_ratio = 1;
    chassis.wheel_radius_m = 0.05f;
    chassis.wheelbase_m = 0.4f;
    chassis.track_m = 0.4f;
    chassis.steer_zero_ticks_by_id = {0, 0, 0, 0};
    for (std::size_t i = 0; i < chassis.legacy_steer.size(); ++i) {
        const auto id = static_cast<std::uint8_t>(i + 1);
        chassis.legacy_steer[i] = {id, 0, 1, 1, 0.5f, 2, chassis.steer_zero_ticks_by_id[i]};
        chassis.legacy_wheel[i] = {id, 0, chassis.wheel_gear_ratio, 1, 0.5f, 10, 0};
    }
    chassis.reference_steer = chassis.legacy_steer;
    chassis.reference_wheel = chassis.legacy_wheel;
    chassis.swerve_set = SwerveCalibrationSet::LegacyCandidate;
    chassis.steer_position_kp = 5;
    chassis.steer_velocity_kp = 0.05f;
    chassis.steer_position_kd = 0;
    chassis.drive_rotor_velocity_kp = 0.02f;
    chassis.period_us = 2000;
    chassis.bench_command_lease_us = 100000;
    chassis.spin_forward_scale = 0.25f;
    chassis.spin_lateral_scale = 0.25f;
    chassis.spin_heading_lead_s = 0;
    chassis.zero_speed_epsilon_m_s = 0.01f;
    chassis.resume_speed_m_s = 0.02f;
    chassis.max_wz_rad_s = 1;
    chassis.steer_speed_rad_s = 1;
    chassis.drive_slew_rad_s2 = 10;
    chassis.steer_slew_rad_s2 = 5;
    chassis.power_idle_w = 5;
    chassis.power_per_abs_amp_w = 8;

    cal.manual = {.max_vx_m_s = 0.2f,
                  .max_vy_m_s = 0.2f,
                  .max_wz_rad_s = 0.5f,
                  .max_gimbal_yaw_rate_rad_s = 0.6f,
                  .max_gimbal_pitch_rate_rad_s = 1.6f};
    cal.spin = {.rate_max_rad_s = cal.manual.max_wz_rad_s,
                .modulation_hz = 0.2f,
                .min_rate_scale = 0.25f,
                .acceleration_limit_rad_s2 = 0.5f,
                .deceleration_limit_rad_s2 = 1,
                .stop_epsilon_rad_s = 0.01f};
    cal.big_yaw_heading = {.heading_kp = 1,
                           .heading_rate_max_rad_s = 0.5f,
                           .rate_kp = 0.1f,
                           .rate_ki = 0,
                           .integral_max_rad_s = 0.1f,
                           .release_epsilon_rad_s = 1e-4f,
                           .native_acceleration_rad_s2 = 2};
    cal.imu = {.chassis_sensor_to_body = {},
               .carrier_sensor_to_body = {},
               .head_sensor_to_body = {},
               .chassis_reference = {1, 1},
               .carrier_reference = {2, 1},
               .head_reference = {3, 1}};
    cal.shooter = {.friction = {{{1, 0, 1, -1, 0.5f, 50, 0}, {2, 0, 1, 1, 0.5f, 50, 0}}},
                   .dial = {4, 0, 1, 1, 0.5f, 1, 0},
                   .friction_speed_rad_s = 25,
                   .dial_step_rad = two_pi / 9,
                   .dial_speed_rad_s = 0.5f,
                   .heat_per_round = 10};
    return cal;
}();
static_assert(kTemplateCalibration.isValid());

} // namespace skywalker::robotics::vehicle::profiles
