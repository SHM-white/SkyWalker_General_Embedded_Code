#pragma once

#include <robotics/vehicle/vehicle_calibration.hpp>

namespace skywalker::robotics::vehicle::profiles {

inline constexpr VehicleCalibration kSentryCalibration = [] {
    VehicleCalibration cal{};
    cal.identity = {.vehicle_name = "sentry",
                    .kind = VehicleKind::Sentry,
                    .hardware_revision = "mc02-installed-20261025-candidate",
                    .calibration_revision = "vehicle-20261025-unverified"};
    cal.confirmations = {.connections = true,
                         .imu_mounting = true,
                         .vision_execute = true,
                         .power_model = false,
                         .shooter_constraints = true};

    constexpr float max_wz_rad_s = 10.0f;
    // Reserve counter-rotation headroom above max chassis spin, capped by DM-J4310 24V safe operating speed.
    constexpr float big_yaw_headroom_rad_s = 5.0f;
    constexpr float big_yaw_motor_safe_max_rad_s = 16.0f;
    constexpr float big_yaw_velocity_limit_rad_s =
        std::min(max_wz_rad_s + big_yaw_headroom_rad_s, big_yaw_motor_safe_max_rad_s);

    // Motor fields: ID, master ID, reduction, sign, effort limit, speed limit, encoder zero.
    // The pitch encoder increases nose-up, opposite to the attitude and vision convention.
    cal.gimbal = {
        .small_yaw = {7, 0, 1, 1, 3.0f, 10, 5670},
        .pitch = {1, 0x00, 1, -1, 10.0f, 10, 0},
        .big_yaw = {6, 0x11, 1, -1, 10.0f, big_yaw_velocity_limit_rad_s, 0},
        .big_yaw_forward_zero_rad = 0.048638f,
        .yaw_low_ticks = 5770,
        .yaw_high_ticks = 7340,
        // Measure the joint center independently of the encoder zero and endpoints.
        .yaw_center_rad = 0.35f,
        // Mechanical lower hard stop is around 2.645 rad; keep soft limit above it to avoid stalling.
        .pitch_min_rad = 2.67f,
        .pitch_max_rad = 3.40f,
        .vision_pitch_horizontal_rad = 3.00f,
        // The vision host currently compensates for capture and transport delay
        // via low_speed_delay_time / high_speed_delay_time. To avoid double
        // compensation, keep this at 0.0f unless host-side prediction is disabled.
        .vision_capture_latency_s = 0.0f,
        // Pitch gravity lookup table keyed by motor encoder position (rad; positive torque lifts head).
        // Fitted from 3x 2027-01-02 bench SirinLink sweeps via scripts/fit_pitch_gravity_table.py (b=0.0807 Nm/(rad/s)).
        .pitch_gravity = {.torque_nm = 0.9937f,
                          .angle_offset_rad = 0.1028f,
                          .use_table = true,
                          .table_count = 10,
                          .table = {{{2.6894f, 0.7578f},
                                     {2.7937f, 0.8429f},
                                     {2.8563f, 0.8449f},
                                     {2.9170f, 0.8792f},
                                     {3.0142f, 0.9015f},
                                     {3.0547f, 0.9244f},
                                     {3.1462f, 0.9167f},
                                     {3.2347f, 0.9104f},
                                     {3.2633f, 0.9113f},
                                     {3.3793f, 0.9803f}}}},
        .period_us = 1000,
        .command_timeout_ms = 100,
    };

    auto &chassis = cal.chassis;
    chassis.wheel_gear_ratio = 3591.0f / 187.0f;
    // Existing geometry placeholders. Measure the effective radius under load.
    chassis.wheel_radius_m = 0.055f;
    chassis.wheelbase_m = 0.4f;
    chassis.track_m = 0.4f;
    // Motor IDs run counterclockwise FL=1, RL=2, RR=3, FR=4. Re-measure after remounting.
    // ID2 moved 180 degrees from 2421, IDs 3/4 moved 180 degrees from 335/1049.
    chassis.steer_zero_ticks_by_id = {3060, 6517, 4431, 5145};
    const auto &zeros = chassis.steer_zero_ticks_by_id;
    // Inverted steering motors. Apply the sign to both feedback and current.
    chassis.legacy_steer = {{
        {1, 0, 1, -1, 3.0f, 20, zeros[0]}, // FL
        {4, 0, 1, -1, 3.0f, 20, zeros[3]}, // FR
        {2, 0, 1, -1, 3.0f, 20, zeros[1]}, // RL
        {3, 0, 1, -1, 3.0f, 20, zeros[2]}, // RR
    }};
    chassis.legacy_wheel = {{
        {1, 0, chassis.wheel_gear_ratio, -1, 20.0f, 50, 0},
        {4, 0, chassis.wheel_gear_ratio, 1, 20.0f, 50, 0},
        {2, 0, chassis.wheel_gear_ratio, 1, 20.0f, 50, 0},
        {3, 0, chassis.wheel_gear_ratio, -1, 20.0f, 50, 0},
    }};
    // JJL0612/sentry_onlychassis 7c7e870 (2026-10-28), in controller order FL, FR, RL, RR.
    constexpr std::array<std::uint16_t, 4> reference_zeros{3060, 986, 2383, 4390};
    chassis.reference_steer = chassis.legacy_steer;
    chassis.reference_wheel = chassis.legacy_wheel;
    for (std::size_t i = 0; i < reference_zeros.size(); ++i) {
        chassis.reference_steer[i].encoder_zero_ticks = reference_zeros[i];
        chassis.reference_steer[i].direction = -1;
        chassis.reference_wheel[i].direction = -1;
    }
    chassis.swerve_set = SwerveCalibrationSet::LegacyCandidate;
    chassis.steer_position_kp = 60;
    chassis.steer_velocity_kp = 0.13f;
    chassis.steer_position_kd = 1.0f;
    chassis.drive_rotor_velocity_kp = 0.08f; // A/(motor-shaft rad/s), converted once in swerveConfig.
    chassis.period_us = 2000;
    chassis.bench_command_lease_us = 1000000;
    chassis.spin_forward_scale = 1.0f;
    chassis.spin_lateral_scale = 1.0f;
    chassis.spin_heading_lead_s = 0.04f;
    chassis.zero_speed_epsilon_m_s = 0.01f;
    chassis.resume_speed_m_s = 0.02f;
    chassis.max_wz_rad_s = max_wz_rad_s;
    chassis.steer_speed_rad_s = 8.0f;
    chassis.drive_slew_rad_s2 = 180.0f;
    chassis.steer_slew_rad_s2 = 100.0f;
    chassis.power_idle_w = 5;
    chassis.power_per_abs_amp_w = 8;

    cal.manual = {.max_vx_m_s = 5.0f,
                  .max_vy_m_s = 5.0f,
                  .max_wz_rad_s = max_wz_rad_s,
                  .max_gimbal_yaw_rate_rad_s = 3.0f,
                  .max_gimbal_pitch_rate_rad_s = 3.0f};
    cal.spin = {.rate_max_rad_s = cal.manual.max_wz_rad_s,
                .modulation_hz = 0.4f,
                .min_rate_scale = 0.4f,
                .acceleration_limit_rad_s2 = 4.0f,
                .deceleration_limit_rad_s2 = 5.0f,
                .stop_epsilon_rad_s = 0.01f};
    // World heading P and rate PI are independent of the motor's internal velocity loop.
    cal.big_yaw_heading = {.heading_kp = 3.0f,
                           .heading_rate_max_rad_s = 6.0f,
                           .rate_kp = 0.25f,
                           .rate_ki = 0.0f,
                           .integral_max_rad_s = 1.5f,
                           .release_epsilon_rad_s = 1e-4f,
                           .native_acceleration_rad_s2 = 45.0f};
    // Establish epochs on each boot/reference reset. Frame IDs do not synchronize clocks.
    cal.imu = {.chassis_sensor_to_body = {},
               .carrier_sensor_to_body = {},
               .head_sensor_to_body = {},
               .chassis_reference = {1, 1},
               .carrier_reference = {2, 1},
               .head_reference = {3, 1}};

    constexpr float step = two_pi / 9;
    cal.shooter = {.friction = {{{1, 0, 1, -1, 1.5f, 2000, 0}, {2, 0, 1, 1, 1.5f, 2000, 0}}},
                   .dial = {4, 0, 36, 1, 10.0, 20, 0},
                   .friction_speed_rad_s = 500,
                   .dial_step_rad = step,
                   .dial_speed_rad_s = 20.0f * step,
                   .heat_per_round = 10};
    return cal;
}();
static_assert(kSentryCalibration.isValid());
static_assert(kSentryCalibration.gimbal.big_yaw.velocity_limit_rad_s > kSentryCalibration.chassis.max_wz_rad_s &&
              kSentryCalibration.gimbal.big_yaw.velocity_limit_rad_s <= 16.0f);

} // namespace skywalker::robotics::vehicle::profiles
