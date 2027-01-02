#pragma once

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <control/feedforward.h>
#include <core/measurement.hpp>

namespace skywalker::robotics::vehicle {

inline constexpr float two_pi = 6.2831853071795864769f;

enum class VehicleKind : std::uint8_t { Sentry, Infantry, Hero, Engineer, Custom };
enum class SwerveCalibrationSet : std::uint8_t { LegacyCandidate, Reference20261028Candidate };

struct VehicleIdentity {
    const char *vehicle_name;
    VehicleKind kind;
    const char *hardware_revision;
    const char *calibration_revision;
};

struct ConfirmationFlags {
    bool connections;
    bool imu_mounting;
    bool vision_execute;
    bool power_model;
    bool shooter_constraints;
};

constexpr bool validDirection(float direction) {
    return direction == 1.0f || direction == -1.0f;
}
constexpr bool finiteConstant(float value) {
    return value == value && value >= -FLT_MAX && value <= FLT_MAX;
}
constexpr bool positive(float value) {
    return finiteConstant(value) && value > 0.0f;
}
constexpr bool nonnegative(float value) {
    return finiteConstant(value) && value >= 0.0f;
}

struct MotorCalibration {
    std::uint8_t id = 0;
    std::uint16_t master_id = 0;
    // Motor shaft speed / output shaft speed. Direction is the installation sign.
    float gear_ratio = 1, direction = 1;
    // DJI current (A) or DM torque (N·m), and output shaft speed (rad/s).
    float effort_limit = 0.5f, velocity_limit_rad_s = 10;
    std::uint16_t encoder_zero_ticks = 0;

    constexpr bool isValid() const {
        return id && validDirection(direction) && positive(gear_ratio) && positive(effort_limit) &&
               positive(velocity_limit_rad_s) && encoder_zero_ticks < 8192;
    }
};

template <std::size_t N> constexpr bool validMotorSet(const std::array<MotorCalibration, N> &motors) {
    for (std::size_t i = 0; i < N; ++i) {
        if (!motors[i].isValid())
            return false;
        for (std::size_t j = 0; j < i; ++j)
            if (motors[i].id == motors[j].id || (motors[i].master_id && motors[i].master_id == motors[j].master_id))
                return false;
    }
    return true;
}

inline constexpr std::size_t kPitchGravityTableCapacity = 32;

struct PitchGravityCalibration {
    float torque_nm;
    float angle_offset_rad;
    bool use_table;
    std::size_t table_count;
    std::array<control_gravity_point, kPitchGravityTableCapacity> table;

    constexpr bool isValid() const {
        if (!finiteConstant(torque_nm) || !finiteConstant(angle_offset_rad))
            return false;
        if (!use_table)
            return table_count <= table.size();
        if (table_count == 0 || table_count > table.size())
            return false;
        for (std::size_t i = 0; i < table_count; ++i) {
            if (!finiteConstant(table[i].angle_rad) || !finiteConstant(table[i].torque))
                return false;
            if (i > 0 && table[i].angle_rad <= table[i - 1].angle_rad)
                return false;
        }
        return true;
    }
};

struct GimbalCalibration {
    MotorCalibration small_yaw, pitch, big_yaw;
    float big_yaw_forward_zero_rad;
    std::uint16_t yaw_low_ticks, yaw_high_ticks;
    float yaw_center_rad;
    float pitch_min_rad, pitch_max_rad;
    float vision_pitch_horizontal_rad, vision_capture_latency_s;
    PitchGravityCalibration pitch_gravity;
    core::TimeUs period_us;
    std::uint32_t command_timeout_ms;

    constexpr float yawMinRad() const {
        return (yaw_low_ticks - small_yaw.encoder_zero_ticks) * two_pi / 8192;
    }
    constexpr float yawMaxRad() const {
        return (yaw_high_ticks - small_yaw.encoder_zero_ticks) * two_pi / 8192;
    }
    constexpr bool isValid() const {
        return small_yaw.isValid() && pitch.isValid() && big_yaw.isValid() &&
               finiteConstant(big_yaw_forward_zero_rad) && yaw_low_ticks < yaw_high_ticks &&
               yaw_high_ticks < 8192 && yawMinRad() < yaw_center_rad && yaw_center_rad < yawMaxRad() &&
               finiteConstant(pitch_min_rad) && finiteConstant(pitch_max_rad) && pitch_min_rad < pitch_max_rad &&
               pitch_min_rad <= vision_pitch_horizontal_rad && vision_pitch_horizontal_rad <= pitch_max_rad &&
               nonnegative(vision_capture_latency_s) && pitch_gravity.isValid() && period_us && command_timeout_ms;
    }
};

struct ChassisCalibration {
    float wheel_gear_ratio, wheel_radius_m, wheelbase_m, track_m;
    std::array<std::uint16_t, 4> steer_zero_ticks_by_id;
    // Module arrays are ordered FL, FR, RL, RR independently of bus IDs.
    std::array<MotorCalibration, 4> legacy_steer, legacy_wheel, reference_steer, reference_wheel;
    SwerveCalibrationSet swerve_set;
    float steer_position_kp, steer_velocity_kp, steer_position_kd, drive_rotor_velocity_kp;
    core::TimeUs period_us, bench_command_lease_us;
    float spin_forward_scale, spin_lateral_scale, spin_heading_lead_s;
    float zero_speed_epsilon_m_s, resume_speed_m_s;
    float max_wz_rad_s, steer_speed_rad_s, drive_slew_rad_s2, steer_slew_rad_s2;
    float power_idle_w, power_per_abs_amp_w;

    constexpr const std::array<MotorCalibration, 4> &activeSteer() const {
        return swerve_set == SwerveCalibrationSet::Reference20261028Candidate ? reference_steer : legacy_steer;
    }
    constexpr const std::array<MotorCalibration, 4> &activeWheel() const {
        return swerve_set == SwerveCalibrationSet::Reference20261028Candidate ? reference_wheel : legacy_wheel;
    }
    constexpr bool isValid() const {
        for (const auto zero : steer_zero_ticks_by_id)
            if (zero >= 8192)
                return false;
        return positive(wheel_gear_ratio) && positive(wheel_radius_m) && positive(wheelbase_m) && positive(track_m) &&
               validMotorSet(legacy_steer) && validMotorSet(legacy_wheel) && validMotorSet(reference_steer) &&
               validMotorSet(reference_wheel) &&
               (swerve_set == SwerveCalibrationSet::LegacyCandidate ||
                swerve_set == SwerveCalibrationSet::Reference20261028Candidate) &&
               nonnegative(steer_position_kp) && nonnegative(steer_velocity_kp) && nonnegative(steer_position_kd) &&
               nonnegative(drive_rotor_velocity_kp) && period_us && bench_command_lease_us &&
               spin_forward_scale >= 0 && spin_forward_scale <= 1 && spin_lateral_scale >= 0 &&
               spin_lateral_scale <= 1 && spin_heading_lead_s >= 0 && spin_heading_lead_s <= 0.25f &&
               nonnegative(zero_speed_epsilon_m_s) && finiteConstant(resume_speed_m_s) &&
               resume_speed_m_s >= zero_speed_epsilon_m_s && positive(max_wz_rad_s) && positive(steer_speed_rad_s) &&
               positive(drive_slew_rad_s2) && positive(steer_slew_rad_s2) && nonnegative(power_idle_w) &&
               nonnegative(power_per_abs_amp_w);
    }
};

struct SpinCalibration {
    float rate_max_rad_s, modulation_hz, min_rate_scale;
    float acceleration_limit_rad_s2, deceleration_limit_rad_s2, stop_epsilon_rad_s;

    float rateCurveRadS(float elapsed_s) const {
        const float t = elapsed_s > 0.0f ? elapsed_s : 0.0f;
        // sin²(π f t) starts at the lower bound and peaks halfway through the period.
        const float wave = 0.5f * (1.0f - std::cos(6.28318530717958647692f * modulation_hz * t));
        return rate_max_rad_s * (min_rate_scale + (1.0f - min_rate_scale) * wave);
    }
    constexpr bool isValid() const {
        return positive(rate_max_rad_s) && positive(modulation_hz) && min_rate_scale >= 0 && min_rate_scale < 1 &&
               nonnegative(acceleration_limit_rad_s2) && positive(deceleration_limit_rad_s2) &&
               nonnegative(stop_epsilon_rad_s);
    }
};

struct BigYawHeadingCalibration {
    float heading_kp, heading_rate_max_rad_s, rate_kp, rate_ki;
    float integral_max_rad_s, release_epsilon_rad_s, native_acceleration_rad_s2;

    constexpr bool isValid() const {
        return nonnegative(heading_kp) && positive(heading_rate_max_rad_s) && nonnegative(rate_kp) &&
               nonnegative(rate_ki) && positive(integral_max_rad_s) && nonnegative(release_epsilon_rad_s) &&
               positive(native_acceleration_rad_s2);
    }
};

struct ManualLimitsCalibration {
    float max_vx_m_s, max_vy_m_s, max_wz_rad_s;
    float max_gimbal_yaw_rate_rad_s, max_gimbal_pitch_rate_rad_s;

    constexpr bool isValid() const {
        return positive(max_vx_m_s) && positive(max_vy_m_s) && positive(max_wz_rad_s) &&
               positive(max_gimbal_yaw_rate_rad_s) && positive(max_gimbal_pitch_rate_rad_s);
    }
};

struct ImuCalibration {
    core::Quaternion chassis_sensor_to_body, carrier_sensor_to_body, head_sensor_to_body;
    core::OrientationReference chassis_reference, carrier_reference, head_reference;

    constexpr bool isValid() const {
        const auto valid_rotation = [](const core::Quaternion &q) {
            return finiteConstant(q.w) && finiteConstant(q.x) && finiteConstant(q.y) && finiteConstant(q.z) &&
                   (q.w != 0 || q.x != 0 || q.y != 0 || q.z != 0);
        };
        return valid_rotation(chassis_sensor_to_body) && valid_rotation(carrier_sensor_to_body) &&
               valid_rotation(head_sensor_to_body);
    }
};

struct ShooterCalibration {
    std::array<MotorCalibration, 2> friction;
    MotorCalibration dial;
    float friction_speed_rad_s, dial_step_rad, dial_speed_rad_s, heat_per_round;

    constexpr bool isValid() const {
        return validMotorSet(friction) && dial.isValid() && positive(friction_speed_rad_s) &&
               friction_speed_rad_s <= friction[0].velocity_limit_rad_s &&
               friction_speed_rad_s <= friction[1].velocity_limit_rad_s && positive(dial_step_rad) &&
               positive(dial_speed_rad_s) && dial_speed_rad_s <= dial.velocity_limit_rad_s && positive(heat_per_round);
    }
};

struct VehicleCalibration {
    VehicleIdentity identity;
    ConfirmationFlags confirmations;
    GimbalCalibration gimbal;
    ChassisCalibration chassis;
    SpinCalibration spin;
    BigYawHeadingCalibration big_yaw_heading;
    ManualLimitsCalibration manual;
    ImuCalibration imu;
    ShooterCalibration shooter;

    // Structural validity is independent of bench confirmation.
    constexpr bool isValid() const {
        return identity.vehicle_name && *identity.vehicle_name && identity.hardware_revision &&
               *identity.hardware_revision && identity.calibration_revision && *identity.calibration_revision &&
               gimbal.isValid() && chassis.isValid() && spin.isValid() && big_yaw_heading.isValid() &&
               manual.isValid() && imu.isValid() && shooter.isValid();
    }
};

} // namespace skywalker::robotics::vehicle
