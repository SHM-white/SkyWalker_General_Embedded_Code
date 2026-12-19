#pragma once

#include <robotics/vehicle/active_vehicle.hpp>

namespace skywalker::robotics::vehicle {

// Preserve the flat, value-typed constants used by existing samples and applications.
// New factories take a VehicleCalibration so callers can select a profile explicitly.
inline constexpr auto connections_confirmed = kActiveCalibration.confirmations.connections;
inline constexpr auto imu_mounting_confirmed = kActiveCalibration.confirmations.imu_mounting;
inline constexpr auto vision_execute_confirmed = kActiveCalibration.confirmations.vision_execute;
inline constexpr auto power_model_calibrated = kActiveCalibration.confirmations.power_model;
inline constexpr auto shooter_constraints_confirmed = kActiveCalibration.confirmations.shooter_constraints;

inline constexpr auto small_yaw = kActiveCalibration.gimbal.small_yaw;
inline constexpr auto pitch = kActiveCalibration.gimbal.pitch;
inline constexpr auto big_yaw = kActiveCalibration.gimbal.big_yaw;
inline constexpr auto reference_big_yaw = kActiveCalibration.gimbal.reference_big_yaw;
inline constexpr auto reference_big_yaw_forward_zero_rad = kActiveCalibration.gimbal.reference_big_yaw_forward_zero_rad;
inline constexpr auto yaw_low_ticks = kActiveCalibration.gimbal.yaw_low_ticks;
inline constexpr auto yaw_high_ticks = kActiveCalibration.gimbal.yaw_high_ticks;
inline constexpr auto yaw_min_rad = kActiveCalibration.gimbal.yawMinRad();
inline constexpr auto yaw_max_rad = kActiveCalibration.gimbal.yawMaxRad();
inline constexpr auto yaw_center_rad = kActiveCalibration.gimbal.yaw_center_rad;
inline constexpr auto pitch_min_rad = kActiveCalibration.gimbal.pitch_min_rad;
inline constexpr auto pitch_max_rad = kActiveCalibration.gimbal.pitch_max_rad;
inline constexpr auto vision_pitch_horizontal_rad = kActiveCalibration.gimbal.vision_pitch_horizontal_rad;
inline constexpr auto vision_capture_latency_s = kActiveCalibration.gimbal.vision_capture_latency_s;
inline constexpr auto gimbal_period_us = kActiveCalibration.gimbal.period_us;
inline constexpr auto gimbal_command_timeout_ms = kActiveCalibration.gimbal.command_timeout_ms;

inline constexpr auto pitch_gravity_torque_nm = kActiveCalibration.gimbal.pitch_gravity.torque_nm;
inline constexpr auto pitch_gravity_angle_offset_rad = kActiveCalibration.gimbal.pitch_gravity.angle_offset_rad;
inline constexpr auto pitch_gravity_use_table = kActiveCalibration.gimbal.pitch_gravity.use_table;
inline constexpr auto pitch_gravity_table = kActiveCalibration.gimbal.pitch_gravity.table;

inline constexpr auto wheel_gear_ratio = kActiveCalibration.chassis.wheel_gear_ratio;
inline constexpr auto wheel_radius_m = kActiveCalibration.chassis.wheel_radius_m;
inline constexpr auto wheelbase_m = kActiveCalibration.chassis.wheelbase_m;
inline constexpr auto track_m = kActiveCalibration.chassis.track_m;
inline constexpr auto steer_zero_ticks_by_id = kActiveCalibration.chassis.steer_zero_ticks_by_id;
inline constexpr auto legacy_steer = kActiveCalibration.chassis.legacy_steer;
inline constexpr auto legacy_wheel = kActiveCalibration.chassis.legacy_wheel;
inline constexpr auto reference_steer = kActiveCalibration.chassis.reference_steer;
inline constexpr auto reference_wheel = kActiveCalibration.chassis.reference_wheel;
inline constexpr auto swerve_calibration_set = kActiveCalibration.chassis.swerve_set;
inline constexpr auto steer = kActiveCalibration.chassis.activeSteer();
inline constexpr auto wheel = kActiveCalibration.chassis.activeWheel();
inline constexpr auto steer_position_kp = kActiveCalibration.chassis.steer_position_kp;
inline constexpr auto steer_velocity_kp = kActiveCalibration.chassis.steer_velocity_kp;
inline constexpr auto steer_position_kd = kActiveCalibration.chassis.steer_position_kd;
inline constexpr auto drive_rotor_velocity_kp = kActiveCalibration.chassis.drive_rotor_velocity_kp;
inline constexpr auto chassis_period_us = kActiveCalibration.chassis.period_us;
inline constexpr auto bench_command_lease_us = kActiveCalibration.chassis.bench_command_lease_us;
inline constexpr auto chassis_spin_forward_scale = kActiveCalibration.chassis.spin_forward_scale;
inline constexpr auto chassis_spin_lateral_scale = kActiveCalibration.chassis.spin_lateral_scale;
inline constexpr auto chassis_spin_heading_lead_s = kActiveCalibration.chassis.spin_heading_lead_s;
inline constexpr auto chassis_zero_speed_epsilon_m_s = kActiveCalibration.chassis.zero_speed_epsilon_m_s;
inline constexpr auto chassis_resume_speed_m_s = kActiveCalibration.chassis.resume_speed_m_s;
inline constexpr auto chassis_max_wz_rad_s = kActiveCalibration.chassis.max_wz_rad_s;
inline constexpr auto chassis_steer_speed_rad_s = kActiveCalibration.chassis.steer_speed_rad_s;
inline constexpr auto chassis_drive_slew_rad_s2 = kActiveCalibration.chassis.drive_slew_rad_s2;
inline constexpr auto chassis_steer_slew_rad_s2 = kActiveCalibration.chassis.steer_slew_rad_s2;
inline constexpr auto power_idle_w = kActiveCalibration.chassis.power_idle_w;
inline constexpr auto power_per_abs_amp_w = kActiveCalibration.chassis.power_per_abs_amp_w;

inline constexpr auto manual_max_vx_m_s = kActiveCalibration.manual.max_vx_m_s;
inline constexpr auto manual_max_vy_m_s = kActiveCalibration.manual.max_vy_m_s;
inline constexpr auto manual_max_wz_rad_s = kActiveCalibration.manual.max_wz_rad_s;
inline constexpr auto manual_max_gimbal_yaw_rate_rad_s = kActiveCalibration.manual.max_gimbal_yaw_rate_rad_s;
inline constexpr auto manual_max_gimbal_pitch_rate_rad_s = kActiveCalibration.manual.max_gimbal_pitch_rate_rad_s;

inline constexpr auto spin_rate_max_rad_s = kActiveCalibration.spin.rate_max_rad_s;
inline constexpr auto spin_modulation_hz = kActiveCalibration.spin.modulation_hz;
inline constexpr auto spin_min_rate_scale = kActiveCalibration.spin.min_rate_scale;
inline constexpr auto spin_acceleration_limit_rad_s2 = kActiveCalibration.spin.acceleration_limit_rad_s2;
inline constexpr auto spin_deceleration_rad_s2 = kActiveCalibration.spin.deceleration_limit_rad_s2;
inline constexpr auto spin_stop_epsilon_rad_s = kActiveCalibration.spin.stop_epsilon_rad_s;

inline constexpr auto big_yaw_heading_kp = kActiveCalibration.big_yaw_heading.heading_kp;
inline constexpr auto big_yaw_heading_rate_max_rad_s = kActiveCalibration.big_yaw_heading.heading_rate_max_rad_s;
inline constexpr auto big_yaw_heading_rate_kp = kActiveCalibration.big_yaw_heading.rate_kp;
inline constexpr auto big_yaw_heading_rate_ki = kActiveCalibration.big_yaw_heading.rate_ki;
inline constexpr auto big_yaw_heading_integral_max_rad_s = kActiveCalibration.big_yaw_heading.integral_max_rad_s;
inline constexpr auto big_yaw_heading_release_epsilon_rad_s = kActiveCalibration.big_yaw_heading.release_epsilon_rad_s;
inline constexpr auto big_yaw_native_acceleration_rad_s2 = kActiveCalibration.big_yaw_heading.native_acceleration_rad_s2;

inline constexpr auto chassis_sensor_to_body = kActiveCalibration.imu.chassis_sensor_to_body;
inline constexpr auto carrier_sensor_to_body = kActiveCalibration.imu.carrier_sensor_to_body;
inline constexpr auto head_sensor_to_body = kActiveCalibration.imu.head_sensor_to_body;
inline constexpr auto chassis_reference = kActiveCalibration.imu.chassis_reference;
inline constexpr auto carrier_reference = kActiveCalibration.imu.carrier_reference;
inline constexpr auto head_reference = kActiveCalibration.imu.head_reference;

inline constexpr auto friction = kActiveCalibration.shooter.friction;
inline constexpr auto dial = kActiveCalibration.shooter.dial;
inline constexpr auto friction_speed_rad_s = kActiveCalibration.shooter.friction_speed_rad_s;
inline constexpr auto dial_step_rad = kActiveCalibration.shooter.dial_step_rad;
inline constexpr auto dial_speed_rad_s = kActiveCalibration.shooter.dial_speed_rad_s;
inline constexpr auto heat_per_round = kActiveCalibration.shooter.heat_per_round;

inline float spinRateCurveRadS(float elapsed_s) {
    return kActiveCalibration.spin.rateCurveRadS(elapsed_s);
}

} // namespace skywalker::robotics::vehicle
