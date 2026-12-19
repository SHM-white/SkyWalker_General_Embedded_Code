#pragma once
#include <algorithm>
#include <drivers/motor/dji_motor.hpp>
#include <robotics/shooter/shooter_executor.hpp>
#include <robotics/vehicle/calibration.hpp>
namespace skywalker::robotics::vehicle {
// 调参：鼠标快速连点、长按及 RC 连发共用射频，Hz；5 是保守初值，须无弹实机标定。
// 拨盘速度仍按 fire_rate_hz × dial_step_rad 换算，并受 dial_speed_rad_s 与硬件速度上限约束。
inline constexpr float requested_fire_rate_hz = 15.0f;
inline motor::dji::Config frictionHardware(std::size_t i, const VehicleCalibration &cal = kActiveCalibration) {
    const auto &c = cal.shooter.friction[i];
    return motor::dji::m3508({.id = c.id,
                              .current_limit_a = c.effort_limit,
                              .gear_ratio = c.gear_ratio,
                              .timing = {.feedback_timeout_ms = 30,
                                         .command_timeout_ms = 20,
                                         .enable_timeout_ms = 100,
                                         .retry_interval_ms = 100}});
}
inline motor::dji::Config dialHardware(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &motor_cal = cal.shooter.dial;
    return motor::dji::m2006({.id = motor_cal.id,
                              .current_limit_a = motor_cal.effort_limit,
                              .gear_ratio = motor_cal.gear_ratio,
                              .timing = {.feedback_timeout_ms = 30,
                                         .command_timeout_ms = 20,
                                         .enable_timeout_ms = 100,
                                         .retry_interval_ms = 100}});
}
inline control::VelocityMotor::Config frictionMotorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &motors = cal.shooter.friction;
    control::VelocityMotor::Config c{};
    c.effort_unit = control::EffortUnit::Ampere;
    // 调参：软件摩擦电流上限，A；仍不能超过 calibration 中的电机保护限值。
    const float current_limit = std::min({10.0f, motors[0].effort_limit, motors[1].effort_limit});
    const float integral_limit = std::min(3.0f, current_limit);
    // 调参：摩擦速度 PID 的输出为 A，误差为输出轴 rad/s（gear_ratio = 1 直驱量纲）。
    // 输出限幅与 effort_abs_max 一致，避免 PID 内部限幅把电流死锁在 1 A。
    c.loop.regulator.feedback = {.kp = 0.05f,
                                 .ki = 0.02f,
                                 .kd = 0.0f,
                                 .derivative_tau_s = 0.0f,
                                 .integral_min = -integral_limit,
                                 .integral_max = integral_limit,
                                 .output_min = -current_limit,
                                 .output_max = current_limit,
                                 .deadband = 0.0f,
                                 .dt_min_s = 0.0002f,
                                 .dt_max_s = 0.020f};
    c.loop.reference_slew = {2000, 2000}; // 调参：升/降速斜率，rad/s²；过小启动慢，过大冲击和电流增加。
    c.loop.requested_velocity_abs_max_rad_s = std::min(motors[0].velocity_limit_rad_s,
                                                       motors[1].velocity_limit_rad_s);
    c.loop.effort_abs_max = current_limit;
    return c;
}
inline control::VelocityMotor::Config dialMotorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &motor_cal = cal.shooter.dial;
    control::VelocityMotor::Config c{};
    c.effort_unit = control::EffortUnit::Ampere;
    // 拨盘只用速度环：单发/连发都按射频给速度；请求消失后撤电流自然滑停。
    // 调参：拨盘电流软上限，A；与摩擦轮独立，不能放大以掩盖机构卡滞。
    const float current_limit = std::min(3.0f, motor_cal.effort_limit);
    // 调参：速度环误差 rad/s、输出 A；kp/ki 与积分限幅控制跟随、静摩擦补偿及饱和。
    c.loop.regulator.feedback = {.kp = 4.0f,
                                 .ki = 2.0f,
                                 .kd = 0.0f,
                                 .derivative_tau_s = 0.0f,
                                 .integral_min = -current_limit,
                                 .integral_max = current_limit,
                                 .output_min = -20,
                                 .output_max = 20,
                                 .deadband = 0.0f,
                                 .dt_min_s = 0.0002f,
                                 .dt_max_s = 0.020f};
    // 调参：速度参考升/降斜率，rad/s²。上升斜率决定“按下请求后多快有转速”（0→10 rad/s 约 20 ms），
    // 不再是单发脉宽；下降斜率仍用于连发热量预留的保守停止距离。两者必须为正。
    c.loop.reference_slew = {500, 60};
    c.loop.requested_velocity_abs_max_rad_s = motor_cal.velocity_limit_rad_s;
    c.loop.effort_abs_max = current_limit;
    return c;
}
inline ShooterExecutor::Config shooterExecutionConfig(bool unloaded_relative = false,
                                                      const VehicleCalibration &cal = kActiveCalibration) {
    const auto &motors = cal.shooter.friction;
    ShooterExecutor::Config c{};
    c.friction_speed_rad_s = cal.shooter.friction_speed_rad_s;
    // 调参：直驱摩擦轮就绪容差（rad/s）与稳定驻留时间（ms）；按 target ≈ 500 rad/s 的 ±5% 起步。
    c.friction_tolerance_rad_s = 25.0f;
    c.friction_dwell_ms = 150;
    c.friction_direction = {motors[0].direction, motors[1].direction};
    c.dial_direction = cal.shooter.dial.direction;
    c.dial_step_rad = cal.shooter.dial_step_rad;
    c.dial_speed_rad_s = cal.shooter.dial_speed_rad_s;
    c.heat_per_round = cal.shooter.heat_per_round;
    // 调参：连发进展/卡弹判定的位置容差，rad。
    c.dial_tolerance_rad = 0.03f;
    // 调参：下一分度相位容差 rad；先测无弹停转偏差，过大可能跨过尚未到达的分度。
    c.dial_phase_tolerance_rad = 0.03f;
    // 调参：连发无进展保护期限，ms；保留超时停机，不自动补发。
    c.jam_timeout_ms = 1500;
    // 调参：视觉请求保持时间，ms；把稀疏的视觉 fire_requested 桥接成连续驱动，手操不受影响。
    c.feed_hold_ms = 120;
    c.allow_relative_dial_reseed = unloaded_relative;
    return c;
}

inline ShooterExecutor::Config shooterExecutionConfig(const VehicleCalibration &cal, bool unloaded_relative = false) {
    return shooterExecutionConfig(unloaded_relative, cal);
}
} // namespace skywalker::robotics::vehicle
