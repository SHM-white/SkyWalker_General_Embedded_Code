#pragma once

#include <cstdint>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <control/position_motor.hpp>
#include <drivers/imu/dm_imu_can.hpp>
#include <drivers/motor/dji_motor.hpp>
#include <drivers/motor/dm_motor.hpp>
#if defined(CONFIG_SKYWALKER_COMMAND_SERVICE)
#include <robotics/command/command_manager.hpp>
#endif
#include <robotics/gimbal/gimbal_axis.hpp>
#include <robotics/gimbal/gimbal_executor.hpp>
#include <robotics/vehicle/calibration.hpp>

namespace skywalker::robotics::vehicle {
// Values and side-effect-free configuration factories only. Applications own
// their devices, receivers, motor instances, startup order and execution loops.
// 视觉/编码器回退 Rate 桥接的速度前馈增益：实车初调先保守，Pitch 几何参考暂关闭前馈。
inline constexpr float yaw_velocity_feedforward_gain = 0.5f;
inline constexpr float pitch_velocity_feedforward_gain = 0.0f;
static_assert(small_yaw.gear_ratio == 1 && pitch.gear_ratio == 1,
              "Native joint profiles require an explicit external gearbox transform otherwise");
static_assert(yaw_low_ticks < yaw_high_ticks && yaw_high_ticks < 8192 && small_yaw.encoder_zero_ticks < 8192);

inline motor::dji::Config yawHardware(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &axis = cal.gimbal.small_yaw;
    return motor::dji::gm6020({.id = axis.id,
                               .current_limit_a = axis.effort_limit,
                               .encoder_zero_ticks = axis.encoder_zero_ticks,
                               .current_mode_confirmed = cal.confirmations.connections,
                               .timing = {.feedback_timeout_ms = 20,
                                          .command_timeout_ms = 20,
                                          .enable_timeout_ms = 100,
                                          .retry_interval_ms = 100}});
}
inline motor::dm::Config pitchHardware(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &axis = cal.gimbal.pitch;
    return motor::dm::j4310Mit({.id = axis.id,
                                .master_id = axis.master_id,
                                .position_max_rad = 12.5f,
                                .velocity_max_rad_s = 30.0f,
                                .torque_max_nm = 10.0f,
                                .torque_limit_nm = axis.effort_limit,
                                .timing = {.feedback_timeout_ms = 50,
                                           .command_timeout_ms = 20,
                                           .enable_timeout_ms = 3000,
                                           .retry_interval_ms = 100}});
}
// 小 Yaw 机械/执行配置，字段顺序与 GimbalAxisConfig 一致：
//   {topology, min_angle_rad, max_angle_rad, max_rate_rad_s, hold_on_zero_rate, reference_init}
//   - min/max_angle_rad：软限位端点，来自 calibration.hpp 的 yaw_min/max_rad（由 ticks 换算）
//   - max_rate_rad_s：关节限速，取 GM6020 输出轴标定
//   - hold_on_zero_rate：Rate 目标为 0 时保持当前位置，而不是松开
//   - reference_init：用标定反馈重建编码器参考（上电即按绝对反馈对齐）
inline constexpr GimbalAxisConfig yawAxisConfig(const VehicleCalibration &cal = kActiveCalibration) {
    return {AxisTopology::Limited, cal.gimbal.yawMinRad(), cal.gimbal.yawMaxRad(),
            cal.gimbal.small_yaw.velocity_limit_rad_s, true, AxisReferenceInit::CalibratedFeedback};
}
// Pitch 同理：限位/限速取自 calibration.hpp 的 pitch_min/max_rad 与 pitch 标定。
inline constexpr GimbalAxisConfig pitchAxisConfig(const VehicleCalibration &cal = kActiveCalibration) {
    return {AxisTopology::Limited, cal.gimbal.pitch_min_rad, cal.gimbal.pitch_max_rad,
            cal.gimbal.pitch.velocity_limit_rad_s, true, AxisReferenceInit::CalibratedFeedback};
}

inline skywalker::control::PositionMotor::Config yawMotorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    skywalker::control::PositionMotor::Config c{};
    c.effort_unit = skywalker::control::EffortUnit::Ampere;
    c.reference = skywalker::control::PositionReference::DriverContinuous;
    // 调参：先确认速度内环，再改位置外环增益/积分限幅；保持原有初值，
    // 不通过提高 kp 掩盖速度、电流饱和。deadband 单位 rad，0.012约0.69°；
    // 根据静止噪声与机械间隙逐步缩小，不能直接清零来消除微调台阶。
    c.loop.position = {.kp = 35.0f,
                       .ki = 0.5f,
                       .kd = 3.6f,
                       .derivative_tau_s = 0.01f,
                       .integral_min = -0.6f,
                       .integral_max = 0.6f,
                       .output_min = -4.0f,
                       .output_max = 4.0f,
                       .deadband = 0.004f,
                       .dt_min_s = 0.0002f,
                       .dt_max_s = 0.020f};
    // 调参：Yaw 编码器回退速度内环（实车安全起步值）。误差单位 rad/s，输出单位 A。
    c.loop.velocity.regulator.feedback = {.kp = 0.45f,
                                          .ki = 0.45f,
                                          .kd = 0.0f,
                                          .derivative_tau_s = 0.0f,
                                          .integral_min = -0.8f,
                                          .integral_max = 0.8f,
                                          .output_min = -3.0f,
                                          .output_max = 3.0f,
                                          .deadband = 0.0f,
                                          .dt_min_s = 0.0002f,
                                          .dt_max_s = 0.020f};
    // 调参：速度参考升/降斜率（rad/s²），实车先保守再逐步放宽。
    c.loop.velocity.reference_slew = {60.0f, 60.0f};
    // 调参：速度反馈滤波时间常数（s）；软死区单位 rad/s。
    c.loop.velocity.measurement_filter_tau_s = 0.005f;
    c.loop.velocity.soft_deadband_rad_s = 0.0f;
    // 调参：内环速度/电流上限；与硬件能力协调，鼠标灵敏度独立设置。
    c.loop.velocity.requested_velocity_abs_max_rad_s = 12.0f;
    c.loop.velocity.effort_abs_max = 3.0f;
    // 视觉 Rate 桥接：只在本轴确实由视觉 Rate 路径驱动时生效，默认增益见文件顶部。
    c.loop.velocity_feedforward_gain = yaw_velocity_feedforward_gain;
    // 头部 IMU 速度内环以 A 为单位，惯量补偿由 external_acceleration_effort_gain 提供。
    c.has_external_velocity = true;
    c.external_velocity.regulator.feedback = {.kp = 1.65f,
                                              .ki = 2.6f,
                                              .kd = 0.0f,
                                              .derivative_tau_s = 0.0f,
                                              .integral_min = -0.9f,
                                              .integral_max = 0.9f,
                                              .output_min = -3.0f,
                                              .output_max = 3.0f,
                                              .deadband = 0.0f,
                                              .dt_min_s = 0.0002f,
                                              .dt_max_s = 0.020f};
    c.external_velocity.regulator.feedforward = {.k_bias = 0.0f,
                                                 .k_static = 0.035f,
                                                 .k_velocity = 0.34f,
                                                 .k_acceleration = 0.0f,
                                                 .k_gravity = 0.0f,
                                                 .velocity_epsilon = 0.08f,
                                                 .acceleration_epsilon = 0.0f,
                                                 .gravity_model = CONTROL_GRAVITY_NONE,
                                                 .static_friction_ramp_rad_s = 0.06f};
    c.external_velocity.reference_slew = {120.0f, 120.0f};
    c.external_velocity.measurement_filter_tau_s = 0.004f;
    c.external_velocity.soft_deadband_rad_s = 0.001f;
    c.external_velocity.requested_velocity_abs_max_rad_s = 10.0f;
    c.external_velocity.effort_abs_max = cal.gimbal.small_yaw.effort_limit;
    c.external_acceleration_effort_gain = 0.024f;
    return c;
}
// The feedforward config borrows the gravity table when use_table is true, so cal
// must outlive the returned motor config (rvalue temporaries are rejected below).
inline constexpr skywalker::control::PositionMotor::Config pitchMotorConfig(
    const VehicleCalibration &cal = kActiveCalibration) {
    skywalker::control::PositionMotor::Config c{};
    c.effort_unit = skywalker::control::EffortUnit::NewtonMeter;
    c.reference = skywalker::control::PositionReference::DriverContinuous;
    // 调参：Pitch 编码器回退位置外环（1 kHz 闭环）。
    c.loop.position = {.kp = 30.0f,
                       .ki = 0.6f,
                       .kd = 2.0f,
                       .derivative_tau_s = 0.01f,
                       .integral_min = -1.2f,
                       .integral_max = 1.2f,
                       .output_min = -6.0f,
                       .output_max = 6.0f,
                       .deadband = 0.003f,
                       .dt_min_s = 0.0002f,
                       .dt_max_s = 0.020f};
    // Pitch 编码器回退速度内环采用较低增益，减小背隙影响。
    c.loop.velocity.regulator.feedback = {.kp = 1.0f,
                                          .ki = 3.5f,
                                          .kd = 0.0f,
                                          .derivative_tau_s = 0.0f,
                                          .integral_min = -2.0f,
                                          .integral_max = 2.0f,
                                          .output_min = -5.0f,
                                          .output_max = 5.0f,
                                          .deadband = 0.0f,
                                          .dt_min_s = 0.0002f,
                                          .dt_max_s = 0.020f};
    // 调参：Pitch 编码器回退升/降斜率（rad/s²）与滤波时间常数（s）。
    c.loop.velocity.reference_slew = {50.0f, 50.0f};
    c.loop.velocity.measurement_filter_tau_s = 0.008f;
    c.loop.velocity.soft_deadband_rad_s = 0.005f;
    // 调参：机构速度/力矩上限，保留原值并按安全机械能力逐步确认。
    c.loop.velocity.requested_velocity_abs_max_rad_s = 6.0f;
    c.loop.velocity.effort_abs_max = 5.0f;
    c.loop.velocity_feedforward_gain = pitch_velocity_feedforward_gain;
    c.gravity_use_measured_position = cal.gimbal.pitch_gravity.use_table;
    // 查表模式下，两个速度内环均直接使用电机编码器实测角度。
    // 余弦模式使用相对水平位置的 Pitch 角度。
    c.encoder_gravity_zero_rad = cal.gimbal.vision_pitch_horizontal_rad;
    c.encoder_gravity_direction = cal.gimbal.pitch.direction;
    control_feedforward_config gravity{};
    gravity.velocity_epsilon = 0.08f;
    if (cal.gimbal.pitch_gravity.use_table) {
        gravity.gravity_model = CONTROL_GRAVITY_TABLE;
        gravity.gravity_table = cal.gimbal.pitch_gravity.table.data();
        gravity.gravity_table_count = cal.gimbal.pitch_gravity.table_count;
    }
    else {
        gravity.gravity_model = CONTROL_GRAVITY_COS;
        gravity.k_gravity = cal.gimbal.pitch_gravity.torque_nm;
        gravity.gravity_angle_offset_rad = cal.gimbal.pitch_gravity.angle_offset_rad;
    }
    c.loop.velocity.regulator.feedforward = gravity;
    c.loop.velocity.regulator.feedforward.k_static = 0.06f;
    c.loop.velocity.regulator.feedforward.k_velocity = 0.19f;
    c.loop.velocity.regulator.feedforward.static_friction_ramp_rad_s = 0.10f;
    c.external_velocity.regulator.feedforward = gravity;
    c.external_velocity.regulator.feedforward.k_static = 0.090f;
    c.external_velocity.regulator.feedforward.k_velocity = 0.205f;
    c.external_velocity.regulator.feedforward.static_friction_ramp_rad_s = 0.05f;
    // 外置头部 IMU 陀螺速度内环。
    c.has_external_velocity = true;
    c.external_velocity.regulator.feedback = {.kp = 1.15f,
                                              .ki = 1.4f,
                                              .kd = 0.0f,
                                              .derivative_tau_s = 0.0f,
                                              .integral_min = -0.6f,
                                              .integral_max = 0.6f,
                                              .output_min = -5.0f,
                                              .output_max = 5.0f,
                                              .deadband = 0.0f,
                                              .dt_min_s = 0.0002f,
                                              .dt_max_s = 0.020f};
    c.external_velocity.reference_slew = {180.0f, 180.0f};
    c.external_velocity.measurement_filter_tau_s = 0.006f;
    c.external_velocity.soft_deadband_rad_s = 0.002f;
    c.external_velocity.requested_velocity_abs_max_rad_s = 6.0f;
    c.external_velocity.effort_abs_max = 5.0f;
    c.external_acceleration_effort_gain = 0.015f;
    c.mit_damping_kd = 0.15f;
    return c;
}
skywalker::control::PositionMotor::Config pitchMotorConfig(const VehicleCalibration &&) = delete;

#if defined(CONFIG_SKYWALKER_COMMAND_SERVICE)
inline constexpr CommandManager::Config gimbalCommandConfig(const VehicleCalibration &cal = kActiveCalibration) {
    CommandManager::Config c{};
    c.mapper.input_profile = RemoteInputProfile::PhysicalRemote;
    c.max_gimbal_yaw_rate_rad_s = cal.manual.max_gimbal_yaw_rate_rad_s;
    c.max_gimbal_pitch_rate_rad_s = cal.manual.max_gimbal_pitch_rate_rad_s;
    c.input_timeout_ms = cal.gimbal.command_timeout_ms;
    c.require_referee_for_chassis = false;
    c.require_referee_for_gimbal = false;
    c.require_referee_for_shooter = false;
    // 发射机构先接线：手动档允许键鼠产生摩擦轮/发射请求，仲裁器据此产出
    // ShooterCommand（含单发事件戳）。摩擦轮/拨盘执行端与热量门控另行接入。
    c.enable_shooter = true;
    c.allow_auto = cal.confirmations.vision_execute && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER) &&
                   DT_HAS_ALIAS(vision_uart);
    c.expected_vision_reference = cal.imu.head_reference;
    return c;
}
#endif
inline GimbalExecutor::Config gimbalExecutionConfig(const VehicleCalibration &cal = kActiveCalibration) {
    return {.command_timeout_ms = cal.gimbal.command_timeout_ms,
            .source_timeout_us = cal.gimbal.command_timeout_ms * 1000ULL,
            .permission_timeout_ms = 300,
            .max_cycle_us = 20000};
}
inline imu::DmImuCanSource::Config headSensorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    imu::DmImuCanSource::Config c{};
#if DT_NODE_HAS_STATUS(DT_ALIAS(imu_can), okay)
    c.can = DEVICE_DT_GET(DT_ALIAS(imu_can));
#else
    c.can = DEVICE_DT_GET(DT_NODELABEL(can3));
#endif
    // The installed head IMU is a dedicated CAN3 quaternion reporter.
    // Changing transport/mode is a hardware-baseline change, not a stage option.
    c.feedback_id = 0x11;
    c.slave_id = 1;
    c.mode = imu::DmImuCanSource::Mode::ActiveReport;
    c.attitude = imu::DmImuCanSource::Attitude::Quaternion;
    c.reference = cal.imu.head_reference;
    c.sensor_to_body = cal.imu.head_sensor_to_body;
    return c;
}
} // namespace skywalker::robotics::vehicle
