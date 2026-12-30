#pragma once
#include <robotics/execution/big_yaw_executor.hpp>
#include <robotics/execution/big_yaw_heading_follower.hpp>
#include <robotics/vehicle/calibration.hpp>
#include <robotics/vehicle/motion_profile.hpp>
namespace skywalker::robotics::vehicle {
inline motor::dm::Config bigYawHardware(const VehicleCalibration &cal = kActiveCalibration) {
    // TODO(hardware): confirm MIT mode and PMAX/VMAX/TMAX stored in the drive.
    const auto &axis = big_yaw_native_velocity_profile_confirmed ? cal.gimbal.reference_big_yaw : cal.gimbal.big_yaw;
    const motor::dm::J4310Options options{.id = axis.id,
                                          .master_id = axis.master_id,
                                          .position_max_rad = 12.5f,
                                          .velocity_max_rad_s = 30,
                                          .torque_max_nm = 10,
                                          .torque_limit_nm = axis.effort_limit,
                                          .timing = {.feedback_timeout_ms = 50,
                                                     .command_timeout_ms = 20,
                                                     .enable_timeout_ms = 3000,
                                                     .retry_interval_ms = 100}};
    return big_yaw_native_velocity_profile_confirmed ? motor::dm::j4310Velocity(options) : motor::dm::j4310Mit(options);
}
// 大 Yaw 速度环的 HIL 初始参数仅用于 MitVelocity / MitHeading。
// 默认 NativeVelocity 仍通过 drive_.setVelocity() 使用 J4310 内部速度环，不受这些参数影响。
inline control::VelocityMotor::Config bigYawMotorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    const auto &axis = cal.gimbal.big_yaw;
    control::VelocityMotor::Config c{};
    c.effort_unit = control::EffortUnit::NewtonMeter;
    // MitVelocity 采用 Hybrid MIT，驱动端 kd=1.90（经 12 s/run 实验 D/F 共 54 组扫参：1.25/1.55/1.90/2.35/2.80，
    // 1.90 两次独立复现最高 mean_plate=0.587、min_plate=0.439、max_by_trq_rms=2.01 N·m 且 by_disables=0；
    // 高于 1.90 在 belt_play 下过阻尼回退，0.582 -> 0.560 -> 0.536），MCU 端提供限幅积分和前馈补偿。
    // 实车仍推荐默认的 NativeVelocity。
    // Hybrid MIT 台架核对清单：
    // 1) 核实实物 DM-J4310 寄存器中的 PMAX/VMAX/TMAX 与 bigYawHardware() 一致（12.5 / 30 / 10）。
    // 2) 空载验证驱动侧 kd=1.90 的阻尼缩放与符号方向，避免正反馈飞车。
    // 3) 带载慢速阶跃时监测电机温升与 RMS 力矩，确保 RMS 力矩 < 3.0 N·m（连续额定值）。
    // 4) 以上台架确认全部完成后，才考虑将实车默认 SKYWALKER_BIG_YAW_BACKEND_MODE
    //    从 0（NativeVelocity）切换至 1（MitVelocity）。
    c.mit_velocity_kd = 1.90f;
    c.loop.regulator.feedback = {.kp = 0.0f,
                                 .ki = 24.0f,
                                 .kd = 0.0f,
                                 .derivative_tau_s = 0,
                                 .integral_min = -2.0f,
                                 .integral_max = 2.0f,
                                 .output_min = -2.2f,
                                 .output_max = 2.2f,
                                 .deadband = 0,
                                 .dt_min_s = 0.0002f,
                                 .dt_max_s = 0.020f};
    // 速度参考升/降斜率（电机轴 rad/s²）：与 big_yaw_native_acceleration_rad_s2 同量级。
    c.loop.reference_slew = {30.0f, 30.0f};
    // 速度反馈滤波时间常数（s）：抑制 CAN 反馈量化噪声，过大会拖慢响应。
    c.loop.measurement_filter_tau_s = 0.005f;
    // 速度软死区（电机轴 rad/s）：小速度不输出力矩，避免静止时来回顶。
    c.loop.soft_deadband_rad_s = 0.02f;
    // 速度指令绝对上限（电机轴 rad/s）= 关节标定上限 × 传动比。
    c.loop.requested_velocity_abs_max_rad_s = axis.velocity_limit_rad_s * axis.gear_ratio;
    // 力矩绝对上限（N·m）。
    c.loop.effort_abs_max = axis.effort_limit;
    return c;
}
inline constexpr BigYawExecutor::Config bigYawExecutionConfig(const VehicleCalibration &cal = kActiveCalibration) {
    BigYawExecutor::Config c{};
    // 仅 MitHeading 启用执行器内部的航向锁。
    c.heading_lock_enabled = big_yaw_heading_lock_enabled;
    // 原生速度后端是否已确认可用；未确认为 false 时执行器拒绝运行。
    c.native_velocity_mode_confirmed = big_yaw_native_velocity_profile_confirmed;
    // 原生速度模式的目标加速度（电机轴 rad/s²）：来自 calibration.hpp 的调参常量。
    c.native_velocity_acceleration_rad_s2 = cal.big_yaw_heading.native_acceleration_rad_s2;
    // MIT 速度后端是否已确认可用（与原生速度二选一）。
    c.mit_mode_confirmed = big_yaw_mit_mode_confirmed;
    // 启动时大 Yaw 相对底盘的前向对齐是否已确认。
    c.heading_reference_confirmed = startup_heading_alignment_confirmed;
    // 航向锁路径的力矩上限（N·m）。
    c.heading.torque_max_nm = cal.gimbal.big_yaw.effort_limit;
    const auto &axis = big_yaw_native_velocity_profile_confirmed ? cal.gimbal.reference_big_yaw : cal.gimbal.big_yaw;
    // 最终关节速率上限（rad/s）：应用侧与执行器都按它钳制。
    c.rate_abs_max_rad_s = axis.velocity_limit_rad_s;
    // 电机轴 → 关节的传动比，只在这里以及执行器里各用一次。
    c.motor_to_joint_ratio = axis.gear_ratio;
    // 电机正方向 → 关节/世界正方向（从上方看逆时针）的符号，只取 ±1。
    c.direction = axis.direction;
    return c;
}
// World-heading follower for the FollowCenter request. Output is a physical
// joint rate; BigYawExecutor applies direction and ratio exactly once.
inline BigYawWorldHeadingFollower::Config bigYawHeadingFollowerConfig(
                                                                      const VehicleCalibration &cal = kActiveCalibration) {
    const auto &axis = big_yaw_native_velocity_profile_confirmed ? cal.gimbal.reference_big_yaw : cal.gimbal.big_yaw;
    BigYawWorldHeadingFollower::Config c{};
    // 航向 P 增益（1/s）：把“捕获目标 - 实测航向”的误差转成额外世界速率。
    c.heading_kp = cal.big_yaw_heading.heading_kp;
    // 航向修正量上限（rad/s）：P 项最多加多少世界速率。
    c.heading_rate_max_rad_s = cal.big_yaw_heading.heading_rate_max_rad_s;
    // 捕获目标最多领先实测航向多少（rad）：防止跟随失败后误差绕过 ±π 反向修正。
    c.heading_error_max_rad = 1.5707963f;
    // 角速度 PI 的 P / I：作用于“目标世界角速度 - 实测头部角速度”。
    c.rate_kp = cal.big_yaw_heading.rate_kp;
    c.rate_ki = cal.big_yaw_heading.rate_ki;
    // 角速度积分上限（rad/s），同时参与抗饱和判断。
    c.rate_integral_max_rad_s = cal.big_yaw_heading.integral_max_rad_s;
    // 最终关节速率输出上限（rad/s），与执行器 rate_abs_max 一致。
    c.output_max_rad_s = axis.velocity_limit_rad_s;
    // 零速判定的浮点噪声容差（rad/s）。
    c.release_epsilon_rad_s = cal.big_yaw_heading.release_epsilon_rad_s;
    // 双 Yaw 分配器的大 Yaw 世界意图是连续轨迹：反向点和“持续前馈 + 回中”抵消
    // 都会自然穿过零速。只有零请求持续 100 ms 才按松杆处理，避免每次过零都丢弃
    // 已积累的航向目标；0 = 旧行为（第一个零速周期就捕获）。
    c.stop_capture_dwell_s = 0.1f;
    // 静止保持死区（rad，约 0.46°）：请求为零时，死区内的航向误差不产生修正，
    // 否则 P 环会一直追陀螺噪声，大 Yaw 微调不停，小 Yaw 也就跟着抖。
    // 调大 → 更稳但允许更大的缓慢漂移；调小 → 更准但低速容易微振。
    c.hold_deadband_rad = 0.008f;
    return c;
}
} // namespace skywalker::robotics::vehicle
