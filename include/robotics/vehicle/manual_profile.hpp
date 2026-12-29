#pragma once

#include <robotics/chassis/spin_speed_profile.hpp>
#include <robotics/command/command_manager.hpp>
#include <robotics/gimbal/dual_yaw_motion_allocator.hpp>
#include <robotics/gimbal/head_imu_vision_controller.hpp>
#include <robotics/gimbal/inertial_gimbal.hpp>
#include <robotics/gimbal/yaw_centering.hpp>
#include <robotics/vehicle/gimbal_profile.hpp>

namespace skywalker::robotics::vehicle {
inline constexpr std::uint32_t manual_command_timeout_ms = gimbal_command_timeout_ms;
// 调参：巡航（左 Middle + 右上/右下）无有效视觉目标时的本地扫描速度，
// 单位 rad/s 的头部世界偏航角速度。方向沿用头部世界坐标约定；
// 0.3 rad/s 约 17.2°/s，是按机构行程、视场和场地待实测的初值。
inline constexpr float cruise_yaw_rate_rad_s = 0.6f;
static_assert(cruise_yaw_rate_rad_s != 0 && cruise_yaw_rate_rad_s <= manual_max_gimbal_yaw_rate_rad_s);
// 调参：巡航俯仰摆头。速率单位 rad/s（0 = 只保持入口关节角），
// 幅度单位 rad，是相对“进入扫描时实测角”的单边行程。
// Pitch 全程只有 pitch_min_rad..pitch_max_rad（2.60..3.40 rad），0.15 rad 约 8.6°；
// 两端各留 margin，避免每次折返都撞软限位形成锯齿。
inline constexpr float cruise_pitch_rate_rad_s = 1.6f;
inline constexpr float cruise_pitch_span_rad = 1.0f;
inline constexpr float cruise_pitch_margin_rad = 0.02f;
inline constexpr float cruise_pitch_min_rad = pitch_min_rad + cruise_pitch_margin_rad;
inline constexpr float cruise_pitch_max_rad = pitch_max_rad - cruise_pitch_margin_rad;
static_assert(cruise_pitch_rate_rad_s >= 0 && cruise_pitch_rate_rad_s <= manual_max_gimbal_pitch_rate_rad_s,
              "cruise pitch rate must fit the pitch joint budget");
static_assert(cruise_pitch_span_rad > 0 && cruise_pitch_min_rad < cruise_pitch_max_rad,
              "cruise pitch span must fit inside the pitch travel");
// Old physical joint-direction hint retained for standalone benches;
// reference-v4 world-rate commands must NOT apply this factor.
inline constexpr float big_yaw_wire_direction = -1.0f;
// 调参：整车合并档位（摇杆 + 键鼠）的鼠标灵敏度，单位 1/原始透传单位。
// 鼠标增量先乘该比例转成归一化角速度，再乘 max_gimbal_yaw/pitch_rate_rad_s，
// 所以它只改变未饱和区的灵敏度，不改变最大角速度。
// 原值 0.002（x=500 原始单位即到满幅）；现在放大 3 倍，鼠标手感更跟手。
inline constexpr float manual_mouse_yaw_scale = 0.08f, manual_mouse_pitch_scale = 0.04f;
// 调参：键鼠方向过渡时间，单位 s。WASD 是开关量，按住 W 再切 A/D 时底盘目标方向
// 会瞬间旋转 45°，舵向目标跳变会拉满舵向电流；按该时间把归一化 vx/vy 线性推进到
// 新组合，插入中间方向指令。0 = 关闭（恢复硬切），调大更柔和（0.1~0.4 起步）。
inline constexpr float manual_keyboard_direction_transition_s = 0.2f;
static_assert(manual_keyboard_direction_transition_s >= 0, "keyboard direction transition must be non-negative");
inline constexpr CommandManager::Config manualCommandConfig(const VehicleCalibration &cal = kActiveCalibration) {
    auto c = gimbalCommandConfig(cal);
    c.require_external_run_gate = true;
    c.max_chassis_vx_m_s = cal.manual.max_vx_m_s;
    c.max_chassis_vy_m_s = cal.manual.max_vy_m_s;
    c.max_chassis_wz_rad_s = cal.manual.max_wz_rad_s;
    c.keyboard_direction_transition_s = manual_keyboard_direction_transition_s;
    c.mapper.mouse_yaw_scale = manual_mouse_yaw_scale;
    c.mapper.mouse_pitch_scale = manual_mouse_pitch_scale;
    return c;
}
static_assert(manualCommandConfig().max_chassis_wz_rad_s > 0);
static_assert(manual_mouse_yaw_scale > 0 && manual_mouse_pitch_scale > 0, "mouse sensitivity must be positive");
inline InertialGimbalAdapter::Config manualInertialConfig(const VehicleCalibration &cal = kActiveCalibration) {
    InertialGimbalAdapter::Config c{};
    c.yaw = yawAxisConfig(cal);
    c.pitch = pitchAxisConfig(cal);
    c.yaw_direction = cal.gimbal.small_yaw.direction;
    c.pitch_direction = cal.gimbal.pitch.direction;
    c.pitch_locked = false;
    c.allow_unknown_quality = true;
    return c;
}
// 整车头部 CAN IMU 姿态外环；机械限位与电机 PID 仍由共享两轴配置负责。
inline InertialGimbalAdapter::Config sentryInertialConfig(const VehicleCalibration &cal = kActiveCalibration) {
    auto c = manualInertialConfig(cal);
    // 姿态误差转关节速度的增益，单位 1/s；Yaw/Pitch 独立于电机位置环 P。
    c.yaw_kp = 3.0f;
    c.pitch_kp = 3.0f;
    // 头部实测角速度误差的阻尼系数，抑制惯性外环超调。
    c.gyro_damping = 0.1f;
    c.pitch.max_rate_rad_s = cal.manual.max_gimbal_pitch_rate_rad_s;
    // 保留视觉完整世界目标；大偏差由回中链路逐步转交大 Yaw。
    // 这里只限制执行速度，不能截断目标角。
    c.max_goal_lead_rad = 0;
    // Pitch 不套用同一超前角：Rate 模式的 Pitch 目标是积分器，钳制会把它
    // 钉在“实测+超前角”上，松杆后持续朝限位爬行并在端点锁死。绝对视觉目标
    // 也先保持不钳制，等 Pitch 方向与机械端点实测后再单独评估。
    c.pitch_max_goal_lead_rad = 0;
    return c;
}
inline HeadImuVisionController::Config sentryVisionImuConfig(const VehicleCalibration &cal = kActiveCalibration) {
    HeadImuVisionController::Config c{};
    c.yaw_direction = cal.gimbal.small_yaw.direction;
    c.pitch_direction = cal.gimbal.pitch.direction;
    c.yaw_min_rad = cal.gimbal.yawMinRad();
    c.yaw_max_rad = cal.gimbal.yawMaxRad();
    c.pitch_min_rad = cal.gimbal.pitch_min_rad;
    c.pitch_max_rad = cal.gimbal.pitch_max_rad;
    c.max_inertial_pitch_rad = 0.9f;
    c.yaw_angle_kp = 16.5f;
    c.yaw_angle_deadband_rad = 0.0005f;
    c.yaw_rate_ff_gain = 1.0f;
    c.yaw_max_rate_rad_s = 7.0f;
    c.pitch_angle_kp = 13.0f;
    c.pitch_angle_deadband_rad = 0.0008f;
    c.pitch_rate_ff_gain = 1.0f;
    c.pitch_max_rate_rad_s = 5.5f;
    c.yaw_brake_decel_rad_s2 = 20.0f;
    c.yaw_limit_margin_rad = 0.03f;
    c.pitch_brake_decel_rad_s2 = 25.0f;
    c.pitch_limit_margin_rad = 0.02f;
    c.limit_return_kp = 8.0f;
    return c;
}
// 调参：变速小陀螺。曲线本身在 calibration.hpp 的 spinRateCurveRadS()。
inline constexpr SpinSpeedProfile::Config spinProfileConfig(const VehicleCalibration &cal = kActiveCalibration) {
    SpinSpeedProfile::Config c{};
    c.max_rate_rad_s = cal.spin.rate_max_rad_s;
    c.acceleration_limit_rad_s2 = cal.spin.acceleration_limit_rad_s2;
    c.deceleration_rad_s2 = cal.spin.deceleration_limit_rad_s2;
    c.stop_epsilon_rad_s = cal.spin.stop_epsilon_rad_s;
    c.curve = cal.spin;
    return c;
}
static_assert(spinProfileConfig().max_rate_rad_s > 0);
// 【已作废】旧的大 Yaw 回中参数：只按小 Yaw 偏角产生一个速度请求。
// 正式云台已改用 dualYawAllocatorConfig() 的主动分配（持续前馈 + 实测残差 +
// 行程预测），本工厂仅保留给历史 bringup 与契约测试，不要在新代码中引用。
inline YawCenteringController::Config manualCenteringConfig(const VehicleCalibration &cal = kActiveCalibration) {
    YawCenteringController::Config c{};
    c.center_rad = cal.gimbal.yaw_center_rad;
    c.follow_direction = cal.gimbal.small_yaw.direction;
    c.max_rate_rad_s = 0.6f;
    c.acceleration_rad_s2 = 0.8f;
    return c;
}
// ============================================================================
// 双 Yaw 调参入口索引（按“先标定方向/参考 → 再测单轴能力 → 最后调分工”的顺序改，
// 不要一次同时改多个分组，否则无法判断改善或恶化来自哪一层）
//
//   1) 几何、方向与电机标定：include/robotics/vehicle/calibration.hpp
//        MotorCalibration 字段顺序 = {id, master_id, gear_ratio, direction,
//        effort_limit, velocity_limit_rad_s, encoder_zero_ticks}
//        small_yaw / pitch / big_yaw / reference_big_yaw 四组标定；
//        yaw_low_ticks/yaw_high_ticks = 小 Yaw 软件端点，yaw_center_rad = 小 Yaw 中心，
//        reference_big_yaw_forward_zero_rad = 大 Yaw 相对底盘前向零点，
//        big_yaw_native_acceleration_rad_s2 = 大 Yaw 执行器目标加速度。
//   2) 小 Yaw 电机环与机械限位：include/robotics/vehicle/gimbal_profile.hpp
//        yawHardware()（GM6020 ID/电流/编码器零点/超时）、
//        yawMotorConfig()（位置环 + 速度内环 PID、参考斜率、速度/电流上限）、
//        yawAxisConfig()（软限位端点、限速、限位停发策略）。
//   3) 大 Yaw 底盘侧执行：include/robotics/vehicle/big_yaw_profile.hpp
//        bigYawHardware()（J4310 后端与 PMAX/VMAX/TMAX）、
//        bigYawMotorConfig()（速度内环）、bigYawExecutionConfig()（关节限速/传动比/方向）、
//        bigYawHeadingFollowerConfig()（世界航向闭环、零速捕获驻留）。
//   4) 大小 Yaw 分工：本文件 dualYawAllocatorConfig()，只有这里决定“谁承担多少”。
//   5) 头部姿态外环：本文件 sentryInertialConfig()（yaw_kp / gyro_damping）。
//   6) 输入灵敏度：本文件 manual_mouse_yaw/pitch_scale 与 calibration.hpp 的
//        manual_max_gimbal_yaw_rate_rad_s / manual_max_gimbal_pitch_rate_rad_s。
// ============================================================================

// 双 Yaw 分配器：正式云台唯一的大小 Yaw 分工点。
//
// 所有几何量都取自 calibration.hpp 已标定的编码器端点/中心，能力量取自电机标定；
// 这里只给“保守预算”，不代表实测加速度能力。调参顺序见
// docs/dev/双Yaw速度加速度分配与视觉轨迹控制方案.md 第 10 节：先标定方向与参考，
// 再单独测两轴响应，最后才改这里的持续/快变分配。
inline DualYawAllocatorConfig dualYawAllocatorConfig(const VehicleCalibration &cal = kActiveCalibration) {
    DualYawAllocatorConfig c{};
    // ---- 小 Yaw 关节几何（编码器坐标，全部来自 calibration.hpp）----
    // 小 Yaw 工作中心：回中要停住的位置，不是编码器零点；改端点时必须同步改它。
    c.joint_center_rad = cal.gimbal.yaw_center_rad;
    // 软件行程两端（rad，编码器坐标）：小 Yaw 允许的最小/最大关节角。
    c.joint_min_rad = cal.gimbal.yawMinRad();
    c.joint_max_rad = cal.gimbal.yawMaxRad();
    // 编码器 → 头部相对角的正负号，只取 ±1，且只在这一处应用一次。
    c.joint_direction = cal.gimbal.small_yaw.direction;
    // 端点前保留的机械/测量余量（rad，约 1.7°）；调大只会更早把运动交给大 Yaw。
    c.joint_margin_rad = 0.03f;
    // 位置偏差允许量（rad）：与 yawMotorConfig() 的位置环死区 0.012 一致，
    // 用于判定“已经贴边”，不是再算一次死区。
    c.joint_tolerance_rad = 0.012f;
    // 小 Yaw 可执行关节速度上限（rad/s，编码器坐标），直接取 GM6020 输出轴标定。
    c.joint_rate_max_rad_s = cal.gimbal.small_yaw.velocity_limit_rad_s;
    // ---- 头部世界速率预算（大小 Yaw 合计能产生的世界角速度）----
    // 头部世界速率硬上限（rad/s）：1 kHz 闭环下允许更高短时修正带宽。
    c.head_rate_max_rad_s = 8.0f;
    // 头部世界加速度上限（rad/s²）：放宽头部加速窗，避免拖慢起步与换向。
    c.head_acceleration_max_rad_s2 = 60.0f;
    // 头部 jerk 上限（rad/s³）：0 = 关闭 jerk 整形，只做每周期加速度钳制。
    c.head_jerk_max_rad_s3 = 0;
    // 持续运动预算（rad/s）：长期可交给大 Yaw 的世界速率，必须 ≤ head_rate_max。
    c.head_steady_rate_max_rad_s = cal.manual.max_gimbal_yaw_rate_rad_s;
    // ---- 大 Yaw 世界意图（发给底盘的 world rate，不是关节速度）----
    // 大 Yaw 世界意图上限（rad/s）：500 Hz 板间链路下放宽跟随余量，避免小 Yaw 频繁贴边。
    c.big_intent_max_rad_s = 4.5f;
    // 大 Yaw 世界意图加速度上限（rad/s²），为大 Yaw 跟随修正保留加速度余量。
    c.big_acceleration_max_rad_s2 = 30.0f;
    // 大 Yaw jerk 上限（rad/s³）：0 = 关闭。
    c.big_jerk_max_rad_s3 = 0;
    // 大 Yaw 意图收敛增益（1/s）：把“持续分量 + 回中”拉向世界意图的速度。
    c.big_track_gain_s_inv = 8.0f;
    // ---- 快慢分离（决定高频由谁承担）----
    // 手动持续运动提取时间常数（s）：加快大 Yaw 接管持续转向。
    c.slow_tau_s = 0.08f;
    // 视觉持续运动时间常数（s）：低频持续跟靶由大 Yaw 承担，高频抖动由小 Yaw 吸收。
    c.vision_slow_tau_s = 0.12f; // 大 yaw 更早跟随持续横移，仍滤除高频抖动。
    // 视觉角度误差 → 头部速率增益（1/s）：与 HeadImuVisionController 外环对齐。
    c.vision_angle_gain_s_inv = 16.5f;
    // ---- 小 Yaw 关节加减速能力（用来收紧头部加速度窗）----
    c.joint_acceleration_max_pos_rad_s2 = 60.0f;
    c.joint_acceleration_max_neg_rad_s2 = 60.0f;
    // ---- 分段非线性回中（小偏角温和不扰动瞄准，大偏角快速拉回留足余量）----
    // 回中死区（rad，约 0.5°）：中心附近不动，避免来回微抖。
    c.center_deadband_rad = 0.0087f;
    // 视觉专用回中死区（rad，约 5.7°）：在余量内吸收小幅自瞄，避免大 Yaw 滞后叠加过冲。
    c.vision_center_deadband_rad = 0.10f;
    // 小偏角回中比例增益（拐点以下）：保持温和不干扰精细瞄准。
    c.center_kp_rad_s_per_rad = 2.0f;
    // 分段拐点（rad，约 9.2°）与大偏角高增益斜率：偏离增大时迅速拉高大 Yaw 回中速率。
    c.center_high_threshold_rad = 0.16f;
    c.center_high_kp_rad_s_per_rad = 7.0f;
    // 回中速率上限（rad/s）：释放大偏角急转时的回中瓶颈。
    c.center_rate_max_rad_s = 2.5f;
    // ---- 小 Yaw 外向制动包络（行程保护）----
    // 制动反应延迟（s）：1 kHz 控制 + 500 Hz 板间下整链延迟显著降低。
    c.brake_delay_s = 0.012f;
    // 延迟期间最坏的外向加速度（rad/s²）。
    c.brake_outward_acceleration_rad_s2 = 6.0f;
    // 有保证的制动减速度（rad/s²）：1 kHz 内环下的制动能力。
    c.brake_deceleration_rad_s2 = 20.0f;
    // ---- 大 Yaw 实际跟不上时的预算收缩 ----
    // 判定“大 Yaw 没跟上”的速率误差阈值（rad/s）。
    c.tracking_error_rad_s = 0.35f;
    // 预算收缩下限（0..1）：最差情况下头部速率预算保留的比例。
    c.tracking_budget_scale_min = 0.4f;
    // 预算收缩/恢复斜率（1/s）：决定收缩快慢，太小会滞后、太大会抖。
    c.tracking_budget_slew_per_s = 0.5f;
    // ---- 静止锁存（防止残余速率持续发给底盘）----
    // 速率静止阈值（rad/s）：所有分量都在此以内才锁存为精确 0。
    c.still_rate_epsilon_rad_s = 0.01f;
    // 加速度静止阈值（rad/s²）：与上面一起判定静止。
    c.still_acceleration_epsilon_rad_s2 = 0.05f;
    // 静止时小 Yaw 归谁管：true = 只保持相对关节角，世界角完全交给大 Yaw；
    // false = 继续按 -direction×载体速度 补偿（第二个世界保持积分器，停杆后
    // 会把陀螺零偏/噪声积成小幅来回，实测 I23/I47 同时振荡就是这个）。
    c.still_hold_joint_relative = true;
    // ---- 时间与新鲜度 ----
    // 小 Yaw 关节反馈超时（us）：超过按 Feedback 拒绝分配。
    c.feedback_timeout_us = 50000;
    // 输入源超时（us）：超过走退化本地路径（仍带同一套行程保护）。
    c.source_timeout_us = 100000;
    // 允许的最大控制周期（us）：超过按 Cycle 处理，不跨周期积分。
    c.max_cycle_us = 20000;
    // 越界退出滞回（0..1 的预算比例）：实测外向速度必须回落到预算的 80% 才
    // 允许再次外向。1 = 用旧行为（一低于预算立刻放开），端点噪声会来回翻。
    c.brake_release_scale = 0.8f;
    // 两次进入制动包络触发重播种的最小间隔（us）。
    c.reseed_interval_us = 100000;
    // ---- 计划角超前保护 ----
    // 计划角最多领先实测头部角 0.5 rad：小 Yaw 被行程卡住时不允许无限累积，
    // 但最终目标本身仍由输入每周期重新给出，不会被截短。
    c.head_angle_lead_max_rad = 0.5f;
    return c;
}
} // namespace skywalker::robotics::vehicle
