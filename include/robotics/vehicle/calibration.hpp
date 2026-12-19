#pragma once

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <control/feedforward.h>
#include <core/measurement.hpp>

namespace skywalker::robotics::vehicle {
// One calibration source for the staged samples and the two vehicle roles.
// TODO(hardware): replace template values using the installed robot's records.
// Keep confirmation flags false until the corresponding bench has passed.
inline constexpr bool connections_confirmed = true;
inline constexpr bool imu_mounting_confirmed = true;
// 调参：视觉执行许可。置 true 且构建启用 AB 接收机、板级提供 vision-uart 别名后，
// 仲裁才会在 Auto 模式选用视觉；启用前必须完成视觉姿态链、参考系与超时验收。
inline constexpr bool vision_execute_confirmed = true;
// 调参：视觉目标的时间语义。AB 帧不带采样时间戳，解码器只能标本地接收时刻，
// 因此外推只使用“本地年龄 + 本常量”；确认真实采集/传输延迟后再填，未知时保持 0。
inline constexpr float vision_capture_latency_s = 0.0f;
inline constexpr bool power_model_calibrated = false;
inline constexpr bool shooter_constraints_confirmed = true;

struct MotorCalibration {
    std::uint8_t id = 0;
    std::uint16_t master_id = 0;
    // 调参：gear_ratio 为电机轴/输出轴转速比；direction 只取 ±1，按实际安装逐轴确认方向。
    float gear_ratio = 1, direction = 1;
    // 调参：effort_limit 为 DJI 电流 A 或 DM 力矩 N·m；velocity_limit 为输出轴 rad/s。
    // 提高速率前先确认输出饱和与机械能力，不能以增加电流补偿输入单位错误。
    float effort_limit = 0.5f, velocity_limit_rad_s = 10;
    // 调参：编码器零点，ticks；修改后需同步机械端点，不能用零点替代独立机械中心。
    std::uint16_t encoder_zero_ticks = 0;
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
template <std::size_t N> constexpr bool validMotorSet(const std::array<MotorCalibration, N> &motors) {
    for (std::size_t i = 0; i < N; ++i) {
        if (!motors[i].id || !validDirection(motors[i].direction) || !positive(motors[i].gear_ratio) ||
            !positive(motors[i].effort_limit) || !positive(motors[i].velocity_limit_rad_s) ||
            motors[i].encoder_zero_ticks >= 8192)
            return false;
        for (std::size_t j = 0; j < i; ++j)
            if (motors[i].id == motors[j].id || (motors[i].master_id && motors[i].master_id == motors[j].master_id))
                return false;
    }
    return true;
}

// TODO(calibration): ID/mode, current-mode firmware, output-shaft units and signs.
// 字段顺序（与 MotorCalibration 一致）：
//   {id, master_id, gear_ratio, direction, effort_limit, velocity_limit_rad_s, encoder_zero_ticks}
//   - effort_limit：DJI 电流上限 A / DM 力矩上限 N·m
//   - velocity_limit_rad_s：输出轴（关节）速度上限 rad/s
//   - encoder_zero_ticks：原始编码器零点，8192 ticks/转
inline constexpr MotorCalibration small_yaw{7, 0, 1, 1, 3.0f, 10, 5670};
// Pitch 编码器增大为抬头，与姿态/视觉 Pitch 低头为正的方向相反。
inline constexpr MotorCalibration pitch{1, 0x00, 1, -1, 10.0f, 10, 0};
inline constexpr MotorCalibration big_yaw{2, 0x12, 1, 1, 10.0f, 10, 0};
inline constexpr std::array<MotorCalibration, 2> friction{{
    {1, 0, 1, -1, 1.5f, 2000, 0},
    {2, 0, 1, 1, 1.5f, 2000, 0},
}};
inline constexpr MotorCalibration dial{4, 0, 36, 1, 10.0, 20, 0};
// Viewed from above with the robot's front at the top, motor IDs run
// counterclockwise: FL=1, RL=2, RR=3, FR=4 (both steer and drive buses).
// Controller arrays remain FL, FR, RL, RR, so their IDs are 1, 4, 2, 3.
// Candidate zeros below follow the original motor IDs, assuming IDs were not
// reassigned. After moving/reorienting modules, measure each forward-facing
// raw encoder again; installation order alone cannot determine a new zero.
// Encoder polarity is fixed for every motion mode.
inline constexpr float wheel_gear_ratio = 3591.0f / 187.0f;
// ID1=FL, ID2=RL, ID3=RR, ID4=FR; 0..8191 ticks, indexed by motor ID - 1.
// ID1 retains the old candidate from h7_framework-main-source.zip (2026-10-02).
// ID2 moved by 180deg: (2421 + 4096) % 8192 = 6517.
// IDs 3/4: clockwise 90deg from the old zeros, then another 180deg.
// Raw zero adjustments: 335+4096=4431, 1049+4096=5145.
inline constexpr std::array<std::uint16_t, 4> steer_zero_ticks_by_id{{3060, 6517, 4431, 5145}};
static_assert(steer_zero_ticks_by_id[0] < 8192 && steer_zero_ticks_by_id[1] < 8192 &&
                  steer_zero_ticks_by_id[2] < 8192 && steer_zero_ticks_by_id[3] < 8192,
              "steer encoder zero must be a 13-bit tick value");
// All four steering motors are mounted upside down: their native positive
// rotation opposes body-positive (CCW viewed from above). The hardware adapter
// applies this sign to angle/velocity feedback AND current output.
inline constexpr std::array<MotorCalibration, 4> legacy_steer{{
    {1, 0, 1, -1, 3.0f, 20, steer_zero_ticks_by_id[0]}, // FL
    {4, 0, 1, -1, 3.0f, 20, steer_zero_ticks_by_id[3]}, // FR
    {2, 0, 1, -1, 3.0f, 20, steer_zero_ticks_by_id[1]}, // RL
    {3, 0, 1, -1, 3.0f, 20, steer_zero_ticks_by_id[2]}, // RR
}};
// Preserve the original direction of each motor ID; reconfirm after remounting.
inline constexpr std::array<MotorCalibration, 4> legacy_wheel{{
    {1, 0, wheel_gear_ratio, -1, 20.0f, 50, 0}, // FL
    {4, 0, wheel_gear_ratio, 1, 20.0f, 50, 0},  // FR
    {2, 0, wheel_gear_ratio, 1, 20.0f, 50, 0},  // RL
    {3, 0, wheel_gear_ratio, -1, 20.0f, 50, 0}, // RR

}};
// Source: JJL0612/sentry_onlychassis 7c7e870 (2026-10-28), NOT a new measurement.
// Same FL/FR/RL/RR coordinates; hardware adapter owns both feedback/output signs.
enum class SwerveCalibrationSet { LegacyCandidate, Reference20261028Candidate };
inline constexpr SwerveCalibrationSet swerve_calibration_set = SwerveCalibrationSet::LegacyCandidate;
inline constexpr std::array<MotorCalibration, 4> reference_steer = [] {
    auto c = legacy_steer;
    constexpr std::uint16_t zeros[] = {3060, 986, 2383, 4390};
    for (std::size_t i = 0; i < 4; ++i) {
        c[i].encoder_zero_ticks = zeros[i];
        c[i].direction = -1;
    }
    return c;
}();
inline constexpr std::array<MotorCalibration, 4> reference_wheel = [] {
    auto c = legacy_wheel;
    for (auto &m : c)
        m.direction = -1;
    return c;
}();
inline constexpr auto steer = swerve_calibration_set == SwerveCalibrationSet::Reference20261028Candidate
                                  ? reference_steer
                                  : legacy_steer;
inline constexpr auto wheel = swerve_calibration_set == SwerveCalibrationSet::Reference20261028Candidate
                                  ? reference_wheel
                                  : legacy_wheel;
static_assert(validMotorSet(steer), "steer calibration must have unique IDs, +/-1 direction and valid limits");
static_assert(validMotorSet(wheel), "wheel calibration must have unique IDs, +/-1 direction and valid limits");
static_assert(validMotorSet(legacy_steer) && validMotorSet(reference_steer),
              "both steer calibration sets must be valid");
static_assert(validMotorSet(legacy_wheel) && validMotorSet(reference_wheel),
              "both wheel calibration sets must be valid");
static_assert(validMotorSet(friction), "friction calibration must have unique IDs, +/-1 direction and valid limits");
static_assert(validDirection(small_yaw.direction) && validDirection(pitch.direction) &&
                  validDirection(big_yaw.direction),
              "single-axis motor direction must be +/-1");
static_assert(small_yaw.encoder_zero_ticks < 8192 && pitch.encoder_zero_ticks < 8192 &&
                  big_yaw.encoder_zero_ticks < 8192,
              "DJI-compatible encoder zero must be a 13-bit tick value");
static_assert(positive(small_yaw.gear_ratio) && positive(pitch.gear_ratio) && positive(big_yaw.gear_ratio) &&
                  positive(small_yaw.effort_limit) && positive(pitch.effort_limit) && positive(big_yaw.effort_limit) &&
                  positive(small_yaw.velocity_limit_rad_s) && positive(pitch.velocity_limit_rad_s) &&
                  positive(big_yaw.velocity_limit_rad_s),
              "gear ratios, effort and velocity limits must be positive");
// J4310 bus IDs are also unverified; MIT backend remains unchanged.
// Joint speed includes body-rotation compensation above the world-follow target.
inline constexpr MotorCalibration reference_big_yaw{6, 0x11, 1, -1, 10.0f, 10.0f, 0};
static_assert(validDirection(reference_big_yaw.direction) && positive(reference_big_yaw.gear_ratio) &&
                  positive(reference_big_yaw.effort_limit) && positive(reference_big_yaw.velocity_limit_rad_s),
              "reference big-Yaw calibration must be valid");
// Calibrated encoder forward zero in the reference firmware, 2026-10-28.
// Confirm that the installed J4310 and CAN identity match before motor operation.
inline constexpr float reference_big_yaw_forward_zero_rad = 0.048638f;
inline constexpr float steer_position_kp = 60, steer_velocity_kp = 0.13f, steer_position_kd = 1.0f;
// A/(motor-shaft rad/s); swerve_profile converts once to wheel-shaft units.
inline constexpr float drive_rotor_velocity_kp = 0.08f;
inline constexpr core::TimeUs chassis_period_us = 2000, bench_command_lease_us = 1000000;

// 调参：手动底盘/云台速度上限，单位 m/s 或 rad/s。
inline constexpr float manual_max_vx_m_s = 1.0f, manual_max_vy_m_s = 1.0f, manual_max_wz_rad_s = 6.0f;
inline constexpr float manual_max_gimbal_yaw_rate_rad_s = 3.0f, manual_max_gimbal_pitch_rate_rad_s = 3.0f;
// 调参：小陀螺边平移的参考倍率；0..1。
inline constexpr float chassis_spin_forward_scale = 1.0f, chassis_spin_lateral_scale = 1.0f;
// 调参：小陀螺平移坐标变换的旋转相位超前补偿时间（秒），用于抵消舵向/驱动执行滞后。
inline constexpr float chassis_spin_heading_lead_s = 0.04f;

// ======================= 变速小陀螺 =======================
// 调参入口就是下面的 spinRateCurveRadS()：它是纯函数，输入“本次开启小陀螺后的
// 时间”，输出该时刻的目标车体世界自转角速度（rad/s，逆时针为正）。想加相位、
// 改频率、反向或换成分段/别的波形，都只改这一个函数；开关、松手回零、撤销停机
// 由 SpinSpeedProfile 负责。
// 平台速度上限；曲线返回值的绝对值也会被夹到这个范围。
inline constexpr float spin_rate_max_rad_s = manual_max_wz_rad_s;
// 三角函数调制频率，Hz；周期 = 1 / 该值（0.4 Hz 约 2.5 s 一个快慢循环）。
inline constexpr float spin_modulation_hz = 0.4f;
// 调制下界占平台速度的比例（0..1）；0.35 表示在 35%..100% 之间来回变。
inline constexpr float spin_min_rate_scale = 0.4f;
// 目标幅值变大时的斜率限制（rad/s²），用于开启瞬间与三角波上升段。
inline constexpr float spin_acceleration_limit_rad_s2 = 4.0f;
// 松手后回零的减速度上限，避免高速直接阶跃到 0。
inline constexpr float spin_deceleration_rad_s2 = 5.0f;
// 回零判定阈值：低于该速率直接锁存为 0。
inline constexpr float spin_stop_epsilon_rad_s = 0.01f;

inline float spinRateCurveRadS(float elapsed_s) {
    const float t = elapsed_s > 0.0f ? elapsed_s : 0.0f;
    // sin²(π f t) = (1 - cos(2π f t)) / 2：t=0 处为 0，先单调升到 1，再回落到 0，
    // 即 t=0 从下界起步、每半个周期到达平台速度、每 1/f 秒完成一次快慢循环。
    const float wave = 0.5f * (1.0f - std::cos(6.28318530717958647692f * spin_modulation_hz * t));
    return spin_rate_max_rad_s * (spin_min_rate_scale + (1.0f - spin_min_rate_scale) * wave);
}
static_assert(positive(spin_rate_max_rad_s) && spin_modulation_hz > 0 && spin_min_rate_scale >= 0 &&
                  spin_min_rate_scale < 1 && spin_acceleration_limit_rad_s2 >= 0 && spin_deceleration_rad_s2 > 0 &&
                  spin_stop_epsilon_rad_s >= 0,
              "variable-speed spin profile must be valid");
// 调参：舵轮启停迟滞，单位 m/s；与轮轴角度/线速度无关。
inline constexpr float chassis_zero_speed_epsilon_m_s = 0.01f, chassis_resume_speed_m_s = 0.02f;
// 调参：底盘运动适配器的车体 wz 上限、舵向目标速率和驱动/舵向参考斜率。
inline constexpr float chassis_max_wz_rad_s = 10.0f, chassis_steer_speed_rad_s = 8.0f;
inline constexpr float chassis_drive_slew_rad_s2 = 180.0f, chassis_steer_slew_rad_s2 = 100.0f;
// 调参：大 Yaw 世界航向闭环（航向 P + 角速度 PI），单位 rad/s；仅作实车整定起点，新硬件上未验证。
// heading_kp 作用于航向误差，修正量上限 heading_rate_max_rad_s；
// rate_kp/rate_ki 作用于“目标世界角速度 - 实测角速度”，积分上限 integral_max_rad_s。
// rate_kp 就是这条世界环的“kd”：实测头部角速度超前于目标时减小关节指令，抑制过冲。
// 实车首次打开 0.25/0.5 时关节速度反复顶到 ±要求上限且掉帧变多，所以 ki 保持 0；
// 现在只从 rate_kp=0.15 起步，逐个确认符号、抖动与掉帧后再考虑加 ki。
// 注意：驱动器内部速度环的 kd 不在这里，见 bigYawMotorConfig() 的说明。
// release_epsilon_rad_s 是回中断的“零速”判断，只用于松手捕获航向，不是运行许可。
inline constexpr float big_yaw_heading_kp = 3.0f, big_yaw_heading_rate_max_rad_s = 6.0f;
inline constexpr float big_yaw_heading_rate_kp = 0.25f, big_yaw_heading_rate_ki = 0.0f;
inline constexpr float big_yaw_heading_integral_max_rad_s = 1.5f;
inline constexpr float big_yaw_heading_release_epsilon_rad_s = 1e-4f;
// 调参：大 Yaw 原生速度模式的目标加速度，单位电机轴 rad/s²。
inline constexpr float big_yaw_native_acceleration_rad_s2 = 45.0f;
static_assert(positive(manual_max_vx_m_s) && positive(manual_max_vy_m_s) && positive(manual_max_wz_rad_s) &&
                  positive(manual_max_gimbal_yaw_rate_rad_s) && positive(manual_max_gimbal_pitch_rate_rad_s),
              "manual speed limits must be positive");
static_assert(chassis_spin_forward_scale >= 0 && chassis_spin_forward_scale <= 1 && chassis_spin_lateral_scale >= 0 &&
                  chassis_spin_lateral_scale <= 1 && finiteConstant(chassis_spin_heading_lead_s) &&
                  chassis_spin_heading_lead_s >= 0 && chassis_spin_heading_lead_s <= 0.25f,
              "spin translation scales and heading lead must be valid");
static_assert(chassis_zero_speed_epsilon_m_s >= 0 && chassis_resume_speed_m_s >= chassis_zero_speed_epsilon_m_s,
              "chassis speed hysteresis must be ordered");
static_assert(positive(chassis_max_wz_rad_s) && positive(chassis_steer_speed_rad_s) &&
                  positive(chassis_drive_slew_rad_s2) && positive(chassis_steer_slew_rad_s2),
              "chassis rate and slew limits must be positive");
static_assert(big_yaw_heading_kp >= 0 && big_yaw_heading_rate_max_rad_s > 0 && big_yaw_heading_rate_kp >= 0 &&
                  big_yaw_heading_rate_ki >= 0 && big_yaw_heading_integral_max_rad_s > 0 &&
                  big_yaw_heading_release_epsilon_rad_s >= 0 && positive(big_yaw_native_acceleration_rad_s2),
              "big-Yaw heading follower gains and acceleration must be valid");

inline constexpr float two_pi = 6.2831853071795864769f;
// 调参：小 Yaw 原始编码器上下限，ticks（8192 ticks/转）；当前为全量程，非实测机械安全端点。
inline constexpr std::uint16_t yaw_low_ticks = 5770, yaw_high_ticks = 7340;
inline constexpr float yaw_min_rad = (yaw_low_ticks - small_yaw.encoder_zero_ticks) * two_pi / 8192;
inline constexpr float yaw_max_rad = (yaw_high_ticks - small_yaw.encoder_zero_ticks) * two_pi / 8192;
// TODO(calibration): measure this independently; encoder zero is not joint center.
// inline constexpr float yaw_center_rad = (yaw_min_rad + yaw_max_rad) * 0.5f;
inline constexpr float yaw_center_rad = 0.35f;
// 调参：Pitch 驱动坐标的软件限位，rad；沿用现值，须与实测机械端点确认后再修改。
inline constexpr float pitch_min_rad = 2.60f, pitch_max_rad = 3.40f;
// 自瞄几何：枪口水平时的 Pitch 编码器位置，rad；3.00 为待实测的初值。
// 与限位独立，不能用修改限位来修正视觉零位。
inline constexpr float vision_pitch_horizontal_rad = 3.00f;
// Pitch gravity compensation in motor-torque coordinates (N*m, positive = nose up).
// theta is zero at horizontal and positive nose down.
// Model: tau_g(theta) = pitch_gravity_torque_nm * cos(theta - pitch_gravity_angle_offset_rad),
// or piecewise-linear interpolation over pitch_gravity_table when pitch_gravity_use_table is true.
// CAD defaults (m=0.982 kg, com=(0.1026, 0.0106) m). Replace with bench-measured static holding torque.
inline constexpr float pitch_gravity_torque_nm = 0.9937f;
inline constexpr float pitch_gravity_angle_offset_rad = 0.1028f;
inline constexpr bool pitch_gravity_use_table = false;
inline constexpr std::array<control_gravity_point, 5> pitch_gravity_table{{
    {-0.45f, 0.846f},
    {-0.20f, 0.949f},
    {0.00f, 0.989f},
    {0.10f, 0.994f},
    {0.25f, 0.983f},
}};
static_assert(finiteConstant(pitch_gravity_torque_nm) && finiteConstant(pitch_gravity_angle_offset_rad));
static_assert(vision_pitch_horizontal_rad >= pitch_min_rad && vision_pitch_horizontal_rad <= pitch_max_rad);
static_assert(yaw_min_rad < yaw_max_rad && yaw_center_rad > yaw_min_rad && yaw_center_rad < yaw_max_rad &&
                  pitch_min_rad < pitch_max_rad,
              "gimbal software limits must be ordered and contain their centers");
// TODO(measure): these are existing geometry placeholders, not validated by
// the reference's empirical radius=0.01 / reduction=1 speed conversion.
// wheel_gear_ratio must include any transmission between the rotor and wheel.
inline constexpr float wheel_radius_m = 0.055f, wheelbase_m = 0.4f, track_m = 0.4f;
static_assert(positive(wheel_radius_m) && positive(wheelbase_m) && positive(track_m),
              "wheel radius, wheelbase and track must be positive");

// TODO(IMU): measure sensor-to-mechanical-body rotations, then establish epochs
// on each boot/reference reset; equal frame IDs do not synchronize two clocks.
inline constexpr core::Quaternion chassis_sensor_to_body{}, carrier_sensor_to_body{}, head_sensor_to_body{};
inline constexpr core::OrientationReference chassis_reference{1, 1}, carrier_reference{2, 1}, head_reference{3, 1};
inline constexpr float power_idle_w = 5, power_per_abs_amp_w = 8;
// TODO(shooter): calibrate wheel speed -> projectile speed, dial angle per round,
// speed tolerance, dwell, jam current/time, heat per round and cooling data.
// 调参：摩擦轮输出轴速度大小，rad/s；方向由各 friction.direction 决定，先无弹确认两轮转向。
inline constexpr float friction_speed_rad_s = 500;
// 调参：拨盘每发对应的输出轴角度，rad；当前为九分度，按实际齿数/机构测量后标定。
inline constexpr float dial_step_rad = two_pi / 9;
// 调参：拨盘输出轴速度上限，rad/s；独立于位置环增益，连发还受 射频×每格角度 限制。
inline constexpr float dial_speed_rad_s = 20.0f * dial_step_rad;
// 调参：每发预留热量，裁判协议热量单位；loaded 必须采用对应裁判规则和真实热量反馈。
inline constexpr float heat_per_round = 10;
} // namespace skywalker::robotics::vehicle
