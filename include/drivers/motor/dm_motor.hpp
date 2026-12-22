#pragma once

#include <cstdint>

#include <drivers/motor/dm_protocol.hpp>
#include <drivers/motor/motor_types.hpp>

namespace skywalker::motor::dm {

enum class Model : std::uint8_t {
    J4310_2EC_V1_1 = 0,
    J4310P_2EC,
    J4340P_2EC,
    J4340P_2EC_V1_1,
    J6248P_2EC,
    J8009P_2EC,
    J8009P_2EC_V1_1,
    J10010L_2EC,
};

struct ModelSpec {
    Model model = Model::J4310_2EC_V1_1;
    float gear_ratio = 0.0f;
    float rated_torque_nm = 0.0f;
    float peak_torque_nm = 0.0f;
    float max_phase_current_a = 0.0f;
    std::uint8_t encoder_bits = 14u;
    Limits default_limits{};
};

struct Options {
    // 电机 CAN ID，范围为 1–15。
    std::uint8_t id = 0;
    // 驱动器发送反馈使用的标准 CAN ID。
    std::uint16_t master_id = 0;
    // 驱动器实际配置的 PMAX，单位 rad。
    float position_max_rad = 0.0f;
    // 驱动器实际配置的 VMAX，单位 rad/s。
    float velocity_max_rad_s = 0.0f;
    // 驱动器实际配置的 TMAX，单位 N·m。
    float torque_max_nm = 0.0f;
    // 应用允许的最大命令力矩绝对值，单位 N·m，不得超过 TMAX。
    float torque_limit_nm = 0.0f;
    // 该电机的反馈、命令、协议超时和重试间隔。
    Timing timing{.feedback_timeout_ms = 50,
                  .command_timeout_ms = 20,
                  .enable_timeout_ms = 3000,
                  .retry_interval_ms = 100};
};

using J4310Options = Options;

struct Config {
    // 达妙电机型号，须为 Model 枚举中受支持的型号。
    Model model = Model::J4310_2EC_V1_1;
    // 固件中持久化的控制模式，须与电机实际设置一致。
    ControlMode mode = ControlMode::Mit;
    // 电机 CAN ID，范围为 1–15。
    std::uint8_t id = 0;
    // 驱动器发送反馈使用的标准 CAN ID。
    std::uint16_t master_id = 0;
    // 驱动器实际配置的 PMAX、VMAX、TMAX，用于命令量化和反馈解码。
    Limits limits{};
    // 应用允许的最大命令力矩绝对值，单位 N·m，不得超过 TMAX。
    float torque_limit_nm = 0.0f;
    // 该电机的反馈、命令、协议超时和重试间隔。
    Timing timing{.feedback_timeout_ms = 50,
                  .command_timeout_ms = 20,
                  .enable_timeout_ms = 3000,
                  .retry_interval_ms = 100};
};

bool isValidModel(Model model);
int modelSpec(Model model, ModelSpec &out);
int defaultLimits(Model model, Limits &out);

Config mit(Model model, const Options &options);
Config velocity(Model model, const Options &options);
Config positionVelocity(Model model, const Options &options);
Config forcePosition(Model model, const Options &options);

Config j4310Mit(const J4310Options &options);
Config j4310Velocity(const J4310Options &options);
Config j4310PositionVelocity(const J4310Options &options);
Config j4310ForcePosition(const J4310Options &options);

struct Descriptor {
    Model model = Model::J4310_2EC_V1_1;
    ControlMode mode = ControlMode::Mit;
    std::uint16_t motor_id = 0;
    std::uint16_t master_id = 0;
    std::uint16_t control_id = 0;
    Limits limits{};
    float torque_limit_nm = 0.0f;
};

int describe(const Config &config, Descriptor &out);

} // namespace skywalker::motor::dm
