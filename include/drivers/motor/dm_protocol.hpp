#pragma once

#include <cstdint>

#include <zephyr/drivers/can.h>

namespace skywalker::motor::dm {

enum class ControlMode : std::uint8_t {
    Mit = 0,
    PositionVelocity,
    Velocity,
    ForcePosition,
};

enum class DriveStatus : std::uint8_t {
    Disabled = 0x0,
    Enabled = 0x1,
    OutputEncoderCalibrationError = 0x3,
    SensorOutputError = 0x4,
    MotorEncoderCalibrationError = 0x5,
    OverVoltage = 0x8,
    UnderVoltage = 0x9,
    OverCurrent = 0xA,
    MosOverTemperature = 0xB,
    MotorOverTemperature = 0xC,
    CommunicationLost = 0xD,
    Overload = 0xE,
    Unknown = 0xF,
};

enum class SpecialCommand : std::uint8_t {
    ClearError = 0xFB,
    Enable = 0xFC,
    Disable = 0xFD,
    SaveZero = 0xFE,
};

struct Limits {
    // 驱动器配置的 PMAX，位置编解码范围的绝对值，单位 rad。
    float position_max_rad = 0.0f;
    // 驱动器配置的 VMAX，速度编解码范围的绝对值，单位 rad/s。
    float velocity_max_rad_s = 0.0f;
    // 驱动器配置的 TMAX，力矩编解码范围的绝对值，单位 N·m。
    float torque_max_nm = 0.0f;
};

struct MitCommand {
    float position_rad = 0.0f;
    float velocity_rad_s = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
    float torque_ff_nm = 0.0f;
};

struct ForcePositionCommand {
    float position_rad = 0.0f;
    float max_velocity_rad_s = 0.0f;
    float current_limit_pu = 0.0f;
};

inline constexpr std::uint16_t kRegisterCommandId = 0x7FFu;

enum class RegisterOp : std::uint8_t {
    Read = 0x33,
    Write = 0x55,
    Store = 0xAA,
};

enum class RegisterId : std::uint8_t {
    UnderVoltage = 0x00,
    TorqueConstant = 0x01,
    OverTemperature = 0x02,
    OverCurrent = 0x03,
    Acceleration = 0x04,
    Deceleration = 0x05,
    MaxSpeed = 0x06,
    MasterId = 0x07,
    EscId = 0x08,
    Timeout = 0x09,
    ControlMode = 0x0A,
    Damp = 0x0B,
    Inertia = 0x0C,
    HwVer = 0x0D,
    SwVer = 0x0E,
    SerialNumber = 0x0F,
    PolePairs = 0x10,
    PhaseResistance = 0x11,
    PhaseInductance = 0x12,
    Flux = 0x13,
    GearRatio = 0x14,
    PositionMax = 0x15,
    VelocityMax = 0x16,
    TorqueMax = 0x17,
    CurrentBandwidth = 0x18,
    SpeedKp = 0x19,
    SpeedKi = 0x1A,
    PositionKp = 0x1B,
    PositionKi = 0x1C,
    OverVoltage = 0x1D,
    GearEfficiency = 0x1E,
    SpeedDamping = 0x1F,
    VelocityBandwidth = 0x20,
    CurrentEnhance = 0x21,
    VelocityEnhance = 0x22,
    CanBaudRate = 0x23,
    SubVer = 0x24,
    BootVer = 0x25,
    Direction = 0x37,
    MotorOffset = 0x38,
    MaxCurrent = 0x3B,
    BusVoltage = 0x3C,
    MosTemperature = 0x3D,
    MotorTemperature = 0x3E,
    MotorPosition = 0x50,
    OutputPosition = 0x51,
};

struct RegisterReply {
    std::uint16_t motor_id = 0;
    RegisterOp op = RegisterOp::Read;
    std::uint8_t reg_id = 0;
    std::uint32_t raw_u32 = 0;
    float value_f32 = 0.0f;
};

struct RawFeedback {
    std::uint8_t motor_id = 0;
    DriveStatus status = DriveStatus::Unknown;
    std::uint16_t position_raw = 0;
    std::uint16_t velocity_raw = 0;
    std::uint16_t torque_raw = 0;
    std::uint8_t mos_temperature_c = 0;
    std::uint8_t rotor_temperature_c = 0;
    std::uint64_t timestamp_ms = 0;
};

struct DecodedFeedback {
    RawFeedback raw{};
    float position_rad = 0.0f;
    float velocity_rad_s = 0.0f;
    float torque_nm = 0.0f;
};

bool isFaultStatus(DriveStatus status);

int controlFrameId(ControlMode mode, std::uint16_t motor_id, std::uint16_t &out);

int buildMitFrame(std::uint16_t motor_id, const Limits &limits, const MitCommand &command, struct can_frame &out);

int buildPositionVelocityFrame(std::uint16_t motor_id, float position_rad, float velocity_rad_s, struct can_frame &out);

int buildVelocityFrame(std::uint16_t motor_id, float velocity_rad_s, struct can_frame &out);

int buildForcePositionFrame(std::uint16_t motor_id, const ForcePositionCommand &command, struct can_frame &out);

int buildSpecialFrame(ControlMode mode, std::uint16_t motor_id, SpecialCommand command, struct can_frame &out);

int buildRegisterReadFrame(std::uint16_t motor_id, std::uint8_t reg_id, struct can_frame &out);

int buildRegisterWriteU32Frame(std::uint16_t motor_id, std::uint8_t reg_id, std::uint32_t value, struct can_frame &out);

int buildRegisterWriteFloatFrame(std::uint16_t motor_id, std::uint8_t reg_id, float value, struct can_frame &out);

int buildRegisterStoreFrame(std::uint16_t motor_id, struct can_frame &out);

int decodeRegisterReply(const struct can_frame &frame, std::uint16_t expected_motor_id, RegisterReply &out);

int decodeFeedback(const struct can_frame &frame, std::uint8_t expected_motor_id, const Limits &limits,
                   DecodedFeedback &out);

} // namespace skywalker::motor::dm
