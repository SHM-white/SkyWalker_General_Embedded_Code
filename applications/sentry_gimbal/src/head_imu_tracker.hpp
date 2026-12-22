#pragma once

#include <cstdint>
#include <core/attitude.hpp>
#include <drivers/imu/imu_receiver.hpp>
#include <robotics/chassis/spin_speed_profile.hpp>
#include <robotics/command/rc_control_adapter.hpp>

namespace skywalker::app {

enum class HeadImuFault : std::uint8_t {
    None = 0,
    InitError = 1,
    NotRunning = 2,
    OrientationStale = 3,
    GyroStale = 4,
    QualityInvalid = 5,
    ReferenceInvalid = 6,
    QuaternionInvalid = 7,
    GyroNonFinite = 8,
    PitchOutOfRange = 9
};

struct HeadImuState {
    core::Euler euler{};
    float yaw_rate_rad_s = 0;
    float pitch_rate_rad_s = 0;
    core::OrientationReference reference{};
    HeadImuFault fault = HeadImuFault::None;
    bool usable = false;
    bool ready = false;
    bool reference_changed = false;
    bool became_unready = false;
};

class HeadImuTracker {
public:
    HeadImuState evaluate(const imu::Snapshot &snapshot, int head_error, float max_inertial_pitch_rad,
                          core::TimeUs now_us);
    bool wasReady() const {
        return was_ready_;
    }

private:
    core::OrientationReference last_reference_{};
    bool reference_known_ = false;
    bool was_ready_ = false;
};

class ManualHeadTarget {
public:
    void reset() {
        seeded_ = false;
    }
    void update(const HeadImuState &head, float desired_yaw_rate_rad_s, float desired_pitch_rate_rad_s,
                float max_inertial_pitch_rad, core::TimeUs dt_us, bool need_seed, bool reseed_yaw);
    void clampToMeasured(const HeadImuState &head, float max_inertial_pitch_rad, bool yaw_clamped, bool pitch_clamped);
    float yawRad() const {
        return world_yaw_rad_;
    }
    float pitchRad() const {
        return world_pitch_rad_;
    }

private:
    bool seeded_ = false;
    float world_yaw_rad_ = 0;
    float world_pitch_rad_ = 0;
};

enum class SpinOwner : std::uint8_t { None, Manual, Cruise };

class SpinController {
public:
    explicit SpinController(const robotics::SpinSpeedProfile::Config &config) : spin_(config) {
    }
    robotics::SpinSpeedProfile::Output update(const robotics::RcControlState &operator_state,
                                              robotics::AutonomousMode effective_autonomous, bool cruise_selected,
                                              bool body_command_ready, float cruise_spin_rate_rad_s,
                                              bool cruise_spin_rate_override, core::TimeUs now_us);

private:
    static constexpr std::uint16_t kKeyShiftMask = 1u << 4;
    static constexpr std::uint16_t kKeyQMask = 1u << 6;
    static constexpr std::uint16_t kKeyEMask = 1u << 7;

    robotics::SpinSpeedProfile spin_;
    bool keyboard_spin_latched_ = false;
    bool shift_was_down_ = false;
    SpinOwner previous_owner_ = SpinOwner::None;
};

} // namespace skywalker::app
