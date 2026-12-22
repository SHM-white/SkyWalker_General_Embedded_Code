#include "head_imu_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace skywalker::app {

HeadImuState HeadImuTracker::evaluate(const imu::Snapshot &snapshot, int head_error,
                                      float max_inertial_pitch_rad, core::TimeUs now_us) {
    constexpr core::TimeUs kTimeoutUs = 20000;
    const auto &sample = snapshot.sample;
    auto orientation = sample.orientation.value;
    const bool quaternion_valid = core::normalize(orientation);
    HeadImuState head{};
    head.euler = core::euler(quaternion_valid ? orientation : core::Quaternion{});
    head.reference = sample.reference;
    const auto &gyro = sample.gyro_rad_s.value;

    // The first failure wins. Its numeric code is published on SirinLink.
    if (head_error)
        head.fault = HeadImuFault::InitError;
    else if (snapshot.state != imu::State::Running)
        head.fault = HeadImuFault::NotRunning;
    else if (!(snapshot.fresh_mask & imu::Orientation) || !core::fresh(sample.orientation.stamp, now_us, kTimeoutUs))
        head.fault = HeadImuFault::OrientationStale;
    else if (!(snapshot.fresh_mask & imu::Gyro) || !core::fresh(sample.gyro_rad_s.stamp, now_us, kTimeoutUs))
        head.fault = HeadImuFault::GyroStale;
    else if (sample.attitude_quality != imu::AttitudeQuality::Tracking &&
             sample.attitude_quality != imu::AttitudeQuality::Unknown)
        head.fault = HeadImuFault::QualityInvalid;
    else if (!head.reference.frame_id || !head.reference.epoch)
        head.fault = HeadImuFault::ReferenceInvalid;
    else if (!quaternion_valid)
        head.fault = HeadImuFault::QuaternionInvalid;
    else if (!core::finite(gyro))
        head.fault = HeadImuFault::GyroNonFinite;
    else if (std::fabs(head.euler.pitch) >= max_inertial_pitch_rad)
        head.fault = HeadImuFault::PitchOutOfRange;

    head.usable = head.fault == HeadImuFault::None;
    if (head.usable) {
        const float roll = head.euler.roll;
        head.yaw_rate_rad_s = (std::sin(roll) * gyro.y + std::cos(roll) * gyro.z) / std::cos(head.euler.pitch);
        head.pitch_rate_rad_s = std::cos(roll) * gyro.y - std::sin(roll) * gyro.z;
        head.reference_changed = reference_known_ && last_reference_ != head.reference;
        last_reference_ = head.reference;
        reference_known_ = true;
    }
    head.ready = head.usable && !head.reference_changed;
    head.became_unready = was_ready_ && !head.ready;
    was_ready_ = head.ready;
    return head;
}

void ManualHeadTarget::update(const HeadImuState &head, float desired_yaw_rate_rad_s, float desired_pitch_rate_rad_s,
                              float max_inertial_pitch_rad, core::TimeUs dt_us, bool need_seed, bool reseed_yaw) {
    constexpr float kTwoPi = 6.28318530717958647692f;
    constexpr float kMaxManualLeadRad = 0.35f;
    need_seed = need_seed || !seeded_;
    const float dt_s = !need_seed && dt_us > 0 && dt_us <= 20000 ? static_cast<float>(dt_us) * 1e-6f : 0.0f;
    if (need_seed) {
        clampToMeasured(head, max_inertial_pitch_rad, true, true);
        seeded_ = true;
    }
    else if (reseed_yaw) {
        world_yaw_rad_ = head.euler.yaw;
    }

    world_yaw_rad_ = std::remainder(world_yaw_rad_ + desired_yaw_rate_rad_s * dt_s, kTwoPi);
    const float yaw_lead = std::clamp(std::remainder(world_yaw_rad_ - head.euler.yaw, kTwoPi), -kMaxManualLeadRad,
                                      kMaxManualLeadRad);
    world_yaw_rad_ = std::remainder(head.euler.yaw + yaw_lead, kTwoPi);
    world_pitch_rad_ = std::clamp(world_pitch_rad_ + desired_pitch_rate_rad_s * dt_s, -max_inertial_pitch_rad,
                                  max_inertial_pitch_rad);
    const float pitch_lead = std::clamp(world_pitch_rad_ - head.euler.pitch, -kMaxManualLeadRad, kMaxManualLeadRad);
    world_pitch_rad_ = std::clamp(head.euler.pitch + pitch_lead, -max_inertial_pitch_rad, max_inertial_pitch_rad);
}

void ManualHeadTarget::clampToMeasured(const HeadImuState &head, float max_inertial_pitch_rad, bool yaw_clamped,
                                       bool pitch_clamped) {
    if (yaw_clamped)
        world_yaw_rad_ = head.euler.yaw;
    if (pitch_clamped)
        world_pitch_rad_ = std::clamp(head.euler.pitch, -max_inertial_pitch_rad, max_inertial_pitch_rad);
}

robotics::SpinSpeedProfile::Output SpinController::update(const robotics::RcControlState &operator_state,
                                                          robotics::AutonomousMode effective_autonomous,
                                                          bool cruise_selected, bool body_command_ready,
                                                          float cruise_spin_rate_rad_s, bool cruise_spin_rate_override,
                                                          core::TimeUs now_us) {
    const std::uint16_t keys = operator_state.remote.keyboard.bits;
    const bool shift_down = (keys & kKeyShiftMask) != 0;
    if (shift_down && !shift_was_down_ && operator_state.run_allowed)
        keyboard_spin_latched_ = !keyboard_spin_latched_;
    if (!operator_state.run_allowed)
        keyboard_spin_latched_ = false;
    shift_was_down_ = shift_down;
    const float wheel = robotics::RcControlAdapter::normalize(operator_state.remote.analog.wheel);
    const float dial = (keys & kKeyEMask) ? 1.0f : (keys & kKeyQMask) ? -1.0f : wheel;

    // Reset the speed curve when control passes between manual and cruise.
    const SpinOwner owner = operator_state.run_allowed && operator_state.fresh ? SpinOwner::Manual
                            : cruise_selected                                ? SpinOwner::Cruise
                                                                             : SpinOwner::None;
    if (owner != previous_owner_)
        spin_.reset();
    previous_owner_ = owner;
    const bool requested = owner == SpinOwner::Cruise
                               ? effective_autonomous == robotics::AutonomousMode::CruiseSpin
                               : owner == SpinOwner::Manual && (operator_state.spin_requested || keyboard_spin_latched_);
    if (owner == SpinOwner::Cruise && cruise_spin_rate_override)
        return spin_.updateWithRate(requested, body_command_ready, cruise_spin_rate_rad_s, now_us);
    return spin_.update(requested, owner != SpinOwner::None && body_command_ready,
                        owner == SpinOwner::Manual ? dial : 0.0f, now_us);
}

} // namespace skywalker::app
