#pragma once

#include "head_imu_tracker.hpp"

#include <cstdint>
#include <limits>
#include <utility>
#include <communication/interboard/interboard_endpoint.hpp>
#include <core/periodic_loop.hpp>
#include <robotics/chassis/imu_heading.hpp>
#include <robotics/gimbal/dual_yaw_motion_allocator.hpp>
#include <robotics/gimbal/gimbal_executor.hpp>
#include <robotics/vehicle/diagnostics.hpp>

namespace skywalker::app {

using GimbalPeerSnapshot = decltype(std::declval<communication::InterBoardEndpoint &>().snapshot());
using GimbalCarrierHeading =
    decltype(robotics::planarYawHeading(std::declval<const imu::Snapshot &>(), core::TimeUs{}));
using GimbalAllocation = decltype(std::declval<robotics::DualYawMotionAllocator &>().update(
    std::declval<robotics::DualYawAllocatorInputs &>(), core::TimeUs{}));

// The application owns all referenced data for the duration of publish().
struct GimbalTelemetryFrame {
    const core::CycleTick &tick;
    const imu::Snapshot &carrier;
    const imu::Snapshot &head_snapshot;
    const GimbalPeerSnapshot &peer;
    const motor::MotorSnapshot &yaw;
    const motor::MotorSnapshot &pitch;
    const motor::MotorSnapshot &friction_left;
    const motor::MotorSnapshot &friction_right;
    const motor::MotorSnapshot &dial;
    const HeadImuState &head;
    const GimbalCarrierHeading &heading;
    const robotics::GimbalExecutionInputs &input;
    const robotics::DualYawAllocatorInputs &alloc_input;
    const GimbalAllocation &allocation;
    const robotics::RunStatus &status;
    robotics::GimbalExecutor &gimbal;
    robotics::vehicle::DiagnosticReason reason;
    std::uint32_t startup_reasons;
    std::uint32_t local_motor_online;
    float yaw_effort_limit;
    float pitch_effort_limit;
    float yaw_direction;
    float head_yaw_target_rad;
    float head_pitch_target_rad;
    bool joint_valid;
    bool pitch_valid;
    bool peer_feedback_valid;
    bool vision_selected;
    bool vision_active;
    bool head_direct_active;
    bool yaw_limit_clamped;
    bool rate_session_changed;
    bool big_channel_authorized;
    bool big_channel_ready;
};

class GimbalTelemetry {
public:
    void recordYawCommitFailure();
    void recordPitchCommitFailure();
    void recordBigYawRate(float rate);
    void publish(robotics::vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame);

private:
    float big_yaw_rate_ = std::numeric_limits<float>::quiet_NaN();
    float max_dt_us_ = 0;
    std::uint32_t events_ = 0;
    int error_ = 0;
    robotics::ControlSource previous_source_ = robotics::ControlSource::None;
    std::uint32_t last_startup_reasons_ = 0;
};

} // namespace skywalker::app
