#pragma once

#include <array>
#include <cstdint>
#include <utility>

#include <communication/interboard/interboard_endpoint.hpp>
#include <communication/referee/referee_receiver.hpp>
#include <core/periodic_loop.hpp>
#include <drivers/imu/imu_receiver.hpp>
#include <drivers/motor/can_bus.hpp>
#include <robotics/chassis/chassis_executor.hpp>
#include <robotics/execution/big_yaw_executor.hpp>
#include <robotics/execution/big_yaw_heading_follower.hpp>
#include <robotics/vehicle/diagnostics.hpp>

namespace skywalker::app {

enum class BigYawGate : std::uint8_t {
    None = 0,
    PeerDisabled = 1,
    BodyGyro = 3,
    PeerImu = 4,
    MissingRequest = 5,
};

class BigYawStopTracker {
public:
    void observe(const robotics::RunStatus &big_status, const robotics::BigYawFeedback &feedback,
                 const motor::MotorSnapshot &big_motor, BigYawGate gate, core::TimeUs dt_us, std::uint64_t now_ms);

private:
    friend class ChassisTelemetry;

    bool was_requested_ = false;
    bool was_active_ = false;
    bool captured_ = false;
    robotics::WaitReason reason_ = robotics::WaitReason::None;
    int error_ = 0;
    BigYawGate gate_ = BigYawGate::None;
    core::TimeUs dt_us_ = 0;
    std::uint32_t count_ = 0;
    std::uint64_t timestamp_ms_ = 0;
    float drive_status_ = -1;
};

using PeerSnapshot = decltype(std::declval<communication::InterBoardEndpoint &>().snapshot());
using RefereeState = decltype(std::declval<communication::RefereeReceiver &>().snapshot().referee);
using BodyImuSnapshot = decltype(std::declval<imu::ImuReceiver &>().snapshot());
using WheelSnapshots = std::array<motor::MotorSnapshot, 4>;

// Borrow the same samples used by control and peer publication for this cycle only.
struct ChassisTelemetryFrame {
    const PeerSnapshot &rx;
    const RefereeState &referee_state;
    const BodyImuSnapshot &body_snapshot;
    const decltype(robotics::ChassisExecutionInputs::command) &chassis_command;
    const robotics::RunStatus &chassis_status;
    const decltype(robotics::BigYawExecutionInputs::request) &big_request;
    const robotics::RunStatus &big_status;
    const robotics::BigYawFeedback &feedback;
    BigYawGate gate;
    bool heading_hold;
    const motor::MotorSnapshot &big_motor;
    const WheelSnapshots &steer;
    const WheelSnapshots &drive;
    std::uint32_t local_motor_online;
    robotics::vehicle::DiagnosticReason board_reason;
    int execution_error;
    int init_big_error;
    int init_power_error;
    const robotics::BigYawWorldHeadingFollower &heading_follower;
    const robotics::BigYawExecutor &big_yaw_axis;
    const core::CycleTick &cycle_tick;
};

class ChassisTelemetry {
public:
    void recordBigCommitError(robotics::vehicle::Diagnostics &diagnostics, int error);
    void publish(robotics::vehicle::Diagnostics &diagnostics, const ChassisTelemetryFrame &frame);

private:
    BigYawStopTracker stop_tracker_{};
    int previous_big_commit_error_ = 0;
};

} // namespace skywalker::app
