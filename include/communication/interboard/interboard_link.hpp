#pragma once
#include <communication/interboard/interboard_codec.hpp>
#include <communication/interboard/interboard_parser.hpp>
namespace skywalker::communication {
// Protocol/session owner. UART bytes and encoded TX frames cross the transport boundary by value.
// All methods must be called by one communication thread; apps publish copies under a mutex.
class InterBoardLink {
public:
    explicit InterBoardLink(BoardRole role) : role_(role) {
    }
    int processRxBytes(const std::uint8_t *, std::size_t, std::uint64_t now_ms);
    using RefereeHandler = void (*)(const RefereeFragment &, void *);
    void setRefereeHandler(RefereeHandler handler, void *context) {
        referee_handler_ = handler;
        referee_context_ = context;
    }
    void setLocalBootId(std::uint64_t boot_id) {
        local_boot_id_ = boot_id;
    }
    void discardPartial() {
        parser_.discardPartial();
    }
    void invalidateControl() {
        parser_.discardPartial();
        control_ = {};
        constraint_ = {};
        feedback_ = {};
        operator_control_ = {};
        big_yaw_request_ = {};
        big_yaw_feedback_ = {};
        gimbal_imu_ = {};
        motor_status_ = {};
    }
    bool peerOnline(std::uint64_t now_ms, std::uint32_t timeout_ms = 200) const;
    int latestGimbalImuYaw(robotics::GimbalImuYaw &) const;
    int latestHeartbeat(robotics::BoardHeartbeat &) const;
    int latestChassisControl(robotics::RemoteChassisControl &) const;
    int latestChassisConstraint(robotics::ChassisConstraint &) const;
    int latestChassisFeedback(robotics::ChassisFeedbackSummary &) const;
    int latestOperatorControl(robotics::OperatorControl &) const;
    int latestBigYawRequest(robotics::BigYawRequest &) const;
    int latestBigYawFeedback(robotics::BigYawFeedback &) const;
    int latestMotorStatus(robotics::MotorOnlineStatus &) const;
    const InterBoardParser::Stats &stats() const {
        return parser_.stats();
    }
    std::uint32_t rejectedFrames() const {
        return rejected_;
    }

private:
    void accept(const FrameMeta &, const std::uint8_t *, std::size_t);
    BoardRole role_;
    InterBoardParser parser_{};
    std::array<robotics::MessageStamp, kMessageCount> sequences_{};
    robotics::BoardHeartbeat heartbeat_{};
    robotics::RemoteChassisControl control_{};
    robotics::ChassisConstraint constraint_{};
    robotics::ChassisFeedbackSummary feedback_{};
    robotics::OperatorControl operator_control_{};
    robotics::BigYawRequest big_yaw_request_{};
    robotics::BigYawFeedback big_yaw_feedback_{};
    robotics::GimbalImuYaw gimbal_imu_{};
    robotics::MotorOnlineStatus motor_status_{};
    std::array<std::uint64_t, 8> retired_boots_{};
    std::size_t retired_count_ = 0; // Full history fails closed until local reboot.
    std::uint32_t rejected_ = 0;
    std::uint64_t local_boot_id_ = 0;
    RefereeHandler referee_handler_ = nullptr;
    void *referee_context_ = nullptr;
};
}
