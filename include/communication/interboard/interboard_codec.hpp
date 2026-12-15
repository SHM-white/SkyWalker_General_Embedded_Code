#pragma once
#include <communication/interboard/interboard_protocol.hpp>
namespace skywalker::communication {
class InterBoardCodec {
public:
    static int encodeRefereeFragment(const RefereeFragment &, std::uint32_t, std::uint8_t *, std::size_t);
    static int decodeRefereeFragment(const FrameMeta &, const std::uint8_t *, std::size_t, RefereeFragment &);
    // Encoders return COMPLETE frame bytes; decoders consume payloads and return 0/-errno.
    // Reference v4 0x0404, 32-byte payload (no sender Boot ID in the frame).
    static int encodeGimbalImuYaw(const robotics::GimbalImuYaw &, std::uint32_t, std::uint8_t *, std::size_t);
    static int decodeGimbalImuYaw(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::GimbalImuYaw &);
    static int encodeHeartbeat(const robotics::BoardHeartbeat &, std::uint32_t sequence, std::uint8_t *, std::size_t);
    static int encodeChassisControl(const robotics::RemoteChassisControl &, std::uint32_t sequence, std::uint8_t *,
                                    std::size_t);
    static int encodeChassisConstraint(const robotics::ChassisConstraint &, std::uint32_t sequence, std::uint8_t *,
                                       std::size_t);
    static int encodeChassisFeedback(const robotics::ChassisFeedbackSummary &, std::uint32_t sequence, std::uint8_t *,
                                     std::size_t);
    static int encodeOperatorControl(const robotics::OperatorControl &, std::uint32_t, std::uint8_t *, std::size_t);
    static int encodeBigYawRequest(const robotics::BigYawRequest &, std::uint32_t, std::uint8_t *, std::size_t);
    static int encodeBigYawFeedback(const robotics::BigYawFeedback &, std::uint32_t, std::uint8_t *, std::size_t);
    static int decodeOperatorControl(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::OperatorControl &);
    static int decodeBigYawRequest(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::BigYawRequest &);
    static int decodeBigYawFeedback(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::BigYawFeedback &);
    static int decodeHeartbeat(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::BoardHeartbeat &);
    static int decodeChassisControl(const FrameMeta &, const std::uint8_t *, std::size_t,
                                    robotics::RemoteChassisControl &);
    static int decodeChassisConstraint(const FrameMeta &, const std::uint8_t *, std::size_t,
                                       robotics::ChassisConstraint &);
    static int decodeChassisFeedback(const FrameMeta &, const std::uint8_t *, std::size_t,
                                     robotics::ChassisFeedbackSummary &);
    static int encodeMotorStatus(const robotics::MotorOnlineStatus &, std::uint32_t, std::uint8_t *, std::size_t);
    static int decodeMotorStatus(const FrameMeta &, const std::uint8_t *, std::size_t, robotics::MotorOnlineStatus &);
};
}
