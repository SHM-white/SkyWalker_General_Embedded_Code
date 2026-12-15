#pragma once
#include <array>
#include <cstddef>
#include <robotics/messages/interboard.hpp>
namespace skywalker::communication {
using robotics::BoardRole;
enum class MessageId : std::uint16_t {
    Heartbeat = 0x0001,
    ChassisControl = 0x0101,
    ChassisConstraint = 0x0102,
    ChassisFeedback = 0x0103,
    OperatorControl = 0x0301,
    BigYawRequest = 0x0402,
    BigYawFeedback = 0x0403,
    GimbalImuYaw = 0x0404, // Reference v4 heading sample, 32B payload.
    RefereeData = 0x0201,  // Chassis -> gimbal, fragmented original referee frame.
    MotorStatus = 0x0501   // Bidirectional local motor online/known bitmasks, 8B payload.
};
inline constexpr std::uint8_t kInterBoardProtocolVersion = 4;
constexpr std::size_t kMaxPayload = 128, kMaxFrame = 142;
struct FrameMeta {
    BoardRole sender_role = BoardRole::Unknown;
    MessageId message_id = MessageId::Heartbeat;
    std::uint32_t frame_sequence = 0;
    std::uint64_t local_receive_ms = 0;
    std::uint8_t version = kInterBoardProtocolVersion;
};
struct InterBoardFrame {
    FrameMeta meta{};
    std::array<std::uint8_t, kMaxPayload> payload{};
    std::size_t size = 0;
};
std::uint16_t interboardCrc16(const std::uint8_t *data, std::size_t size);
int messageIndex(MessageId id);
constexpr std::size_t kMessageCount = 10;
constexpr std::size_t kRefereeFrameCapacity = 256, kRefereeFragmentCapacity = 100;
struct RefereeRelayFrame {
    std::array<std::uint8_t, kRefereeFrameCapacity> bytes{};
    std::uint16_t size = 0;
    std::uint32_t transfer_id = 0, source_age_ms = 0;
    std::uint64_t receive_ms = 0, sender_boot_id = 0, receiver_boot_id = 0;
};
struct RefereeFragment {
    std::uint64_t sender_boot_id = 0, receiver_boot_id = 0;
    std::uint32_t transfer_id = 0, source_age_ms = 0;
    std::uint16_t total_size = 0, offset = 0;
    std::array<std::uint8_t, kRefereeFragmentCapacity> bytes{};
    std::size_t size = 0;
    std::uint64_t receive_ms = 0;
};
}
