#include <cerrno>
#include <cmath>
#include <cstring>
#include <communication/wire.hpp>
#include <communication/interboard/interboard_codec.hpp>
namespace skywalker::communication {
using namespace robotics;
using namespace wire;
namespace {
int frame(BoardRole role, MessageId id, std::uint32_t seq, const std::uint8_t *payload, std::size_t n,
          std::uint8_t *out, std::size_t cap) {
    if (!out)
        return -EINVAL;
    if (cap < n + 14)
        return -ENOSPC;
    std::uint8_t tmp[kMaxFrame]{};
    tmp[0] = 0xa5;
    tmp[1] = 0x5a;
    tmp[2] = kInterBoardProtocolVersion;
    tmp[3] = static_cast<std::uint8_t>(role);
    storeLe16(tmp + 4, static_cast<std::uint16_t>(id));
    storeLe16(tmp + 6, n);
    storeLe32(tmp + 8, seq);
    std::memcpy(tmp + 12, payload, n);
    storeLe16(tmp + 12 + n, interboardCrc16(tmp, 12 + n));
    std::memcpy(out, tmp, n + 14);
    return n + 14;
}
bool header(const FrameMeta &m, MessageId id, BoardRole role) {
    return m.message_id == id && m.sender_role == role && m.version == kInterBoardProtocolVersion;
}
// v4's on-wire mechanism state is the reference firmware's
// Waiting/Starting/Running/Stopping/Fault/Disabled, not Motor::ExecutionState.
std::uint8_t referenceExecutionState(ExecutionState state) {
    switch (state) {
    case ExecutionState::Waiting:
        return 0; // Waiting
    case ExecutionState::Recovering:
        return 1; // Starting
    case ExecutionState::Ready:
        return 1; // Starting, ready is separately indicated
    case ExecutionState::Active:
        return 2; // Running
    case ExecutionState::EStopLatched:
        return 4; // Fault
    case ExecutionState::ConfigBlocked:
        return 4; // Fault
    }
    return 4;
}
ExecutionState localExecutionState(std::uint8_t value) {
    switch (value) {
    case 0:
        return ExecutionState::Waiting;
    case 1:
        return ExecutionState::Recovering;
    case 2:
        return ExecutionState::Active;
    case 3:
        return ExecutionState::Recovering;
    case 4:
        return ExecutionState::ConfigBlocked;
    default:
        return ExecutionState::Waiting; // reference Disabled=5
    }
}
}
int InterBoardCodec::decodeHeartbeat(const FrameMeta &m, const std::uint8_t *p, std::size_t n, BoardHeartbeat &out) {
    if (!p || n != 20 || m.version != kInterBoardProtocolVersion || m.message_id != MessageId::Heartbeat ||
        (m.sender_role != BoardRole::GimbalController && m.sender_role != BoardRole::ChassisController) ||
        p[0] != static_cast<std::uint8_t>(m.sender_role) || p[1] > 6 || p[2] > 1 || p[3] > 1 || !loadLe64(p + 12))
        return -EINVAL;
    BoardHeartbeat t{};
    t.role = static_cast<BoardRole>(p[0]);
    t.safety_state = static_cast<SafetyState>(p[1]);
    t.ready = p[2];
    t.sync_requested = p[3];
    t.active_reasons = loadLe32(p + 4);
    t.sender_uptime_ms = loadLe32(p + 8);
    t.sender_boot_id = loadLe64(p + 12);
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
int InterBoardCodec::decodeRefereeFragment(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                           RefereeFragment &out) {
    if (!p || n <= 28 || n > kMaxPayload || !header(m, MessageId::RefereeData, BoardRole::ChassisController))
        return -EINVAL;
    RefereeFragment value{};
    value.sender_boot_id = loadLe64(p);
    value.receiver_boot_id = loadLe64(p + 8);
    value.transfer_id = loadLe32(p + 16);
    value.source_age_ms = loadLe32(p + 20);
    value.total_size = loadLe16(p + 24);
    value.offset = loadLe16(p + 26);
    value.size = n - 28;
    value.receive_ms = m.local_receive_ms;
    if (!value.sender_boot_id || !value.receiver_boot_id || value.total_size < 9 ||
        value.total_size > kRefereeFrameCapacity || value.offset >= value.total_size ||
        value.size > static_cast<std::size_t>(value.total_size - value.offset) || value.source_age_ms > 300)
        return -EINVAL;
    std::memcpy(value.bytes.data(), p + 28, value.size);
    out = value;
    return 0;
}
int InterBoardCodec::encodeRefereeFragment(const RefereeFragment &value, std::uint32_t sequence, std::uint8_t *out,
                                           std::size_t cap) {
    if (!value.size || value.size > kRefereeFragmentCapacity)
        return -EINVAL;
    std::uint8_t payload[kMaxPayload]{};
    storeLe64(payload, value.sender_boot_id);
    storeLe64(payload + 8, value.receiver_boot_id);
    storeLe32(payload + 16, value.transfer_id);
    storeLe32(payload + 20, value.source_age_ms);
    storeLe16(payload + 24, value.total_size);
    storeLe16(payload + 26, value.offset);
    std::memcpy(payload + 28, value.bytes.data(), value.size);
    RefereeFragment decoded{};
    const int result = decodeRefereeFragment({BoardRole::ChassisController, MessageId::RefereeData, sequence, 0},
                                             payload, value.size + 28, decoded);
    return result < 0 ? result
                      : frame(BoardRole::ChassisController, MessageId::RefereeData, sequence, payload, value.size + 28,
                              out, cap);
}
int InterBoardCodec::encodeHeartbeat(const BoardHeartbeat &t, std::uint32_t seq, std::uint8_t *out, std::size_t cap) {
    std::uint8_t p[20]{};
    p[0] = static_cast<std::uint8_t>(t.role);
    p[1] = static_cast<std::uint8_t>(t.safety_state);
    p[2] = t.ready;
    p[3] = t.sync_requested;
    storeLe32(p + 4, t.active_reasons);
    storeLe32(p + 8, t.sender_uptime_ms);
    storeLe64(p + 12, t.sender_boot_id);
    BoardHeartbeat check{};
    int ret = decodeHeartbeat({t.role, MessageId::Heartbeat, seq, 0}, p, sizeof(p), check);
    if (ret < 0)
        return ret;
    return frame(t.role, MessageId::Heartbeat, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeChassisControl(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                          RemoteChassisControl &out) {
    if (!p || n != 32 || !header(m, MessageId::ChassisControl, BoardRole::GimbalController) || p[0] > 2 || p[1] > 4 ||
        p[2] > 2 || p[3])
        return -EINVAL;
    RemoteChassisControl t{};
    t.command.mode = static_cast<ChassisMode>(p[0]);
    t.command.source = static_cast<ControlSource>(p[1]);
    t.global_action = static_cast<SafetyAction>(p[2]);
    t.command.vx_m_s = loadFloatLe(p + 4);
    t.command.vy_m_s = loadFloatLe(p + 8);
    t.command.wz_rad_s = loadFloatLe(p + 12);
    if (!std::isfinite(t.command.vx_m_s) || !std::isfinite(t.command.vy_m_s) || !std::isfinite(t.command.wz_rad_s))
        return -EINVAL;
    t.active_reasons = loadLe32(p + 16);
    t.command.stamp = {m.local_receive_ms, loadLe32(p + 20), true};
    t.receiver_boot_id = loadLe64(p + 24);
    t.stamp = t.command.stamp;
    out = t;
    return 0;
}
int InterBoardCodec::encodeChassisControl(const RemoteChassisControl &t, std::uint32_t seq, std::uint8_t *out,
                                          std::size_t cap) {
    std::uint8_t p[32]{};
    p[0] = static_cast<std::uint8_t>(t.command.mode);
    p[1] = static_cast<std::uint8_t>(t.command.source);
    p[2] = static_cast<std::uint8_t>(t.global_action);
    storeFloatLe(p + 4, t.command.vx_m_s);
    storeFloatLe(p + 8, t.command.vy_m_s);
    storeFloatLe(p + 12, t.command.wz_rad_s);
    storeLe32(p + 16, t.active_reasons);
    storeLe32(p + 20, t.command.stamp.sequence);
    storeLe64(p + 24, t.receiver_boot_id);
    RemoteChassisControl check{};
    int ret = decodeChassisControl({BoardRole::GimbalController, MessageId::ChassisControl, seq, 0}, p, sizeof(p),
                                   check);
    if (ret < 0)
        return ret;
    return frame(BoardRole::GimbalController, MessageId::ChassisControl, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeChassisConstraint(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                             ChassisConstraint &out) {
    if (!p || n != 20 || !header(m, MessageId::ChassisConstraint, BoardRole::GimbalController) || p[0] > 1 ||
        p[1] > 1 || p[2] > 1 || p[3])
        return -EINVAL;
    ChassisConstraint t{};
    t.output.valid = p[0];
    t.output.enabled = p[1];
    t.power_valid = p[2];
    t.power_limit_w = loadFloatLe(p + 4);
    t.buffer_energy_j = loadFloatLe(p + 8);
    if (!std::isfinite(t.power_limit_w) || t.power_limit_w < 0 || !std::isfinite(t.buffer_energy_j) ||
        t.buffer_energy_j < 0)
        return -EINVAL;
    t.output_age_ms = loadLe32(p + 12);
    t.power_age_ms = loadLe32(p + 16);
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    t.output.stamp = t.stamp;
    t.output.stamp.valid = t.output.valid;
    out = t;
    return 0;
}
int InterBoardCodec::encodeChassisConstraint(const ChassisConstraint &t, std::uint32_t seq, std::uint8_t *out,
                                             std::size_t cap) {
    std::uint8_t p[20]{};
    p[0] = t.output.valid;
    p[1] = t.output.enabled;
    p[2] = t.power_valid;
    storeFloatLe(p + 4, t.power_limit_w);
    storeFloatLe(p + 8, t.buffer_energy_j);
    storeLe32(p + 12, t.output_age_ms);
    storeLe32(p + 16, t.power_age_ms);
    ChassisConstraint check{};
    int ret = decodeChassisConstraint({BoardRole::GimbalController, MessageId::ChassisConstraint, seq, 0}, p, sizeof(p),
                                      check);
    if (ret < 0)
        return ret;
    return frame(BoardRole::GimbalController, MessageId::ChassisConstraint, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeChassisFeedback(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                           ChassisFeedbackSummary &out) {
    if (!p || n != 32 || !header(m, MessageId::ChassisFeedback, BoardRole::ChassisController) || p[0] > 5 || p[1] > 6 ||
        p[2] > 1 || p[3] > 1 || (loadLe32(p + 12) & ~3u))
        return -EINVAL;
    ChassisFeedbackSummary t{};
    t.execution_state = localExecutionState(p[0]);
    t.safety_state = static_cast<SafetyState>(p[1]);
    t.ready = p[2];
    t.armed = p[3];
    t.active_reasons = loadLe32(p + 4);
    t.last_command_sequence = loadLe32(p + 8);
    t.valid_fields = loadLe32(p + 12);
    t.vx_m_s = loadFloatLe(p + 16);
    t.vy_m_s = loadFloatLe(p + 20);
    t.wz_rad_s = loadFloatLe(p + 24);
    t.power_w = loadFloatLe(p + 28);
    if (!std::isfinite(t.vx_m_s) || !std::isfinite(t.vy_m_s) || !std::isfinite(t.wz_rad_s) ||
        !std::isfinite(t.power_w) || t.power_w < 0)
        return -EINVAL;
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
int InterBoardCodec::encodeChassisFeedback(const ChassisFeedbackSummary &t, std::uint32_t seq, std::uint8_t *out,
                                           std::size_t cap) {
    std::uint8_t p[32]{};
    p[0] = referenceExecutionState(t.execution_state);
    p[1] = static_cast<std::uint8_t>(t.safety_state);
    p[2] = t.ready;
    p[3] = t.armed;
    storeLe32(p + 4, t.active_reasons);
    storeLe32(p + 8, t.last_command_sequence);
    storeLe32(p + 12, t.valid_fields);
    storeFloatLe(p + 16, t.vx_m_s);
    storeFloatLe(p + 20, t.vy_m_s);
    storeFloatLe(p + 24, t.wz_rad_s);
    storeFloatLe(p + 28, t.power_w);
    ChassisFeedbackSummary check{};
    int ret = decodeChassisFeedback({BoardRole::ChassisController, MessageId::ChassisFeedback, seq, 0}, p, sizeof(p),
                                    check);
    if (ret < 0)
        return ret;
    return frame(BoardRole::ChassisController, MessageId::ChassisFeedback, seq, p, sizeof(p), out, cap);
}

int InterBoardCodec::encodeOperatorControl(const OperatorControl &t, std::uint32_t seq, std::uint8_t *out,
                                           std::size_t cap) {
    std::uint8_t p[36]{};
    p[0] = t.run_allowed;
    p[1] = t.emergency_stop;
    storeLe32(p + 4, t.source_sequence);
    storeLe32(p + 8, t.source_age_ms);
    storeLe32(p + 12, t.clear_event_id);
    storeLe32(p + 16, t.clear_event_age_ms);
    storeLe64(p + 20, t.sender_boot_id);
    storeLe64(p + 28, t.receiver_boot_id);
    OperatorControl check{};
    const int ret = decodeOperatorControl({BoardRole::GimbalController, MessageId::OperatorControl, seq, 0}, p,
                                          sizeof(p), check);
    return ret < 0 ? ret : frame(BoardRole::GimbalController, MessageId::OperatorControl, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeOperatorControl(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                           OperatorControl &out) {
    if (!p || n != 36 || !header(m, MessageId::OperatorControl, BoardRole::GimbalController) || p[0] > 1 || p[1] > 1 ||
        p[2] || p[3] || !loadLe64(p + 20) || !loadLe64(p + 28) || (p[0] && p[1]) ||
        (loadLe32(p + 12) && (p[0] || p[1])) || (!loadLe32(p + 12) && loadLe32(p + 16) != UINT32_MAX))
        return -EINVAL;
    OperatorControl t{};
    t.run_allowed = p[0];
    t.emergency_stop = p[1];
    t.source_sequence = loadLe32(p + 4);
    t.source_age_ms = loadLe32(p + 8);
    t.clear_event_id = loadLe32(p + 12);
    t.clear_event_age_ms = loadLe32(p + 16);
    t.sender_boot_id = loadLe64(p + 20);
    t.receiver_boot_id = loadLe64(p + 28);
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
int InterBoardCodec::encodeBigYawRequest(const BigYawRequest &t, std::uint32_t seq, std::uint8_t *out,
                                         std::size_t cap) {
    std::uint8_t p[36]{};
    p[0] = static_cast<std::uint8_t>(t.mode);
    p[1] = t.permission.valid;
    p[2] = t.permission.enabled;
    storeFloatLe(p + 4, t.target_rate_rad_s);
    storeLe32(p + 8, t.source_sequence);
    storeLe32(p + 12, t.source_age_ms);
    storeLe32(p + 16, t.command_age_ms);
    storeLe64(p + 20, t.receiver_boot_id);
    storeLe32(p + 28, t.permission_age_ms);
    storeLe32(p + 32, t.stamp.sequence);
    BigYawRequest check{};
    int ret = decodeBigYawRequest({BoardRole::GimbalController, MessageId::BigYawRequest, seq, 0}, p, sizeof(p), check);
    return ret < 0 ? ret : frame(BoardRole::GimbalController, MessageId::BigYawRequest, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeBigYawRequest(const FrameMeta &m, const std::uint8_t *p, std::size_t n, BigYawRequest &out) {
    if (!p || n != 36 || !header(m, MessageId::BigYawRequest, BoardRole::GimbalController) || p[0] > 1 || p[1] > 1 ||
        p[2] > 1 || p[3])
        return -EINVAL;
    BigYawRequest t{};
    t.mode = static_cast<BigYawMode>(p[0]);
    t.target_rate_rad_s = loadFloatLe(p + 4);
    if (!std::isfinite(t.target_rate_rad_s))
        return -EINVAL;
    t.source_sequence = loadLe32(p + 8);
    t.source_age_ms = loadLe32(p + 12);
    t.command_age_ms = loadLe32(p + 16);
    t.receiver_boot_id = loadLe64(p + 20);
    t.permission_age_ms = loadLe32(p + 28);
    t.stamp = {m.local_receive_ms, loadLe32(p + 32), true};
    t.permission.valid = p[1];
    t.permission.enabled = p[2];
    t.permission.stamp = {m.local_receive_ms, m.frame_sequence, bool(p[1])};
    out = t;
    return 0;
}
int InterBoardCodec::encodeBigYawFeedback(const BigYawFeedback &t, std::uint32_t seq, std::uint8_t *out,
                                          std::size_t cap) {
    std::uint8_t p[24]{};
    p[0] = referenceExecutionState(t.execution_state);
    p[1] = t.ready;
    p[2] = t.armed;
    p[3] = t.valid;
    storeFloatLe(p + 4, t.actual_rate_rad_s);
    storeLe32(p + 8, t.active_reasons);
    storeLe32(p + 12, t.last_command_sequence);
    storeLe32(p + 16, t.source_sequence);
    storeLe32(p + 20, t.production_age_ms);
    BigYawFeedback check{};
    int ret = decodeBigYawFeedback({BoardRole::ChassisController, MessageId::BigYawFeedback, seq, 0}, p, sizeof(p),
                                   check);
    return ret < 0 ? ret : frame(BoardRole::ChassisController, MessageId::BigYawFeedback, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeBigYawFeedback(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                          BigYawFeedback &out) {
    if (!p || n != 24 || !header(m, MessageId::BigYawFeedback, BoardRole::ChassisController) || p[0] > 5 || p[1] > 1 ||
        p[2] > 1 || p[3] > 1)
        return -EINVAL;
    BigYawFeedback t{};
    t.execution_state = localExecutionState(p[0]);
    t.ready = p[1];
    t.armed = p[2];
    t.valid = p[3];
    t.actual_rate_rad_s = loadFloatLe(p + 4);
    if (!std::isfinite(t.actual_rate_rad_s))
        return -EINVAL;
    t.active_reasons = loadLe32(p + 8);
    t.last_command_sequence = loadLe32(p + 12);
    t.source_sequence = loadLe32(p + 16);
    t.production_age_ms = loadLe32(p + 20);
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
}

namespace skywalker::communication {
// Reference 0x0404 is the sole on-wire IMU heading message.
int InterBoardCodec::decodeGimbalImuYaw(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                        robotics::GimbalImuYaw &out) {
    if (!p || n != 32 || !header(m, MessageId::GimbalImuYaw, BoardRole::GimbalController) || p[0] > 1 || p[1] || p[2] ||
        p[3])
        return -EINVAL;
    robotics::GimbalImuYaw t{};
    t.valid = p[0];
    t.yaw_rad = wire::loadFloatLe(p + 4);
    t.yaw_rate_rad_s = wire::loadFloatLe(p + 8);
    t.source_age_ms = wire::loadLe32(p + 12);
    t.sample_sequence = wire::loadLe32(p + 16);
    t.zero_generation = wire::loadLe32(p + 20);
    t.receiver_boot_id = (std::uint64_t)wire::loadLe32(p + 24) | ((std::uint64_t)wire::loadLe32(p + 28) << 32);
    if (!std::isfinite(t.yaw_rad) || std::fabs(t.yaw_rad) > 3.142f || !std::isfinite(t.yaw_rate_rad_s) ||
        std::fabs(t.yaw_rate_rad_s) > 35 || !t.receiver_boot_id ||
        (t.valid && (!t.zero_generation || t.source_age_ms > 50)))
        return -EINVAL;
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
int InterBoardCodec::encodeGimbalImuYaw(const robotics::GimbalImuYaw &t, std::uint32_t seq, std::uint8_t *out,
                                        std::size_t cap) {
    std::uint8_t p[32]{};
    p[0] = t.valid;
    wire::storeFloatLe(p + 4, t.yaw_rad);
    wire::storeFloatLe(p + 8, t.yaw_rate_rad_s);
    wire::storeLe32(p + 12, t.source_age_ms);
    wire::storeLe32(p + 16, t.sample_sequence);
    wire::storeLe32(p + 20, t.zero_generation);
    wire::storeLe32(p + 24, static_cast<std::uint32_t>(t.receiver_boot_id & 0xffffffffULL));
    wire::storeLe32(p + 28, static_cast<std::uint32_t>(t.receiver_boot_id >> 32));
    robotics::GimbalImuYaw check{};
    const int ret = decodeGimbalImuYaw({BoardRole::GimbalController, MessageId::GimbalImuYaw, seq, 0}, p, sizeof(p),
                                       check);
    return ret < 0 ? ret : frame(BoardRole::GimbalController, MessageId::GimbalImuYaw, seq, p, sizeof(p), out, cap);
}
int InterBoardCodec::decodeMotorStatus(const FrameMeta &m, const std::uint8_t *p, std::size_t n,
                                       robotics::MotorOnlineStatus &out) {
    if (!p || n != 8 || m.version != kInterBoardProtocolVersion || m.message_id != MessageId::MotorStatus ||
        (m.sender_role != BoardRole::GimbalController && m.sender_role != BoardRole::ChassisController))
        return -EINVAL;
    const std::uint32_t known_mask = wire::loadLe32(p);
    const std::uint32_t online_mask = wire::loadLe32(p + 4);
    if ((known_mask & ~robotics::kVehicleMotorMaskAll) != 0u || (online_mask & ~known_mask) != 0u)
        return -EINVAL;
    robotics::MotorOnlineStatus t{};
    t.role = m.sender_role;
    t.known_mask = known_mask;
    t.online_mask = online_mask;
    t.stamp = {m.local_receive_ms, m.frame_sequence, true};
    out = t;
    return 0;
}
int InterBoardCodec::encodeMotorStatus(const robotics::MotorOnlineStatus &t, std::uint32_t seq, std::uint8_t *out,
                                       std::size_t cap) {
    std::uint8_t p[8]{};
    wire::storeLe32(p, t.known_mask);
    wire::storeLe32(p + 4, t.online_mask);
    robotics::MotorOnlineStatus check{};
    const int ret = decodeMotorStatus({t.role, MessageId::MotorStatus, seq, 0}, p, sizeof(p), check);
    return ret < 0 ? ret : frame(t.role, MessageId::MotorStatus, seq, p, sizeof(p), out, cap);
}
}
