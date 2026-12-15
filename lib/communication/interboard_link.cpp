#include <cerrno>
#include <algorithm>
#include <communication/interboard/interboard_link.hpp>
namespace skywalker::communication {
using namespace robotics;
void InterBoardLink::accept(const FrameMeta &m, const std::uint8_t *p, std::size_t n) {
    if (m.sender_role == role_) {
        ++rejected_;
        return;
    }
    const int idx = messageIndex(m.message_id);
    if (idx < 0)
        return;
    BoardHeartbeat hb{};
    if (m.message_id == MessageId::Heartbeat) {
        if (InterBoardCodec::decodeHeartbeat(m, p, n, hb) < 0) {
            ++rejected_;
            return;
        }
        if (heartbeat_.stamp.valid && hb.sender_boot_id != heartbeat_.sender_boot_id) {
            if (retired_count_ == retired_boots_.size() ||
                std::find(retired_boots_.begin(), retired_boots_.end(), hb.sender_boot_id) != retired_boots_.end()) {
                ++rejected_;
                return;
            }
            retired_boots_[retired_count_++] = heartbeat_.sender_boot_id;
        }
        if (!heartbeat_.stamp.valid || hb.sender_boot_id != heartbeat_.sender_boot_id) {
            sequences_ = {};
            control_ = {};
            constraint_ = {};
            feedback_ = {};
            operator_control_ = {};
            big_yaw_request_ = {};
            big_yaw_feedback_ = {};
            gimbal_imu_ = {};
            motor_status_ = {};
        }
    }
    else if (!heartbeat_.stamp.valid) {
        ++rejected_;
        return;
    }
    if (sequences_[idx].valid && !sequenceAfter(m.frame_sequence, sequences_[idx].sequence)) {
        ++rejected_;
        return;
    }
    int ret = 0;
    switch (m.message_id) {
    case MessageId::Heartbeat:
        heartbeat_ = hb;
        break;
    case MessageId::ChassisControl: {
        RemoteChassisControl c{};
        ret = InterBoardCodec::decodeChassisControl(m, p, n, c);
        if (ret == 0 && local_boot_id_ && c.receiver_boot_id != local_boot_id_)
            ret = -ESTALE;
        // Repeated transport frames must not renew the producer's command age.
        else if (ret == 0 &&
                 (!control_.stamp.valid || sequenceAfter(c.command.stamp.sequence, control_.command.stamp.sequence)))
            control_ = c;
        break;
    }
    case MessageId::ChassisConstraint:
        ret = InterBoardCodec::decodeChassisConstraint(m, p, n, constraint_);
        break;
    case MessageId::ChassisFeedback:
        ret = InterBoardCodec::decodeChassisFeedback(m, p, n, feedback_);
        break;
    case MessageId::OperatorControl: {
        OperatorControl c{};
        ret = InterBoardCodec::decodeOperatorControl(m, p, n, c);
        if (ret == 0 && c.sender_boot_id == heartbeat_.sender_boot_id &&
            (!local_boot_id_ || c.receiver_boot_id == local_boot_id_))
            operator_control_ = c;
        else if (ret == 0)
            ret = -ESTALE;
        break;
    }
    case MessageId::BigYawRequest: {
        BigYawRequest r{};
        ret = InterBoardCodec::decodeBigYawRequest(m, p, n, r);
        if (ret == 0 && local_boot_id_ && r.receiver_boot_id != local_boot_id_)
            ret = -ESTALE;
        // Use the request producer sequence, not the transport frame sequence.
        else if (ret == 0 &&
                 (!big_yaw_request_.stamp.valid || sequenceAfter(r.stamp.sequence, big_yaw_request_.stamp.sequence)))
            big_yaw_request_ = r;
        else if (ret == 0 && r.mode == BigYawMode::Disabled && r.stamp.sequence == big_yaw_request_.stamp.sequence) {
            // A newer wire frame may revoke the same producer request. Do not
            // renew its age or allow an equal-sequence frame to re-enable it.
            big_yaw_request_.mode = BigYawMode::Disabled;
            big_yaw_request_.target_rate_rad_s = 0;
            big_yaw_request_.permission.enabled = false;
        }
        break;
    }
    case MessageId::GimbalImuYaw: {
        GimbalImuYaw t{};
        ret = InterBoardCodec::decodeGimbalImuYaw(m, p, n, t);
        if (!ret && local_boot_id_ && t.receiver_boot_id != local_boot_id_)
            ret = -ESTALE;
        // 0x0404 不带发送方身份，只能用当前心跳会话绑定。
        if (!ret)
            t.sender_boot_id = heartbeat_.sender_boot_id;
        if (!ret && gimbal_imu_.stamp.valid && t.zero_generation != gimbal_imu_.zero_generation &&
            !sequenceAfter(t.zero_generation, gimbal_imu_.zero_generation))
            ret = -ESTALE;
        if (!ret && gimbal_imu_.stamp.valid && t.zero_generation == gimbal_imu_.zero_generation &&
            !sequenceAfter(t.sample_sequence, gimbal_imu_.sample_sequence)) {
            if (!t.valid)
                gimbal_imu_.valid = false;
            if (t.sample_sequence != gimbal_imu_.sample_sequence)
                ret = -ESTALE;
        }
        else if (!ret)
            gimbal_imu_ = t;
        break;
    }
    case MessageId::BigYawFeedback:
        ret = InterBoardCodec::decodeBigYawFeedback(m, p, n, big_yaw_feedback_);
        break;
    case MessageId::MotorStatus:
        ret = InterBoardCodec::decodeMotorStatus(m, p, n, motor_status_);
        break;
    case MessageId::RefereeData: {
        RefereeFragment fragment{};
        ret = InterBoardCodec::decodeRefereeFragment(m, p, n, fragment);
        if (!ret && (!peerOnline(m.local_receive_ms) || fragment.sender_boot_id != heartbeat_.sender_boot_id))
            ret = -ESTALE;
        if (!ret && referee_handler_)
            referee_handler_(fragment, referee_context_);
        break;
    }
    default:
        return;
    }
    if (ret < 0) {
        ++rejected_;
        return;
    }
    sequences_[idx] = {m.local_receive_ms, m.frame_sequence, true};
}
int InterBoardLink::processRxBytes(const std::uint8_t *p, std::size_t n, std::uint64_t now) {
    if ((!p && n) || (role_ != BoardRole::GimbalController && role_ != BoardRole::ChassisController))
        return -EINVAL;
    auto drain = [&]() {
        FrameMeta m{};
        std::uint8_t payload[kMaxPayload];
        std::size_t size = 0;
        while (parser_.popFrame(m, payload, sizeof(payload), size))
            accept(m, payload, size);
    };
    parser_.consume(nullptr, 0, now);
    drain();
    for (std::size_t i = 0; i < n; ++i) {
        parser_.consume(p + i, 1, now);
        drain();
    }
    return 0;
}
bool InterBoardLink::peerOnline(std::uint64_t now, std::uint32_t timeout) const {
    return isFresh(heartbeat_.stamp, now, timeout);
}
int InterBoardLink::latestHeartbeat(BoardHeartbeat &out) const {
    if (!heartbeat_.stamp.valid)
        return -EAGAIN;
    out = heartbeat_;
    return 0;
}
int InterBoardLink::latestChassisControl(RemoteChassisControl &out) const {
    if (!control_.stamp.valid)
        return -EAGAIN;
    out = control_;
    return 0;
}
int InterBoardLink::latestChassisConstraint(ChassisConstraint &out) const {
    if (!constraint_.stamp.valid)
        return -EAGAIN;
    out = constraint_;
    return 0;
}
int InterBoardLink::latestChassisFeedback(ChassisFeedbackSummary &out) const {
    if (!feedback_.stamp.valid)
        return -EAGAIN;
    out = feedback_;
    return 0;
}

int InterBoardLink::latestOperatorControl(OperatorControl &out) const {
    if (!operator_control_.stamp.valid)
        return -EAGAIN;
    out = operator_control_;
    return 0;
}
int InterBoardLink::latestBigYawRequest(BigYawRequest &out) const {
    if (!big_yaw_request_.stamp.valid)
        return -EAGAIN;
    out = big_yaw_request_;
    return 0;
}
int InterBoardLink::latestBigYawFeedback(BigYawFeedback &out) const {
    if (!big_yaw_feedback_.stamp.valid)
        return -EAGAIN;
    out = big_yaw_feedback_;
    return 0;
}
}

namespace skywalker::communication {
int InterBoardLink::latestGimbalImuYaw(robotics::GimbalImuYaw &out) const {
    if (!gimbal_imu_.stamp.valid)
        return -EAGAIN;
    out = gimbal_imu_;
    return 0;
}
int InterBoardLink::latestMotorStatus(robotics::MotorOnlineStatus &out) const {
    if (!motor_status_.stamp.valid)
        return -EAGAIN;
    out = motor_status_;
    return 0;
}
}
