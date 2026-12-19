#include "chassis_telemetry.hpp"

#include <cstddef>
#include <limits>
#include <core/attitude.hpp>
#include <robotics/messages/common.hpp>
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
#include <robotics/diagnostics/sirin_link_catalog.hpp>
#endif

namespace skywalker::app {

using robotics::RunStatus;
using robotics::WaitReason;
using robotics::vehicle::DiagnosticReason;
using robotics::vehicle::Diagnostics;

void BigYawStopTracker::observe(const RunStatus &big_status, const robotics::BigYawFeedback &feedback,
                               const motor::MotorSnapshot &big_motor, BigYawGate gate, core::TimeUs dt_us,
                               std::uint64_t now_ms) {
    // Keep short stops across diagnostic windows, including withdrawal while still enabling.
    if ((was_requested_ && !big_status.requested) || (was_active_ && !feedback.armed)) {
        captured_ = true;
        reason_ = big_status.reason;
        error_ = big_status.error ? big_status.error : big_motor.last_fault.error;
        gate_ = gate;
        dt_us_ = dt_us;
        ++count_;
        timestamp_ms_ = now_ms;
        drive_status_ = big_motor.native_drive_status_valid ? float(big_motor.native_drive_status) : -1;
    }
    was_requested_ = big_status.requested;
    was_active_ = feedback.armed;
}

void ChassisTelemetry::recordBigCommitError(Diagnostics &diagnostics, int error) {
    if (error != previous_big_commit_error_) {
        diagnostics.event("big_yaw_commit", error);
        previous_big_commit_error_ = error;
    }
}

#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)
namespace {

DiagnosticReason classifyBigYawReason(const ChassisTelemetryFrame &frame) {
    if (frame.init_big_error || frame.init_power_error)
        return DiagnosticReason::InitFailed;
    if (!frame.rx.online)
        return DiagnosticReason::PeerStale;

    switch (frame.big_status.reason) {
    case WaitReason::Command:
        return DiagnosticReason::CommandStale;
    case WaitReason::Transport:
    case WaitReason::Drive:
        return DiagnosticReason::TransportError;
    case WaitReason::Feedback:
        return DiagnosticReason::FeedbackStale;
    case WaitReason::Reference:
        return DiagnosticReason::ImuStale;
    case WaitReason::Configuration:
        return DiagnosticReason::Configuration;
    case WaitReason::Power:
        return DiagnosticReason::Permission;
    case WaitReason::Cycle:
        return DiagnosticReason::CycleInvalid;
    default:
        break;
    }
    if (frame.heading_hold)
        return DiagnosticReason::FeedbackStale;
    return frame.feedback.armed ? DiagnosticReason::Ready : DiagnosticReason::Disarmed;
}

bool bodyGyroFresh(const ChassisTelemetryFrame &frame) {
    return frame.body_snapshot.state == imu::State::Running &&
           core::fresh(frame.body_snapshot.sample.gyro_rad_s.stamp, frame.cycle_tick.now_us, 50000);
}

#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
using robotics::diagnostics::Variable;

void publishChassis(Diagnostics &diagnostics, const ChassisTelemetryFrame &frame) {
    const auto sample_us = frame.cycle_tick.now_us;
    const auto &command = frame.chassis_command;
    diagnostics.publish(Variable::ChassisMode, static_cast<std::uint32_t>(command.mode), sample_us);
    diagnostics.publish(Variable::ChassisState, static_cast<std::uint32_t>(frame.chassis_status.state), sample_us);
    diagnostics.publish(Variable::ChassisReason, static_cast<std::uint32_t>(frame.board_reason), sample_us);
    diagnostics.publish(Variable::ChassisError, static_cast<std::int32_t>(frame.execution_error), sample_us);
    diagnostics.publish(Variable::ChassisDtUs, static_cast<float>(frame.cycle_tick.dt_us), sample_us);
    diagnostics.publish(Variable::ChassisVxCmd, command.vx_m_s, sample_us);
    diagnostics.publish(Variable::ChassisVyCmd, command.vy_m_s, sample_us);
    diagnostics.publish(Variable::ChassisWzCmd, command.wz_rad_s, sample_us);
}

void publishBigYaw(Diagnostics &diagnostics, const ChassisTelemetryFrame &frame, std::uint32_t big_stop_count) {
    const auto sample_us = frame.cycle_tick.now_us;
    const auto &rx = frame.rx;
    const auto &big_status = frame.big_status;
    const auto &feedback = frame.feedback;
    const auto &big_motor = frame.big_motor;
    const auto &heading_follower = frame.heading_follower;
    const auto &big_axis = frame.big_yaw_axis;
    const auto &hd = heading_follower.diagnostics();
    const bool heading_init = heading_follower.initialized();
    const bool staged_valid = big_axis.nativeVelocityStaged();
    diagnostics.publish(Variable::BigYawState, static_cast<std::uint32_t>(big_status.state), sample_us);
    diagnostics.publish(Variable::BigYawReason, static_cast<std::uint32_t>(big_status.reason), sample_us);
    diagnostics.publish(Variable::BigYawGate, static_cast<std::uint32_t>(frame.gate), sample_us);
    diagnostics.publish(Variable::BigYawArmed, feedback.armed, sample_us);
    diagnostics.publish(Variable::BigYawWorldTarget, rx.big_yaw_request.target_rate_rad_s, sample_us,
                        rx.big_yaw_request.stamp.valid);
    diagnostics.publish(Variable::BigYawJointTarget, frame.big_request.target_rate_rad_s, sample_us,
                        rx.big_yaw_request.stamp.valid);
    diagnostics.publish(Variable::BigYawStagedRate, staged_valid ? big_axis.stagedJointRateRadS() : 0.0f,
                        sample_us, staged_valid);
    diagnostics.publish(Variable::BigYawActualRate, feedback.valid ? feedback.actual_rate_rad_s : 0.0f,
                        sample_us, feedback.valid);
    diagnostics.publish(Variable::BigYawHeadingTarget,
                        heading_init ? heading_follower.targetHeadingRad() : 0.0f, sample_us, heading_init);
    diagnostics.publish(Variable::BigYawHeadingErr, heading_init ? heading_follower.headingErrorRad() : 0.0f,
                        sample_us, heading_init);
    diagnostics.publish(Variable::BigYawRateIntegral, heading_follower.rateIntegralRadS(), sample_us);
    diagnostics.publish(Variable::BigYawEncoderRaw,
                        big_motor.native_position_valid ? big_motor.native_position_rad : 0.0f, sample_us,
                        big_motor.native_position_valid);
    diagnostics.publish(Variable::BigYawEncoderUnwrapped,
                        big_motor.native_unwrapped_position_valid
                            ? static_cast<float>(big_motor.native_unwrapped_position_rad)
                            : 0.0f,
                        sample_us, big_motor.native_unwrapped_position_valid);
    diagnostics.publish(Variable::BigYawStopCount, big_stop_count, sample_us);
    diagnostics.publish(Variable::BigYawCaptureCount, static_cast<std::uint32_t>(hd.capture_count), sample_us);

    const bool big_trq_valid =
        big_motor.feedback_fresh && bool(big_motor.feedback.valid & motor::FeedbackTorque);
    const bool big_temp_valid =
        big_motor.feedback_fresh && bool(big_motor.feedback.valid & motor::FeedbackTemperature);
    diagnostics.publish(Variable::MotorBigYawTorque, big_trq_valid ? big_motor.feedback.torque_nm : 0.0f,
                        sample_us, big_trq_valid);
    diagnostics.publish(Variable::MotorBigYawTemp, big_temp_valid ? big_motor.feedback.temperature_c : 0.0f,
                        sample_us, big_temp_valid);
    diagnostics.publish(Variable::MotorBigYawState, static_cast<std::uint32_t>(big_motor.state), sample_us);
    diagnostics.publish(Variable::MotorBigYawDriveStatus,
                        big_motor.native_drive_status_valid ? big_motor.native_drive_status : 0u, sample_us,
                        big_motor.native_drive_status_valid);
    diagnostics.publish(Variable::MotorBigYawFault, static_cast<std::uint32_t>(big_motor.last_fault.reason),
                        sample_us);
}

void publishSwerve(Diagnostics &diagnostics, const ChassisTelemetryFrame &frame) {
    const auto sample_us = frame.cycle_tick.now_us;
    const auto &steer_snaps = frame.steer;
    const auto &drive_snaps = frame.drive;
    constexpr Variable steer_vars[4] = {Variable::SwerveSteer0Angle, Variable::SwerveSteer1Angle,
                                        Variable::SwerveSteer2Angle, Variable::SwerveSteer3Angle};
    constexpr Variable drive_vel_vars[4] = {Variable::SwerveDrive0Vel, Variable::SwerveDrive1Vel,
                                            Variable::SwerveDrive2Vel, Variable::SwerveDrive3Vel};
    constexpr Variable drive_curr_vars[4] = {Variable::SwerveDrive0Curr, Variable::SwerveDrive1Curr,
                                             Variable::SwerveDrive2Curr, Variable::SwerveDrive3Curr};
    for (std::size_t i = 0; i < 4; ++i) {
        const bool s_ok = steer_snaps[i].feedback_fresh &&
                          bool(steer_snaps[i].feedback.valid & motor::FeedbackPosition);
        const bool dv_ok = drive_snaps[i].feedback_fresh &&
                           bool(drive_snaps[i].feedback.valid & motor::FeedbackVelocity);
        const bool dc_ok = drive_snaps[i].feedback_fresh &&
                           bool(drive_snaps[i].feedback.valid & motor::FeedbackCurrent);
        diagnostics.publish(steer_vars[i], s_ok ? steer_snaps[i].feedback.position_rad : 0.0f, sample_us, s_ok);
        diagnostics.publish(drive_vel_vars[i], dv_ok ? drive_snaps[i].feedback.velocity_rad_s : 0.0f, sample_us,
                            dv_ok);
        diagnostics.publish(drive_curr_vars[i], dc_ok ? drive_snaps[i].feedback.current_a : 0.0f, sample_us,
                            dc_ok);
    }
}

void publishLinkAndReferee(Diagnostics &diagnostics, const ChassisTelemetryFrame &frame) {
    using robotics::kChassisMotorMask;
    using robotics::kGimbalMotorMask;
    using robotics::packVehicleMotorStatus;

    const auto sample_us = frame.cycle_tick.now_us;
    const auto &rx = frame.rx;
    const auto &referee_state = frame.referee_state;
    const auto &body_snapshot = frame.body_snapshot;
    const bool body_gyro_ok = bodyGyroFresh(frame);
    const auto &body_accel = body_snapshot.sample.accel_m_s2;
    diagnostics.publish(Variable::ImuBodyGyroZ,
                        body_gyro_ok ? body_snapshot.sample.gyro_rad_s.value.z : 0.0f, sample_us, body_gyro_ok);
    diagnostics.publish(Variable::ImuBodyAccelNorm,
                        body_accel.stamp.valid ? core::norm(body_accel.value) : 0.0f, sample_us,
                        body_accel.stamp.valid);
    diagnostics.publish(Variable::PeerOnline, rx.online, sample_us);
    diagnostics.publish(Variable::PeerGimbalYaw, rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rad : 0.0f, sample_us,
                        rx.gimbal_imu.valid);
    diagnostics.publish(Variable::PeerGimbalRate, rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rate_rad_s : 0.0f,
                        sample_us, rx.gimbal_imu.valid);
    diagnostics.publish(Variable::PeerReqAgeMs, robotics::ageMs(rx.big_yaw_request.stamp, frame.cycle_tick.now_ms),
                        sample_us);
    const bool ref_pwr_ok = referee_state.online && referee_state.power.stamp.valid;
    const bool ref_lim_ok = referee_state.online && referee_state.power.limit_stamp.valid;
    diagnostics.publish(Variable::RefereeOnline, referee_state.online, sample_us);
    diagnostics.publish(Variable::RefereeChassisPower,
                        ref_pwr_ok ? referee_state.power.chassis_power_w : 0.0f, sample_us, ref_pwr_ok);
    diagnostics.publish(Variable::RefereePowerLimit,
                        ref_lim_ok ? referee_state.power.chassis_power_limit_w : 0.0f, sample_us, ref_lim_ok);
    diagnostics.publish(Variable::RefereeBufferEnergy,
                        ref_pwr_ok ? referee_state.power.buffer_energy_j : 0.0f, sample_us, ref_pwr_ok);
    diagnostics.publish(Variable::LinkRxErrors, diagnostics.linkRxErrors(), sample_us);
    diagnostics.publish(Variable::LinkTxDrops, diagnostics.linkTxDrops(), sample_us);
    diagnostics.publish(Variable::PeerCrcErrors, rx.parser_stats.crc_errors, sample_us);
    diagnostics.publish(Variable::PeerRejectedFrames, rx.rejected_frames, sample_us);
    const std::uint32_t peer_known =
        rx.online ? (rx.peer_motor_status.known_mask & kGimbalMotorMask) : 0u;
    const std::uint32_t peer_online =
        rx.online ? (rx.peer_motor_status.online_mask & peer_known) : 0u;
    diagnostics.publish(Variable::VehicleMotorStatus,
                        packVehicleMotorStatus(kChassisMotorMask | peer_known,
                                               frame.local_motor_online | peer_online),
                        sample_us);
}
#endif

} // namespace
#endif

void ChassisTelemetry::publish(Diagnostics &diagnostics, const ChassisTelemetryFrame &frame) {
    const auto &tick = frame.cycle_tick;
    const auto &big_status = frame.big_status;
    const auto &feedback = frame.feedback;
    const auto &big_motor = frame.big_motor;
    stop_tracker_.observe(big_status, feedback, big_motor, frame.gate, tick.dt_us, tick.now_ms);

#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)
    const auto &stop = stop_tracker_;
    const auto &rx = frame.rx;
    const auto &follower = frame.heading_follower;
    const auto &axis = frame.big_yaw_axis;
    const auto &hd = follower.diagnostics();
    const float unavailable = std::numeric_limits<float>::quiet_NaN();
    const std::array<float, 30> trace{
        109,                                                                                       // I19 chassis schema
        float(unsigned(frame.gate)),                                                               // I20 live gate
        float(unsigned(big_status.reason)),                                                        // I21 live reason
        float(rx.gimbal_imu.valid),                                                                // I22 peer heading usable
        rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rad : unavailable,                                 // I23 peer world yaw
        rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rate_rad_s : unavailable,                          // I24 peer world rate
        bodyGyroFresh(frame) ? frame.body_snapshot.sample.gyro_rad_s.value.z : unavailable,        // I25 body gyro z
        rx.big_yaw_request.target_rate_rad_s,                                                      // I26 world intent
        follower.initialized() ? follower.targetHeadingRad() : unavailable,                        // I27 target heading
        follower.initialized() ? follower.headingErrorRad() : unavailable,                         // I28 error
        axis.nativeVelocityStaged() ? axis.stagedJointRateRadS() : unavailable,                    // I29 post-slew joint rate
        big_motor.native_position_valid ? big_motor.native_position_rad : unavailable,             // I30 raw encoder
        big_motor.native_unwrapped_position_valid ? float(big_motor.native_unwrapped_position_rad)
                                                  : unavailable,                                   // I31 unwrapped encoder
        big_motor.native_unwrapped_position_valid ? float(big_motor.native_wrap_count) : unavailable,// I32 wraps
        big_motor.native_drive_status_valid ? float(big_motor.native_drive_status) : unavailable,  // I33 DM status
        float(unsigned(big_motor.last_fault.reason)),                                              // I34 fault
        float(stop.count_ & 0xffff),                                                               // I35 stops
        float(stop.timestamp_ms_ & 0xffff),                                                        // I36 stop low
        float((stop.timestamp_ms_ >> 16) & 0xffff),                                                // I37 stop high
        float(hd.capture_count & 0xffff),                                                          // I38 captures
        float(hd.capture_reason),                                                                  // I39 cause
        follower.rateIntegralRadS(),                                                               // I40 integral
        stop.drive_status_,                                                                        // I41 stop DM
        float(hd.capture_ms & 0xffff),                                                             // I42 time low
        float((hd.capture_ms >> 16) & 0xffff),                                                     // I43 time high
        float(hd.clamp_count & 0xffff),                                                            // I44 clamps
        float(previous_big_commit_error_),                                                         // I45 CAN error
        follower.initialized() ? follower.worldRateRadS() : unavailable,                           // I46 world rate
        0,                                                                                         // I47 reserved
        0,                                                                                         // I48 reserved
    };

    int error = big_status.error ? big_status.error : previous_big_commit_error_;
    if (frame.init_big_error)
        error = frame.init_big_error;
    else if (frame.init_power_error)
        error = frame.init_power_error;
    else if (stop.captured_)
        error = stop.error_;

    diagnostics.status({.reason = classifyBigYawReason(frame),
                        .valid = feedback.valid,
                        .enabled = feedback.armed,
                        .target = frame.big_request.target_rate_rad_s,
                        .feedback = feedback.actual_rate_rad_s,
                        .age_ms = robotics::ageMs(rx.big_yaw_request.stamp, tick.now_ms),
                        .dt_us = float(stop.captured_ ? stop.dt_us_ : tick.dt_us),
                        .effort = big_motor.feedback.torque_nm,
                        .detail = float(unsigned(stop.captured_ ? stop.reason_ : big_status.reason)),
                        .error = error,
                        .extra0 = float(unsigned(big_motor.state)),
                        .extra1 = float(unsigned(stop.captured_ ? stop.gate_ : frame.gate)),
                        .extended = true,
                        .extension = trace});
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
    publishChassis(diagnostics, frame);
    publishBigYaw(diagnostics, frame, stop.count_);
    publishSwerve(diagnostics, frame);
    publishLinkAndReferee(diagnostics, frame);
#endif
#else
    (void)diagnostics;
#endif
}

} // namespace skywalker::app
