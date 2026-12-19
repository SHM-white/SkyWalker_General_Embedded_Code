#include "gimbal_telemetry.hpp"

#include <algorithm>
#include <cmath>
#include <core/attitude.hpp>
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
#include <robotics/diagnostics/sirin_link_catalog.hpp>
#endif

namespace skywalker::app {

using namespace robotics;
namespace vehicle = robotics::vehicle;

namespace {
// Schema 113 I31. Axis pairs use the low bit for yaw and the high bit for pitch.
enum class Event : std::uint8_t {
    RequestLimited = 0,
    ReferenceLimited = 2,
    PositionSaturated = 4,
    EffortLimited = 6,
    TargetLimited = 8,
    Restart = 10,
    Skipped = 12,
    YawError = 14,
    PitchError = 15,
    TravelLimited = 16,
    SourceChanged = 17,
    CycleInvalid = 18,
    ImuStale = 19,
    TrackingLimited = 20,
    BigSaturated = 21
};

constexpr std::uint32_t bit(Event event) {
    return 1u << static_cast<unsigned>(event);
}

#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)
// I7 packs the source into bits 0..3 and the mode into bits 4..6.
enum class StateFlag : std::uint8_t {
    YawExecuted = 7,
    PitchExecuted = 8,
    YawRateControl = 9,
    PitchRateControl = 10,
    YawAccepted = 11,
    PitchAccepted = 12,
    VisionActive = 13,
    HeadUsable = 14,
    YawValid = 15,
    PitchValid = 16,
    BigAuthorized = 17,
    BigReady = 18
};

constexpr std::uint32_t flag(StateFlag field, bool value) {
    return value ? 1u << static_cast<unsigned>(field) : 0u;
}

enum class Axis : std::uint8_t { Yaw, Pitch };

std::uint32_t axisEvents(const control::PositionMotor::Telemetry &execution, const GimbalAxis::TargetStatus &target,
                         bool executed, bool observed, float effort_limit, Axis axis) {
    const auto axisBit = [axis](Event event) { return bit(event) << static_cast<unsigned>(axis); };
    const auto &out = execution.output;
    std::uint32_t events = 0;
    if (executed) {
        if (out.velocity_request_limited)
            events |= axisBit(Event::RequestLimited);
        if (std::fabs(out.velocity_request_rad_s - out.velocity.velocity_reference_rad_s) >
            1e-5f * (1 + std::fabs(out.velocity_request_rad_s)))
            events |= axisBit(Event::ReferenceLimited);
        if (out.position.saturated)
            events |= axisBit(Event::PositionSaturated);
        if (out.velocity.regulator.feedback.saturated || std::fabs(out.velocity.regulator.output) > effort_limit ||
            std::fabs(execution.effort_command) >= effort_limit)
            events |= axisBit(Event::EffortLimited);
    }
    else {
        events |= axisBit(Event::Skipped);
    }
    if (observed) {
        if (target.mechanical_limited || target.lead_limited)
            events |= axisBit(Event::TargetLimited);
        if (target.restart_reason != AxisRestartReason::None ||
            (target.target_valid && target.integration_dt_s == 0 && target.reference_requested))
            events |= axisBit(Event::Restart);
        if (execution.error)
            events |= bit(axis == Axis::Yaw ? Event::YawError : Event::PitchError);
    }
    return events;
}

#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
using robotics::diagnostics::Variable;

void publishKinematics(vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame, bool yaw_velocity_valid) {
    const auto sample_us = frame.tick.now_us;
    const auto &input = frame.input;
    const auto &head = frame.head;
    const auto &ys = frame.yaw;
    const auto &alloc_input = frame.alloc_input;
    const auto &heading = frame.heading;
    diagnostics.publish(Variable::GimbalMode, static_cast<std::uint32_t>(input.command.mode), sample_us);
    diagnostics.publish(Variable::GimbalState, static_cast<std::uint32_t>(frame.status.state), sample_us);
    diagnostics.publish(Variable::GimbalDtUs, static_cast<float>(frame.tick.dt_us), sample_us);
    diagnostics.publish(Variable::YawAngle, head.usable ? head.euler.yaw : 0.0f, sample_us, head.usable);
    diagnostics.publish(Variable::YawTarget, frame.head_direct_active ? frame.head_yaw_target_rad : 0.0f, sample_us,
                        frame.head_direct_active);
    diagnostics.publish(Variable::YawRate, head.usable ? head.yaw_rate_rad_s : 0.0f, sample_us, head.usable);
    diagnostics.publish(Variable::PitchAngle, head.usable ? head.euler.pitch : 0.0f, sample_us, head.usable);
    diagnostics.publish(Variable::PitchTarget, frame.head_direct_active ? frame.head_pitch_target_rad : 0.0f,
                        sample_us, frame.head_direct_active);
    diagnostics.publish(Variable::JointAngle, frame.joint_valid ? ys.feedback.position_rad : 0.0f, sample_us,
                        frame.joint_valid);
    diagnostics.publish(Variable::JointRate, alloc_input.joint_rate_rad_s, sample_us,
                        (head.usable && alloc_input.carrier_valid) || yaw_velocity_valid);
    diagnostics.publish(Variable::BigYawWorldRate, alloc_input.carrier_rate_rad_s, sample_us,
                        alloc_input.carrier_valid);
    diagnostics.publish(Variable::CarrierHeading, alloc_input.carrier_valid ? heading.yaw_rad : 0.0f, sample_us,
                        alloc_input.carrier_valid);
    diagnostics.publish(Variable::CarrierRate, alloc_input.carrier_valid ? heading.rate_rad_s : 0.0f, sample_us,
                        alloc_input.carrier_valid);
    const auto &accel = frame.carrier.sample.accel_m_s2;
    diagnostics.publish(Variable::ImuAccelNorm, accel.stamp.valid ? core::norm(accel.value) : 0.0f, sample_us,
                        accel.stamp.valid);
    diagnostics.publish(Variable::LinkRxErrors, diagnostics.linkRxErrors(), sample_us);
    diagnostics.publish(Variable::LinkTxDrops, diagnostics.linkTxDrops(), sample_us);
    diagnostics.publish(Variable::PitchRate, head.usable ? head.pitch_rate_rad_s : 0.0f, sample_us, head.usable);
}

void publishMotorFeedback(vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame,
                          const control::PositionMotor::Telemetry &yaw_execution,
                          const control::PositionMotor::Telemetry &pitch_execution, bool yaw_executed,
                          bool pitch_executed, bool yaw_velocity_valid, bool pitch_velocity_valid) {
    const auto sample_us = frame.tick.now_us;
    const auto &ys = frame.yaw;
    const auto &ps = frame.pitch;
    diagnostics.publish(Variable::YawVelReq, yaw_executed ? yaw_execution.output.velocity_request_rad_s : 0.0f,
                        sample_us, yaw_executed);
    diagnostics.publish(Variable::YawVelRef,
                        yaw_executed ? yaw_execution.output.velocity.velocity_reference_rad_s : 0.0f, sample_us,
                        yaw_executed);
    diagnostics.publish(Variable::YawEffort, yaw_executed ? yaw_execution.effort_command : 0.0f, sample_us,
                        yaw_executed);
    diagnostics.publish(Variable::PitchJoint, frame.pitch_valid ? ps.feedback.position_rad : 0.0f, sample_us,
                        frame.pitch_valid);
    diagnostics.publish(Variable::PitchVelReq, pitch_executed ? pitch_execution.output.velocity_request_rad_s : 0.0f,
                        sample_us, pitch_executed);
    diagnostics.publish(Variable::PitchVelRef,
                        pitch_executed ? pitch_execution.output.velocity.velocity_reference_rad_s : 0.0f, sample_us,
                        pitch_executed);
    diagnostics.publish(Variable::PitchEffort, pitch_executed ? pitch_execution.effort_command : 0.0f, sample_us,
                        pitch_executed);

    const bool yaw_curr_valid = ys.feedback_fresh && bool(ys.feedback.valid & motor::FeedbackCurrent);
    const bool yaw_temp_valid = ys.feedback_fresh && bool(ys.feedback.valid & motor::FeedbackTemperature);
    const bool pitch_trq_valid = ps.feedback_fresh && bool(ps.feedback.valid & motor::FeedbackTorque);
    const bool pitch_temp_valid = ps.feedback_fresh && bool(ps.feedback.valid & motor::FeedbackTemperature);
    diagnostics.publish(Variable::MotorYawVel, yaw_velocity_valid ? ys.feedback.velocity_rad_s : 0.0f, sample_us,
                        yaw_velocity_valid);
    diagnostics.publish(Variable::MotorYawCurrent, yaw_curr_valid ? ys.feedback.current_a : 0.0f, sample_us,
                        yaw_curr_valid);
    diagnostics.publish(Variable::MotorYawTemp, yaw_temp_valid ? ys.feedback.temperature_c : 0.0f, sample_us,
                        yaw_temp_valid);
    diagnostics.publish(Variable::MotorPitchVel, pitch_velocity_valid ? ps.feedback.velocity_rad_s : 0.0f, sample_us,
                        pitch_velocity_valid);
    diagnostics.publish(Variable::MotorPitchTorque, pitch_trq_valid ? ps.feedback.torque_nm : 0.0f, sample_us,
                        pitch_trq_valid);
    diagnostics.publish(Variable::MotorPitchTemp, pitch_temp_valid ? ps.feedback.temperature_c : 0.0f, sample_us,
                        pitch_temp_valid);
}

void publishDualYaw(vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame, float big_yaw_rate) {
    const auto sample_us = frame.tick.now_us;
    const auto &feedback = frame.peer.big_yaw_feedback;
    const auto &allocation = frame.allocation;
    const bool big_target_valid = std::isfinite(big_yaw_rate);
    diagnostics.publish(Variable::BigYawTargetRate, big_target_valid ? big_yaw_rate : 0.0f, sample_us,
                        big_target_valid);
    diagnostics.publish(Variable::BigYawActualRate, frame.peer_feedback_valid ? feedback.actual_rate_rad_s : 0.0f,
                        sample_us, frame.peer_feedback_valid);
    diagnostics.publish(Variable::DualYawCenterErr, allocation.enabled ? allocation.center_error_rad : 0.0f, sample_us,
                        allocation.enabled);
    diagnostics.publish(Variable::DualYawCenterRate, allocation.enabled ? allocation.center_rate_rad_s : 0.0f,
                        sample_us, allocation.enabled);
    diagnostics.publish(Variable::DualYawSlowRate, allocation.enabled ? allocation.slow_rate_rad_s : 0.0f, sample_us,
                        allocation.enabled);
}

void publishStatusAndFeeder(vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame, int cycle_error,
                            std::uint32_t response_state, std::uint32_t cycle_events) {
    const auto sample_us = frame.tick.now_us;
    const auto &input = frame.input;
    const auto &peer_state = frame.peer;
    const auto &fls = frame.friction_left;
    const auto &frs = frame.friction_right;
    const auto &ds = frame.dial;
    diagnostics.publish(Variable::GimbalSource, static_cast<std::uint32_t>(input.command.source), sample_us);
    diagnostics.publish(Variable::GimbalReason, static_cast<std::uint32_t>(frame.reason), sample_us);
    diagnostics.publish(Variable::GimbalError, static_cast<std::int32_t>(cycle_error), sample_us);
    diagnostics.publish(Variable::GimbalFlags, response_state, sample_us);
    diagnostics.publish(Variable::GimbalEvents, cycle_events, sample_us);
    diagnostics.publish(Variable::HeadImuReason, static_cast<std::uint32_t>(frame.head.fault), sample_us);
    diagnostics.publish(Variable::PeerOnline, peer_state.online, sample_us);

    const bool fl_vel_valid = fls.feedback_fresh && bool(fls.feedback.valid & motor::FeedbackVelocity);
    const bool fr_vel_valid = frs.feedback_fresh && bool(frs.feedback.valid & motor::FeedbackVelocity);
    const bool d_vel_valid = ds.feedback_fresh && bool(ds.feedback.valid & motor::FeedbackVelocity);
    diagnostics.publish(Variable::ShooterFricLVel, fl_vel_valid ? fls.feedback.velocity_rad_s : 0.0f, sample_us,
                        fl_vel_valid);
    diagnostics.publish(Variable::ShooterFricRVel, fr_vel_valid ? frs.feedback.velocity_rad_s : 0.0f, sample_us,
                        fr_vel_valid);
    diagnostics.publish(Variable::ShooterDialVel, d_vel_valid ? ds.feedback.velocity_rad_s : 0.0f, sample_us,
                        d_vel_valid);
    diagnostics.publish(Variable::VisionActive, frame.vision_active, sample_us);
    diagnostics.publish(Variable::PeerCrcErrors, peer_state.parser_stats.crc_errors, sample_us);
    diagnostics.publish(Variable::PeerRejectedFrames, peer_state.rejected_frames, sample_us);
    const std::uint32_t peer_known =
        peer_state.online ? (peer_state.peer_motor_status.known_mask & kChassisMotorMask) : 0u;
    const std::uint32_t peer_online =
        peer_state.online ? (peer_state.peer_motor_status.online_mask & peer_known) : 0u;
    diagnostics.publish(Variable::VehicleMotorStatus,
                        packVehicleMotorStatus(kGimbalMotorMask | peer_known, frame.local_motor_online | peer_online),
                        sample_us);
}
#endif
#endif
} // namespace

void GimbalTelemetry::recordYawCommitFailure() {
    events_ |= bit(Event::YawError);
}

void GimbalTelemetry::recordPitchCommitFailure() {
    events_ |= bit(Event::PitchError);
}

void GimbalTelemetry::recordBigYawRate(float rate) {
    big_yaw_rate_ = rate;
}

void GimbalTelemetry::publish(vehicle::Diagnostics &diagnostics, const GimbalTelemetryFrame &frame) {
#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)
    if (frame.startup_reasons != last_startup_reasons_) {
        last_startup_reasons_ = frame.startup_reasons;
        diagnostics.event("startup_action", static_cast<int>(frame.startup_reasons));
    }

    const auto &input = frame.input;
    const auto &status = frame.status;
    const auto &head = frame.head;
    const auto &ys = frame.yaw;
    const auto &ps = frame.pitch;
    const auto &alloc_input = frame.alloc_input;
    const auto &allocation = frame.allocation;
    auto &gimbal = frame.gimbal;
    const auto yaw_execution = gimbal.yawTelemetry();
    const auto pitch_execution = gimbal.pitchTelemetry();
    const auto &yaw_target = gimbal.yawTargetDiagnostics();
    const auto &pitch_target = gimbal.pitchTargetDiagnostics();
    const bool cycle_invalid = !frame.tick.dt_valid || status.reason == WaitReason::Cycle;
    const bool yaw_executed = !cycle_invalid && status.state == RunState::Active && input.yaw_output_valid &&
                              yaw_execution.output_valid;
    const bool pitch_executed = !cycle_invalid && status.state == RunState::Active && input.pitch_output_valid &&
                                pitch_execution.output_valid;
    const bool yaw_reference_accepted = yaw_executed && yaw_target.reference_accepted;
    const bool pitch_reference_accepted = pitch_executed && pitch_target.reference_accepted;
    const bool yaw_velocity_valid = ys.feedback_fresh && bool(ys.feedback.valid & motor::FeedbackVelocity) &&
                                    std::isfinite(ys.feedback.velocity_rad_s);
    const bool pitch_velocity_valid = ps.feedback_fresh && bool(ps.feedback.valid & motor::FeedbackVelocity) &&
                                      std::isfinite(ps.feedback.velocity_rad_s);
    static_assert(unsigned(ControlSource::LocalBehavior) < 16 && unsigned(GimbalMode::AbsoluteAngle) < 8);
    const std::uint32_t response_state =
        unsigned(input.command.source) | (unsigned(input.command.mode) << 4) |
        flag(StateFlag::YawExecuted, yaw_executed) | flag(StateFlag::PitchExecuted, pitch_executed) |
        flag(StateFlag::YawRateControl, input.yaw_use_rate_reference || input.yaw_direct.valid) |
        flag(StateFlag::PitchRateControl, input.pitch_use_rate_reference || input.pitch_direct.valid) |
        flag(StateFlag::YawAccepted, yaw_reference_accepted) | flag(StateFlag::PitchAccepted, pitch_reference_accepted) |
        flag(StateFlag::VisionActive, frame.vision_active) | flag(StateFlag::HeadUsable, head.usable) |
        flag(StateFlag::YawValid, frame.joint_valid) | flag(StateFlag::PitchValid, frame.pitch_valid) |
        flag(StateFlag::BigAuthorized, frame.big_channel_authorized) | flag(StateFlag::BigReady, frame.big_channel_ready);

    std::uint32_t cycle_events = axisEvents(yaw_execution, yaw_target, yaw_executed, !cycle_invalid,
                                            frame.yaw_effort_limit, Axis::Yaw);
    cycle_events |= axisEvents(pitch_execution, pitch_target, pitch_executed, !cycle_invalid, frame.pitch_effort_limit,
                               Axis::Pitch);
    if (allocation.travel_limited || (frame.head_direct_active && frame.yaw_limit_clamped))
        cycle_events |= bit(Event::TravelLimited);
    if (input.command.source != previous_source_ || head.reference_changed || frame.rate_session_changed)
        cycle_events |= bit(Event::SourceChanged);
    previous_source_ = input.command.source;
    if (cycle_invalid)
        cycle_events |= bit(Event::CycleInvalid);
    if (!alloc_input.carrier_valid || (frame.vision_selected && !head.ready))
        cycle_events |= bit(Event::ImuStale);
    if (allocation.tracking_limited)
        cycle_events |= bit(Event::TrackingLimited);
    if (allocation.big_saturated)
        cycle_events |= bit(Event::BigSaturated);
    events_ |= cycle_events;
    const int cycle_error = status.error                          ? status.error
                            : yaw_execution.error                 ? yaw_execution.error
                            : pitch_execution.error               ? pitch_execution.error
                            : frame.vision_selected && !head.usable ? frame.head_snapshot.diagnostics.last_error
                                                                    : 0;
    if (cycle_error)
        error_ = cycle_error;
    max_dt_us_ = std::max(max_dt_us_, float(frame.tick.dt_us));

#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
    publishKinematics(diagnostics, frame, yaw_velocity_valid);
    publishMotorFeedback(diagnostics, frame, yaw_execution, pitch_execution, yaw_executed, pitch_executed,
                         yaw_velocity_valid, pitch_velocity_valid);
    publishDualYaw(diagnostics, frame, big_yaw_rate_);
    publishStatusAndFeeder(diagnostics, frame, cycle_error, response_state, cycle_events);
#endif

    // Diagnostics supplies I0..I6. Retain the window across throttled or dropped frames.
    const float unavailable = std::numeric_limits<float>::quiet_NaN();
    const bool consumed = diagnostics.gimbalResponse(
        {.time_ms = frame.tick.now_ms,
         .state = response_state,
         .error = error_,
         .signals = {frame.head_direct_active ? frame.head_yaw_target_rad : unavailable, // I9
                     head.usable ? head.euler.yaw : unavailable, // I10
                     frame.head_direct_active ? frame.head_pitch_target_rad : unavailable, // I11
                     head.usable ? head.euler.pitch : unavailable, // I12
                     yaw_executed && yaw_target.target_valid ? float(gimbal.yawTargetRad()) : unavailable, // I13
                     frame.joint_valid ? ys.feedback.position_rad : unavailable,                                 // I14
                     yaw_reference_accepted ? yaw_target.reference_velocity_rad_s : unavailable,           // I15
                     yaw_executed ? yaw_execution.output.velocity_request_rad_s : unavailable,             // I16
                     yaw_executed ? yaw_execution.output.velocity.velocity_reference_rad_s : unavailable,  // I17
                     yaw_velocity_valid ? ys.feedback.velocity_rad_s : unavailable,                        // I18
                     yaw_executed ? yaw_execution.effort_command : unavailable,                            // I19 A
                     pitch_executed && pitch_target.target_valid ? float(gimbal.pitchTargetRad())
                                                                 : unavailable,                               // I20
                     frame.pitch_valid ? ps.feedback.position_rad : unavailable,                                    // I21
                     pitch_reference_accepted ? pitch_target.reference_velocity_rad_s : unavailable,          // I22
                     pitch_executed ? pitch_execution.output.velocity_request_rad_s : unavailable,            // I23
                     pitch_executed ? pitch_execution.output.velocity.velocity_reference_rad_s : unavailable, // I24
                     pitch_velocity_valid ? ps.feedback.velocity_rad_s : unavailable,                         // I25
                     pitch_executed ? pitch_execution.effort_command : unavailable,            // I26 Nm
                     alloc_input.carrier_valid ? alloc_input.carrier_rate_rad_s : unavailable, // I27
                     head.usable && yaw_velocity_valid
                         ? (head.yaw_rate_rad_s - frame.yaw_direction * ys.feedback.velocity_rad_s)
                         : unavailable,      // I28
                     big_yaw_rate_}, // I29 last submitted, permission-gated big-Yaw world intent
         .max_dt_us = max_dt_us_,
         .events = events_});
    if (consumed) {
        events_ = 0;
        error_ = 0;
        max_dt_us_ = 0;
    }
#else
    (void)diagnostics;
    (void)frame;
#endif
}

} // namespace skywalker::app
