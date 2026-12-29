#include "chassis_app.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <core/clock.hpp>
#include <robotics/chassis/reference_v4_motion.hpp>
#include <robotics/messages/common.hpp>
#include <zephyr/drivers/regulator.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(sentry_chassis);

namespace skywalker::app {

using namespace robotics;
namespace vehicle = robotics::vehicle;

namespace {
// UART DMA on STM32H7 must bypass the data cache, independently of ChassisApp's storage.
communication::AsyncUart::DmaBuffers link_dma __nocache;
communication::AsyncUart::DmaBuffers referee_dma __nocache;
} // namespace

ChassisApp::ChassisApp(const vehicle::VehicleCalibration &cal)
    : cal_(cal),
      transport_({.kind = communication::InterBoardTransportKind::Uart,
                  .uart = DEVICE_DT_GET(DT_ALIAS(interboard_uart))},
                 &link_dma),
      endpoint_(transport_, {.role = BoardRole::ChassisController, .control_period_ms = 2}),
      referee_(DEVICE_DT_GET(DT_ALIAS(referee_uart)), referee_dma),
      steer_{motor::Motor(vehicle::steerHardware(0, cal_)), motor::Motor(vehicle::steerHardware(1, cal_)),
             motor::Motor(vehicle::steerHardware(2, cal_)), motor::Motor(vehicle::steerHardware(3, cal_))},
      drive_{motor::Motor(vehicle::wheelHardware(0, cal_)), motor::Motor(vehicle::wheelHardware(1, cal_)),
             motor::Motor(vehicle::wheelHardware(2, cal_)), motor::Motor(vehicle::wheelHardware(3, cal_))},
      big_drive_(vehicle::bigYawHardware(cal_)), feedback_timeout_ms_(big_drive_.info().timing.feedback_timeout_ms),
      disabled_encoder_timeout_ms_(big_drive_.info().timing.retry_interval_ms + feedback_timeout_ms_),
      wheels_(steer_[0], steer_[1], steer_[2], steer_[3], drive_[0], drive_[1], drive_[2], drive_[3]),
      steer_bus_(DEVICE_DT_GET(DT_NODELABEL(can1))), drive_bus_(DEVICE_DT_GET(DT_NODELABEL(can2))),
      big_bus_(DEVICE_DT_GET(DT_NODELABEL(can3))),
      hardware_({{&steer_[0], &steer_[1], &steer_[2], &steer_[3], &drive_[0], &drive_[1], &drive_[2], &drive_[3]}},
                wheels_, vehicle::swerveHardwareConfig(cal_)),
      chassis_(hardware_, vehicle::swerveConfig(cal_), vehicle::chassisExecutionConfig(cal_)),
      estimator_({.fading_factor = 1.0002f}),
      body_source_(DEVICE_DT_GET(DT_ALIAS(accel0)), DEVICE_DT_GET(DT_ALIAS(gyro0)),
                   {.sample_period_us = 1000,
                    .reference = cal_.imu.chassis_reference,
                    .sensor_to_body = cal_.imu.chassis_sensor_to_body},
                   &estimator_),
      body_(body_source_, {.poll_interval_us = 500, .priority = 2}), motion_(vehicle::chassisMotionConfig(cal_)),
      big_yaw_config_(vehicle::bigYawExecutionConfig(cal_)),
      heading_follower_(vehicle::bigYawHeadingFollowerConfig(cal_)),
      big_yaw_axis_(big_drive_, vehicle::bigYawMotorConfig(cal_), big_yaw_config_) {
}

void ChassisApp::init() {
    diagnostics_.start("sentry_chassis", "chassis", "steer=0.8A; drive=0.5A; big-yaw joint limit=installed profile");
    constexpr auto backend = vehicle::big_yaw_native_velocity_profile_confirmed ? "NativeVelocity"
                             : vehicle::big_yaw_heading_lock_enabled           ? "MitHeading"
                                                                               : "MitVelocity";
    LOG_INF("big_yaw_backend=%s mit_velocity_kd=%.2f effort_limit=%.2f", backend,
            static_cast<double>(vehicle::bigYawMotorConfig(cal_).mit_velocity_kd),
            static_cast<double>(cal_.gimbal.big_yaw.effort_limit));
    indicator_.start(diagnostics_);
    referee_.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *context) {
            auto &link = *static_cast<communication::InterBoardEndpoint *>(context);
            (void)link.submitRefereeFrame(bytes, size, core::monotonicTimeUs() / 1000);
        },
        &endpoint_);

    init_.body = body_.start();
    init_.link = endpoint_.start();
    init_.referee = referee_.start();

    const bool confirmed = cal_.confirmations.connections;
    init_.steer_bus = confirmed ? steer_bus_.attach(steer_[0], steer_[1], steer_[2], steer_[3]) : -ENODEV;
    init_.drive_bus = confirmed ? drive_bus_.attach(drive_[0], drive_[1], drive_[2], drive_[3]) : -ENODEV;
    init_.big_bus = confirmed ? big_bus_.attach(big_drive_) : -ENODEV;
    if (init_.steer_bus == 0)
        init_.steer_bus = steer_bus_.start();
    if (init_.drive_bus == 0)
        init_.drive_bus = drive_bus_.start();
    if (init_.big_bus == 0)
        init_.big_bus = big_bus_.start();

    init_.chassis = init_.steerStarted() && init_.driveStarted() ? chassis_.begin() : -ENODEV;
    // A started CAN bus still needs commits if executor initialization fails.
    init_.big_yaw = init_.bigStarted() ? big_yaw_axis_.begin() : init_.big_bus;
    init_.power = confirmed ? regulator_enable(DEVICE_DT_GET(DT_NODELABEL(power1))) : -ENODEV;

    diagnostics_.event("interboard", init_.link);
    diagnostics_.event("referee", init_.referee);
    diagnostics_.event("steer_bus", init_.steer_bus);
    diagnostics_.event("drive_bus", init_.drive_bus);
    diagnostics_.event("big_yaw", init_.big_yaw);
    diagnostics_.event("chassis", init_.chassis);
    diagnostics_.event("body_imu", init_.body);
    diagnostics_.event("motor_rail", init_.power);
}

[[noreturn]] void ChassisApp::run() {
    core::PeriodicLoop loop(cal_.chassis.period_us);
    for (;;) {
        step(loop);
        loop.sleepUntilNext();
    }
}

void ChassisApp::step(core::PeriodicLoop &loop) {
    // Snapshot before sampling validation time so higher-priority CAN/IMU workers
    // cannot produce timestamps ahead of tick.now_us.
    const auto inputs = acquireSnapshots();
    const auto tick = loop.beginCycle(big_yaw_config_.max_cycle_us);
    syncPeerSession(inputs, tick);
    auto chassis = stepChassis(inputs, tick);
    const auto big = stepBigYaw(inputs, tick);
    commitBuses(chassis.status);
    const auto motors = publishPeerState(chassis.status);
    updateIndicatorsAndTelemetry(inputs, chassis, big, motors, tick);
}

ChassisApp::CycleInputs ChassisApp::acquireSnapshots() const {
    return {.rx = endpoint_.snapshot(),
            .referee = referee_.snapshot().referee,
            .body = body_.snapshot(),
            .yaw_encoder = big_drive_.snapshot()};
}

void ChassisApp::syncPeerSession(const CycleInputs &inputs, const core::CycleTick &tick) {
    endpoint_.setReferee(inputs.referee);
    const auto &peer = inputs.rx.peer;
    if (peer.stamp.valid && peer_boot_ != peer.sender_boot_id) {
        peer_boot_ = peer.sender_boot_id;
        (void)chassis_.suspend(tick.now_us, WaitReason::Reference, -ESTALE);
        (void)big_yaw_axis_.suspend(tick.now_us, WaitReason::Reference, -ESTALE);
    }
}

ChassisApp::ChassisStepResult ChassisApp::stepChassis(const CycleInputs &inputs, const core::CycleTick &tick) {
    const auto &rx = inputs.rx;
    ChassisExecutionInputs input{};
    input.command = rx.control.command;
    input.permission = inputs.referee.robot.chassis_output;
    input.require_permission = false;
    if (rx.control.global_action != SafetyAction::Active || !rx.online || !rx.local_boot_id ||
        rx.control.receiver_boot_id != rx.local_boot_id)
        input.command.mode = ChassisMode::Disabled;

    const auto body_sample = body_heading_.update(inputs.body, input.command.mode == ChassisMode::Disabled, tick.now_us);
    // J4310 wraps at 25 rad, not a whole number of turns. Use the continuous coordinate
    // and allow for the stop retry interval while disabled, without refreshing the sample.
    const auto &encoder = inputs.yaw_encoder;
    const bool disabled = encoder.native_drive_status == static_cast<std::uint32_t>(motor::dm::DriveStatus::Disabled);
    const auto timeout_ms = disabled ? disabled_encoder_timeout_ms_ : feedback_timeout_ms_;
    const bool encoder_valid = isFresh({encoder.feedback.timestamp_ms, 1, encoder.native_unwrapped_position_valid},
                                       tick.now_ms, timeout_ms);

    const auto &gyro = inputs.body.sample.gyro_rad_s;
    const bool gyro_fresh = inputs.body.state == imu::State::Running && core::fresh(gyro.stamp, tick.now_us, 50000) &&
                            std::isfinite(gyro.value.z);
    const float spin_rate = gyro_fresh ? gyro.value.z : input.command.wz_rad_s;
    const auto &axis = cal_.gimbal.reference_big_yaw;
    input.command = referenceV4ChassisToBody(input.command, encoder_valid, encoder.native_unwrapped_position_rad,
                                             cal_.gimbal.reference_big_yaw_forward_zero_rad, axis.direction,
                                             axis.gear_ratio, cal_.chassis.spin_forward_scale,
                                             cal_.chassis.spin_lateral_scale,
                                             spin_rate * cal_.chassis.spin_heading_lead_s);
    input.command = motion_.update(input.command, body_sample, rx.gimbal_imu, rx.local_boot_id,
                                   input.command.mode == ChassisMode::Disabled, tick.now_ms, rx.peer);
    input.transport_ready = init_.chassisTransportReady(rx.online);
    const auto status = init_.chassis == 0
                            ? chassis_.update(input, tick.now_us)
                            : chassis_.suspend(tick.now_us, WaitReason::Configuration, init_.chassis, true);
    return {.command = input.command, .status = status};
}

ChassisApp::BigYawStepResult ChassisApp::stepBigYaw(const CycleInputs &inputs, const core::CycleTick &tick) {
    const auto &rx = inputs.rx;
    BigYawExecutionInputs input{};
    // Only the endpoint can supply a current request. Never renew an expired one.
    input.request = rx.big_yaw_request;
    auto gate = BigYawGate::None;
    if (!input.request.stamp.valid)
        gate = BigYawGate::MissingRequest;
    else if (input.request.mode == BigYawMode::Disabled)
        gate = BigYawGate::PeerDisabled;

    bool heading_hold = false;
    bool following = false;
    if (input.request.mode == BigYawMode::FollowCenter && !big_yaw_config_.heading_lock_enabled) {
        const auto &gyro = inputs.body.sample.gyro_rad_s;
        const bool gyro_valid = inputs.body.state == imu::State::Running &&
                                core::fresh(gyro.stamp, tick.now_us, 50000) && core::finite(gyro.value);
        float joint_rate = 0;
        int follow_error = -ESTALE;
        if (gyro_valid) {
            BigYawWorldHeadingInputs follow{};
            follow.head = rx.gimbal_imu;
            follow.now_ms = tick.now_ms;
            follow.body_rate_rad_s = gyro.value.z;
            follow.desired_world_rate_rad_s = input.request.target_rate_rad_s;
            // The executor skips missed intervals, so the follower must skip integration too.
            follow.dt_s = tick.dt_valid ? static_cast<float>(tick.dt_us) * 1e-6f : 0;
            follow_error = heading_follower_.step(follow, joint_rate);
        }
        if (follow_error < 0) {
            // Keep FollowCenter enabled at zero joint rate until world heading can be recaptured.
            gate = gyro_valid ? BigYawGate::PeerImu : BigYawGate::BodyGyro;
            input.request.target_rate_rad_s = 0;
            heading_hold = true;
        }
        else {
            following = true;
            const auto limit = big_yaw_config_.rate_abs_max_rad_s;
            input.request.target_rate_rad_s = std::clamp(joint_rate, -limit, limit);
        }
    }
    if (!following && !big_yaw_config_.heading_lock_enabled)
        heading_follower_.reset();

    input.head = rx.gimbal_imu;
    input.peer_boot_id = rx.peer.sender_boot_id;
    input.local_boot_id = rx.local_boot_id;
    input.peer_online = rx.online;
    input.transport_ready = init_.bigYawTransportReady(rx.online);
    const auto status = init_.big_yaw == 0
                            ? big_yaw_axis_.update(input, tick.now_us)
                            : big_yaw_axis_.suspend(tick.now_us, WaitReason::Configuration, init_.big_yaw, true);
    return {.request = input.request, .status = status, .gate = gate, .heading_hold = heading_hold};
}

void ChassisApp::commitBuses(RunStatus &chassis_status) {
    if (init_.steerStarted()) {
        const int error = steer_bus_.commit().error;
        if (error < 0)
            chassis_status.error = error;
    }
    if (init_.driveStarted()) {
        const int error = drive_bus_.commit().error;
        if (error < 0)
            chassis_status.error = error;
    }
    if (init_.bigStarted())
        telemetry_.recordBigCommitError(diagnostics_, big_bus_.commit().error);
}

ChassisApp::MotorSnapshots ChassisApp::publishPeerState(const RunStatus &chassis_status) {
    endpoint_.setStatus(chassis_status);
    endpoint_.setBigYawFeedback(big_yaw_axis_.feedback());
    MotorSnapshots motors{
        .feedback = big_yaw_axis_.feedback(),
        .big = big_drive_.snapshot(),
        .steer = {steer_[0].snapshot(), steer_[1].snapshot(), steer_[2].snapshot(), steer_[3].snapshot()},
        .drive = {drive_[0].snapshot(), drive_[1].snapshot(), drive_[2].snapshot(), drive_[3].snapshot()},
    };
    for (std::size_t i = 0; i < motors.steer.size(); ++i) {
        if (motors.steer[i].feedback_fresh)
            motors.local_motor_online |= 1u << i;
        if (motors.drive[i].feedback_fresh)
            motors.local_motor_online |= 1u << (i + 4);
    }
    if (motors.big.feedback_fresh)
        motors.local_motor_online |= 1u << 8;
    endpoint_.setMotorStatus(kChassisMotorMask, motors.local_motor_online);
    return motors;
}

vehicle::DiagnosticReason ChassisApp::classifyBoardReason(bool peer_online, const RunStatus &chassis,
                                                         const BigYawStepResult &big, bool active) const {
    using vehicle::DiagnosticReason;
    if (init_.hasFatalInitError())
        return DiagnosticReason::InitFailed;
    if (!peer_online)
        return DiagnosticReason::PeerStale;
    if (chassis.reason == WaitReason::Feedback || big.status.reason == WaitReason::Feedback || big.heading_hold)
        return DiagnosticReason::FeedbackStale;
    return active ? DiagnosticReason::Ready : DiagnosticReason::CommandStale;
}

void ChassisApp::updateIndicatorsAndTelemetry(const CycleInputs &inputs, const ChassisStepResult &chassis,
                                              const BigYawStepResult &big, const MotorSnapshots &motors,
                                              const core::CycleTick &tick) {
    const bool active = chassis.status.state == RunState::Active || big.status.state == RunState::Active;
    const auto reason = classifyBoardReason(inputs.rx.online, chassis.status, big, active);
    const int execution_error = chassis.status.error < 0 ? chassis.status.error : big.status.error;
    indicator_.update(reason, active, false, execution_error);
    telemetry_.publish(diagnostics_, {.rx = inputs.rx,
                                      .referee_state = inputs.referee,
                                      .body_snapshot = inputs.body,
                                      .chassis_command = chassis.command,
                                      .chassis_status = chassis.status,
                                      .big_request = big.request,
                                      .big_status = big.status,
                                      .feedback = motors.feedback,
                                      .gate = big.gate,
                                      .heading_hold = big.heading_hold,
                                      .big_motor = motors.big,
                                      .steer = motors.steer,
                                      .drive = motors.drive,
                                      .local_motor_online = motors.local_motor_online,
                                      .board_reason = reason,
                                      .execution_error = execution_error,
                                      .init_big_error = init_.big_yaw,
                                      .init_power_error = init_.power,
                                      .heading_follower = heading_follower_,
                                      .big_yaw_axis = big_yaw_axis_,
                                      .cycle_tick = tick});
}

} // namespace skywalker::app
