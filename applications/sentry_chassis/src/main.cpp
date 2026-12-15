#include <algorithm>
#include <cerrno>
#include <cmath>
#include <limits>
#include <communication/interboard/configured_interboard_transport.hpp>
#include <communication/interboard/interboard_endpoint.hpp>
#include <communication/referee/referee_receiver.hpp>
#include <core/clock.hpp>
#include <drivers/imu/bmi088_imu.hpp>
#include <drivers/imu/imu_receiver.hpp>
#include <robotics/vehicle/motion_profile.hpp>
#include <robotics/chassis/reference_v4_motion.hpp>
#include <drivers/motor/can_bus.hpp>
#include <robotics/execution/big_yaw_heading_follower.hpp>
#include <robotics/vehicle/big_yaw_profile.hpp>
#include <robotics/vehicle/chassis_profile.hpp>
#include <robotics/vehicle/diagnostics.hpp>
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
#include <robotics/diagnostics/sirin_link_catalog.hpp>
#endif
#include <robotics/vehicle/led_status.hpp>
#include <drivers/led/status_led.hpp>
#include <zephyr/drivers/regulator.h>

namespace {
using namespace skywalker;
using namespace robotics;
namespace installed = robotics::vehicle;
communication::AsyncUart::DmaBuffers link_dma __nocache;
enum class BigYawGate : std::uint8_t {
    None = 0,
    PeerDisabled = 1,
    BodyGyro = 3,
    PeerImu = 4,
    MissingRequest = 5,
};
std::uint32_t age(const MessageStamp &stamp, std::uint64_t now_ms) {
    return stamp.valid && now_ms >= stamp.timestamp_ms
               ? static_cast<std::uint32_t>(std::min<std::uint64_t>(now_ms - stamp.timestamp_ms, UINT32_MAX))
               : UINT32_MAX;
}
} // namespace

int main() {
    static installed::Diagnostics diagnostics;
    diagnostics.start("sentry_chassis", "chassis", "steer=0.8A; drive=0.5A; big-yaw joint limit=installed profile");
    static led::StatusLed status_led;
    const int status_led_error = status_led.start();
    if constexpr (led::StatusLed::available)
        diagnostics.event("status_led", status_led_error);
    (void)status_led.setStatus(led::LedStatus::Initializing);
    static communication::ConfiguredInterBoardTransport transport({.kind = communication::InterBoardTransportKind::Uart,
                                                                   .uart = DEVICE_DT_GET(DT_ALIAS(interboard_uart))},
                                                                  &link_dma);
    static communication::InterBoardEndpoint endpoint(transport,
                                                      {.role = BoardRole::ChassisController, .control_period_ms = 2});
    static communication::AsyncUart::DmaBuffers referee_dma __nocache;
    static communication::RefereeReceiver referee(DEVICE_DT_GET(DT_ALIAS(referee_uart)), referee_dma);
    referee.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *context) {
            auto &link = *static_cast<communication::InterBoardEndpoint *>(context);
            (void)link.submitRefereeFrame(bytes, size, core::monotonicTimeUs() / 1000);
        },
        &endpoint);
    static motor::Motor s0(installed::steerHardware(0)), s1(installed::steerHardware(1)),
        s2(installed::steerHardware(2)), s3(installed::steerHardware(3));
    static motor::Motor d0(installed::wheelHardware(0)), d1(installed::wheelHardware(1)),
        d2(installed::wheelHardware(2)), d3(installed::wheelHardware(3));
    static motor::Motor big_drive(installed::bigYawHardware());
    const auto big_yaw_timing = big_drive.info().timing;
    const auto disabled_encoder_timeout_ms = big_yaw_timing.retry_interval_ms + big_yaw_timing.feedback_timeout_ms;
    static motor::Group wheels(s0, s1, s2, s3, d0, d1, d2, d3);
    static motor::CanBus steer_bus(DEVICE_DT_GET(DT_NODELABEL(can1))), drive_bus(DEVICE_DT_GET(DT_NODELABEL(can2))),
        big_bus(DEVICE_DT_GET(DT_NODELABEL(can3)));
    static SwerveHardware hardware({{&s0, &s1, &s2, &s3, &d0, &d1, &d2, &d3}}, wheels,
                                   installed::swerveHardwareConfig());
    static ChassisExecutor chassis(hardware, installed::swerveConfig(), installed::chassisExecutionConfig());
    static control::QuaternionEkf estimator({.fading_factor = 1.0002f});
    static imu::Bmi088Imu body_source(DEVICE_DT_GET(DT_ALIAS(accel0)), DEVICE_DT_GET(DT_ALIAS(gyro0)),
                                      {.sample_period_us = 1000,
                                       .reference = installed::chassis_reference,
                                       .sensor_to_body = installed::chassis_sensor_to_body},
                                      &estimator);
    static imu::ImuReceiver body(body_source, {.poll_interval_us = 500, .priority = 2});
    static ImuHeadingReference body_heading;
    static ChassisMotionAdapter motion(installed::chassisMotionConfig());
    // Reference mode=1 requires BMI088 body yaw-rate compensation.
    const bool need_body = true;
    const int body_error = need_body ? body.start() : 0;
    const int link_error = endpoint.start();
    const int referee_error = referee.start();
    static const auto big_yaw_config = installed::bigYawExecutionConfig();
    // One owner for the world-heading capture/integral. The executor keeps the
    // native velocity backend, sign, ratio, slew and command limits.
    static BigYawWorldHeadingFollower heading_follower(installed::bigYawHeadingFollowerConfig());
    static BigYawExecutor big_axis(big_drive, installed::bigYawMotorConfig(), big_yaw_config);
    int steer_error = installed::connections_confirmed ? steer_bus.attach(s0, s1, s2, s3) : -ENODEV;
    int drive_error = installed::connections_confirmed ? drive_bus.attach(d0, d1, d2, d3) : -ENODEV;
    int big_error = installed::connections_confirmed ? big_bus.attach(big_drive) : -ENODEV;
    if (steer_error == 0)
        steer_error = steer_bus.start();
    if (drive_error == 0)
        drive_error = drive_bus.start();
    if (big_error == 0)
        big_error = big_bus.start();
    const bool steer_started = steer_error == 0, drive_started = drive_error == 0, big_started = big_error == 0;
    const int chassis_error = steer_started && drive_started ? chassis.begin() : -ENODEV;
    if (big_error == 0)
        big_error = big_axis.begin();
    const int power_error = installed::connections_confirmed ? regulator_enable(DEVICE_DT_GET(DT_NODELABEL(power1)))
                                                             : -ENODEV;
    diagnostics.event("interboard", link_error);
    diagnostics.event("referee", referee_error);
    diagnostics.event("steer_bus", steer_error);
    diagnostics.event("drive_bus", drive_error);
    diagnostics.event("big_yaw", big_error);
    diagnostics.event("chassis", chassis_error);
    diagnostics.event("body_imu", body_error);
    diagnostics.event("motor_rail", power_error);
    std::uint64_t peer_boot = 0;
    int previous_big_commit_error = 0;
    core::TimeUs previous_cycle_us = 0, last_big_stop_dt_us = 0;
    bool big_was_requested = false, big_was_active = false, have_big_stop = false;
    WaitReason last_big_stop_reason = WaitReason::None;
    int last_big_stop_error = 0;
    BigYawGate last_big_stop_gate = BigYawGate::None;
    std::uint32_t big_stop_count = 0;
    std::uint64_t last_big_stop_ms = 0;
    float last_big_stop_drive_status = -1;
    std::int64_t deadline = k_uptime_ticks();
    const auto period = k_us_to_ticks_ceil64(installed::chassis_period_us);
    for (;;) {
        const auto rx = endpoint.snapshot();
        const auto referee_snapshot = referee.snapshot();
        const auto &referee_state = referee_snapshot.referee;
        const auto body_snapshot = body.snapshot();
        const auto yaw_feedback = big_drive.snapshot();
        const auto now_us = core::monotonicTimeUs(), now_ms = now_us / 1000;
        const auto dt_us = previous_cycle_us && now_us > previous_cycle_us ? now_us - previous_cycle_us : 0;
        const bool cycle_valid = dt_us && dt_us <= big_yaw_config.max_cycle_us;
        previous_cycle_us = now_us;
        endpoint.setReferee(referee_state);
        if (rx.peer.stamp.valid && peer_boot != rx.peer.sender_boot_id) {
            peer_boot = rx.peer.sender_boot_id;
            (void)chassis.suspend(now_us, WaitReason::Reference, -ESTALE);
            (void)big_axis.suspend(now_us, WaitReason::Reference, -ESTALE);
        }
        ChassisExecutionInputs input{};
        input.command = rx.control.command;
        input.permission = referee_state.robot.chassis_output;
        input.require_permission = false;
        if (rx.control.global_action != SafetyAction::Active || !rx.online || !rx.local_boot_id ||
            rx.control.receiver_boot_id != rx.local_boot_id)
            input.command.mode = ChassisMode::Disabled;
        const auto body_sample = body_heading.update(body_snapshot, input.command.mode == ChassisMode::Disabled,
                                                     now_us);
        // Unlike our old Body-frame v4 implementation, the reference sends
        // gimbal-relative translation. The absolute encoder zero is fixed.
        // Use the continuous native protocol coordinate, not the raw +-PMAX
        // value: a J4310 wraps every 25 rad, which is not a multiple of 2*pi.
        // It keeps the calibrated forward zero and survives an RX gap.
        // Disabled replies arrive on stop retries. Keep the direction reference
        // across that interval using the original sample timestamp.
        const bool encoder_reports_disabled =
            yaw_feedback.native_drive_status == static_cast<std::uint32_t>(motor::dm::DriveStatus::Disabled);
        const auto encoder_timeout_ms = encoder_reports_disabled ? disabled_encoder_timeout_ms
                                                                 : big_yaw_timing.feedback_timeout_ms;
        const bool encoder_valid = isFresh({yaw_feedback.feedback.timestamp_ms, 1,
                                           yaw_feedback.native_unwrapped_position_valid}, now_ms, encoder_timeout_ms);
        const bool body_gyro_fresh = body_snapshot.state == imu::State::Running &&
                                     core::fresh(body_snapshot.sample.gyro_rad_s.stamp, now_us, 50000) &&
                                     std::isfinite(body_snapshot.sample.gyro_rad_s.value.z);
        const float spin_rate_for_lead = body_gyro_fresh ? body_snapshot.sample.gyro_rad_s.value.z
                                                         : input.command.wz_rad_s;
        input.command = referenceV4ChassisToBody(input.command, encoder_valid,
                                                 yaw_feedback.native_unwrapped_position_rad,
                                                 installed::reference_big_yaw_forward_zero_rad,
                                                 installed::reference_big_yaw.direction,
                                                 installed::reference_big_yaw.gear_ratio,
                                                 installed::chassis_spin_forward_scale,
                                                 installed::chassis_spin_lateral_scale,
                                                 spin_rate_for_lead * installed::chassis_spin_heading_lead_s);
        input.command = motion.update(input.command, body_sample, rx.gimbal_imu, rx.local_boot_id,
                                      input.command.mode == ChassisMode::Disabled, now_ms, rx.peer);
        input.transport_ready = steer_error == 0 && drive_error == 0 && chassis_error == 0 && power_error == 0 &&
                                rx.online;
        // This fixed manual entry uses the real peer RC authority and bounded
        // current profiles; measured-power/referee execution is a later stage.
        auto status = chassis_error == 0 ? chassis.update(input, now_us)
                                         : chassis.suspend(now_us, WaitReason::Configuration, chassis_error, true);
        BigYawExecutionInputs big_input{};
        // 4dc29fb: consume only the endpoint's currently valid request. Never
        // renew a cached request's timestamp after it expires on the link.
        big_input.request = rx.big_yaw_request;
        auto big_gate = !rx.big_yaw_request.stamp.valid                  ? BigYawGate::MissingRequest
                        : big_input.request.mode == BigYawMode::Disabled ? BigYawGate::PeerDisabled
                                                                         : BigYawGate::None;
        bool heading_follow_active = false;
        bool big_heading_hold = false;
        if (big_input.request.mode == BigYawMode::FollowCenter && !installed::big_yaw_heading_lock_enabled) {
            // The wire rate is a *world* rate for the head, while the native
            // velocity backend takes a physical joint rate. The follower owns
            // heading capture and the rate PI; the executor still applies
            // direction/ratio, slew and the joint limit exactly once.
            const bool body_gyro_valid = body_snapshot.state == imu::State::Running &&
                                         core::fresh(body_snapshot.sample.gyro_rad_s.stamp, now_us, 50000) &&
                                         core::finite(body_snapshot.sample.gyro_rad_s.value);
            float joint_rate = 0;
            int follow_error = -ESTALE;
            if (body_gyro_valid) {
                BigYawWorldHeadingInputs follow{};
                follow.head = rx.gimbal_imu;
                follow.now_ms = now_ms;
                follow.body_rate_rad_s = body_snapshot.sample.gyro_rad_s.value.z;
                follow.desired_world_rate_rad_s = big_input.request.target_rate_rad_s;
                // A missed interval stages no motor output this cycle; do not
                // integrate a heading step over it either.
                follow.dt_s = cycle_valid ? static_cast<float>(dt_us) * 1e-6f : 0;
                follow_error = heading_follower.step(follow, joint_rate);
            }
            if (follow_error < 0) {
                // 世界航向暂时不可重建（对端航向失效或本体陀螺失效）。这里不能
                // 停发使能：大 Yaw 掉使能后变成自由轮，只能靠重启/人工恢复，正是
                // “快速摆头后大 Yaw 失能”的表现。改为保持 FollowCenter 的使能请求，
                // 把关节速率压到零（锁住关节、跟着车体走），航向恢复后跟随器会在
                // 新样本上重新捕获目标，不需要断电。
                big_gate = body_gyro_valid ? BigYawGate::PeerImu : BigYawGate::BodyGyro;
                big_input.request.target_rate_rad_s = 0;
                big_heading_hold = true;
            }
            else {
                heading_follow_active = true;
                big_input.request.target_rate_rad_s = std::clamp(joint_rate, -big_yaw_config.rate_abs_max_rad_s,
                                                                 big_yaw_config.rate_abs_max_rad_s);
            }
        }
        if (!heading_follow_active && !installed::big_yaw_heading_lock_enabled)
            heading_follower.reset();
        big_input.head = rx.gimbal_imu;
        big_input.peer_boot_id = rx.peer.sender_boot_id;
        big_input.local_boot_id = rx.local_boot_id;
        big_input.peer_online = rx.online;
        big_input.transport_ready = big_error == 0 && power_error == 0 && rx.online;
        const auto big_status = big_error == 0 ? big_axis.update(big_input, now_us)
                                               : big_axis.suspend(now_us, WaitReason::Configuration, big_error, true);
        // One writer publishes each of the three physical buses once per cycle.
        if (steer_started) {
            const int error = steer_bus.commit().error;
            if (error < 0)
                status.error = error;
        }
        if (drive_started) {
            const int error = drive_bus.commit().error;
            if (error < 0)
                status.error = error;
        }
        if (big_started) {
            const int error = big_bus.commit().error;
            if (error != previous_big_commit_error) {
                diagnostics.event("big_yaw_commit", error);
                previous_big_commit_error = error;
            }
        }
        endpoint.setStatus(status);
        endpoint.setBigYawFeedback(big_axis.feedback());
        const auto feedback = big_axis.feedback();
        const auto big_motor = big_drive.snapshot();
        const motor::MotorSnapshot steer_snaps[4] = {s0.snapshot(), s1.snapshot(), s2.snapshot(), s3.snapshot()};
        const motor::MotorSnapshot drive_snaps[4] = {d0.snapshot(), d1.snapshot(), d2.snapshot(), d3.snapshot()};
        std::uint32_t local_motor_online = 0;
        for (std::size_t i = 0; i < 4; ++i) {
            if (steer_snaps[i].feedback_fresh)
                local_motor_online |= 1u << i;
            if (drive_snaps[i].feedback_fresh)
                local_motor_online |= 1u << (i + 4);
        }
        if (big_motor.feedback_fresh)
            local_motor_online |= 1u << 8;
        endpoint.setMotorStatus(kChassisMotorMask, local_motor_online);
        // Retain short interruptions across the 20 ms diagnostic sampling period.
        // Enabling -> withdrawn also counts, even before the first Active state.
        if ((big_was_requested && !big_status.requested) || (big_was_active && !feedback.armed)) {
            have_big_stop = true;
            last_big_stop_reason = big_status.reason;
            last_big_stop_error = big_status.error ? big_status.error : big_motor.last_fault.error;
            last_big_stop_gate = big_gate;
            last_big_stop_dt_us = dt_us;
            ++big_stop_count;
            last_big_stop_ms = now_ms;
            last_big_stop_drive_status = big_motor.native_drive_status_valid ? float(big_motor.native_drive_status)
                                                                             : -1;
        }
        big_was_requested = big_status.requested;
        big_was_active = feedback.armed;
        const auto reason = link_error || referee_error || chassis_error || big_error || power_error
                                ? installed::DiagnosticReason::InitFailed
                            : !rx.online ? installed::DiagnosticReason::PeerStale
                            : status.reason == WaitReason::Feedback || big_status.reason == WaitReason::Feedback
                                ? installed::DiagnosticReason::FeedbackStale
                            : big_heading_hold ? installed::DiagnosticReason::FeedbackStale
                            : status.state == RunState::Active || big_status.state == RunState::Active
                                ? installed::DiagnosticReason::Ready
                                : installed::DiagnosticReason::CommandStale;
        const int execution_error = status.error < 0 ? status.error : big_status.error;
        (void)status_led.setStatus(
            installed::statusLedFor(reason, status.state == RunState::Active || big_status.state == RunState::Active,
                                    false, execution_error));
#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)
        const auto big_reason = big_error || power_error                   ? installed::DiagnosticReason::InitFailed
                                : !rx.online                               ? installed::DiagnosticReason::PeerStale
                                : big_status.reason == WaitReason::Command ? installed::DiagnosticReason::CommandStale
                                : big_status.reason == WaitReason::Transport
                                    ? installed::DiagnosticReason::TransportError
                                : big_status.reason == WaitReason::Feedback ? installed::DiagnosticReason::FeedbackStale
                                : big_status.reason == WaitReason::Reference ? installed::DiagnosticReason::ImuStale
                                : big_status.reason == WaitReason::Configuration
                                    ? installed::DiagnosticReason::Configuration
                                : big_status.reason == WaitReason::Drive ? installed::DiagnosticReason::TransportError
                                : big_status.reason == WaitReason::Power ? installed::DiagnosticReason::Permission
                                : big_status.reason == WaitReason::Cycle ? installed::DiagnosticReason::CycleInvalid
                                : big_heading_hold ? installed::DiagnosticReason::FeedbackStale
                                : feedback.armed   ? installed::DiagnosticReason::Ready
                                                   : installed::DiagnosticReason::Disarmed;
        const float unavailable = std::numeric_limits<float>::quiet_NaN();
        const auto &hd = heading_follower.diagnostics();
        const std::array<float, 30>
            trace{109,                                                              // I19 chassis schema
                  float(unsigned(big_gate)),                                        // I20 live gate
                  float(unsigned(big_status.reason)),                               // I21 live execution reason
                  float(rx.gimbal_imu.valid),                                       // I22 peer heading usable
                  rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rad : unavailable,        // I23 peer world yaw
                  rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rate_rad_s : unavailable, // I24 peer world rate
                  body_snapshot.state == imu::State::Running &&
                          core::fresh(body_snapshot.sample.gyro_rad_s.stamp, now_us, 50000)
                      ? body_snapshot.sample.gyro_rad_s.value.z
                      : unavailable,                    // I25 body gyro z
                  rx.big_yaw_request.target_rate_rad_s, // I26 received world intent
                  heading_follower.initialized() ? heading_follower.targetHeadingRad()
                                                 : unavailable, // I27 target heading
                  heading_follower.initialized() ? heading_follower.headingErrorRad() : unavailable, // I28 error
                  big_axis.nativeVelocityStaged() ? big_axis.stagedJointRateRadS()
                                                  : unavailable, // I29 post-slew joint rate
                  big_motor.native_position_valid ? big_motor.native_position_rad : unavailable, // I30 raw encoder
                  big_motor.native_unwrapped_position_valid ? float(big_motor.native_unwrapped_position_rad)
                                                            : unavailable, // I31 unwrapped
                  big_motor.native_unwrapped_position_valid ? float(big_motor.native_wrap_count)
                                                            : unavailable, // I32 wrap count
                  big_motor.native_drive_status_valid ? float(big_motor.native_drive_status)
                                                      : unavailable, // I33 DM status
                  float(unsigned(big_motor.last_fault.reason)),      // I34 last motor fault reason
                  float(big_stop_count & 0xffff),                    // I35 stop count
                  float(last_big_stop_ms & 0xffff),                  // I36 stop time low
                  float((last_big_stop_ms >> 16) & 0xffff),          // I37 stop time high
                  float(hd.capture_count & 0xffff),                  // I38 heading captures
                  float(hd.capture_reason),                          // I39 last capture cause
                  heading_follower.rateIntegralRadS(),               // I40 integral
                  last_big_stop_drive_status,                        // I41 DM status at stop
                  float(hd.capture_ms & 0xffff),                     // I42 capture time low
                  float((hd.capture_ms >> 16) & 0xffff),             // I43 capture time high
                  float(hd.clamp_count & 0xffff),                    // I44 90-degree clamp entries
                  float(previous_big_commit_error),                  // I45 CAN commit error
                  heading_follower.initialized() ? heading_follower.worldRateRadS()
                                                 : unavailable, // I46 legacy world rate before body compensation
                  0,                                            // I47 reserved; native executor restored to 4dc29fb
                  0};                                           // I48 reserved (legacy immediate stop capture)
        diagnostics.status({.reason = big_reason,
                            .valid = feedback.valid,
                            .enabled = feedback.armed,
                            .target = big_input.request.target_rate_rad_s,
                            .feedback = feedback.actual_rate_rad_s,
                            .age_ms = age(rx.big_yaw_request.stamp, now_ms),
                            .dt_us = float(have_big_stop ? last_big_stop_dt_us : dt_us),
                            .effort = big_motor.feedback.torque_nm,
                            .detail = float(unsigned(have_big_stop ? last_big_stop_reason : big_status.reason)),
                            .error = big_error          ? big_error
                                     : power_error      ? power_error
                                     : have_big_stop    ? last_big_stop_error
                                     : big_status.error ? big_status.error
                                                        : previous_big_commit_error,
                            .extra0 = float(unsigned(big_motor.state)),
                            .extra1 = float(unsigned(have_big_stop ? last_big_stop_gate : big_gate)),
                            .extended = true,
                            .extension = trace});
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        {
            using skywalker::robotics::diagnostics::Variable;
            const std::uint64_t sample_us = now_us;

            diagnostics.publish(Variable::ChassisMode, static_cast<std::uint32_t>(input.command.mode), sample_us);
            diagnostics.publish(Variable::ChassisState, static_cast<std::uint32_t>(status.state), sample_us);
            diagnostics.publish(Variable::ChassisReason, static_cast<std::uint32_t>(reason), sample_us);
            diagnostics.publish(Variable::ChassisError, static_cast<std::int32_t>(execution_error), sample_us);
            diagnostics.publish(Variable::ChassisDtUs, static_cast<float>(dt_us), sample_us);
            diagnostics.publish(Variable::ChassisVxCmd, input.command.vx_m_s, sample_us);
            diagnostics.publish(Variable::ChassisVyCmd, input.command.vy_m_s, sample_us);
            diagnostics.publish(Variable::ChassisWzCmd, input.command.wz_rad_s, sample_us);

            const bool heading_init = heading_follower.initialized();
            const bool staged_valid = big_axis.nativeVelocityStaged();
            diagnostics.publish(Variable::BigYawState, static_cast<std::uint32_t>(big_status.state), sample_us);
            diagnostics.publish(Variable::BigYawReason, static_cast<std::uint32_t>(big_status.reason), sample_us);
            diagnostics.publish(Variable::BigYawGate, static_cast<std::uint32_t>(big_gate), sample_us);
            diagnostics.publish(Variable::BigYawArmed, feedback.armed, sample_us);
            diagnostics.publish(Variable::BigYawWorldTarget, rx.big_yaw_request.target_rate_rad_s, sample_us,
                                rx.big_yaw_request.stamp.valid);
            diagnostics.publish(Variable::BigYawJointTarget, big_input.request.target_rate_rad_s, sample_us,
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

            const bool body_gyro_ok = body_snapshot.state == imu::State::Running &&
                                      core::fresh(body_snapshot.sample.gyro_rad_s.stamp, now_us, 50000);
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
            diagnostics.publish(Variable::PeerReqAgeMs, age(rx.big_yaw_request.stamp, now_ms), sample_us);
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
                                                       local_motor_online | peer_online),
                                sample_us);
        }
#endif
#endif
        deadline += period;
        const auto ticks = k_uptime_ticks();
        if (deadline <= ticks)
            deadline += ((ticks - deadline) / period + 1) * period;
        k_sleep(K_TIMEOUT_ABS_TICKS(deadline));
    }
}
