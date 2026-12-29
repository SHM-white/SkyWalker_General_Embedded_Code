#include "gimbal_app.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <robotics/messages/common.hpp>
#include <robotics/vehicle/startup_action.hpp>
#include <zephyr/drivers/regulator.h>
#include <zephyr/logging/log.h>

namespace skywalker::app {

LOG_MODULE_REGISTER(sentry_gimbal, LOG_LEVEL_INF);

using namespace robotics;
namespace vehicle = robotics::vehicle;

namespace {
constexpr core::TimeUs kMaxCycleUs = 20000;
constexpr auto kManualSource = ControlSource::KeyboardMouse;

// STM32H7 UART DMA must bypass the data cache independently of GimbalApp's storage.
communication::AsyncUart::DmaBuffers link_dma __nocache;
communication::AsyncUart::DmaBuffers remote_dma __nocache;
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
communication::AsyncUart::DmaBuffers vision_dma __nocache;
#endif
#if DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER)
communication::AsyncUart::DmaBuffers navigation_dma __nocache;
#endif

// The startup assessment and the command manager share the same mapping.
CommandManager::Config makeCommandConfig(const vehicle::VehicleCalibration &cal) {
    auto config = vehicle::manualCommandConfig(cal);
    config.mapper.input_profile = RemoteInputProfile::KeyboardMouseSelectable;
    // 解锁即合并键鼠：不再要求右拨杆上拨选择来源，摇杆离开死区时按轴优先。
    config.mapper.merge_keyboard_mouse = true;
    config.allow_navigation = DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER);
    config.allow_auto = DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER);
    config.mapper.auto_on_up = false;
    // 左 Middle 由右拨杆选择普通导航/巡航/巡航+小陀螺。
    config.enable_cruise = true;
    config.cruise_yaw_rate_rad_s = vehicle::cruise_yaw_rate_rad_s;
    config.cruise_pitch_rate_rad_s = vehicle::cruise_pitch_rate_rad_s;
    config.cruise_pitch_span_rad = vehicle::cruise_pitch_span_rad;
    config.cruise_pitch_min_rad = cal.gimbal.pitch_min_rad + vehicle::cruise_pitch_margin_rad;
    config.cruise_pitch_max_rad = cal.gimbal.pitch_max_rad - vehicle::cruise_pitch_margin_rad;
    config.requested_fire_rate_hz = vehicle::requested_fire_rate_hz;
    config.mapper.cruise_on_middle = true;
    config.mapper.navigation_on_middle = true;
    config.require_referee_for_chassis = false;
    config.require_referee_for_gimbal = false;
    return config;
}
} // namespace

GimbalApp::GimbalApp(const vehicle::VehicleCalibration &cal)
    : cal_(cal),
      transport_({.kind = communication::InterBoardTransportKind::Uart,
                  .uart = DEVICE_DT_GET(DT_ALIAS(interboard_uart))},
                 &link_dma),
      endpoint_(transport_, {.role = BoardRole::GimbalController, .control_period_ms = 2, .imu_period_ms = 2}),
      remote_(DEVICE_DT_GET(DT_ALIAS(remote_uart)), remote_dma, robotics::defaultRemoteReceiverConfig()),
      remote_source_(remote_),
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
      vision_protocol_({.command_reference = cal_.imu.head_reference, .allow_unknown_ballistics = true}),
      vision_(DEVICE_DT_GET(DT_ALIAS(vision_uart)), vision_dma, vision_protocol_, {.feedback_period_us = 2000}),
      vision_source_(vision_),
#endif
#if DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER)
      navigation_(DEVICE_DT_GET(DT_ALIAS(navigation_uart)), navigation_dma), navigation_source_(navigation_),
#endif
#if IS_ENABLED(CONFIG_SKYWALKER_REFEREE) && IS_ENABLED(CONFIG_SKYWALKER_INTERBOARD_ENDPOINT)
      referee_source_(endpoint_),
#endif
      command_config_(makeCommandConfig(cal_)), commands_(command_config_),
      controls_({.enable_cruise_switches = true,
                 .semantic_startup_unlock = true,
                 .default_auto_on_boot = true,
                 .default_boot_autonomous = AutonomousMode::Navigation}),
      onboard_estimator_({.initialization_samples = 800, .adapt_gyro_bias = false, .fading_factor = 1.0002f}),
      onboard_source_(DEVICE_DT_GET(DT_ALIAS(accel0)), DEVICE_DT_GET(DT_ALIAS(gyro0)),
                      {.sample_period_us = 1000,
                       .reference = cal_.imu.carrier_reference,
                       .sensor_to_body = cal_.imu.carrier_sensor_to_body,
                       .correct_gyro_bias = false,
                       .planar_yaw_enabled = true},
                      &onboard_estimator_),
      onboard_(onboard_source_, {.poll_interval_us = 500, .priority = 2}), head_source_(vehicle::headSensorConfig(cal_)),
      head_(head_source_, {.poll_interval_us = 500, .priority = 2}),
      vision_imu_config_(vehicle::sentryVisionImuConfig(cal_)), vision_control_(vision_imu_config_),
      dual_yaw_(vehicle::dualYawAllocatorConfig(cal_)), spin_config_(vehicle::spinProfileConfig(cal_)),
      spin_(spin_config_), yaw_(vehicle::yawHardware(cal_)), pitch_(vehicle::pitchHardware(cal_)),
      yaw_bus_(DEVICE_DT_GET(DT_NODELABEL(can1))), pitch_bus_(DEVICE_DT_GET(DT_NODELABEL(can2))), group_(yaw_, pitch_),
      yaw_motor_config_(vehicle::yawMotorConfig(cal_)), pitch_motor_config_(vehicle::pitchMotorConfig(cal_)),
      gimbal_(yaw_, pitch_, group_, yaw_motor_config_, vehicle::yawAxisConfig(cal_), pitch_motor_config_,
              vehicle::pitchAxisConfig(cal_), vehicle::gimbalExecutionConfig(cal_)),
      friction_left_(vehicle::frictionHardware(0, cal_)), friction_right_(vehicle::frictionHardware(1, cal_)),
      dial_(vehicle::dialHardware(cal_)), friction_group_(friction_left_, friction_right_), dial_group_(dial_),
      shooter_(friction_left_, friction_right_, dial_, friction_group_, dial_group_, vehicle::frictionMotorConfig(cal_),
               vehicle::dialMotorConfig(cal_), vehicle::shooterExecutionConfig(false, cal_)) {
}

void GimbalApp::init() {
    diagnostics_.start("sentry_gimbal", "gimbal",
                       "dual-yaw allocation; CAN head IMU for vision; carrier BMI088 for big yaw");
    indicator_.start(diagnostics_);
#if IS_ENABLED(CONFIG_SKYWALKER_REFEREE) && IS_ENABLED(CONFIG_SKYWALKER_INTERBOARD_ENDPOINT)
#if DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER)
    // Forward reassembled referee frames from the chassis to the navigation UART.
    referee_source_.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *context) {
            auto &receiver = *static_cast<communication::navigation::NavigationReceiver *>(context);
            (void)receiver.forwardRefereeFrame(bytes, size);
        },
        &navigation_);
#endif
#endif

    init_.command = commands_.registerSource(remote_source_);
#if DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER)
    if (init_.command == 0)
        init_.command = commands_.registerSource(navigation_source_);
#endif
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
    if (init_.command == 0)
        init_.command = commands_.registerSource(vision_source_);
#endif
#if IS_ENABLED(CONFIG_SKYWALKER_REFEREE) && IS_ENABLED(CONFIG_SKYWALKER_INTERBOARD_ENDPOINT)
    if (init_.command == 0)
        init_.command = commands_.bindPermissions(referee_source_);
#endif
    init_.link = endpoint_.start();
    if (init_.command == 0)
        init_.command = commands_.start();
    init_.carrier_imu = onboard_.start();
    init_.head_imu = head_.start();

    const bool confirmed = cal_.confirmations.connections;
    init_.yaw_bus = confirmed ? yaw_bus_.attach(yaw_, friction_left_, friction_right_, dial_) : -ENODEV;
    init_.pitch_bus = confirmed ? pitch_bus_.attach(pitch_) : -ENODEV;
    if (init_.yaw_bus == 0)
        init_.yaw_bus = yaw_bus_.start();
    if (init_.pitch_bus == 0)
        init_.pitch_bus = pitch_bus_.start();
    init_.gimbal = init_.yawStarted() && init_.pitchStarted() ? gimbal_.begin() : -ENODEV;
    init_.shooter = init_.yawStarted() ? shooter_.begin() : -ENODEV;
    init_.power = confirmed ? regulator_enable(DEVICE_DT_GET(DT_NODELABEL(power1))) : -ENODEV;

    diagnostics_.event("interboard", init_.link);
    diagnostics_.event("command", init_.command);
    diagnostics_.event("carrier_imu", init_.carrier_imu);
    diagnostics_.event("head_imu", init_.head_imu);
    diagnostics_.event("yaw_bus", init_.yaw_bus);
    diagnostics_.event("pitch_bus", init_.pitch_bus);
    init_.vision_imu = vision_control_.validate();
    diagnostics_.event("vision_imu", init_.vision_imu);
    diagnostics_.event("gimbal", init_.gimbal);
    init_.dual_yaw = dual_yaw_.validate();
    diagnostics_.event("dual_yaw", init_.dual_yaw);
    diagnostics_.event("shooter", init_.shooter);
    diagnostics_.event("motor_rail", init_.power);
    LOG_INF("cmd=%d link=%d carrier_imu=%d head_imu=%d yaw_bus=%d pitch_bus=%d gimbal=%d dual_yaw=%d motor_rail=%d",
            init_.command, init_.link, init_.carrier_imu, init_.head_imu, init_.yaw_bus, init_.pitch_bus, init_.gimbal,
            init_.dual_yaw, init_.power);
}

[[noreturn]] void GimbalApp::run() {
    core::PeriodicLoop loop(cal_.gimbal.period_us);
    for (;;) {
        step(loop);
        loop.sleepUntilNext();
    }
}

void GimbalApp::step(core::PeriodicLoop &loop) {
    // Finish sampling before taking the validation time, including higher-priority CAN and IMU updates.
    const auto snap = acquireSnapshots();
    const auto tick = loop.beginCycle(kMaxCycleUs);
    const auto auth = updateOperatorAuthority(snap, tick);
    const auto spin_out = updateSpin(auth, tick);
    const auto sensors = evaluateSensors(snap, tick);
    const auto cmd = resolveGimbalCommand(auth, sensors, snap, tick);
    auto gimbal_res = stepDualYawAndGimbal(cmd, auth, sensors, snap, tick);
    stepVisionFeedbackAndFeeder(cmd, auth, sensors, gimbal_res, tick);
    const auto published = publishInterboardAndCommit(cmd, auth, sensors, gimbal_res, spin_out, tick);
    updateIndicatorsAndTelemetry(cmd, auth, sensors, gimbal_res, published, tick);
}

GimbalApp::CycleSnapshots GimbalApp::acquireSnapshots() {
    CycleSnapshots snap{.carrier = onboard_.snapshot(),
                        .head = head_.snapshot(),
                        .peer = endpoint_.snapshot(),
                        .yaw = yaw_.snapshot(),
                        .pitch = pitch_.snapshot(),
                        .have_action_snapshot = commands_.snapshot(frame_) == 0,
                        .remote = remote_frame_};
    (void)remote_.snapshot(remote_frame_);
    return snap;
}

GimbalApp::OperatorAuthority GimbalApp::updateOperatorAuthority(const CycleSnapshots &snap,
                                                               const core::CycleTick &tick) {
    const auto &peer_state = snap.peer;
    const auto startup_test = vehicle::assessStartupAction(snap.remote.remote,
                                                           snap.have_action_snapshot ? &frame_.observed : nullptr,
                                                           command_config_, spin_config_, tick.now_us);
    auto operator_state = controls_.update(snap.remote.remote, tick.now_ms, startup_test.noAction());
    const bool peer_revoked = (was_peer_online_ && !peer_state.online) ||
                              (last_peer_boot_ && peer_state.peer.sender_boot_id &&
                               last_peer_boot_ != peer_state.peer.sender_boot_id);
    if (peer_state.peer.sender_boot_id)
        last_peer_boot_ = peer_state.peer.sender_boot_id;
    was_peer_online_ = peer_state.online;
    if (peer_revoked) {
        controls_.withdraw();
        operator_state.armed = false;
        operator_state.run_allowed = false;
        operator_state.manual_active = false;
        operator_state.navigation_active = false;
        operator_state.navigation_hold = false;
        operator_state.autonomous = AutonomousMode::None;
        operator_state.mode = robotics::RcMode::Safe;
    }
    // 左 Middle 导航档失联时 navigation_hold 维持导航授权；左 Up 手动档失联
    // 仍由 withdraw() 撤销 run_allowed 并锁定。
    const bool operator_authorized = operator_state.fresh || operator_state.navigation_hold;
    const bool autonomous_allowed = operator_state.navigation_active && operator_authorized && init_.setupReady();
    const bool gimbal_allowed = operator_state.run_allowed || autonomous_allowed;
    // 已授权的模式选择在同一临界区内交给命令线程；返回的行为版本用于拒绝旧快照。
    // selection.valid=true 只表示“本应用提供选择”，不授予运行权。
    OperatorSelection selection{};
    selection.valid = true;
    selection.mode = autonomous_allowed           ? OperatorMode::Navigation
                     : operator_state.run_allowed ? OperatorMode::Manual
                                                  : OperatorMode::Safe;
    selection.autonomous = autonomous_allowed ? operator_state.autonomous : AutonomousMode::None;
    selection.accepted_remote_stamp = operator_state.remote.stamp;
    const auto operator_session = static_cast<std::uint32_t>(operator_state.start_event_id);
    const auto expected_revision = commands_.setOperatorGate(gimbal_allowed, operator_session, selection);
    const bool have_decision = commands_.snapshot(frame_) == 0;
    // 快照必须属于当前会话、行为版本和主模式。普通导航可由串口提升至任一巡航档。
    const auto &decision = frame_.decision;
    const bool same_autonomous_behavior =
        decision.autonomous == selection.autonomous ||
        (isCruise(decision.autonomous) &&
         (isCruise(selection.autonomous) || selection.autonomous == AutonomousMode::Navigation));
    const bool decision_matches = have_decision && decision.operator_session == operator_session &&
                                  decision.operator_revision == expected_revision &&
                                  decision.operator_mode == selection.mode &&
                                  (selection.mode != OperatorMode::Navigation || same_autonomous_behavior);
    const AutonomousMode effective_autonomous =
        autonomous_allowed
            ? (decision_matches ? combineAutonomousCruise(operator_state.autonomous, decision.autonomous)
                                : operator_state.autonomous)
            : AutonomousMode::None;
    const bool cruise_selected = autonomous_allowed && isCruise(effective_autonomous);
    const bool cruise_spin_rate_override = autonomous_allowed && decision_matches &&
                                           effective_autonomous == AutonomousMode::CruiseSpin &&
                                           decision.cruise_spin_rate_override;
    const float cruise_spin_rate_rad_s = cruise_spin_rate_override ? decision.cruise_spin_rate_rad_s : 0.0f;

    return {.state = operator_state,
            .startup_reasons = startup_test.reasons,
            .session = operator_session,
            .operator_authorized = operator_authorized,
            .autonomous_allowed = autonomous_allowed,
            .gimbal_allowed = gimbal_allowed,
            .effective_autonomous = effective_autonomous,
            .cruise_spin_rate_rad_s = cruise_spin_rate_rad_s,
            .cruise_spin_rate_override = cruise_spin_rate_override,
            .cruise_selected = cruise_selected,
            .have_decision = have_decision,
            .decision_matches = decision_matches,
            .chassis_command_fresh = isFresh(decision.command.chassis.stamp, tick.now_ms, command_config_.input_timeout_ms),
            .chassis_permission_ok = (decision.chassis_reasons & PermissionDenied) == 0};
}

SpinSpeedProfile::Output GimbalApp::updateSpin(const OperatorAuthority &auth, const core::CycleTick &tick) {
    const bool body_command_ready = auth.decision_matches && auth.chassis_command_fresh &&
                                    frame_.decision.command.chassis.mode == ChassisMode::BodyVelocity &&
                                    auth.chassis_permission_ok;
    return spin_.update(auth.state, auth.effective_autonomous, auth.cruise_selected, body_command_ready,
                        auth.cruise_spin_rate_rad_s, auth.cruise_spin_rate_override, tick.now_us);
}

GimbalApp::SensorState GimbalApp::evaluateSensors(const CycleSnapshots &snap, const core::CycleTick &tick) {
    const auto heading = planarYawHeading(snap.carrier, tick.now_us);
    const bool heading_fresh = heading.valid && core::fresh(heading.stamp, tick.now_us, 20000);
    const bool was_ready = head_tracker_.wasReady();
    const auto head = head_tracker_.evaluate(snap.head, init_.head_imu, vision_imu_config_.max_inertial_pitch_rad,
                                            tick.now_us);
    // Reset throughout a vision outage and on the first recovered sample.
    if ((!head.ready || !was_ready) && last_head_source_ == ControlSource::Vision)
        dual_yaw_.reset();

    const auto &ps = snap.pitch;
    const auto &ys = snap.yaw;
    const bool pitch_valid = ps.feedback_fresh && ps.position_reference_valid &&
                             bool(ps.feedback.valid & motor::FeedbackPosition) &&
                             std::isfinite(ps.feedback.position_rad);
    const bool joint_valid = ys.feedback_fresh && ys.position_reference_valid &&
                             bool(ys.feedback.valid & motor::FeedbackPosition);
    const auto &feedback = snap.peer.big_yaw_feedback;
    const bool peer_feedback_valid = snap.peer.online && feedback.valid &&
                                     forwardedFresh(feedback.stamp, feedback.production_age_ms, tick.now_ms, 250) &&
                                     std::isfinite(feedback.actual_rate_rad_s) &&
                                     std::fabs(feedback.actual_rate_rad_s) <=
                                         cal_.gimbal.big_yaw.velocity_limit_rad_s * 1.5f;
    return {snap, heading, head, heading_fresh, pitch_valid, joint_valid, peer_feedback_valid};
}

GimbalApp::ResolvedGimbalCommand GimbalApp::resolveGimbalCommand(const OperatorAuthority &auth,
                                                                const SensorState &sensors,
                                                                const CycleSnapshots &snap,
                                                                const core::CycleTick &tick) {
    const auto &decision = frame_.decision;
    ResolvedGimbalCommand cmd{};
    auto &input = cmd.input;
    input.command = decision.command.gimbal;
    input.source_stamp = sourceStamp(frame_, input.command.source);
    const auto hold = [&] {
        input.command = {};
        input.command.mode = GimbalMode::Hold;
        input.command.source = ControlSource::LocalBehavior;
        input.command.stamp = {tick.now_ms, decision.command.gimbal.stamp.sequence, true};
        input.source_stamp = {tick.now_us, decision.command.gimbal.stamp.sequence, true};
    };
    if (!auth.gimbal_allowed || !auth.decision_matches ||
        (auth.state.run_allowed && input.command.source != kManualSource)) {
        // Bridge command-thread mode synchronization only within the same authorized session.
        const bool mode_sync_hold = auth.gimbal_allowed && gimbal_was_active_ && auth.have_decision &&
                                    decision.operator_session == auth.session &&
                                    (decision.gimbal_reasons & PermissionDenied) == 0 &&
                                    isFresh(decision.command.gimbal.stamp, tick.now_ms, command_config_.input_timeout_ms);
        if (mode_sync_hold)
            hold();
        else
            input.command.mode = GimbalMode::Disabled;
    }

    cmd.raw_head_rate_rad_s = input.command.yaw_rate_rad_s;
    cmd.raw_pitch_rate_rad_s = input.command.pitch_rate_rad_s;
    cmd.head_source_changed = input.command.source != last_head_source_;
    if (cmd.head_source_changed) {
        dual_yaw_.reset();
        last_head_source_ = input.command.source;
    }
    commands_.setPlantState(snap.pitch.feedback.position_rad, sensors.pitch_valid);

    // Keep Hold pending until both measured axes can seed the new scan.
    const bool scan_selected = auth.decision_matches && auth.cruise_selected &&
                               decision.gimbal_behavior == GimbalBehavior::Scan &&
                               input.command.source == ControlSource::LocalBehavior &&
                               input.command.mode == GimbalMode::Rate;
    cmd.scan_entered = scan_selected && !scan_was_selected_;
    if (!scan_selected)
        scan_entry_pending_ = false;
    else if (cmd.scan_entered)
        scan_entry_pending_ = true;
    scan_was_selected_ = scan_selected;
    if (scan_selected && scan_entry_pending_) {
        if (sensors.joint_valid && sensors.pitch_valid && sensors.heading_fresh) {
            dual_yaw_.reset();
            if (gimbal_.reseedYawTarget() == 0 && gimbal_.reseedPitchTarget() == 0) {
                scan_entry_pending_ = false;
                manual_target_.reset();
            }
        }
        if (scan_entry_pending_) {
            input.command.mode = GimbalMode::Hold;
            input.command.yaw_rate_rad_s = 0;
        }
    }

    const auto &selected_vision = decision.selected_vision;
    cmd.vision_selected = selected_vision.stamp.valid && input.command.source == ControlSource::Vision &&
                          input.command.mode != GimbalMode::Disabled && auth.gimbal_allowed && auth.decision_matches;
    cmd.vision_active = cmd.vision_selected && sensors.head.ready && sensors.joint_valid && sensors.pitch_valid &&
                        selected_vision.value.reference == sensors.head.reference;
    if (cmd.vision_selected && !cmd.vision_active) {
        if (auth.gimbal_allowed && (decision.gimbal_reasons & PermissionDenied) == 0)
            hold();
        else
            input.command.mode = GimbalMode::Disabled;
    }

    if (cmd.vision_selected) {
        // AB timestamps local reception. Keep the original bounded prediction interval.
        const auto &v = selected_vision.value.yaw;
        const float local_age_s = tick.now_us >= selected_vision.stamp.time_us
                                      ? float(tick.now_us - selected_vision.stamp.time_us) * 1e-6f
                                      : 0.0f;
        const float age_s = std::min(local_age_s + cal_.gimbal.vision_capture_latency_s, 0.05f);
        cmd.vision_angle_rad = v.angle_rad + v.rate_rad_s * age_s + 0.5f * v.acceleration_rad_s2 * age_s * age_s;
        cmd.vision_rate_rad_s = v.rate_rad_s + v.acceleration_rad_s2 * age_s;
        cmd.vision_acceleration_rad_s2 = v.acceleration_rad_s2;
        const auto &p = selected_vision.value.pitch;
        cmd.vision_pitch_rad = p.angle_rad + p.rate_rad_s * age_s + 0.5f * p.acceleration_rad_s2 * age_s * age_s;
        cmd.vision_pitch_rate_rad_s = p.rate_rad_s + p.acceleration_rad_s2 * age_s;
        cmd.vision_pitch_acceleration_rad_s2 = p.acceleration_rad_s2;
    }
    return cmd;
}

GimbalApp::GimbalStepResult GimbalApp::stepDualYawAndGimbal(const ResolvedGimbalCommand &cmd,
                                                           const OperatorAuthority &auth, const SensorState &sensors,
                                                           const CycleSnapshots &snap, const core::CycleTick &tick) {
    auto input = cmd.input;
    const auto &head = sensors.head;
    const auto &heading = sensors.heading;
    const auto &ys = snap.yaw;
    const auto &ps = snap.pitch;
    const auto &config = vision_imu_config_;
    const auto direction = cal_.gimbal.small_yaw.direction;

    // Allocate once, before the head loop. Only a moving small yaw can offset carrier motion.
    DualYawAllocatorInputs alloc_input{};
    alloc_input.head_rate_target_rad_s = cmd.raw_head_rate_rad_s;
    alloc_input.joint_rad = ys.feedback.position_rad;
    alloc_input.joint_rate_rad_s = head.usable && sensors.heading_fresh
                                       ? direction * (head.yaw_rate_rad_s - heading.rate_rad_s)
                                       : (bool(ys.feedback.valid & motor::FeedbackVelocity)
                                              ? ys.feedback.velocity_rad_s
                                              : 0.0f);
    alloc_input.joint_stamp = {ys.feedback.timestamp_ms * 1000ULL, ys.feedback.timestamp_ms, sensors.joint_valid};
    alloc_input.carrier_rate_rad_s = sensors.heading_fresh ? heading.rate_rad_s : 0.0f;
    alloc_input.carrier_stamp = heading.stamp;
    alloc_input.carrier_valid = sensors.heading_fresh;
    alloc_input.source_stamp = input.source_stamp;
    alloc_input.head_angle_measured_rad = head.usable ? head.euler.yaw : 0.0f;
    alloc_input.head_angle_valid = head.usable;
    const bool yaw_motion_commanded = cmd.vision_active || input.command.mode == GimbalMode::Rate ||
                                      input.command.mode == GimbalMode::AbsoluteAngle;
    alloc_input.enabled = auth.gimbal_allowed && yaw_motion_commanded;
    alloc_input.permission_valid = auth.gimbal_allowed && cal_.confirmations.connections &&
                                   cal_.confirmations.imu_mounting;
    alloc_input.big_yaw_available = yaw_motion_commanded && sensors.peer_feedback_valid &&
                                    snap.peer.big_yaw_feedback.armed && sensors.heading_fresh && sensors.joint_valid;
    alloc_input.vision_active = cmd.vision_active;
    alloc_input.vision_angle_rad = cmd.vision_angle_rad;
    alloc_input.vision_rate_rad_s = cmd.vision_rate_rad_s;
    alloc_input.vision_acceleration_rad_s2 = cmd.vision_acceleration_rad_s2;
    alloc_input.vision_epoch = head.usable ? head.reference.epoch : 0;
    const auto allocation = dual_yaw_.update(alloc_input, tick.now_us);
    if (allocation.joint_reseed_requested)
        (void)gimbal_.reseedYawTarget();

    const bool manual_head_eligible = !cmd.vision_active && head.ready && sensors.joint_valid && sensors.pitch_valid &&
                                      auth.gimbal_allowed &&
                                      (input.command.mode == GimbalMode::Rate || input.command.mode == GimbalMode::Hold);
    const bool head_direct_active = cmd.vision_active || manual_head_eligible;
    HeadImuVisionInputs vision_in{};
    vision_in.yaw_target_rad = cmd.vision_angle_rad;
    vision_in.yaw_target_rate_rad_s = cmd.vision_rate_rad_s;
    vision_in.yaw_target_acc_rad_s2 = allocation.travel_limited ? 0.0f : cmd.vision_acceleration_rad_s2;
    vision_in.pitch_target_rad = cmd.vision_pitch_rad;
    vision_in.pitch_target_rate_rad_s = cmd.vision_pitch_rate_rad_s;
    vision_in.pitch_target_acc_rad_s2 = cmd.vision_pitch_acceleration_rad_s2;
    if (manual_head_eligible) {
        const bool need_seed = !gimbal_was_active_ || cmd.head_source_changed || head.reference_changed ||
                               cmd.scan_entered;
        const bool rate = input.command.mode == GimbalMode::Rate;
        const float yaw_rate = rate ? (allocation.enabled
                                           ? allocation.head_reference_rate_rad_s
                                           : std::clamp(cmd.raw_head_rate_rad_s, -config.yaw_max_rate_rad_s,
                                                        config.yaw_max_rate_rad_s))
                                    : 0.0f;
        // Manual pitch is positive up. World pitch is positive down.
        const float pitch_rate = rate ? std::clamp(-cmd.raw_pitch_rate_rad_s, -config.pitch_max_rate_rad_s,
                                                   config.pitch_max_rate_rad_s)
                                      : 0.0f;
        manual_target_.update(head, yaw_rate, pitch_rate, config.max_inertial_pitch_rad, tick.dt_us, need_seed,
                              allocation.joint_reseed_requested);
        vision_in.yaw_target_rad = manual_target_.yawRad();
        vision_in.yaw_target_rate_rad_s = yaw_rate;
        vision_in.yaw_target_acc_rad_s2 = 0.0f;
        vision_in.pitch_target_rad = manual_target_.pitchRad();
        vision_in.pitch_target_rate_rad_s = pitch_rate;
        vision_in.pitch_target_acc_rad_s2 = 0.0f;
    }
    else {
        manual_target_.reset();
    }

    HeadImuVisionOutput vision_out{};
    if (head_direct_active) {
        vision_in.head_yaw_rad = head.euler.yaw;
        vision_in.head_pitch_rad = head.euler.pitch;
        vision_in.head_yaw_rate_rad_s = head.yaw_rate_rad_s;
        vision_in.head_pitch_rate_rad_s = head.pitch_rate_rad_s;
        vision_in.head_valid = head.ready;
        vision_in.yaw_target_valid = true;
        vision_in.pitch_target_valid = true;
        vision_in.yaw_joint_rad = ys.feedback.position_rad;
        vision_in.yaw_joint_valid = sensors.joint_valid;
        vision_in.pitch_joint_rad = ps.feedback.position_rad;
        vision_in.pitch_joint_valid = sensors.pitch_valid;
        vision_in.carrier_rate_rad_s = alloc_input.carrier_rate_rad_s;
        vision_in.carrier_valid = sensors.heading_fresh;
        vision_in.yaw_outward_budget_pos_rad_s = allocation.outward_budget_pos_rad_s;
        vision_in.yaw_outward_budget_neg_rad_s = allocation.outward_budget_neg_rad_s;
        vision_in.yaw_budget_valid = allocation.joint_rate_valid;
        vision_out = vision_control_.update(vision_in);
        if (manual_head_eligible)
            manual_target_.clampToMeasured(head, config.max_inertial_pitch_rad, vision_out.yaw_limit_clamped,
                                           vision_out.pitch_limit_clamped);
        if (cmd.vision_active)
            input.command.mode = GimbalMode::Rate;
        input.yaw_output_valid = vision_out.yaw_valid;
        input.pitch_output_valid = vision_out.pitch_valid;
        input.yaw_direct = {vision_out.yaw_valid, vision_out.yaw_limit_clamped, vision_out.yaw_input};
        input.pitch_direct = {vision_out.pitch_valid, vision_out.pitch_limit_clamped, vision_out.pitch_input};
    }
    else {
        // Encoder fallback retains joint signs and compensates only a fresh carrier rate.
        if (input.command.mode == GimbalMode::Rate) {
            input.command.yaw_rate_rad_s = allocation.joint_rate_valid
                                               ? allocation.joint_rate_rad_s
                                               : direction * (cmd.raw_head_rate_rad_s - alloc_input.carrier_rate_rad_s);
            input.command.pitch_rate_rad_s = -cmd.raw_pitch_rate_rad_s * cal_.gimbal.pitch.direction;
        }
        input.pitch_output_valid = sensors.pitch_valid;
    }
    const bool head_direct_session = head_direct_active && input.yaw_direct.valid && input.pitch_direct.valid;
    const bool rate_session_changed = head_direct_session != head_direct_session_previous_;
    head_direct_session_previous_ = head_direct_session;
    input.yaw_use_rate_reference = false;
    input.pitch_use_rate_reference = false;
    input.yaw_restart_rate_session = rate_session_changed && !head_direct_session;
    input.pitch_restart_rate_session = rate_session_changed && !head_direct_session;
    input.transport_ready = init_.setupReady();
    const auto status = init_.gimbal == 0 ? gimbal_.update(input, tick.now_us)
                                         : gimbal_.suspend(tick.now_us, WaitReason::Configuration, init_.gimbal, true);
    gimbal_was_active_ = status.state == RunState::Active;

    // Re-read yaw after execution. Brief feedback gaps keep the peer enabled for up to 100 ms.
    const auto center_yaw = yaw_.snapshot();
    const bool center_joint_valid = center_yaw.feedback_fresh && center_yaw.position_reference_valid &&
                                    bool(center_yaw.feedback.valid & motor::FeedbackPosition);
    const bool yaw_running = gimbal_.yawTelemetry().output_valid;
    const bool big_channel_authorized_base = init_.setupReady() && auth.operator_authorized && auth.gimbal_allowed &&
                                             auth.decision_matches && snap.peer.online && cal_.confirmations.imu_mounting;
    const bool big_channel_local_ready = center_joint_valid && yaw_running;
    constexpr std::uint64_t kLocalHoldMs = 100;
    if (big_channel_local_ready)
        last_big_local_ready_ms_ = tick.now_ms;
    const bool big_channel_local_held =
        big_channel_local_ready || (last_big_local_ready_ms_ != 0 && tick.now_ms >= last_big_local_ready_ms_ &&
                                    tick.now_ms - last_big_local_ready_ms_ <= kLocalHoldMs);
    const bool big_channel_authorized = big_channel_authorized_base && big_channel_local_held;
    return {.input = input,
            .alloc_input = alloc_input,
            .allocation = allocation,
            .status = status,
            .head_yaw_target_rad = vision_in.yaw_target_rad,
            .head_pitch_target_rad = vision_in.pitch_target_rad,
            .head_direct_active = head_direct_active,
            .yaw_limit_clamped = vision_out.yaw_limit_clamped,
            .rate_session_changed = rate_session_changed,
            .yaw_running = yaw_running,
            .big_channel_authorized = big_channel_authorized,
            .big_channel_ready = big_channel_authorized && sensors.heading_fresh};
}

void GimbalApp::stepVisionFeedbackAndFeeder(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                            const SensorState &sensors, const GimbalStepResult &gimbal_res,
                                            const core::CycleTick &tick) {
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
    communication::vision::Feedback vision_feedback{};
    vision_feedback.mode = auth.autonomous_allowed ? communication::vision::Mode::AutoAim
                                                   : communication::vision::Mode::Idle;
    vision_feedback.reference = sensors.head.reference;
    if (sensors.head.ready) {
        // Preserve the acquisition timestamps even when the carrier is available.
        vision_feedback.orientation = sensors.snap.head.sample.orientation;
        vision_feedback.gyro_rad_s = sensors.snap.head.sample.gyro_rad_s;
    }
    (void)vision_.setFeedback(vision_feedback);
#else
    (void)sensors;
#endif
    ShooterExecutionInputs shooter_input{};
    shooter_input.command = frame_.decision.command.shooter;
    const auto source = shooter_input.command.source;
    const bool shooter_source_matches = auth.state.run_allowed
                                            ? source == kManualSource
                                            : auth.autonomous_allowed && (source == ControlSource::Vision ||
                                                                          source == ControlSource::LocalBehavior);
    if (!auth.gimbal_allowed || !auth.decision_matches || !shooter_source_matches)
        shooter_input.command.mode = ShooterMode::Disabled;
    else if (cmd.vision_selected && !cmd.vision_active && source == ControlSource::Vision &&
             shooter_input.command.mode == ShooterMode::FireContinuous) {
        shooter_input.command.mode = ShooterMode::Ready;
        shooter_input.command.fire_rate_hz = 0;
    }
    shooter_input.source_stamp = sourceStamp(frame_, source);
    shooter_input.transport_ready = init_.setupReady() && init_.shooter == 0;
    shooter_input.gimbal = gimbal_res.status;
    shooter_input.allow_feed = cal_.confirmations.shooter_constraints;
    shooter_input.require_permission = false;
    shooter_input.require_heat = false;
    shooter_input.emergency_stop = !init_.setupReady();
    (void)shooter_.update(shooter_input, tick.now_us);
}

GimbalApp::PublishedCycleState GimbalApp::publishInterboardAndCommit(const ResolvedGimbalCommand &cmd,
                                                                    const OperatorAuthority &auth,
                                                                    const SensorState &sensors,
                                                                    GimbalStepResult &gimbal_res,
                                                                    const SpinSpeedProfile::Output &spin_out,
                                                                    const core::CycleTick &tick) {
    const auto &snap = sensors.snap;
    const auto &input = gimbal_res.input;
    auto &status = gimbal_res.status;
    const auto now_ms = tick.now_ms;
    if (now_ms >= next_send_ms_) {
        next_send_ms_ = now_ms + 2;
        BigYawRequest request{};
        request.source_sequence = static_cast<std::uint32_t>(input.source_stamp.sequence);
        request.source_age_ms = core::ageMs(input.source_stamp, tick.now_us);
        request.command_age_ms = robotics::ageMs(input.command.stamp, now_ms);
        const bool local_authority = auth.autonomous_allowed && auth.decision_matches &&
                                     input.command.source == ControlSource::LocalBehavior;
        const bool visual_authority = auth.autonomous_allowed && auth.decision_matches && cmd.vision_active;
        const bool manual_authority = auth.state.run_allowed && auth.state.fresh && auth.decision_matches;
        const bool authority_valid = local_authority || visual_authority || manual_authority;
        request.permission = {authority_valid, authority_valid && gimbal_res.big_channel_ready, input.command.stamp};
        // Keep FollowCenter at zero rate if heading is temporarily unavailable.
        request.mode = gimbal_res.big_channel_authorized ? BigYawMode::FollowCenter : BigYawMode::Disabled;
        request.target_rate_rad_s = gimbal_res.big_channel_ready ? gimbal_res.allocation.big.rate_rad_s : 0;
        const auto &peer_state = snap.peer;
        const auto &heading = sensors.heading;
        const auto now_us = tick.now_us;
        if (peer_state.online && peer_state.peer.sender_boot_id) {
            GimbalImuYaw sample{};
            sample.valid = sensors.heading_fresh;
            sample.yaw_rad = heading.yaw_rad;
            sample.yaw_rate_rad_s = heading.rate_rad_s;
            sample.zero_generation = heading.generation;
            sample.sample_sequence = static_cast<std::uint32_t>(heading.stamp.sequence);
            sample.source_age_ms = heading.stamp.valid && now_us >= heading.stamp.time_us
                                       ? static_cast<std::uint32_t>(
                                             std::min<std::uint64_t>((now_us - heading.stamp.time_us + 999) / 1000,
                                                                     UINT32_MAX))
                                       : UINT32_MAX;
            sample.receiver_boot_id = peer_state.peer.sender_boot_id;
            sample.stamp = {now_ms, request_sequence_ + 1, true};
            endpoint_.submitGimbalImuYaw(sample);
        }
        request.stamp = {now_ms, ++request_sequence_, true};
        endpoint_.submitBigYaw(request);
        telemetry_.recordBigYawRate(request.target_rate_rad_s);

        auto wheel_command = frame_.decision.command.chassis;
        // Hold ordinary navigation at zero translation during remote loss. Cruise already supplies a command.
        if (auth.autonomous_allowed && auth.state.navigation_hold && auth.decision_matches &&
            !isCruise(auth.effective_autonomous) && wheel_command.mode == ChassisMode::Disabled &&
            wheel_command.stamp.valid) {
            wheel_command.mode = ChassisMode::BodyVelocity;
            wheel_command.vx_m_s = wheel_command.vy_m_s = wheel_command.wz_rad_s = 0;
            wheel_command.source = ControlSource::Autonomous;
        }
        const bool autonomous_command = auth.autonomous_allowed && auth.decision_matches &&
                                        wheel_command.source == ControlSource::Autonomous;
        const bool manual_command = auth.state.run_allowed && auth.state.fresh && auth.decision_matches &&
                                    wheel_command.source == kManualSource;
        if (!auth.chassis_command_fresh || (!autonomous_command && !manual_command)) {
            wheel_command.mode = ChassisMode::Disabled;
            wheel_command.vx_m_s = wheel_command.vy_m_s = wheel_command.wz_rad_s = 0;
        }
        else if (wheel_command.mode != ChassisMode::Disabled && auth.chassis_permission_ok &&
                 (manual_command || (autonomous_command && auth.cruise_selected)))
            wheel_command.wz_rad_s = spin_out.applied_rad_s;
        endpoint_.submit(wheel_command);
    }

    // Submit first, then commit CAN1 (yaw and feeder) and CAN2 (pitch) once each.
    if (init_.yawStarted()) {
        const int error = yaw_bus_.commit().error;
        if (error < 0) {
            status.error = error;
            telemetry_.recordYawCommitFailure();
        }
    }
    if (init_.pitchStarted()) {
        const int error = pitch_bus_.commit().error;
        if (error < 0) {
            status.error = error;
            telemetry_.recordPitchCommitFailure();
        }
    }

    PublishedCycleState published{.friction_left = friction_left_.snapshot(),
                                  .friction_right = friction_right_.snapshot(),
                                  .dial = dial_.snapshot()};
    if (snap.yaw.feedback_fresh)
        published.local_motor_online |= 1u << 9;
    if (snap.pitch.feedback_fresh)
        published.local_motor_online |= 1u << 10;
    if (published.friction_left.feedback_fresh)
        published.local_motor_online |= 1u << 11;
    if (published.friction_right.feedback_fresh)
        published.local_motor_online |= 1u << 12;
    if (published.dial.feedback_fresh)
        published.local_motor_online |= 1u << 13;
    endpoint_.setMotorStatus(kGimbalMotorMask, published.local_motor_online);
    endpoint_.setStatus(status);
    return published;
}

vehicle::DiagnosticReason GimbalApp::classifyBoardReason(const ResolvedGimbalCommand &cmd,
                                                         const OperatorAuthority &auth, const SensorState &sensors,
                                                         const GimbalStepResult &gimbal_res) const {
    using vehicle::DiagnosticReason;
    if (!init_.setupReady() || init_.link || init_.carrier_imu || (cmd.vision_selected && init_.head_imu))
        return DiagnosticReason::InitFailed;
    if (!auth.state.fresh && !auth.state.navigation_hold)
        return DiagnosticReason::RemoteStale;
    if (!auth.gimbal_allowed)
        return DiagnosticReason::Disarmed;
    if (!cal_.confirmations.imu_mounting)
        return DiagnosticReason::Configuration;
    if (!sensors.heading_fresh || (cmd.vision_selected && !sensors.head.ready))
        return DiagnosticReason::ImuStale;
    if (!sensors.snap.peer.online || !sensors.peer_feedback_valid)
        return DiagnosticReason::PeerStale;
    if (!sensors.joint_valid || !gimbal_res.yaw_running)
        return DiagnosticReason::FeedbackStale;
    return gimbal_res.status.state == RunState::Active ? DiagnosticReason::Ready : DiagnosticReason::CommandStale;
}

void GimbalApp::updateIndicatorsAndTelemetry(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                             const SensorState &sensors, const GimbalStepResult &gimbal_res,
                                             const PublishedCycleState &published, const core::CycleTick &tick) {
    const auto &snap = sensors.snap;
    const auto &status = gimbal_res.status;
    const auto reason = classifyBoardReason(cmd, auth, sensors, gimbal_res);
    indicator_.update(reason, status.state == RunState::Active, false, status.error);
    telemetry_.publish(diagnostics_, {.tick = tick,
                                      .carrier = snap.carrier,
                                      .head_snapshot = snap.head,
                                      .peer = snap.peer,
                                      .yaw = snap.yaw,
                                      .pitch = snap.pitch,
                                      .friction_left = published.friction_left,
                                      .friction_right = published.friction_right,
                                      .dial = published.dial,
                                      .head = sensors.head,
                                      .heading = sensors.heading,
                                      .input = gimbal_res.input,
                                      .alloc_input = gimbal_res.alloc_input,
                                      .allocation = gimbal_res.allocation,
                                      .status = status,
                                      .gimbal = gimbal_,
                                      .reason = reason,
                                      .startup_reasons = auth.startup_reasons,
                                      .local_motor_online = published.local_motor_online,
                                      .yaw_effort_limit = yaw_motor_config_.loop.velocity.effort_abs_max,
                                      .pitch_effort_limit = pitch_motor_config_.loop.velocity.effort_abs_max,
                                      .yaw_direction = static_cast<float>(cal_.gimbal.small_yaw.direction),
                                      .head_yaw_target_rad = gimbal_res.head_yaw_target_rad,
                                      .head_pitch_target_rad = gimbal_res.head_pitch_target_rad,
                                      .joint_valid = sensors.joint_valid,
                                      .pitch_valid = sensors.pitch_valid,
                                      .peer_feedback_valid = sensors.peer_feedback_valid,
                                      .vision_selected = cmd.vision_selected,
                                      .vision_active = cmd.vision_active,
                                      .head_direct_active = gimbal_res.head_direct_active,
                                      .yaw_limit_clamped = gimbal_res.yaw_limit_clamped,
                                      .rate_session_changed = gimbal_res.rate_session_changed,
                                      .big_channel_authorized = gimbal_res.big_channel_authorized,
                                      .big_channel_ready = gimbal_res.big_channel_ready});
}

} // namespace skywalker::app
