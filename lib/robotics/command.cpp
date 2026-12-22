#include <algorithm>
#include <cmath>
#include <cerrno>
#include <robotics/command/cruise_scan.hpp>
#include <robotics/command/manual_command_mapper.hpp>
#include <robotics/command/command_arbiter.hpp>
namespace skywalker::robotics {
namespace {
MouseShooterGesture::Config gestureConfig(const CommandArbiter::Config &config) {
    auto gesture = config.mouse_gesture;
    gesture.input_timeout_ms = config.input_timeout_ms;
    return gesture;
}
void fillManualMotion(const OperatorIntent &i, const CommandArbiter::Config &c, RobotCommand &out) {
    const auto scale = [](float v, float limit) { return std::clamp(v, -1.0f, 1.0f) * limit; };
    out.chassis.mode = ChassisMode::BodyVelocity;
    out.chassis.source = i.source;
    out.chassis.vx_m_s = scale(i.chassis_vx_norm, c.max_chassis_vx_m_s);
    out.chassis.vy_m_s = scale(i.chassis_vy_norm, c.max_chassis_vy_m_s);
    out.chassis.wz_rad_s = scale(i.chassis_wz_norm, c.max_chassis_wz_rad_s);
    out.gimbal.mode = GimbalMode::Rate;
    out.gimbal.source = i.source;
    out.gimbal.yaw_rate_rad_s = i.mouse_rate_mapping ? std::clamp(i.mouse_yaw_rate_rad_s, -c.max_gimbal_yaw_rate_rad_s,
                                                                  c.max_gimbal_yaw_rate_rad_s)
                                                     : scale(i.gimbal_yaw_rate_norm, c.max_gimbal_yaw_rate_rad_s);
    out.gimbal.pitch_rate_rad_s = i.mouse_rate_mapping
                                      ? std::clamp(i.mouse_pitch_rate_rad_s, -c.max_gimbal_pitch_rate_rad_s,
                                                   c.max_gimbal_pitch_rate_rad_s)
                                      : scale(i.gimbal_pitch_rate_norm, c.max_gimbal_pitch_rate_rad_s);
}
}
int ManualCommandMapper::map(const RemoteState &r, OperatorIntent &out) const {
    if (!std::isfinite(config_.channel_range) || config_.channel_range <= 0 ||
        !std::isfinite(config_.analog_deadband) || config_.analog_deadband < 0 || config_.analog_deadband >= 1 ||
        (config_.input_profile != RemoteInputProfile::PhysicalRemote &&
         (!std::isfinite(config_.mouse_yaw_scale) || !std::isfinite(config_.mouse_pitch_scale) ||
          !std::isfinite(config_.mouse_yaw_rate_per_unit) || !std::isfinite(config_.mouse_pitch_rate_per_unit))) ||
        (config_.input_profile != RemoteInputProfile::PhysicalRemote &&
         config_.input_profile != RemoteInputProfile::KeyboardMouseSelectable &&
         config_.input_profile != RemoteInputProfile::ShooterSelectable))
        return -EINVAL;
    OperatorIntent n{};
    n.stamp = r.stamp;
    if (!r.online || !r.stamp.valid) {
        out = n;
        return 0;
    }
    if (r.left_switch == RcSwitch::Unknown || r.right_switch == RcSwitch::Unknown)
        return -EINVAL;
    const bool shooter_selectable = config_.input_profile == RemoteInputProfile::ShooterSelectable;
    // 统一键位：左 Up 为手动档；只有视觉执行样例（auto_on_up）保留 Up=Auto。
    n.mode = shooter_selectable ? (r.left_switch == RcSwitch::Down ? OperatorMode::Safe : OperatorMode::Manual)
             : r.left_switch == RcSwitch::Down ? OperatorMode::Safe
             : r.left_switch == RcSwitch::Middle
                 ? (config_.navigation_on_middle ? OperatorMode::Navigation : OperatorMode::Manual)
             : config_.auto_on_up ? OperatorMode::Auto
                                  : OperatorMode::Manual;
    // 左 Middle 的自主子模式由右拨杆决定；巡航未启用时固定为普通导航。
    if (n.mode == OperatorMode::Navigation)
        n.autonomous = selectAutonomousMode(r, config_.cruise_on_middle);
    const bool physical = config_.input_profile == RemoteInputProfile::PhysicalRemote;
    // 台架右 Middle 选择键鼠；旧键鼠配置仍使用右 Up，避免与物理遥控的发射拨杆抢同一位置。
    // merge_keyboard_mouse 打开后手动档始终合并键鼠，右 Up 保留摩擦轮与拨弹含义。
    const bool keyboard_mouse = !physical && (config_.merge_keyboard_mouse ||
                                              (shooter_selectable ? r.right_switch == RcSwitch::Middle
                                                                  : r.right_switch == RcSwitch::Up));
    n.source = keyboard_mouse ? ControlSource::KeyboardMouse : ControlSource::Remote;
    const auto norm = [&](float x) { return normalizeChannel(x, config_.channel_range, config_.analog_deadband); };
    const float analog_vx = norm(r.analog.left_y);
    const float analog_vy = -norm(r.analog.left_x);
    const float analog_yaw = -norm(r.analog.right_x);
    const float analog_pitch = norm(r.analog.right_y);
    // 拨轮不再映射底盘或大 Yaw；右 Down 在手动档请求固定小陀螺。
    n.chassis_wz_norm = n.mode == OperatorMode::Manual && r.right_switch == RcSwitch::Down ? 1.0f : 0.0f;
    auto key = [&](unsigned bit) { return (r.keyboard.bits >> bit) & 1u; };
    // 键盘是开关量：摇杆离开死区时该轴听摇杆，回中时交给 W/S/A/D。
    const auto pick = [](float analog, float alternative) { return analog != 0.0f ? analog : alternative; };
    const float mouse_yaw_norm = std::clamp(-float(r.mouse.x) * config_.mouse_yaw_scale, -1.0f, 1.0f);
    const float mouse_pitch_norm = std::clamp(-float(r.mouse.y) * config_.mouse_pitch_scale, -1.0f, 1.0f);
    // 云台两轴独立比较：鼠标与摇杆都换算成同一归一化角速度后取幅值更大的一个，
    // 相等时保留摇杆。键盘是开关量，仍按“摇杆离开死区优先”处理。
    const auto stronger = [](float analog, float mouse) {
        return std::fabs(mouse) > std::fabs(analog) ? mouse : analog;
    };
    // 键鼠方向过渡要知道该轴的值来自 W/S/A/D 还是摇杆：摇杆离开死区时该轴听摇杆，
    // 过渡状态直接对齐，不做插值。
    n.chassis_vx_from_keyboard = keyboard_mouse && analog_vx == 0.0f;
    n.chassis_vy_from_keyboard = keyboard_mouse && analog_vy == 0.0f;
    n.chassis_vx_norm = keyboard_mouse ? pick(analog_vx, float(key(0)) - float(key(1))) : analog_vx;
    n.chassis_vy_norm = keyboard_mouse ? pick(analog_vy, float(key(2)) - float(key(3))) : analog_vy;
    n.gimbal_yaw_rate_norm = keyboard_mouse ? stronger(analog_yaw, mouse_yaw_norm) : analog_yaw;
    n.gimbal_pitch_rate_norm = keyboard_mouse ? stronger(analog_pitch, mouse_pitch_norm) : analog_pitch;
    if (keyboard_mouse) {
        // 台架合同：ShooterSelectable 保留独立 (rad/s)/原始单位 灵敏度，避免机构限速
        // 改变未饱和区灵敏度；整车合并档位走上面的归一化比较，维持原手动灵敏度。
        if (shooter_selectable) {
            n.mouse_rate_mapping = true;
            n.mouse_yaw_rate_rad_s = -float(r.mouse.x) * config_.mouse_yaw_rate_per_unit;
            n.mouse_pitch_rate_rad_s = -float(r.mouse.y) * config_.mouse_pitch_rate_per_unit;
        }
        const bool rc_continuous = config_.merge_keyboard_mouse && r.right_switch == RcSwitch::Up;
        n.friction_requested = r.mouse.right || r.mouse.left || rc_continuous;
        n.fire_requested = r.mouse.left || rc_continuous;
    }
    else {
        n.friction_requested = r.right_switch == RcSwitch::Up;
        n.fire_requested = r.right_switch == RcSwitch::Up;
    }
    out = n;
    return 0;
}
CommandArbiter::CommandArbiter(const Config &config)
    : config_(config), config_error_(validateConfig()), mouse_gesture_(gestureConfig(config)) {
}
void CommandArbiter::shapeKeyboardMotion(OperatorIntent &i, core::TimeUs now) {
    // 只有键鼠来源手动档是开关量方向；摇杆、视觉、导航都是连续输入，不经过这里。
    const bool keyboard = i.source == ControlSource::KeyboardMouse && i.mode != OperatorMode::Safe;
    const float transition = config_.keyboard_direction_transition_s;
    if (!keyboard || !(transition > 0)) {
        keyboard_vx_norm_ = i.chassis_vx_norm;
        keyboard_vy_norm_ = i.chassis_vy_norm;
        keyboard_transition_us_ = now;
        keyboard_transition_seeded_ = true;
        return;
    }
    const float dt = keyboard_transition_seeded_ && now > keyboard_transition_us_
                         ? static_cast<float>(now - keyboard_transition_us_) * 1e-6f
                         : 0.0f;
    keyboard_transition_us_ = now;
    const float step = dt / transition;
    const auto advance = [&](float &state, float target, bool from_keyboard) {
        // 摇杆离开死区时该轴听摇杆：状态直接对齐，避免回中瞬间从旧键盘值跳变。
        if (!keyboard_transition_seeded_ || !from_keyboard)
            state = target;
        else if (state < target)
            state = std::min(target, state + step);
        else if (state > target)
            state = std::max(target, state - step);
    };
    advance(keyboard_vx_norm_, i.chassis_vx_norm, i.chassis_vx_from_keyboard);
    advance(keyboard_vy_norm_, i.chassis_vy_norm, i.chassis_vy_from_keyboard);
    keyboard_transition_seeded_ = true;
    i.chassis_vx_norm = keyboard_vx_norm_;
    i.chassis_vy_norm = keyboard_vy_norm_;
}
void CommandArbiter::reset() {
    sequence_ = 0;
    previous_mode_ = OperatorMode::Safe;
    auto_entry_us_ = last_step_us_ = override_quiet_since_us_ = 0;
    auto_baseline_sequence_ = last_seen_vision_sequence_ = 0;
    have_vision_sequence_ = have_step_time_ = manual_override_ = have_override_quiet_time_ = false;
    navigation_active_ = false;
    navigation_entry_us_ = navigation_baseline_sequence_ = 0;
    navigation_cruise_baseline_sequence_ = 0;
    operator_session_ = 0;
    resetCruisePitch();
    keyboard_vx_norm_ = keyboard_vy_norm_ = 0;
    keyboard_transition_us_ = 0;
    keyboard_transition_seeded_ = false;
    withdrawMouseShooter();
    clearVisionShooter();
}
void CommandArbiter::clearEntryBaselines() {
    // 新会话不允许复用上一会话的“已看到帧”基线。
    navigation_active_ = false;
    navigation_entry_us_ = 0;
    navigation_baseline_sequence_ = 0;
    navigation_cruise_baseline_sequence_ = 0;
    auto_entry_us_ = 0;
    auto_baseline_sequence_ = 0;
    manual_override_ = have_override_quiet_time_ = false;
    resetCruisePitch();
    clearVisionShooter();
}
void CommandArbiter::resetCruisePitch() {
    // 下一次扫描必须重新用当时实测关节角播种，不沿用旧幅度区间。
    cruise_pitch_planned_rad_ = cruise_pitch_low_rad_ = cruise_pitch_high_rad_ = 0;
    cruise_pitch_last_us_ = 0;
    cruise_pitch_direction_ = 1;
    cruise_pitch_seeded_ = false;
}
float CommandArbiter::cruisePitchRate(const CommandInputs &in, core::TimeUs now) {
    if (!(config_.cruise_pitch_rate_rad_s > 0) || !(config_.cruise_pitch_span_rad > 0))
        return 0.0f;
    if (!cruise_pitch_seeded_) {
        // 没有可信的关节实测角时先保持，下一周期再播种。
        if (!in.pitch_joint_valid || !std::isfinite(in.pitch_joint_rad))
            return 0.0f;
        const float span = config_.cruise_pitch_span_rad;
        cruise_pitch_low_rad_ = std::max(config_.cruise_pitch_min_rad, in.pitch_joint_rad - span);
        cruise_pitch_high_rad_ = std::min(config_.cruise_pitch_max_rad, in.pitch_joint_rad + span);
        cruise_pitch_planned_rad_ = std::clamp(in.pitch_joint_rad, cruise_pitch_low_rad_, cruise_pitch_high_rad_);
        cruise_pitch_direction_ = 1;
        cruise_pitch_last_us_ = now;
        cruise_pitch_seeded_ = true;
    }
    const float dt = now > cruise_pitch_last_us_ ? static_cast<float>(now - cruise_pitch_last_us_) * 1e-6f : 0.0f;
    cruise_pitch_last_us_ = now;
    if (!(cruise_pitch_high_rad_ > cruise_pitch_low_rad_))
        return 0.0f;
    cruise_pitch_planned_rad_ += static_cast<float>(cruise_pitch_direction_) * config_.cruise_pitch_rate_rad_s * dt;
    if (cruise_pitch_planned_rad_ >= cruise_pitch_high_rad_) {
        cruise_pitch_planned_rad_ = cruise_pitch_high_rad_;
        cruise_pitch_direction_ = -1;
    }
    else if (cruise_pitch_planned_rad_ <= cruise_pitch_low_rad_) {
        cruise_pitch_planned_rad_ = cruise_pitch_low_rad_;
        cruise_pitch_direction_ = 1;
    }
    return static_cast<float>(cruise_pitch_direction_) * config_.cruise_pitch_rate_rad_s;
}
void CommandArbiter::withdrawMouseShooter() {
    mouse_gesture_.withdraw();
    mouse_fire_ = {};
}
void CommandArbiter::clearVisionShooter() {
    vision_friction_armed_ = false;
    vision_friction_hold_since_us_ = 0;
}
ManualCommandMapper::Config CommandArbiter::mapperConfig() const {
    return effectiveMapperConfig(config_);
}
int CommandArbiter::observeRemoteFrame(const RemoteState &remote, bool run_allowed, std::uint64_t now_ms) {
    OperatorIntent mapped{};
    const int ret = ManualCommandMapper(mapperConfig()).map(remote, mapped);
    if (ret < 0) {
        withdrawMouseShooter();
        return ret;
    }
    const bool selected = mapped.mode != OperatorMode::Safe && mapped.source == ControlSource::KeyboardMouse;
    if (!config_.enable_shooter || config_.mapper.input_profile == RemoteInputProfile::PhysicalRemote) {
        withdrawMouseShooter();
        return 0;
    }
    return mouse_gesture_.update(remote, selected, run_allowed, now_ms, mouse_fire_);
}

}

namespace skywalker::robotics {
namespace {
std::uint32_t permissionReason(const OutputPermission &p, std::uint64_t now, std::uint32_t timeout) {
    // Missing or expired referee data is not a denial. Only a currently valid
    // explicit false restricts the selected action.
    if (!p.valid || !p.stamp.valid || !isFresh(p.stamp, now, timeout))
        return 0;
    return p.enabled ? 0u : PermissionDenied;
}
}
int CommandArbiter::validateConfig() const {
    const float nonnegative[] = {config_.max_chassis_vx_m_s, config_.max_chassis_vy_m_s, config_.max_chassis_wz_rad_s,
                                 config_.max_gimbal_yaw_rate_rad_s, config_.max_gimbal_pitch_rate_rad_s};
    for (float v : nonnegative)
        if (!std::isfinite(v) || v < 0)
            return -EINVAL;
    if (!std::isfinite(config_.keyboard_direction_transition_s) ||
        config_.keyboard_direction_transition_s < 0)
        return -EINVAL;
    if (config_.enable_shooter &&
        (!std::isfinite(config_.requested_fire_rate_hz) || config_.requested_fire_rate_hz <= 0))
        return -EINVAL;
    // 本地巡航扫描只在执行线程门控下生效，且扫描速率必须落在头部速率预算内。
    if (config_.enable_cruise && (!config_.require_external_run_gate || !std::isfinite(config_.cruise_yaw_rate_rad_s) ||
                                  config_.cruise_yaw_rate_rad_s == 0 ||
                                  std::fabs(config_.cruise_yaw_rate_rad_s) > config_.max_gimbal_yaw_rate_rad_s))
        return -EINVAL;
    // 俯仰扫描：速率与幅度可以为 0（保持入口角），但不得为负/非有限，
    // 且必须落在 Pitch 关节速率预算与配置的软限位内。
    if (config_.enable_cruise &&
        (!std::isfinite(config_.cruise_pitch_rate_rad_s) || config_.cruise_pitch_rate_rad_s < 0 ||
         config_.cruise_pitch_rate_rad_s > config_.max_gimbal_pitch_rate_rad_s ||
         !std::isfinite(config_.cruise_pitch_span_rad) || config_.cruise_pitch_span_rad < 0 ||
         !std::isfinite(config_.cruise_pitch_min_rad) || !std::isfinite(config_.cruise_pitch_max_rad) ||
         config_.cruise_pitch_min_rad >= config_.cruise_pitch_max_rad))
        return -EINVAL;
    if (!config_.input_timeout_ms || (config_.allow_navigation && !config_.navigation_timeout_us) ||
        ((config_.require_referee_for_chassis || config_.require_referee_for_gimbal ||
          config_.require_referee_for_shooter) &&
         !config_.permission_timeout_ms))
        return -EINVAL;
    // Vision and auto-override parameters are only meaningful when the auto
    // source is actually enabled; manual startup must not fail on unused tuning.
    if (config_.allow_auto &&
        (!std::isfinite(config_.max_vision_yaw_acceleration_rad_s2) ||
         !std::isfinite(config_.max_vision_pitch_acceleration_rad_s2) ||
         config_.max_vision_yaw_acceleration_rad_s2 <= 0 || config_.max_vision_pitch_acceleration_rad_s2 <= 0 ||
         !config_.vision_timeout_us || !config_.expected_vision_reference.frame_id ||
         !config_.expected_vision_reference.epoch || !config_.override_release_us ||
         !std::isfinite(config_.override_enter_norm) || !std::isfinite(config_.override_exit_norm) ||
         config_.override_exit_norm < 0 || config_.override_exit_norm >= config_.override_enter_norm ||
         config_.override_enter_norm > 1))
        return -EINVAL;
    OperatorIntent unused{};
    const int ret = ManualCommandMapper(config_.mapper).map(RemoteState{}, unused);
    if (ret < 0)
        return ret;
    const bool mouse_shooter_enabled = config_.enable_shooter &&
                                       config_.mapper.input_profile != RemoteInputProfile::PhysicalRemote;
    return mouse_shooter_enabled ? MouseShooterGesture(gestureConfig(config_)).configError() : 0;
}
void CommandArbiter::updateAutoOverride(OperatorIntent &i, const CommandInputs &in, core::TimeUs now) {
    const float magnitude = std::max(std::fabs(i.gimbal_yaw_rate_norm), std::fabs(i.gimbal_pitch_rate_norm));
    if (!manual_override_ && magnitude >= config_.override_enter_norm) {
        manual_override_ = true;
        have_override_quiet_time_ = false;
    }
    if (!manual_override_)
        return;
    if (magnitude > config_.override_exit_norm) {
        have_override_quiet_time_ = false;
        return;
    }
    i.gimbal_yaw_rate_norm = i.gimbal_pitch_rate_norm = 0;
    if (!have_override_quiet_time_) {
        have_override_quiet_time_ = true;
        override_quiet_since_us_ = now;
    }
    if (now - override_quiet_since_us_ >= config_.override_release_us) {
        manual_override_ = have_override_quiet_time_ = false;
        auto_entry_us_ = now;
        auto_baseline_sequence_ = in.vision.stamp.valid ? in.vision.stamp.sequence : 0;
    }
}
CommandDecision CommandArbiter::update(const CommandInputs &in) {
    const auto now = in.now_us;
    CommandDecision n{};
    const MessageStamp stamp{now / 1000, sequence_ + 1u, true};
    const auto finish = [&](int ret) {
        n.requested.stamp = n.requested.chassis.stamp = n.requested.gimbal.stamp = n.requested.shooter.stamp = stamp;
        n.command.stamp = n.command.chassis.stamp = n.command.gimbal.stamp = n.command.shooter.stamp = stamp;
        sequence_ = stamp.sequence;
        n.error = ret;
        // 会话与版本在所有早退上都要随快照一起返回，否则执行线程无法匹配。
        n.operator_session = in.operator_session;
        n.operator_revision = in.operator_revision;
        // 本地生成云台命令（扫描/自主 Hold）或视觉摩擦轮保活命令用自己的生产时间；其他来源保留原始戳。
        const auto &gimbal = n.command.gimbal;
        if ((gimbal.source == ControlSource::LocalBehavior && gimbal.mode != GimbalMode::Disabled) ||
            (n.command.shooter.source == ControlSource::LocalBehavior &&
             n.command.shooter.mode != ShooterMode::Disabled))
            n.local_gimbal_stamp = {now, std::uint64_t(stamp.sequence), true};
        else
            n.local_gimbal_stamp = {};
        if (gimbal.mode == GimbalMode::Disabled)
            n.gimbal_behavior = GimbalBehavior::None;
        return n;
    };
    const auto disable = [&](std::uint32_t reason, int ret) {
        withdrawMouseShooter();
        clearVisionShooter();
        n.mouse_fire = {};
        previous_mode_ = OperatorMode::Safe;
        navigation_active_ = false;
        manual_override_ = have_override_quiet_time_ = false;
        n.chassis_reasons = n.gimbal_reasons = n.shooter_reasons = reason;
        return finish(ret);
    };
    if (config_error_ < 0)
        return disable(InvalidManagerConfig, -EINVAL);
    if (have_step_time_ && now < last_step_us_)
        return disable(ClockRegression, -ESTALE);
    last_step_us_ = now;
    have_step_time_ = true;
    bool regressed = false;
    if (in.vision.stamp.valid) {
        regressed = have_vision_sequence_ && in.vision.stamp.sequence < last_seen_vision_sequence_;
        if (!regressed)
            last_seen_vision_sequence_ = in.vision.stamp.sequence;
        have_vision_sequence_ = true;
    }
    const auto ms = now / 1000;
    const bool rc_available = in.remote.online && isFresh(in.remote.stamp, ms, config_.input_timeout_ms);
    OperatorIntent i{};
    if (in.operator_selection.valid) {
        // 执行线程已接受并授权的模式：掉线不改写选择，也不依赖管理线程是否见过帧。
        if (!in.run_allowed)
            return disable(OperatorGateDenied, 0);
        const auto &selection = in.operator_selection;
        if (selection.mode == OperatorMode::Safe)
            return disable(SafeRequested, 0);
        if (selection.mode == OperatorMode::Manual) {
            OperatorIntent mapped{};
            // 选择与遥控映射不一致时本周期不执行旧手动输入，等下一轮选择同步。
            if (!rc_available || ManualCommandMapper(mapperConfig()).map(in.remote, mapped) < 0 ||
                mapped.mode != OperatorMode::Manual)
                return disable(RcUnavailable, 0);
            i = mapped;
        }
        else {
            if (selection.mode == OperatorMode::Auto && !config_.allow_auto)
                return disable(AutoUnavailable, 0);
            i.mode = selection.mode;
            i.source = ControlSource::Autonomous;
            i.stamp = in.remote.stamp;
            i.autonomous = selection.mode == OperatorMode::Navigation ? selection.autonomous : AutonomousMode::None;
        }
    }
    else if (!rc_available) {
        // 旧调用方：左 Middle 导航档已解锁时，遥控链路掉线不撤销导航；手动档失联仍立即锁定。
        if (!in.run_allowed || !config_.allow_navigation || !navigation_active_)
            return disable(RcUnavailable, 0);
        i.mode = OperatorMode::Navigation;
        i.source = ControlSource::Autonomous;
        i.stamp = in.remote.stamp;
    }
    else {
        if (!in.run_allowed)
            return disable(OperatorGateDenied, 0);
        if (ManualCommandMapper(mapperConfig()).map(in.remote, i) < 0)
            return disable(InvalidInputs, -EINVAL);
    }
    const auto &robot = in.referee.robot;
    const auto cr = config_.require_referee_for_chassis
                        ? permissionReason(robot.chassis_output, ms, config_.permission_timeout_ms)
                        : 0u;
    const auto gr = config_.require_referee_for_gimbal
                        ? permissionReason(robot.gimbal_output, ms, config_.permission_timeout_ms)
                        : 0u;
    const auto sr = config_.enable_shooter && config_.require_referee_for_shooter
                        ? permissionReason(robot.shooter_output, ms, config_.permission_timeout_ms)
                        : 0u;
    const bool rc_continuous = rc_available && i.source == ControlSource::KeyboardMouse &&
                               config_.mapper.merge_keyboard_mouse && in.remote.right_switch == RcSwitch::Up;
    if (rc_available) {
        if (observeRemoteFrame(in.remote, !gr && !sr, ms) < 0)
            return disable(InvalidInputs, -ESTALE);
        n.mouse_fire = mouse_fire_;
        if (i.source == ControlSource::KeyboardMouse) {
            i.friction_requested = mouse_fire_.friction_requested || rc_continuous;
            i.fire_requested = mouse_fire_.kind != MouseFeedKind::Idle || rc_continuous;
        }
    }
    else {
        // 失联导航保活时没有可信遥控帧；不能把“离线”当成 InvalidInputs 撤权。
        withdrawMouseShooter();
    }
    n.operator_mode = i.mode;
    // 非自主模式不携带子模式，避免执行线程把残留的巡航选择当成本次行为。
    n.autonomous = (i.mode == OperatorMode::Navigation || i.mode == OperatorMode::Auto) ? i.autonomous
                                                                                        : AutonomousMode::None;
    if (i.mode == OperatorMode::Safe)
        return disable(SafeRequested, 0);
    if (i.mode == OperatorMode::Auto && !config_.allow_auto)
        return disable(AutoUnavailable, 0);
    // 解锁会话变化时清理入口基线：新会话必须重新等待新导航/视觉帧。
    if (in.operator_session != operator_session_) {
        operator_session_ = in.operator_session;
        clearEntryBaselines();
    }
    const bool navigation_mode = i.mode == OperatorMode::Navigation;
    const bool rc_cruise_mode = navigation_mode && config_.enable_cruise && isCruise(i.autonomous);
    bool cruise_mode = false;
    const bool automatic_aim = i.mode == OperatorMode::Auto || (navigation_mode && config_.allow_auto);
    if (navigation_mode) {
        // 巡航只需要本地扫描能力，不要求导航接收器存在。
        if (!config_.allow_navigation && !rc_cruise_mode)
            return disable(NavigationUnavailable, 0);
        withdrawMouseShooter();
        n.mouse_fire = {};
        manual_override_ = have_override_quiet_time_ = false;
        if (!navigation_active_) {
            navigation_active_ = true;
            navigation_entry_us_ = now;
            navigation_baseline_sequence_ = in.navigation.stamp.sequence;
            navigation_cruise_baseline_sequence_ = in.navigation_cruise.stamp.sequence;
        }
        AutonomousMode nav_autonomous = AutonomousMode::None;
        bool nav_cruise_valid = false;
        const auto &nav_cruise = in.navigation_cruise;
        if (config_.allow_navigation && config_.enable_cruise) {
            nav_cruise_valid =
                nav_cruise.stamp.valid &&
                core::fresh(nav_cruise.stamp, now, config_.navigation_timeout_us) &&
                (nav_cruise.value.flags & ~communication::navigation::kCruiseFlagMask) == 0 &&
                std::isfinite(nav_cruise.value.spin_rate_rad_s) &&
                nav_cruise.stamp.sequence > navigation_cruise_baseline_sequence_ &&
                nav_cruise.stamp.time_us >= navigation_entry_us_;
            if (nav_cruise_valid)
                nav_autonomous = cruiseModeFromNavFlags(nav_cruise.value.flags);
        }
        const AutonomousMode effective_autonomous =
            config_.enable_cruise ? combineAutonomousCruise(i.autonomous, nav_autonomous) : i.autonomous;
        n.autonomous = effective_autonomous;
        cruise_mode = config_.enable_cruise && isCruise(effective_autonomous);
        if (nav_cruise_valid && (nav_cruise.value.flags & communication::navigation::CruiseSpin) != 0 &&
            nav_cruise.value.spin_rate_rad_s != 0.0f) {
            const float limited_spin = std::clamp(nav_cruise.value.spin_rate_rad_s, -config_.max_chassis_wz_rad_s,
                                                  config_.max_chassis_wz_rad_s);
            if (limited_spin != nav_cruise.value.spin_rate_rad_s)
                n.chassis_reasons |= ValueLimited;
            n.cruise_spin_rate_rad_s = limited_spin;
            n.cruise_spin_rate_override = true;
        }
        if (cruise_mode) {
            // 每轮从合法零速重建：导航过期后不得残留上一帧平移。
            auto &chassis = n.requested.chassis;
            chassis.mode = ChassisMode::BodyVelocity;
            chassis.source = ControlSource::Autonomous;
            chassis.vx_m_s = chassis.vy_m_s = chassis.wz_rad_s = 0.0f;
            // 未启用导航接收器时这只是可选源缺失，不撤销整车。
            if (!config_.allow_navigation)
                n.chassis_reasons |= NavigationUnavailable;
        }
        const auto &nav = in.navigation;
        if (!nav.stamp.valid)
            n.chassis_reasons |= NavigationMissing;
        else if (!core::fresh(nav.stamp, now, config_.navigation_timeout_us))
            n.chassis_reasons |= NavigationStale;
        else if (!std::isfinite(nav.value.vx_m_s) || !std::isfinite(nav.value.vy_m_s) ||
                 !std::isfinite(nav.value.wz_rad_s))
            n.chassis_reasons |= InvalidNavigation;
        else if (nav.stamp.sequence <= navigation_baseline_sequence_ || nav.stamp.time_us < navigation_entry_us_)
            n.chassis_reasons |= WaitNewNavigation;
        else {
            auto &chassis = n.requested.chassis;
            chassis.mode = ChassisMode::BodyVelocity;
            chassis.source = ControlSource::Autonomous;
            chassis.vx_m_s = std::clamp(nav.value.vx_m_s, -config_.max_chassis_vx_m_s, config_.max_chassis_vx_m_s);
            chassis.vy_m_s = std::clamp(nav.value.vy_m_s, -config_.max_chassis_vy_m_s, config_.max_chassis_vy_m_s);
            // 巡航的 wz 由执行线程的小陀螺独占，不与导航角速度相加。
            if (!cruise_mode)
                chassis.wz_rad_s = std::clamp(nav.value.wz_rad_s, -config_.max_chassis_wz_rad_s,
                                              config_.max_chassis_wz_rad_s);
            if (chassis.vx_m_s != nav.value.vx_m_s || chassis.vy_m_s != nav.value.vy_m_s ||
                (!cruise_mode && chassis.wz_rad_s != nav.value.wz_rad_s))
                n.chassis_reasons |= ValueLimited;
        }
    }
    else
        navigation_active_ = false;
    if (automatic_aim) {
        if (previous_mode_ != i.mode) {
            auto_entry_us_ = now;
            auto_baseline_sequence_ = in.vision.stamp.valid ? in.vision.stamp.sequence : 0;
            clearVisionShooter();
        }
        if (!navigation_mode)
            updateAutoOverride(i, in, now);
    }
    else {
        manual_override_ = have_override_quiet_time_ = false;
        clearVisionShooter();
    }
    previous_mode_ = i.mode;
    if (!navigation_mode) {
        shapeKeyboardMotion(i, now);
        fillManualMotion(i, config_, n.requested);
    }
    n.manual_override = manual_override_;
    n.override_quiet = have_override_quiet_time_;
    bool visual_control = false;
    if (automatic_aim && manual_override_) {
        n.gimbal_reasons |= ManualOverride;
        if (n.override_quiet)
            n.gimbal_reasons |= OverrideQuiet;
    }
    else if (automatic_aim) {
        n.requested.gimbal = {};
        n.requested.gimbal.mode = GimbalMode::Hold;
        // 自主 Hold 由本机生成，使用独立的本地来源时间，不再借用导航/视觉戳。
        n.requested.gimbal.source = ControlSource::LocalBehavior;
        n.gimbal_behavior = GimbalBehavior::Hold;
        const auto &v = in.vision.value;
        const float values[] = {v.yaw.angle_rad,    v.pitch.angle_rad,         v.yaw.rate_rad_s,
                                v.pitch.rate_rad_s, v.yaw.acceleration_rad_s2, v.pitch.acceleration_rad_s2};
        bool finite = true;
        for (float value : values)
            finite = finite && std::isfinite(value);
        if (!in.vision.stamp.valid)
            n.gimbal_reasons |= VisionMissing;
        else if (regressed)
            n.gimbal_reasons |= InvalidVision;
        else if (!core::fresh(in.vision.stamp, now, config_.vision_timeout_us))
            n.gimbal_reasons |= VisionStale;
        else if (!v.control_requested)
            n.gimbal_reasons |= VisionStopped;
        else if (v.reference != config_.expected_vision_reference)
            n.gimbal_reasons |= VisionReferenceMismatch;
        else if (!finite)
            n.gimbal_reasons |= InvalidVision;
        else if (in.vision.stamp.sequence <= auto_baseline_sequence_ || in.vision.stamp.time_us < auto_entry_us_)
            n.gimbal_reasons |= WaitNewVision;
        else {
            visual_control = true;
            n.selected_vision = in.vision;
            n.gimbal_behavior = GimbalBehavior::Track;
            auto &target = n.selected_vision.value;
            const auto limit = [&](float value, float maximum) {
                const float bounded = std::clamp(value, -maximum, maximum);
                if (bounded != value)
                    n.gimbal_reasons |= ValueLimited;
                return bounded;
            };
            target.yaw.rate_rad_s = limit(target.yaw.rate_rad_s, config_.max_gimbal_yaw_rate_rad_s);
            target.pitch.rate_rad_s = limit(target.pitch.rate_rad_s, config_.max_gimbal_pitch_rate_rad_s);
            target.yaw.acceleration_rad_s2 = limit(target.yaw.acceleration_rad_s2,
                                                   config_.max_vision_yaw_acceleration_rad_s2);
            target.pitch.acceleration_rad_s2 = limit(target.pitch.acceleration_rad_s2,
                                                     config_.max_vision_pitch_acceleration_rad_s2);
            auto &g = n.requested.gimbal;
            g.mode = GimbalMode::AbsoluteAngle;
            g.source = ControlSource::Vision;
            g.yaw_target_rad = target.yaw.angle_rad;
            g.pitch_target_rad = target.pitch.angle_rad;
            g.yaw_rate_rad_s = target.yaw.rate_rad_s;
            g.pitch_rate_rad_s = target.pitch.rate_rad_s;
        }
    }
    // 巡航：没有可用视觉目标时由本地生成低速扫描。非法目标/参考不匹配
    // 仍保留原拒绝语义，不用扫描掩盖故障。
    const bool bad_vision = (n.gimbal_reasons & (InvalidVision | VisionReferenceMismatch)) != 0;
    bool cruise_scan = false;
    if (cruise_mode && !visual_control && !manual_override_)
        cruise_scan = !bad_vision;
    if (cruise_scan) {
        // Pitch 摆头方向与幅度由仲裁器自己维护；视觉接管或退出扫描后重新播种。
        n.requested.gimbal = makeCruiseScanCommand(config_.cruise_yaw_rate_rad_s, cruisePitchRate(in, now));
        n.selected_vision = {};
        n.gimbal_behavior = GimbalBehavior::Scan;
    }
    else
        resetCruisePitch();
    if (!config_.enable_shooter) {
        clearVisionShooter();
        n.shooter_reasons |= ShooterNotArmed;
    }
    else if (i.mode == OperatorMode::Manual || manual_override_) {
        clearVisionShooter();
        if (!i.friction_requested)
            n.shooter_reasons |= ShooterNotArmed;
        else {
            auto &s = n.requested.shooter;
            s.mode = ShooterMode::Ready;
            s.source = i.source;
            if (i.fire_requested) {
                const bool mouse_single = !rc_continuous && i.source == ControlSource::KeyboardMouse &&
                                          mouse_fire_.kind == MouseFeedKind::ClickSingle;
                s.mode = mouse_single ? ShooterMode::FireSingle : ShooterMode::FireContinuous;
                s.fire_rate_hz = config_.requested_fire_rate_hz;
                if (mouse_single) {
                    // 此戳只来自实际按下帧；仲裁 finish 仅刷新普通命令戳。
                    s.fire_event_id = mouse_fire_.click_event_id;
                    s.fire_event_stamp = mouse_fire_.click_stamp;
                }
            }
        }
    }
    else {
        if (gr || sr || bad_vision)
            clearVisionShooter();
        const bool vision_fire = !gr && !sr && visual_control && in.vision.value.fire_requested;
        if (vision_fire) {
            vision_friction_armed_ = true;
            vision_friction_hold_since_us_ = now;
            auto &s = n.requested.shooter;
            s.mode = ShooterMode::FireContinuous;
            s.source = ControlSource::Vision;
            s.fire_rate_hz = config_.requested_fire_rate_hz;
        }
        else {
            const bool vision_hold = vision_friction_armed_ && !gr && !sr && !bad_vision &&
                                     config_.vision_friction_hold_us > 0 && now >= vision_friction_hold_since_us_ &&
                                     now - vision_friction_hold_since_us_ < config_.vision_friction_hold_us;
            if (vision_hold) {
                auto &s = n.requested.shooter;
                s.mode = ShooterMode::Ready;
                s.source = visual_control ? ControlSource::Vision : ControlSource::LocalBehavior;
            }
            else {
                clearVisionShooter();
                if (!navigation_mode && i.friction_requested) {
                    auto &s = n.requested.shooter;
                    s.mode = ShooterMode::Ready;
                    s.source = i.source;
                }
                else
                    n.shooter_reasons |= ShooterNotArmed;
            }
        }
    }
    n.command = n.requested;
    n.chassis_reasons |= cr;
    n.gimbal_reasons |= gr;
    n.shooter_reasons |= sr;
    if (cr) {
        // A valid referee motion veto means a zero-speed closed-loop hold,
        // not an operator Disabled command or a four-wheel suspend.
        n.command.chassis.vx_m_s = 0;
        n.command.chassis.vy_m_s = 0;
        n.command.chassis.wz_rad_s = 0;
    }
    if (gr)
        n.command.gimbal = {};
    if (sr)
        n.command.shooter = {};
    if (n.command.gimbal.source != ControlSource::Vision)
        n.selected_vision = {};
    if ((n.command.shooter.mode == ShooterMode::FireContinuous || n.command.shooter.mode == ShooterMode::FireSingle) &&
        (n.command.gimbal.mode == GimbalMode::Hold || n.command.gimbal.mode == GimbalMode::Disabled)) {
        n.command.shooter.mode = ShooterMode::Ready;
        n.command.shooter.source = i.source;
        n.command.shooter.fire_rate_hz = 0;
        n.command.shooter.fire_event_id = 0;
        n.command.shooter.fire_event_stamp = {};
        n.shooter_reasons |= AimNotControlling;
        withdrawMouseShooter();
    }
    if (gr || sr) {
        withdrawMouseShooter();
        clearVisionShooter();
    }
    return finish(0);
}
}
