#include <cerrno>
#include <core/clock.hpp>
#include <robotics/command/command_manager.hpp>
namespace skywalker::robotics {
BUILD_ASSERT(CONFIG_SKYWALKER_COMMAND_PRIORITY >= 0 &&
             CONFIG_SKYWALKER_COMMAND_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES);
BUILD_ASSERT(CONFIG_SKYWALKER_COMMAND_PERIOD_MS > 0);
namespace {
using AimMeasurement = core::Measurement<communication::vision::AimCommand>;
SourceValue emptyValue(SourceRole role) {
    if (role == SourceRole::Aim)
        return AimMeasurement{};
    if (role == SourceRole::Navigation)
        return communication::navigation::Command{};
    return RemoteState{};
}
bool matches(SourceRole role, const SourceValue &value) {
    if (role == SourceRole::Operator)
        return std::holds_alternative<RemoteState>(value);
    if (role == SourceRole::Navigation)
        return std::holds_alternative<communication::navigation::Command>(value);
    return std::holds_alternative<AimMeasurement>(value);
}
}
CommandManager::CommandManager(const Config &config)
    : arbiter_(config), require_gimbal_permissions_(config.require_referee_for_gimbal),
      require_shooter_permissions_(config.require_referee_for_shooter),
      permission_timeout_ms_(config.permission_timeout_ms), require_external_gate_(config.require_external_run_gate) {
}
std::uint32_t CommandManager::setOperatorGate(bool allowed, std::uint32_t session, const OperatorSelection &selection) {
    if (k_is_in_isr())
        return 0;
    const auto now = core::monotonicTimeUs() / 1000;
    // 巡航两档（右上/右下）的云台与平移完全相同，只有底盘 wz 不同，因此
    // 子模式互切不算行为版本变化：可以复用同一会话内仍新鲜的巡航云台决策。
    const auto behaviorClass = [](AutonomousMode mode) { return isCruise(mode) ? AutonomousMode::Cruise : mode; };
    const auto key = k_spin_lock(&operator_gate_lock_);
    const bool changed = operator_gate_.allowed != allowed || operator_gate_.session != session ||
                         operator_gate_.selection.valid != selection.valid ||
                         operator_gate_.selection.mode != selection.mode ||
                         behaviorClass(operator_gate_.selection.autonomous) != behaviorClass(selection.autonomous);
    if (changed) {
        operator_gate_.allowed = allowed;
        operator_gate_.session = session;
        operator_gate_.boundary_ms = now;
        ++operator_gate_.revision;
    }
    // accepted_remote_stamp 每次照实复制：新遥控帧本身不递增 revision，
    // 否则会每帧清空鼠标手势、重建控制目标。
    operator_gate_.selection = selection;
    const auto revision = operator_gate_.revision;
    k_spin_unlock(&operator_gate_lock_, key);
    return revision;
}
void CommandManager::setPlantState(float pitch_joint_rad, bool pitch_joint_valid) {
    if (k_is_in_isr())
        return;
    const auto key = k_spin_lock(&operator_gate_lock_);
    plant_.pitch_joint_rad = pitch_joint_rad;
    plant_.pitch_joint_valid = pitch_joint_valid;
    k_spin_unlock(&operator_gate_lock_, key);
}
int CommandManager::registerSource(ICommandSource &source) {
    if (k_is_in_isr())
        return -EWOULDBLOCK;
    if (start_attempted_)
        return -EBUSY;
    const auto role = source.role();
    if (role != SourceRole::Operator && role != SourceRole::Aim && role != SourceRole::Navigation)
        return -EINVAL;
    for (std::size_t i = 0; i < source_count_; ++i)
        if (sources_[i].source == &source || sources_[i].role == role)
            return -EEXIST;
    if (source_count_ == sources_.size())
        return -ENOSPC;
    auto &slot = sources_[source_count_++];
    slot.source = &source;
    slot.role = role;
    slot.cached.value = emptyValue(role);
    return 0;
}
int CommandManager::bindPermissions(IPermissionSource &source) {
    if (k_is_in_isr())
        return -EWOULDBLOCK;
    if (start_attempted_)
        return -EBUSY;
    if (permissions_)
        return -EEXIST;
    permissions_ = &source;
    return 0;
}
int CommandManager::failStart(int error, std::uint32_t reason) {
    CommandSnapshot failed{};
    failed.decision.error = error;
    failed.decision.chassis_reasons = failed.decision.gimbal_reasons = failed.decision.shooter_reasons = reason;
    for (std::size_t i = 0; i < source_count_; ++i) {
        const auto &slot = sources_[i];
        (slot.role == SourceRole::Operator     ? failed.remote
         : slot.role == SourceRole::Navigation ? failed.navigation
                                               : failed.vision) = slot.cached.diagnostics;
    }
    failed.permission = permission_diagnostics_;
    publish(failed); // Disabled, invalid stamps; already-started sources stay alive.
    return error;
}
int CommandManager::start() {
    if (k_is_in_isr())
        return -EWOULDBLOCK;
    if (start_attempted_)
        return -EALREADY;
    start_attempted_ = true;
    if (arbiter_.configError() < 0)
        return failStart(arbiter_.configError(), InvalidManagerConfig);
    bool have_operator = false;
    for (std::size_t i = 0; i < source_count_; ++i)
        have_operator = have_operator || sources_[i].role == SourceRole::Operator;
    if (!have_operator)
        return failStart(-EINVAL, RcUnavailable);
    for (std::size_t i = 0; i < source_count_; ++i) {
        auto &slot = sources_[i];
        const int ret = slot.source->start();
        if (ret < 0) {
            slot.cached.diagnostics.error = ret;
            return failStart(ret, InvalidInputs);
        }
    }
    if (permissions_) {
        const int ret = permissions_->start();
        if (ret < 0) {
            permission_diagnostics_.error = ret;
            return failStart(ret, PermissionMissing);
        }
    }
    k_thread_create(&thread_, stack_, K_KERNEL_STACK_SIZEOF(stack_), entry, this, nullptr, nullptr,
                    CONFIG_SKYWALKER_COMMAND_PRIORITY, 0, K_NO_WAIT);
    return 0;
}
void CommandManager::publish(const CommandSnapshot &value) {
    const auto key = k_spin_lock(&output_lock_);
    output_ = value;
    have_output_ = true;
    k_spin_unlock(&output_lock_, key);
}
int CommandManager::current(RobotCommand &out) const {
    if (k_is_in_isr())
        return -EWOULDBLOCK;
    const auto key = k_spin_lock(&output_lock_);
    const int ret = have_output_ ? 0 : -EAGAIN;
    if (ret == 0)
        out = output_.decision.command;
    k_spin_unlock(&output_lock_, key);
    return ret;
}
int CommandManager::snapshot(CommandSnapshot &out) const {
    if (k_is_in_isr())
        return -EWOULDBLOCK;
    const auto key = k_spin_lock(&output_lock_);
    const int ret = have_output_ ? 0 : -EAGAIN;
    if (ret == 0)
        out = output_;
    k_spin_unlock(&output_lock_, key);
    return ret;
}
void CommandManager::entry(void *self, void *, void *) {
    static_cast<CommandManager *>(self)->run();
}
void CommandManager::run() {
    std::uint32_t gate_revision = 0;
    bool safe_gate_latched = false;
    for (;;) {
        CommandSnapshot next{};
        for (std::size_t i = 0; i < source_count_; ++i) {
            auto &slot = sources_[i];
            SourceSample sample{};
            int ret = slot.source->sample(sample);
            if (ret == 0 && !matches(slot.role, sample.value))
                ret = -EINVAL;
            if (ret == 0) {
                slot.cached = sample;
            }
            else if (ret == -EAGAIN) {
                slot.cached.diagnostics.sample_error = ret;
            }
            else {
                slot.cached.value = emptyValue(slot.role);
                slot.cached.navigation_cruise = {};
                slot.cached.diagnostics = sample.diagnostics;
                slot.cached.diagnostics.sample_error = ret;
            }
            if (slot.role == SourceRole::Operator) {
                next.observed.remote = *std::get_if<RemoteState>(&slot.cached.value);
                next.remote = slot.cached.diagnostics;
            }
            else if (slot.role == SourceRole::Navigation) {
                next.observed.navigation = *std::get_if<communication::navigation::Command>(&slot.cached.value);
                next.observed.navigation_cruise = slot.cached.navigation_cruise;
                next.navigation = slot.cached.diagnostics;
            }
            else {
                next.observed.vision = *std::get_if<AimMeasurement>(&slot.cached.value);
                next.vision = slot.cached.diagnostics;
            }
        }
        if (permissions_) {
            RefereeState candidate{};
            SourceDiagnostics diagnostics{};
            const int ret = permissions_->sample(core::monotonicTimeUs() / 1000, candidate, diagnostics);
            if (ret == 0) {
                permission_cache_ = candidate;
                permission_diagnostics_ = diagnostics;
            }
            else if (ret == -EAGAIN) {
                permission_diagnostics_.sample_error = ret;
            }
            else {
                permission_cache_ = {};
                permission_diagnostics_ = diagnostics;
                permission_diagnostics_.sample_error = ret;
            }
            next.observed.referee = permission_cache_;
            next.permission = permission_diagnostics_;
        }
        next.observed.now_us = core::monotonicTimeUs();
        const auto now_ms = next.observed.now_us / 1000;
        OperatorGate gate{};
        PlantState plant{};
        {
            // 选择、会话、行为版本与机械反馈一次性复制，避免读到两次写入的混合。
            const auto key = k_spin_lock(&operator_gate_lock_);
            gate = operator_gate_;
            plant = plant_;
            k_spin_unlock(&operator_gate_lock_, key);
        }
        next.observed.pitch_joint_rad = plant.pitch_joint_rad;
        next.observed.pitch_joint_valid = plant.pitch_joint_valid;
        if (require_external_gate_) {
            if (gate.revision != gate_revision) {
                gate_revision = gate.revision;
                safe_gate_latched = false;
                arbiter_.withdrawMouseShooter();
            }
            next.observed.run_allowed = gate.allowed && !safe_gate_latched;
            // 选择、会话与行为版本与允许状态同批复制，避免读到两次更新的混合。
            next.observed.operator_selection = gate.selection;
            next.observed.operator_session = gate.session;
            next.observed.operator_revision = gate.revision;
        }
        const auto permission_available = [&](const OutputPermission &permission) {
            // Missing/expired referee data is allowed; only a current explicit
            // denial restricts the selected output.
            return !permission.valid || !permission.stamp.valid ||
                   !isFresh(permission.stamp, now_ms, permission_timeout_ms_) || permission.enabled;
        };
        const bool output_allowed = permission_available(next.observed.referee.robot.shooter_output) &&
                                    permission_available(next.observed.referee.robot.gimbal_output);
        for (std::size_t i = 0; i < source_count_; ++i) {
            auto &slot = sources_[i];
            if (slot.role != SourceRole::Operator)
                continue;
            // 调参：每轮消费上限与接收队列容量一致，避免失控的源占满管理线程。
            for (unsigned budget = 0; budget < 32; ++budget) {
                RemoteState frame{};
                const int ret = slot.source->nextOperatorFrame(frame);
                if (ret == -ENOTSUP || ret == -EAGAIN)
                    break;
                if (ret < 0) {
                    arbiter_.withdrawMouseShooter();
                    slot.cached.diagnostics.sample_error = ret;
                    next.remote.sample_error = ret;
                    break;
                }
                const bool after_boundary = !require_external_gate_ || frame.stamp.timestamp_ms > gate.boundary_ms;
                if (require_external_gate_ && after_boundary && frame.left_switch == RcSwitch::Down) {
                    safe_gate_latched = true;
                    next.observed.run_allowed = false;
                }
                const bool frame_allowed = next.observed.run_allowed && after_boundary && output_allowed;
                arbiter_.observeRemoteFrame(frame, frame_allowed, now_ms);
                // 接收线程可能在 snapshot 后生产新帧；仲裁不可再退回旧快照。
                if (!next.observed.remote.stamp.valid ||
                    sequenceAfter(frame.stamp.sequence, next.observed.remote.stamp.sequence)) {
                    next.observed.remote = frame;
                    slot.cached.value = frame;
                }
            }
        }
        next.decision = arbiter_.update(next.observed);
        publish(next);
        k_sleep(K_MSEC(CONFIG_SKYWALKER_COMMAND_PERIOD_MS));
    }
}
}
