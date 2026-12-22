#include <drivers/motor/motor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <errno.h>
#include <limits>
#include <type_traits>

#include <zephyr/kernel.h>

#include <drivers/motor/can_bus.hpp>

namespace skywalker::motor {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr std::uint16_t kDjiEncoderTicks = 8192;

std::uint64_t nowMs() {
    const std::int64_t now = k_uptime_get();
    return now <= 0 ? 1u : static_cast<std::uint64_t>(now);
}

bool isFresh(std::uint64_t stamp, std::uint32_t limit, std::uint64_t now) {
    return stamp != 0u && now >= stamp && now - stamp <= limit;
}

bool validTiming(const Timing &timing) {
    return timing.feedback_timeout_ms > 0u && timing.command_timeout_ms > 0u && timing.retry_interval_ms > 0u &&
           timing.enable_timeout_ms > 0u;
}

float djiProtocolCurrentMax(dji::Model model) {
    switch (model) {
    case dji::Model::M3508C620:
        return 20.0f;
    case dji::Model::M2006C610:
        return 10.0f;
    case dji::Model::GM6020Current:
        return 3.0f;
    }
    return 0.0f;
}

std::int16_t djiRawCurrentMax(dji::Model model) {
    return model == dji::Model::M2006C610 ? 10000 : 16384;
}

bool validDjiModel(dji::Model model) {
    return model == dji::Model::M3508C620 || model == dji::Model::M2006C610 || model == dji::Model::GM6020Current;
}

bool validDmMode(dm::ControlMode mode) {
    return mode == dm::ControlMode::Mit || mode == dm::ControlMode::Velocity ||
           mode == dm::ControlMode::PositionVelocity || mode == dm::ControlMode::ForcePosition;
}

int checkCommand(const dji::Config &config, const Command &command) {
    if (command.kind != CommandKind::Current)
        return -ENOTSUP;
    if (!std::isfinite(command.primary))
        return -EINVAL;
    if (std::fabs(command.primary) > config.current_limit_a)
        return -ERANGE;
    return 0;
}

int checkCommand(const dm::Config &config, const Command &command) {
    const dm::Limits &limits = config.limits;
    switch (command.kind) {
    case CommandKind::Torque:
        if (config.mode != dm::ControlMode::Mit)
            return -ENOTSUP;
        if (!std::isfinite(command.primary))
            return -EINVAL;
        return std::fabs(command.primary) <= config.torque_limit_nm ? 0 : -ERANGE;
    case CommandKind::Mit: {
        if (config.mode != dm::ControlMode::Mit)
            return -ENOTSUP;
        const dm::MitCommand &mit = command.mit;
        if (!std::isfinite(mit.position_rad) || !std::isfinite(mit.velocity_rad_s) || !std::isfinite(mit.kp) ||
            !std::isfinite(mit.kd) || !std::isfinite(mit.torque_ff_nm))
            return -EINVAL;
        return std::fabs(mit.position_rad) <= limits.position_max_rad &&
                       std::fabs(mit.velocity_rad_s) <= limits.velocity_max_rad_s && mit.kp >= 0.0f &&
                       mit.kp <= 500.0f && mit.kd >= 0.0f && mit.kd <= 5.0f &&
                       std::fabs(mit.torque_ff_nm) <= config.torque_limit_nm
                   ? 0
                   : -ERANGE;
    }
    case CommandKind::Velocity:
        if (config.mode != dm::ControlMode::Velocity)
            return -ENOTSUP;
        if (!std::isfinite(command.primary))
            return -EINVAL;
        return std::fabs(command.primary) <= limits.velocity_max_rad_s ? 0 : -ERANGE;
    case CommandKind::PositionVelocity:
        if (config.mode != dm::ControlMode::PositionVelocity)
            return -ENOTSUP;
        if (!std::isfinite(command.primary) || !std::isfinite(command.secondary))
            return -EINVAL;
        return std::fabs(command.primary) <= limits.position_max_rad && command.secondary >= 0.0f &&
                       command.secondary <= limits.velocity_max_rad_s
                   ? 0
                   : -ERANGE;
    case CommandKind::ForcePosition: {
        if (config.mode != dm::ControlMode::ForcePosition)
            return -ENOTSUP;
        const dm::ForcePositionCommand &fp = command.force_position;
        if (!std::isfinite(fp.position_rad) || !std::isfinite(fp.max_velocity_rad_s) ||
            !std::isfinite(fp.current_limit_pu))
            return -EINVAL;
        return std::fabs(fp.position_rad) <= limits.position_max_rad && fp.max_velocity_rad_s >= 0.0f &&
                       fp.max_velocity_rad_s <= std::min(limits.velocity_max_rad_s, 100.0f) &&
                       fp.current_limit_pu >= 0.0f && fp.current_limit_pu <= 1.0f
                   ? 0
                   : -ERANGE;
    }
    default:
        return -ENOTSUP;
    }
}

} // namespace

namespace dji {

Config gm6020(const Gm6020Options &options) {
    return {Model::GM6020Current,           options.id,    options.current_limit_a, 1.0f, options.encoder_zero_ticks,
            options.current_mode_confirmed, options.timing};
}

Config m3508(const M3508Options &options) {
    return {Model::M3508C620, options.id, options.current_limit_a, options.gear_ratio, 0, true, options.timing};
}

Config m2006(const M2006Options &options) {
    return {Model::M2006C610, options.id, options.current_limit_a, options.gear_ratio, 0, true, options.timing};
}

int describe(const Config &config, Descriptor &out) {
    if (!validDjiModel(config.model) || config.id == 0u || config.id > (config.model == Model::GM6020Current ? 7u : 8u))
        return -ERANGE;
    Descriptor next{};
    next.model = config.model;
    next.motor_id = config.id;
    next.feedback_id = static_cast<std::uint16_t>((config.model == Model::GM6020Current ? 0x204u : 0x200u) + config.id);
    next.command_id = config.id <= 4u ? (config.model == Model::GM6020Current ? 0x1FEu : 0x200u)
                                      : (config.model == Model::GM6020Current ? 0x2FEu : 0x1FFu);
    next.command_slot = config.id <= 4u ? config.id - 1u : config.id - 5u;
    next.protocol_current_max_a = djiProtocolCurrentMax(config.model);
    next.configured_current_limit_a = config.current_limit_a;
    next.gear_ratio = config.gear_ratio;
    next.temperature_valid = config.model != Model::M2006C610;
    out = next;
    return 0;
}

} // namespace dji

namespace dm {

namespace {
constexpr ModelSpec kModelSpecs[] = {
    {Model::J4310_2EC_V1_1, 10.0f, 3.0f, 7.0f, 10.261194f, 14u, {12.5f, 30.0f, 10.0f}},
    {Model::J4310P_2EC, 10.0f, 3.5f, 12.5f, 20.522388f, 16u, {12.5f, 30.0f, 10.0f}},
    {Model::J4340P_2EC, 40.0f, 9.0f, 27.0f, 10.261194f, 14u, {12.5f, 8.0f, 28.0f}},
    {Model::J4340P_2EC_V1_1, 40.0f, 12.0f, 40.0f, 20.522388f, 16u, {12.5f, 10.0f, 28.0f}},
    {Model::J6248P_2EC, 48.0f, 30.0f, 97.0f, 41.044777f, 16u, {12.5f, 20.0f, 120.0f}},
    {Model::J8009P_2EC, 9.0f, 20.0f, 40.0f, 41.044776f, 14u, {12.5f, 45.0f, 54.0f}},
    {Model::J8009P_2EC_V1_1, 9.0f, 20.0f, 40.0f, 41.044776f, 16u, {12.5f, 45.0f, 54.0f}},
    {Model::J10010L_2EC, 10.0f, 40.0f, 120.0f, 99.74f, 14u, {12.5f, 25.0f, 200.0f}},
};

Config makeConfig(Model model, const Options &options, ControlMode mode) {
    return {model,
            mode,
            options.id,
            options.master_id,
            {options.position_max_rad, options.velocity_max_rad_s, options.torque_max_nm},
            options.torque_limit_nm,
            options.timing};
}
} // namespace

bool isValidModel(Model model) {
    for (const auto &spec : kModelSpecs) {
        if (spec.model == model) {
            return true;
        }
    }
    return false;
}

int modelSpec(Model model, ModelSpec &out) {
    for (const auto &spec : kModelSpecs) {
        if (spec.model == model) {
            out = spec;
            return 0;
        }
    }
    return -EINVAL;
}

int defaultLimits(Model model, Limits &out) {
    ModelSpec spec{};
    const int ret = modelSpec(model, spec);
    if (ret < 0) {
        return ret;
    }
    out = spec.default_limits;
    return 0;
}

Config mit(Model model, const Options &options) {
    return makeConfig(model, options, ControlMode::Mit);
}

Config velocity(Model model, const Options &options) {
    return makeConfig(model, options, ControlMode::Velocity);
}

Config positionVelocity(Model model, const Options &options) {
    return makeConfig(model, options, ControlMode::PositionVelocity);
}

Config forcePosition(Model model, const Options &options) {
    return makeConfig(model, options, ControlMode::ForcePosition);
}

Config j4310Mit(const J4310Options &options) {
    return mit(Model::J4310_2EC_V1_1, options);
}

Config j4310Velocity(const J4310Options &options) {
    return velocity(Model::J4310_2EC_V1_1, options);
}

Config j4310PositionVelocity(const J4310Options &options) {
    return positionVelocity(Model::J4310_2EC_V1_1, options);
}

Config j4310ForcePosition(const J4310Options &options) {
    return forcePosition(Model::J4310_2EC_V1_1, options);
}

int describe(const Config &config, Descriptor &out) {
    if (!isValidModel(config.model) || !validDmMode(config.mode))
        return -EINVAL;
    if (config.id == 0u || config.id > 15u || config.master_id > CAN_STD_ID_MASK)
        return -ERANGE;
    Descriptor next{};
    next.model = config.model;
    next.mode = config.mode;
    next.motor_id = config.id;
    next.master_id = config.master_id;
    const int ret = controlFrameId(config.mode, config.id, next.control_id);
    if (ret < 0)
        return ret;
    next.limits = config.limits;
    next.torque_limit_nm = config.torque_limit_nm;
    out = next;
    return 0;
}

} // namespace dm

Motor::Motor(dji::Config config) : config_(config), protocol_state_(DjiRuntime{}) {
}
Motor::Motor(dm::Config config) : config_(config), protocol_state_(DmRuntime{}) {
}

int Motor::validateConfig() const {
    return std::visit(
        [](const auto &config) -> int {
            if (!validTiming(config.timing))
                return -ERANGE;
            using T = std::decay_t<decltype(config)>;
            if constexpr (std::is_same_v<T, dji::Config>) {
#if !defined(CONFIG_SKYWALKER_MOTOR_DJI)
                return -ENOTSUP;
#endif
                if (!validDjiModel(config.model) || config.id == 0u ||
                    config.id > (config.model == dji::Model::GM6020Current ? 7u : 8u))
                    return -ERANGE;
                if (!std::isfinite(config.current_limit_a) || config.current_limit_a <= 0.0f ||
                    config.current_limit_a > djiProtocolCurrentMax(config.model) || !std::isfinite(config.gear_ratio) ||
                    config.gear_ratio <= 0.0f || config.encoder_zero_ticks >= kDjiEncoderTicks)
                    return -ERANGE;
                if (config.model == dji::Model::GM6020Current && !config.current_mode_confirmed)
                    return -EINVAL;
            }
            else {
#if !defined(CONFIG_SKYWALKER_MOTOR_DM)
                return -ENOTSUP;
#endif
                if (!dm::isValidModel(config.model) || !validDmMode(config.mode))
                    return -EINVAL;
                const dm::Limits &limits = config.limits;
                if (config.id == 0u || config.id > 15u || config.master_id > CAN_STD_ID_MASK ||
                    !std::isfinite(limits.position_max_rad) || limits.position_max_rad <= 0.0f ||
                    !std::isfinite(limits.velocity_max_rad_s) || limits.velocity_max_rad_s <= 0.0f ||
                    !std::isfinite(limits.torque_max_nm) || limits.torque_max_nm <= 0.0f ||
                    !std::isfinite(config.torque_limit_nm) || config.torque_limit_nm <= 0.0f ||
                    config.torque_limit_nm > limits.torque_max_nm)
                    return -ERANGE;
            }
            return 0;
        },
        config_);
}

MotorInfo Motor::info() const {
    return std::visit(
        [](const auto &config) {
            MotorInfo out{};
            out.timing = config.timing;
            using T = std::decay_t<decltype(config)>;
            if constexpr (std::is_same_v<T, dji::Config>) {
                out.capabilities = CommandCurrent | FeedbackPosition | FeedbackVelocity | FeedbackCurrent;
                if (config.model != dji::Model::M2006C610)
                    out.capabilities |= FeedbackTemperature;
                if (config.model == dji::Model::GM6020Current && config.gear_ratio == 1.0f)
                    out.capabilities |= FeedbackAbsolutePosition;
                out.current_limit_a = config.current_limit_a;
            }
            else {
                out.capabilities = FeedbackPosition | FeedbackVelocity | FeedbackTorque | FeedbackTemperature;
                switch (config.mode) {
                case dm::ControlMode::Mit:
                    out.capabilities |= CommandTorque | CommandMit;
                    break;
                case dm::ControlMode::Velocity:
                    out.capabilities |= CommandVelocity;
                    break;
                case dm::ControlMode::PositionVelocity:
                    out.capabilities |= CommandPositionVelocity;
                    break;
                case dm::ControlMode::ForcePosition:
                    out.capabilities |= CommandForcePosition;
                    break;
                }
                out.torque_limit_nm = config.torque_limit_nm;
            }
            return out;
        },
        config_);
}

MotorSnapshot Motor::snapshot() const {
    const k_spinlock_key_t key = k_spin_lock(&lock_);
    MotorSnapshot out = snapshot_;
    const bool started = started_;
    k_spin_unlock(&lock_, key);
    const std::uint64_t now = nowMs();
    out.feedback_fresh = started && isFresh(out.feedback.timestamp_ms, info().timing.feedback_timeout_ms, now);
    if (!out.feedback_fresh)
        out.output_permitted = false;
    return out;
}

bool Motor::feedbackFresh(std::uint64_t now_ms) const {
    const k_spinlock_key_t key = k_spin_lock(&lock_);
    const std::uint64_t stamp = snapshot_.feedback.timestamp_ms;
    const bool started = started_;
    k_spin_unlock(&lock_, key);
    return started && isFresh(stamp, info().timing.feedback_timeout_ms, now_ms);
}

bool Motor::active() const {
    const auto view = snapshot();
    return view.enabled_requested && view.state == MotorState::Active && view.output_permitted && view.feedback_fresh;
}

bool Motor::busStarted() const {
    const auto key = k_spin_lock(&lock_);
    const bool started = started_;
    k_spin_unlock(&lock_, key);
    return started;
}

void Motor::wakeBus() {
    if (bus_ != nullptr)
        bus_->wake();
}

void Motor::markStarted() {
    const auto key = k_spin_lock(&lock_);
    started_ = true;
    snapshot_.state = MotorState::Offline;
    snapshot_.stop.progress = StopProgress::Pending;
    snapshot_.stop.request_generation = cancellation_generation_;
    stop_pending_ = true;
    next_retry_ms_ = nowMs();
    k_spin_unlock(&lock_, key);
    wakeBus();
}

int Motor::enable() {
    if (!busStarted())
        return -EACCES;
    const auto key = k_spin_lock(&lock_);
    if (!snapshot_.enabled_requested) {
        snapshot_.enabled_requested = true;
        stop_pending_ = false;
        next_retry_ms_ = nowMs();
        snapshot_.stop = {};
    }
    k_spin_unlock(&lock_, key);
    wakeBus();
    return 0;
}

int Motor::requestDisable() {
    const auto key = k_spin_lock(&lock_);
    if (!snapshot_.enabled_requested) {
        k_spin_unlock(&lock_, key);
        return 0;
    }
    if (cancellation_generation_ == std::numeric_limits<std::uint64_t>::max() ||
        protocol_generation_ == std::numeric_limits<std::uint64_t>::max()) {
        k_spin_unlock(&lock_, key);
        return -EOVERFLOW;
    }
    snapshot_.enabled_requested = false;
    snapshot_.output_permitted = false;
    ++cancellation_generation_;
    ++protocol_generation_;
    staged_.valid = false;
    attempt_ = AttemptKind::None;
    attempt_tx_done_ = false;
    probe_sent_ = false;
    stop_pending_ = true;
    stop_tx_done_ = false;
    stop_last_tx_ms_ = 0;
    stop_first_tx_ms_ = 0;
    stop_tx_completed_order_ = 0;
    snapshot_.stop = {StopProgress::Pending, cancellation_generation_, 0};
    if (snapshot_.state != MotorState::Fault)
        snapshot_.state = isFresh(snapshot_.feedback.timestamp_ms, info().timing.feedback_timeout_ms, nowMs())
                              ? MotorState::Disabled
                              : MotorState::Offline;
    next_retry_ms_ = nowMs();
    k_spin_unlock(&lock_, key);
    wakeBus();
    return 0;
}

int Motor::disable() {
    return busStarted() ? requestDisable() : -EACCES;
}

void Motor::markAttemptTxComplete(AttemptKind kind, std::uint64_t generation, std::uint64_t completed_ms,
                                  std::uint64_t completed_order) {
    const auto key = k_spin_lock(&lock_);
    if (snapshot_.enabled_requested && attempt_ == kind && protocol_generation_ == generation) {
        attempt_tx_done_ = true;
        attempt_tx_completed_ms_ = completed_ms;
        attempt_tx_completed_order_ = completed_order;
    }
    k_spin_unlock(&lock_, key);
}

void Motor::markPrepared(std::uint64_t generation) {
    const auto key = k_spin_lock(&lock_);
    if (snapshot_.enabled_requested && protocol_generation_ == generation && snapshot_.state != MotorState::Active) {
        if (snapshot_.enable_generation == std::numeric_limits<std::uint64_t>::max()) {
            snapshot_.last_fault = {FaultReason::EnableTimeout, -EOVERFLOW, this, nowMs()};
            k_spin_unlock(&lock_, key);
            return;
        }
        ++snapshot_.enable_generation;
        snapshot_.state = MotorState::Active;
        snapshot_.output_permitted = true;
        prepared_ms_ = nowMs();
        attempt_ = AttemptKind::None;
        attempt_tx_done_ = false;
        probe_sent_ = false;
        stop_pending_ = false;
    }
    k_spin_unlock(&lock_, key);
    wakeBus();
}

void Motor::markStopped(StopProgress progress, int tx_error, std::uint64_t generation, std::uint64_t completed_ms,
                        std::uint64_t completed_order) {
    const auto key = k_spin_lock(&lock_);
    if (!snapshot_.enabled_requested && snapshot_.stop.request_generation == generation) {
        if (snapshot_.stop.progress != StopProgress::DriveConfirmed || progress != StopProgress::TxComplete)
            snapshot_.stop.progress = progress;
        snapshot_.stop.tx_error = tx_error;
        if (progress == StopProgress::TxComplete || progress == StopProgress::DriveConfirmed) {
            stop_pending_ = false;
            stop_tx_done_ = true;
            stop_last_tx_ms_ = completed_ms;
            if (stop_first_tx_ms_ == 0)
                stop_first_tx_ms_ = completed_ms;
            stop_tx_completed_order_ = completed_order;
            next_retry_ms_ = completed_ms + info().timing.retry_interval_ms;
        }
    }
    k_spin_unlock(&lock_, key);
}

void Motor::markFaultCleared(std::uint64_t generation) {
    const auto key = k_spin_lock(&lock_);
    if (snapshot_.enabled_requested && attempt_ == AttemptKind::ClearFault && protocol_generation_ == generation) {
        attempt_ = AttemptKind::None;
        attempt_tx_done_ = false;
        snapshot_.state = isFresh(snapshot_.feedback.timestamp_ms, info().timing.feedback_timeout_ms, nowMs())
                              ? MotorState::Disabled
                              : MotorState::Offline;
        snapshot_.output_permitted = false;
        next_retry_ms_ = nowMs();
    }
    k_spin_unlock(&lock_, key);
    wakeBus();
}

int Motor::bindProducer(const void *producer) {
    if (producer == nullptr)
        return -EINVAL;
    const auto key = k_spin_lock(&lock_);
    int error = 0;
    if (producer_ != nullptr && producer_ != producer)
        error = -EBUSY;
    else
        producer_ = producer;
    k_spin_unlock(&lock_, key);
    return error;
}

int Motor::stage(const Command &command, const void *producer, bool computed_effort,
                 std::uint64_t sampled_enable_generation) {
    const int check = std::visit([&](const auto &cfg) { return checkCommand(cfg, command); }, config_);
    if (check < 0)
        return check;
    const auto key = k_spin_lock(&lock_);
    int error = 0;
    if (producer_ != producer)
        error = -EACCES;
    else if (staged_.revision == std::numeric_limits<std::uint64_t>::max())
        error = -EOVERFLOW;
    else {
        staged_.command = command;
        staged_.valid = true;
        staged_.written_ms = nowMs();
        ++staged_.revision;
        staged_.cancellation_generation = cancellation_generation_;
        staged_.computed_effort = computed_effort;
        staged_.sampled_enable_generation = sampled_enable_generation;
        snapshot_.command_revision = staged_.revision;
        snapshot_.command_written_ms = staged_.written_ms;
    }
    k_spin_unlock(&lock_, key);
    return error;
}

StagedCommand Motor::copyStaged() const {
    const auto key = k_spin_lock(&lock_);
    const auto command = staged_;
    k_spin_unlock(&lock_, key);
    return command;
}

int Motor::invalidateComputedEffortFrom(const void *producer) {
    const auto key = k_spin_lock(&lock_);
    if (producer_ != producer) {
        k_spin_unlock(&lock_, key);
        return -EACCES;
    }
    if (staged_.computed_effort) {
        invalidated_effort_revision_ = staged_.revision;
        staged_.valid = false;
    }
    k_spin_unlock(&lock_, key);
    wakeBus();
    return 0;
}

int Motor::invalidateComputedEffort() {
    return invalidateComputedEffortFrom(nullptr);
}

int Motor::setCurrent(float ampere) {
    Command command{};
    command.kind = CommandKind::Current;
    command.primary = ampere;
    return stage(command);
}

int Motor::setCurrent(float ampere, std::uint64_t generation) {
    return setCurrentFrom(nullptr, ampere, generation);
}

int Motor::setCurrentFrom(const void *producer, float ampere, std::uint64_t generation) {
    Command command{};
    command.kind = CommandKind::Current;
    command.primary = ampere;
    return stage(command, producer, true, generation);
}

int Motor::setTorque(float torque) {
    Command command{};
    command.kind = CommandKind::Torque;
    command.primary = torque;
    return stage(command);
}

int Motor::setTorque(float torque, std::uint64_t generation) {
    return setTorqueFrom(nullptr, torque, generation);
}

int Motor::setTorqueFrom(const void *producer, float torque, std::uint64_t generation) {
    Command command{};
    command.kind = CommandKind::Torque;
    command.primary = torque;
    return stage(command, producer, true, generation);
}

int Motor::setMit(const dm::MitCommand &mit) {
    Command command{};
    command.kind = CommandKind::Mit;
    command.mit = mit;
    return stage(command);
}

int Motor::setMitFrom(const void *producer, const dm::MitCommand &mit, std::uint64_t generation) {
    Command command{};
    command.kind = CommandKind::Mit;
    command.mit = mit;
    return stage(command, producer, true, generation);
}

int Motor::setVelocity(float velocity) {
    Command command{};
    command.kind = CommandKind::Velocity;
    command.primary = velocity;
    return stage(command);
}

int Motor::setPositionVelocity(float position, float velocity) {
    Command command{};
    command.kind = CommandKind::PositionVelocity;
    command.primary = position;
    command.secondary = velocity;
    return stage(command);
}

int Motor::setForcePosition(float rad, float max_rad_s, float current_limit_pu) {
    return setForcePosition({rad, max_rad_s, current_limit_pu});
}

int Motor::setForcePosition(const dm::ForcePositionCommand &fp) {
    Command command{};
    command.kind = CommandKind::ForcePosition;
    command.force_position = fp;
    return stage(command);
}

int Motor::reseedPosition(double position) {
    if (!std::isfinite(position))
        return -EINVAL;
    if (std::fabs(position) > static_cast<double>(std::numeric_limits<float>::max()))
        return -ERANGE;
    if ((info().capabilities & FeedbackPosition) == 0)
        return -ENOTSUP;
    const auto key = k_spin_lock(&lock_);
    int error = 0;
    if (!isFresh(snapshot_.feedback.timestamp_ms, info().timing.feedback_timeout_ms, nowMs()))
        error = -EAGAIN;
    else if (snapshot_.reference_generation == std::numeric_limits<std::uint64_t>::max())
        error = -EOVERFLOW;
    else if (auto *state = std::get_if<DjiRuntime>(&protocol_state_)) {
        const auto &cfg = std::get<dji::Config>(config_);
        const double ticks = position * static_cast<double>(cfg.gear_ratio) * kDjiEncoderTicks / kTwoPi;
        if (!std::isfinite(ticks) || std::fabs(ticks) >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
            error = -ERANGE;
        else
            state->total_encoder_ticks = static_cast<std::int64_t>(std::llround(ticks));
    }
    else {
        auto &dm_state = std::get<DmRuntime>(protocol_state_);
        dm_state.position_offset_rad = position - dm_state.accumulated_native_rad;
    }
    if (error == 0) {
        snapshot_.feedback.position_rad = static_cast<float>(position);
        snapshot_.feedback.valid |= FeedbackPosition;
        snapshot_.position_reference_valid = true;
        ++snapshot_.reference_generation;
        if (staged_.computed_effort) {
            invalidated_effort_revision_ = staged_.revision;
            staged_.valid = false;
        }
    }
    k_spin_unlock(&lock_, key);
    return error;
}

void Motor::expireFeedbackBeforeAccept(std::uint64_t received_ms, std::uint64_t callback_order) {
    const auto key = k_spin_lock(&lock_);
    const auto previous = snapshot_.feedback.timestamp_ms;
    const bool expired = previous != 0 && received_ms > previous &&
                         received_ms - previous > info().timing.feedback_timeout_ms &&
                         (callback_order == 0 || callback_order > feedback_event_order_) &&
                         snapshot_.state == MotorState::Active;
    k_spin_unlock(&lock_, key);
    if (expired)
        raiseFault({FaultReason::FeedbackExpired, -ETIMEDOUT, this, received_ms});
}

int Motor::acceptDjiFeedback(const dji::RawFeedback &raw, std::uint64_t received_ms) {
    if (received_ms == 0u || raw.encoder >= kDjiEncoderTicks || !std::holds_alternative<dji::Config>(config_))
        return -EBADMSG;
    const dji::Config &config = std::get<dji::Config>(config_);
    expireFeedbackBeforeAccept(received_ms);
    Feedback next{};
    next.velocity_rad_s = static_cast<float>(raw.speed_rpm) * static_cast<float>(kTwoPi / 60.0) / config.gear_ratio;
    next.valid = FeedbackVelocity;
    if (std::abs(static_cast<int>(raw.current_raw)) <= djiRawCurrentMax(config.model)) {
        next.current_a = static_cast<float>(raw.current_raw) * djiProtocolCurrentMax(config.model) /
                         static_cast<float>(djiRawCurrentMax(config.model));
        next.valid |= FeedbackCurrent;
    }
    if (config.model != dji::Model::M2006C610) {
        next.temperature_c = static_cast<float>(raw.temperature_raw);
        next.valid |= FeedbackTemperature;
    }
    if (config.model == dji::Model::GM6020Current && config.gear_ratio == 1.0f) {
        std::int32_t ticks = static_cast<std::int32_t>(raw.encoder) - config.encoder_zero_ticks;
        if (ticks >= static_cast<std::int32_t>(kDjiEncoderTicks / 2u))
            ticks -= kDjiEncoderTicks;
        if (ticks < -static_cast<std::int32_t>(kDjiEncoderTicks / 2u))
            ticks += kDjiEncoderTicks;
        next.absolute_position_rad = static_cast<float>(ticks * kTwoPi / kDjiEncoderTicks);
        next.valid |= FeedbackAbsolutePosition;
    }
    next.timestamp_ms = received_ms;

    const k_spinlock_key_t key = k_spin_lock(&lock_);
    if (snapshot_.feedback.timestamp_ms != 0u && received_ms <= snapshot_.feedback.timestamp_ms) {
        k_spin_unlock(&lock_, key);
        return -ESTALE;
    }
    DjiRuntime &state = std::get<DjiRuntime>(protocol_state_);
    const bool gap = state.has_encoder &&
                     received_ms - snapshot_.feedback.timestamp_ms > config.timing.feedback_timeout_ms;
    if (gap) {
        if (snapshot_.position_reference_valid &&
            snapshot_.reference_generation < std::numeric_limits<std::uint64_t>::max())
            ++snapshot_.reference_generation;
        snapshot_.position_reference_valid = false;
    }
    if (!state.has_encoder) {
        state.has_encoder = true;
        snapshot_.position_reference_valid = true;
    }
    else if (!gap && snapshot_.position_reference_valid) {
        std::int32_t delta = static_cast<std::int32_t>(raw.encoder) - state.last_encoder;
        if (delta > static_cast<std::int32_t>(kDjiEncoderTicks / 2u))
            delta -= kDjiEncoderTicks;
        if (delta < -static_cast<std::int32_t>(kDjiEncoderTicks / 2u))
            delta += kDjiEncoderTicks;
        state.total_encoder_ticks += delta;
    }
    state.last_encoder = raw.encoder;
    if (snapshot_.position_reference_valid) {
        next.position_rad = static_cast<float>(state.total_encoder_ticks * kTwoPi /
                                               (kDjiEncoderTicks * static_cast<double>(config.gear_ratio)));
        next.valid |= FeedbackPosition;
    }
    snapshot_.feedback = next;
    snapshot_.native_dji_feedback = raw;
    snapshot_.native_dji_feedback.timestamp_ms = received_ms;
    snapshot_.native_dji_feedback_valid = true;
    if (started_ && snapshot_.state == MotorState::Offline && !snapshot_.enabled_requested)
        snapshot_.state = MotorState::Disabled;
    k_spin_unlock(&lock_, key);
    return 0;
}

int Motor::acceptDmFeedback(const dm::DecodedFeedback &decoded, std::uint64_t received_ms,
                            std::uint64_t callback_order) {
    if (received_ms == 0u || callback_order == 0u || !std::holds_alternative<dm::Config>(config_) ||
        !std::isfinite(decoded.position_rad) || !std::isfinite(decoded.velocity_rad_s) ||
        !std::isfinite(decoded.torque_nm))
        return -EINVAL;
    const dm::Config &config = std::get<dm::Config>(config_);
    if (decoded.raw.motor_id != config.id)
        return -ENOENT;
    expireFeedbackBeforeAccept(received_ms, callback_order);
    Feedback next{};
    next.velocity_rad_s = decoded.velocity_rad_s;
    next.torque_nm = decoded.torque_nm;
    next.temperature_c = static_cast<float>(decoded.raw.rotor_temperature_c);
    next.valid = FeedbackVelocity | FeedbackTorque | FeedbackTemperature;
    next.timestamp_ms = received_ms;

    bool drive_fault = false;
    bool unexpected_disabled = false;
    bool clear_confirmed = false;
    std::uint64_t clear_generation = 0;
    bool retry_disable = false;
    const k_spinlock_key_t key = k_spin_lock(&lock_);
    if (callback_order <= feedback_event_order_ ||
        (snapshot_.feedback.timestamp_ms != 0u && received_ms < snapshot_.feedback.timestamp_ms)) {
        k_spin_unlock(&lock_, key);
        return -ESTALE;
    }
    DmRuntime &state = std::get<DmRuntime>(protocol_state_);
    const bool gap = state.has_native_position &&
                     received_ms - snapshot_.feedback.timestamp_ms > config.timing.feedback_timeout_ms;
    if (gap) {
        if (snapshot_.position_reference_valid &&
            snapshot_.reference_generation < std::numeric_limits<std::uint64_t>::max())
            ++snapshot_.reference_generation;
        snapshot_.position_reference_valid = false;
        state.accumulated_native_rad = 0.0;
    }
    if (!state.has_native_position) {
        state.has_native_position = true;
        state.accumulated_native_rad = 0.0;
        state.position_offset_rad = 0.0;
        snapshot_.position_reference_valid = true;
    }
    else if (!gap && snapshot_.position_reference_valid) {
        const double p_max = static_cast<double>(config.limits.position_max_rad);
        double delta = static_cast<double>(decoded.position_rad) - static_cast<double>(state.last_native_position_rad);
        if (delta > p_max)
            delta -= 2.0 * p_max;
        else if (delta < -p_max)
            delta += 2.0 * p_max;
        state.accumulated_native_rad += delta;
    }
    state.last_native_position_rad = decoded.position_rad;
    if (snapshot_.position_reference_valid) {
        next.position_rad = static_cast<float>(state.position_offset_rad + state.accumulated_native_rad);
        next.valid |= FeedbackPosition;
    }
    snapshot_.feedback = next;
    feedback_event_order_ = callback_order;
    snapshot_.native_mos_temperature_c = static_cast<float>(decoded.raw.mos_temperature_c);
    snapshot_.native_rotor_temperature_c = static_cast<float>(decoded.raw.rotor_temperature_c);
    snapshot_.native_temperatures_valid = true;
    snapshot_.native_position_rad = decoded.position_rad;
    snapshot_.native_position_valid = true;
    // The protocol wraps at ±PMAX (25 rad for J4310), which is not a multiple
    // of 2*pi. Extend the raw angle with a span counter so a calibrated raw
    // zero stays a continuous direction reference across any number of wraps.
    const double p_max = static_cast<double>(config.limits.position_max_rad);
    if (std::isfinite(p_max) && p_max > 0.0) {
        const double span = 2.0 * p_max;
        if (!state.native_unwrap_initialized) {
            state.native_unwrap_initialized = true;
            state.native_wrap_count = 0;
        }
        else {
            const double delta = static_cast<double>(decoded.position_rad) -
                                 static_cast<double>(state.last_native_unwrap_raw_rad);
            // raw falls from +PMAX to -PMAX when travelling upwards.
            if (delta < -0.5 * span && state.native_wrap_count < std::numeric_limits<std::int64_t>::max())
                ++state.native_wrap_count;
            else if (delta > 0.5 * span && state.native_wrap_count > std::numeric_limits<std::int64_t>::min())
                --state.native_wrap_count;
        }
        state.last_native_unwrap_raw_rad = decoded.position_rad;
        snapshot_.native_unwrapped_position_rad = static_cast<double>(decoded.position_rad) +
                                                  static_cast<double>(state.native_wrap_count) * span;
        snapshot_.native_unwrapped_position_valid = true;
        snapshot_.native_wrap_count = state.native_wrap_count;
    }
    snapshot_.native_drive_status = static_cast<std::uint32_t>(decoded.raw.status);
    snapshot_.native_drive_status_valid = true;
    if (decoded.raw.status == dm::DriveStatus::Disabled && stop_tx_done_ && stop_tx_completed_order_ != 0u &&
        callback_order > stop_tx_completed_order_ && !snapshot_.enabled_requested)
        snapshot_.stop.progress = StopProgress::DriveConfirmed;
    // A status frame that was already on the wire before our own enable reached
    // the drive still reports Disabled. Treating that as `UnexpectedDisabled`
    // disables and re-enables the drive in a loop, which is exactly the state
    // that is hard to leave after a fast reversal. Give the handshake a short
    // settling window before a disabled report is considered a lost enable.
    static constexpr std::uint64_t unexpected_disabled_grace_ms = 100;
    unexpected_disabled = snapshot_.state == MotorState::Active && decoded.raw.status == dm::DriveStatus::Disabled &&
                          (prepared_ms_ == 0u || received_ms > prepared_ms_ + unexpected_disabled_grace_ms);
    drive_fault = dm::isFaultStatus(decoded.raw.status);
    clear_generation = protocol_generation_;
    clear_confirmed = attempt_ == AttemptKind::ClearFault && attempt_tx_done_ && attempt_tx_completed_order_ != 0u &&
                      callback_order > attempt_tx_completed_order_ && decoded.raw.status == dm::DriveStatus::Disabled;
    const bool enable_confirmed = snapshot_.enabled_requested && attempt_ == AttemptKind::Enable && attempt_tx_done_ &&
                                  attempt_tx_completed_order_ != 0u && callback_order > attempt_tx_completed_order_ &&
                                  decoded.raw.status == dm::DriveStatus::Enabled;
    const auto enable_generation = protocol_generation_;
    if (!snapshot_.enabled_requested && !drive_fault)
        snapshot_.state = MotorState::Disabled;
    if (decoded.raw.status == dm::DriveStatus::Enabled && !snapshot_.enabled_requested && !stop_pending_ &&
        nowMs() >= next_retry_ms_) {
        stop_pending_ = true;
        retry_disable = true;
    }
    k_spin_unlock(&lock_, key);

    if (retry_disable)
        wakeBus();
    if (clear_confirmed)
        markFaultCleared(clear_generation);
    else if (drive_fault)
        raiseFault({FaultReason::DriveFault, -EIO, this, received_ms});
    else if (unexpected_disabled)
        raiseFault({FaultReason::UnexpectedDisabled, -EHOSTDOWN, this, received_ms});
    else if (enable_confirmed)
        markPrepared(enable_generation);
    return 0;
}

void Motor::raiseFault(const FaultInfo &fault) {
    FaultInfo record = fault;
    if (record.source_motor == nullptr)
        record.source_motor = this;
    if (record.occurred_ms == 0)
        record.occurred_ms = nowMs();
    const auto key = k_spin_lock(&lock_);
    const bool communication = record.reason == FaultReason::FeedbackExpired ||
                               record.reason == FaultReason::TransportError || record.reason == FaultReason::RxOverflow;
    const auto next_state = record.reason == FaultReason::DriveFault ? MotorState::Fault
                            : communication                          ? MotorState::Offline
                                                                     : MotorState::Disabled;
    const bool changed = snapshot_.state != next_state;
    snapshot_.last_fault = record;
    snapshot_.output_permitted = false;
    if (changed || communication) {
        if (protocol_generation_ < std::numeric_limits<std::uint64_t>::max())
            ++protocol_generation_;
        attempt_ = AttemptKind::None;
        attempt_tx_done_ = false;
        probe_sent_ = false;
        next_retry_ms_ = nowMs();
    }
    snapshot_.state = next_state;
    if (communication && snapshot_.position_reference_valid) {
        snapshot_.position_reference_valid = false;
        if (snapshot_.reference_generation < std::numeric_limits<std::uint64_t>::max())
            ++snapshot_.reference_generation;
        snapshot_.feedback.valid &= ~FeedbackPosition;
    }
    k_spin_unlock(&lock_, key);
    wakeBus();
}

} // namespace skywalker::motor
