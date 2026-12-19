#include <drivers/buzzer/status_buzzer.hpp>

#if SKYWALKER_STATUS_BUZZER_AVAILABLE

#include <algorithm>
#include <errno.h>

namespace skywalker::buzzer {

int StatusBuzzer::start() {
    if (!pwm_is_ready_dt(&spec_))
        return -ENODEV;
    if (!atomic_cas(&state_, Stopped, Starting))
        return -EALREADY;

    const int error = writeSilence();
    atomic_set(&last_error_, error);
    if (error < 0) {
        atomic_set(&state_, Stopped);
        return error;
    }

    // Publish the initial Boot request only once the wakeup semaphore is usable.
    k_sem_init(&changed_, 0, 1);
    atomic_set(&state_, Started);
    k_thread_create(&thread_, stack_, K_KERNEL_STACK_SIZEOF(stack_), entry, this, nullptr, nullptr,
                    CONFIG_SKYWALKER_STATUS_BUZZER_PRIORITY, 0, K_NO_WAIT);
    return 0;
}

int StatusBuzzer::play(const TonePattern &pattern, bool restart) {
    if (pattern.steps.empty())
        return -EINVAL;
    for (const auto &step : pattern.steps) {
        if (step.duration_ms == 0)
            return -EINVAL;
    }
    if (atomic_get(&state_) != Started)
        return -EAGAIN;

    const auto key = k_spin_lock(&lock_);
    const bool changed = request_.pattern != &pattern || restart;
    if (changed) {
        request_.pattern = &pattern;
        ++request_.version;
    }
    k_spin_unlock(&lock_, key);
    if (changed)
        k_sem_give(&changed_);
    return 0;
}

int StatusBuzzer::setSignal(BuzzerSignal signal, bool restart) {
    return play(patterns::forSignal(signal), restart);
}

int StatusBuzzer::silence() {
    return play(patterns::Silent);
}

void StatusBuzzer::setMuted(bool muted) {
    const auto key = k_spin_lock(&lock_);
    const bool changed = request_.muted != muted;
    if (changed) {
        request_.muted = muted;
        ++request_.version;
    }
    k_spin_unlock(&lock_, key);
    if (changed && atomic_get(&state_) == Started)
        k_sem_give(&changed_);
}

bool StatusBuzzer::isMuted() const {
    return snapshot().muted;
}

int StatusBuzzer::lastError() const {
    return atomic_get(&last_error_);
}

StatusBuzzer::Request StatusBuzzer::snapshot() const {
    const auto key = k_spin_lock(&lock_);
    const auto value = request_;
    k_spin_unlock(&lock_, key);
    return value;
}

int StatusBuzzer::writeSilence() {
    return pwm_set_dt(&spec_, spec_.period, 0);
}

int StatusBuzzer::write(const ToneStep &step) {
    if (step.frequency_hz == 0 || step.duty_percent == 0)
        return writeSilence();

    const auto freq = std::clamp<unsigned>(step.frequency_hz, 200, 12000);
    const auto duty = std::clamp<unsigned>(step.duty_percent, 1, 50);
    const auto period_ns = 1'000'000'000ULL / freq;
    const auto pulse_ns = (period_ns * duty) / 100ULL;
    return pwm_set_dt(&spec_, static_cast<std::uint32_t>(period_ns), static_cast<std::uint32_t>(pulse_ns));
}

void StatusBuzzer::entry(void *self, void *, void *) {
    static_cast<StatusBuzzer *>(self)->run();
}

bool StatusBuzzer::waitStepOrChange(std::uint16_t duration_ms, std::uint32_t observed_version) {
    const std::int64_t deadline = k_uptime_get() + duration_ms;
    for (;;) {
        const std::int64_t now = k_uptime_get();
        if (now >= deadline)
            return false;
        if (k_sem_take(&changed_, K_MSEC(deadline - now)) != 0)
            return false;
        if (snapshot().version != observed_version)
            return true;
    }
}

void StatusBuzzer::waitForChange(std::uint32_t observed_version) {
    while (snapshot().version == observed_version)
        (void)k_sem_take(&changed_, K_FOREVER);
}

void StatusBuzzer::run() {
    for (;;) {
        const auto request = snapshot();
        const std::uint32_t version = request.version;
        if (request.muted) {
            atomic_set(&last_error_, writeSilence());
            waitForChange(version);
            continue;
        }

        const auto &pattern = *request.pattern;
        std::size_t index = 0;
        for (;;) {
            const auto &step = pattern.steps[index];
            atomic_set(&last_error_, write(step));
            if (waitStepOrChange(step.duration_ms, version))
                break;
            if (++index < pattern.steps.size())
                continue;
            if (!pattern.repeat) {
                // The final step may be audible. Stop PWM before sleeping indefinitely.
                atomic_set(&last_error_, writeSilence());
                waitForChange(version);
                break;
            }
            index = 0;
        }
    }
}

} // namespace skywalker::buzzer

#endif // SKYWALKER_STATUS_BUZZER_AVAILABLE
