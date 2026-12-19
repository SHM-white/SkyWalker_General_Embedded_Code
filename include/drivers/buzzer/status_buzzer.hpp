#pragma once

#include <drivers/buzzer/buzzer_patterns.hpp>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SKYWALKER_STATUS_BUZZER) && IS_ENABLED(CONFIG_PWM) &&                                               \
    DT_NODE_EXISTS(DT_ALIAS(buzzer0)) && DT_NODE_HAS_STATUS(DT_ALIAS(buzzer0), okay)
#define SKYWALKER_STATUS_BUZZER_AVAILABLE 1
#else
#define SKYWALKER_STATUS_BUZZER_AVAILABLE 0
#endif

#if SKYWALKER_STATUS_BUZZER_AVAILABLE
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#endif

namespace skywalker::buzzer {

#if SKYWALKER_STATUS_BUZZER_AVAILABLE

// Use static storage. The worker runs for the lifetime of the firmware.
class StatusBuzzer {
public:
    static constexpr bool available = true;

    StatusBuzzer() = default;
    StatusBuzzer(const StatusBuzzer &) = delete;
    StatusBuzzer &operator=(const StatusBuzzer &) = delete;

    int start();
    // Use static patterns and step tables. Repeating a request preserves playback unless restart is set.
    int play(const TonePattern &pattern, bool restart = false);
    int setSignal(BuzzerSignal signal, bool restart = false);
    int silence();
    // Unmuting starts the latest requested pattern from its first step.
    void setMuted(bool muted);
    bool isMuted() const;
    int lastError() const;

private:
    struct Request {
        const TonePattern *pattern = &patterns::Boot;
        bool muted = false;
        std::uint32_t version = 0;
    };

    static void entry(void *self, void *, void *);
    void run();
    bool waitStepOrChange(std::uint16_t duration_ms, std::uint32_t observed_version);
    void waitForChange(std::uint32_t observed_version);
    Request snapshot() const;
    int writeSilence();
    int write(const ToneStep &step);

    const pwm_dt_spec spec_ = PWM_DT_SPEC_GET(DT_ALIAS(buzzer0));
    enum : atomic_val_t { Stopped, Starting, Started };
    atomic_t state_ = Stopped;
    atomic_t last_error_ = 0;
    mutable k_spinlock lock_{};
    Request request_{};
    k_sem changed_{};
    k_thread thread_{};
    K_KERNEL_STACK_MEMBER(stack_, CONFIG_SKYWALKER_STATUS_BUZZER_STACK_SIZE);
};

#else

class StatusBuzzer {
public:
    static constexpr bool available = false;

    StatusBuzzer() = default;
    StatusBuzzer(const StatusBuzzer &) = delete;
    StatusBuzzer &operator=(const StatusBuzzer &) = delete;

    int start() {
        return 0;
    }
    int play(const TonePattern &, bool = false) {
        return 0;
    }
    int setSignal(BuzzerSignal, bool = false) {
        return 0;
    }
    int silence() {
        return 0;
    }
    void setMuted(bool) {
    }
    bool isMuted() const {
        return false;
    }
    int lastError() const {
        return 0;
    }
};

#endif

} // namespace skywalker::buzzer
