#pragma once

#include <cstdint>
#include <drivers/buzzer/status_buzzer.hpp>
#include <drivers/led/status_led.hpp>
#include <robotics/vehicle/led_status.hpp>
#include <zephyr/kernel.h>

namespace skywalker::robotics::vehicle {

inline constexpr buzzer::BuzzerSignal statusBuzzerFor(DiagnosticReason reason, bool active, bool emergency_stop = false,
                                                      int execution_error = 0) noexcept {
    using buzzer::BuzzerSignal;
    if (emergency_stop)
        return BuzzerSignal::EStop;
    if (execution_error < 0)
        return BuzzerSignal::InitFault;
    switch (reason) {
    case DiagnosticReason::InitFailed:
    case DiagnosticReason::Configuration:
    case DiagnosticReason::TransportError:
        return BuzzerSignal::InitFault;
    case DiagnosticReason::RemoteStale:
    case DiagnosticReason::PeerStale:
        return BuzzerSignal::LinkLost;
    case DiagnosticReason::FeedbackStale:
    case DiagnosticReason::ImuStale:
    case DiagnosticReason::CycleInvalid:
        return BuzzerSignal::SensorFault;
    case DiagnosticReason::Ready:
        return active ? BuzzerSignal::Running : BuzzerSignal::Ready;
    case DiagnosticReason::Disarmed:
    case DiagnosticReason::Permission:
        return BuzzerSignal::Disarmed;
    case DiagnosticReason::Boot:
        return BuzzerSignal::Boot;
    default:
        return BuzzerSignal::Silent;
    }
}

// Keep in static storage and call update periodically from the diagnostics owner.
class BoardIndicator {
public:
    BoardIndicator() = default;
    BoardIndicator(const BoardIndicator &) = delete;
    BoardIndicator &operator=(const BoardIndicator &) = delete;

    void start(Diagnostics &diagnostics) {
        const int led_err = led_.start();
        const int buzzer_err = buzzer_.start();
        if constexpr (led::StatusLed::available)
            diagnostics.event("status_led", led_err);
        if constexpr (buzzer::StatusBuzzer::available)
            diagnostics.event("status_buzzer", buzzer_err);
        (void)led_.setStatus(led::LedStatus::Initializing);
        boot_chime_until_ms_ = static_cast<std::uint64_t>(k_uptime_get()) + kBootChimeGraceMs;
    }

    void update(DiagnosticReason reason, bool active, bool emergency_stop = false, int execution_error = 0) {
        (void)led_.setStatus(statusLedFor(reason, active, emergency_stop, execution_error));
        const auto signal = statusBuzzerFor(reason, active, emergency_stop, execution_error);
        if (signal == buzzer::BuzzerSignal::EStop || signal == buzzer::BuzzerSignal::InitFault ||
            static_cast<std::uint64_t>(k_uptime_get()) >= boot_chime_until_ms_)
            (void)buzzer_.setSignal(signal);
    }

    void setBuzzerMuted(bool muted) {
        buzzer_.setMuted(muted);
    }

    bool isBuzzerMuted() const {
        return buzzer_.isMuted();
    }

    led::StatusLed &led() {
        return led_;
    }

    buzzer::StatusBuzzer &buzzer() {
        return buzzer_;
    }

private:
    static constexpr std::uint64_t kBootChimeGraceMs = 450;
    led::StatusLed led_{};
    buzzer::StatusBuzzer buzzer_{};
    std::uint64_t boot_chime_until_ms_ = 0;
};

} // namespace skywalker::robotics::vehicle
