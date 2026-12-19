#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace skywalker::buzzer {

struct ToneStep {
    std::uint16_t frequency_hz = 0; // Zero frequency or duty is a rest.
    std::uint16_t duration_ms = 0;  // Must be nonzero, including for rests.
    std::uint8_t duty_percent = 25;
};

// The player borrows both the pattern and its steps for the firmware lifetime.
struct TonePattern {
    std::span<const ToneStep> steps{};
    bool repeat = false;

    constexpr TonePattern() = default;

    template <std::size_t N>
    constexpr TonePattern(const ToneStep (&items)[N], bool looping = false) : steps(items), repeat(looping) {
    }

    template <std::size_t N>
    constexpr TonePattern(const std::array<ToneStep, N> &items, bool looping = false) : steps(items), repeat(looping) {
    }
};

enum class BuzzerSignal : std::uint8_t {
    Silent,
    Boot,
    Ready,
    Running,
    Disarmed,
    LinkLost,
    SensorFault,
    InitFault,
    EStop,
    HardwareTest
};

} // namespace skywalker::buzzer
