#pragma once

#include <drivers/buzzer/buzzer_pattern.hpp>

namespace skywalker::buzzer::patterns {

inline constexpr std::array<ToneStep, 1> silent_steps{{{0, 1000, 0}}};
inline constexpr TonePattern Silent{silent_steps, false};

inline constexpr std::array<ToneStep, 6> boot_steps{{
    {2700, 70}, {0, 30}, {3300, 70}, {0, 30}, {4000, 90}, {0, 10},
}};
inline constexpr TonePattern Boot{boot_steps, false};

inline constexpr std::array<ToneStep, 4> ready_steps{{{3500, 70}, {0, 50}, {4000, 100}, {0, 10}}};
inline constexpr TonePattern Ready{ready_steps, false};

inline constexpr TonePattern Running{silent_steps, false};

inline constexpr std::array<ToneStep, 2> disarmed_steps{{{2400, 60, 10}, {0, 10}}};
inline constexpr TonePattern Disarmed{disarmed_steps, false};

inline constexpr std::array<ToneStep, 4> link_lost_steps{{{3200, 90}, {0, 90}, {3200, 90}, {0, 2730}}};
inline constexpr TonePattern LinkLost{link_lost_steps, true};

inline constexpr std::array<ToneStep, 6> sensor_fault_steps{{
    {2800, 80}, {0, 80}, {2800, 80}, {0, 80}, {2800, 80}, {0, 2600},
}};
inline constexpr TonePattern SensorFault{sensor_fault_steps, true};

inline constexpr std::array<ToneStep, 6> init_fault_steps{{
    {3800, 160}, {2200, 160}, {0, 120}, {3800, 160}, {2200, 160}, {0, 1440},
}};
inline constexpr TonePattern InitFault{init_fault_steps, true};

inline constexpr std::array<ToneStep, 4> estop_steps{{{4000, 120}, {0, 80}, {4000, 120}, {0, 880}}};
inline constexpr TonePattern EStop{estop_steps, true};

inline constexpr std::array<ToneStep, 4> hardware_test_steps{{{2000, 200}, {2800, 200}, {3500, 200}, {4000, 200}}};
inline constexpr TonePattern HardwareTest{hardware_test_steps, false};

inline constexpr const TonePattern &forSignal(BuzzerSignal signal) noexcept {
    switch (signal) {
    case BuzzerSignal::Silent:
        return Silent;
    case BuzzerSignal::Boot:
        return Boot;
    case BuzzerSignal::Ready:
        return Ready;
    case BuzzerSignal::Running:
        return Running;
    case BuzzerSignal::Disarmed:
        return Disarmed;
    case BuzzerSignal::LinkLost:
        return LinkLost;
    case BuzzerSignal::SensorFault:
        return SensorFault;
    case BuzzerSignal::InitFault:
        return InitFault;
    case BuzzerSignal::EStop:
        return EStop;
    case BuzzerSignal::HardwareTest:
        return HardwareTest;
    }
    return Silent;
}

} // namespace skywalker::buzzer::patterns
