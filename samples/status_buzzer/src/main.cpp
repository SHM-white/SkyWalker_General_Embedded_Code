#include <drivers/buzzer/status_buzzer.hpp>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

using namespace skywalker::buzzer;

namespace {

StatusBuzzer status_buzzer;

void demonstrate(BuzzerSignal signal, const char *label, int duration_ms) {
    printk("status_buzzer: %s\n", label);
    (void)status_buzzer.setSignal(signal, true);
    k_sleep(K_MSEC(duration_ms));
}

} // namespace

int main() {
    if constexpr (!StatusBuzzer::available) {
        printk("status_buzzer: check CONFIG_SKYWALKER_STATUS_BUZZER, CONFIG_PWM and the buzzer0 alias\n");
        return 0;
    }

    // Suppress the automatic Boot chime so the sweep is the first sound.
    status_buzzer.setMuted(true);
    const int error = status_buzzer.start();
    printk("status_buzzer: start=%d\n", error);
    if (error < 0)
        return error;

    for (;;) {
        printk("status_buzzer: HardwareTest (2000/2800/3500/4000 Hz, 200 ms each)\n");
        (void)status_buzzer.setSignal(BuzzerSignal::HardwareTest, true);
        status_buzzer.setMuted(false);
        k_sleep(K_MSEC(1800));

        demonstrate(BuzzerSignal::Boot, "Boot (ascending chime)", 1200);
        demonstrate(BuzzerSignal::Ready, "Ready (two tones)", 1200);
        demonstrate(BuzzerSignal::Disarmed, "Disarmed (soft blip)", 1200);
        demonstrate(BuzzerSignal::LinkLost, "LinkLost (double beep every 3 s)", 5000);
        demonstrate(BuzzerSignal::SensorFault, "SensorFault (triple beep every 3 s)", 5000);
        demonstrate(BuzzerSignal::InitFault, "InitFault (high-low pairs every 2.2 s)", 4000);
        demonstrate(BuzzerSignal::EStop, "EStop (rapid double beep every 1.2 s)", 3200);

        printk("status_buzzer: silence\n");
        (void)status_buzzer.silence();
        k_sleep(K_SECONDS(2));
    }
}
