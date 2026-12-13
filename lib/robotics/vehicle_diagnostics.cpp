#include <robotics/vehicle/diagnostics.hpp>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_output.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <zephyr/sys/printk.h>
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
#include <robotics/diagnostics/sirin_link.hpp>
#endif

namespace {
using namespace skywalker::robotics::vehicle;
const device *const diagnostic_uart = DEVICE_DT_GET(DT_ALIAS(diagnostic_uart));
struct Packet {
    std::uint16_t size = 0;
    bool wire = false;
    // Legacy extended frames use 200 bytes; compact gimbal frames use 132;
    // SirinLink wire frames can reach the 500-byte protocol maximum.
    std::uint8_t data[512]{};
};
K_MSGQ_DEFINE(control_queue, sizeof(Packet), 8, 4);
K_MSGQ_DEFINE(diagnostic_queue, sizeof(Packet), 16, 4);
K_SEM_DEFINE(tx_ready, 0, K_SEM_MAX_LIMIT);
atomic_t dropped_packets = 0;
int output_error = -EAGAIN;

// Runtime output selection. The constants in diagnostics_config.hpp are the
// power-on defaults; the host may override them over the diagnostic UART with
// ASCII lines such as "mode=vofa", "mode=log", "mode=off", "period=20".
atomic_t output_mode = ATOMIC_INIT(static_cast<atomic_val_t>(diagnostic_output));
atomic_t output_period_ms = ATOMIC_INIT(static_cast<atomic_val_t>(diagnostic_period_ms));

DiagnosticOutput currentOutput() {
    return static_cast<DiagnosticOutput>(atomic_get(&output_mode));
}
std::uint32_t currentPeriodMs() {
    return static_cast<std::uint32_t>(atomic_get(&output_period_ms));
}
bool textEnabled() {
    return currentOutput() == DiagnosticOutput::Log;
}

// STM32H723 runs with D-cache. The async UART driver rejects DMA buffers that
// are not in the nocache region, so the TX frame and the two alternating RX
// buffers live there. One TX frame is in flight at a time; the worker waits for
// UART_TX_DONE before the buffer is reused.
static_assert(!IS_ENABLED(CONFIG_DCACHE) || IS_ENABLED(CONFIG_NOCACHE_MEMORY),
              "diagnostic DMA buffers require CONFIG_NOCACHE_MEMORY when DCACHE is enabled");
alignas(32) std::uint8_t tx_buffer[512] __nocache;
alignas(32) std::uint8_t rx_buffers[2][256] __nocache;
K_SEM_DEFINE(tx_done, 0, 1);
atomic_t rx_in_use = 0;
atomic_t rx_disabled = 0;
bool async_tx = false;
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
skywalker::robotics::diagnostics::SirinLink sirin_link;
bool sendWire(const std::uint8_t *wire, std::size_t size, void *);
std::uint32_t externalMode(DiagnosticOutput mode) {
    switch (mode) {
    case DiagnosticOutput::Vofa:
        return 0;
    case DiagnosticOutput::Log:
        return 1;
    case DiagnosticOutput::Off:
        return 2;
    case DiagnosticOutput::SirinLink:
        return 3;
    }
    return 0;
}
// CONFIG diag.mode uses the external numbering 0=vofa, 1=log, 2=off, 3=sirinlink.
void applyDiagParameter(std::uint16_t index, std::uint32_t value, void *) {
    if (index == 0) {
        static constexpr DiagnosticOutput modes[] = {DiagnosticOutput::Vofa, DiagnosticOutput::Log,
                                                     DiagnosticOutput::Off, DiagnosticOutput::SirinLink};
        if (value < 4) {
            atomic_set(&output_mode, static_cast<atomic_val_t>(modes[value]));
            if (value != 3) {
                sirin_link.clearSubscriptions();
            }
        }
    } else if (index == 1 && value >= 5 && value <= 1000) {
        atomic_set(&output_period_ms, static_cast<atomic_val_t>(value));
    }
}
#endif
char command_line[96] = {};
std::size_t command_length = 0;

bool commandIs(const char *text, std::size_t length, const char *literal) {
    return std::strlen(literal) == length && std::memcmp(text, literal, length) == 0;
}
void applyCommand(const char *line, std::size_t length) {
    while (length && (line[0] == ' ' || line[0] == '\t')) {
        ++line;
        --length;
    }
    while (length && (line[length - 1] == ' ' || line[length - 1] == '\t'))
        --length;
    std::size_t equals = 0;
    while (equals < length && line[equals] != '=')
        ++equals;
    if (equals == length)
        return;
    const char *key = line;
    const std::size_t key_length = equals;
    const char *value = line + equals + 1;
    const std::size_t value_length = length - equals - 1;
    if (commandIs(key, key_length, "mode")) {
        if (commandIs(value, value_length, "vofa"))
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Vofa));
        else if (commandIs(value, value_length, "log"))
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Log));
        else if (commandIs(value, value_length, "off"))
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Off));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        else if (commandIs(value, value_length, "sirinlink"))
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::SirinLink));
#endif
        else if (commandIs(value, value_length, "default"))
            atomic_set(&output_mode, static_cast<atomic_val_t>(diagnostic_output));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        sirin_link.setParameterValue(0, externalMode(currentOutput()));
#endif
    }
    else if (commandIs(key, key_length, "period")) {
        std::uint32_t period = 0;
        bool valid = value_length > 0;
        for (std::size_t i = 0; valid && i < value_length; ++i) {
            if (value[i] < '0' || value[i] > '9') {
                valid = false;
                break;
            }
            period = period * 10 + static_cast<std::uint32_t>(value[i] - '0');
            if (period > 1000)
                valid = false;
        }
        if (valid) {
            const auto clamped = std::clamp<std::uint32_t>(period, 5, 1000);
            atomic_set(&output_period_ms, static_cast<atomic_val_t>(clamped));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
            sirin_link.setParameterValue(1, clamped);
#endif
        }
    }
}
void diagnosticEvent(const device *dev, uart_event *event, void *) {
    switch (event->type) {
    case UART_TX_DONE:
    case UART_TX_ABORTED:
        k_sem_give(&tx_done);
        break;
    case UART_RX_RDY: {
        const auto *bytes = event->data.rx.buf + event->data.rx.offset;
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        if (currentOutput() == DiagnosticOutput::SirinLink) {
            (void)sirin_link.feed(bytes, event->data.rx.len);
            break;
        }
#endif
        for (std::size_t i = 0; i < event->data.rx.len; ++i) {
            const char byte = static_cast<char>(bytes[i]);
            if (byte == '\r')
                continue;
            if (byte == '\n') {
                applyCommand(command_line, command_length);
                command_length = 0;
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
                if (currentOutput() == DiagnosticOutput::SirinLink && i + 1 < event->data.rx.len) {
                    (void)sirin_link.feed(bytes + i + 1, event->data.rx.len - (i + 1));
                    break;
                }
#endif
            }
            else if (command_length < sizeof(command_line) - 1) {
                command_line[command_length++] = byte;
            }
        }
        break;
    }
    case UART_RX_BUF_REQUEST:
        for (unsigned i = 0; i < 2; ++i) {
            if (!atomic_test_and_set_bit(&rx_in_use, i)) {
                if (uart_rx_buf_rsp(dev, rx_buffers[i], sizeof(rx_buffers[i])) < 0)
                    atomic_clear_bit(&rx_in_use, i);
                break;
            }
        }
        break;
    case UART_RX_BUF_RELEASED:
        for (unsigned i = 0; i < 2; ++i) {
            if (event->data.rx_buf.buf == rx_buffers[i])
                atomic_clear_bit(&rx_in_use, i);
        }
        break;
    case UART_RX_DISABLED:
        atomic_set(&rx_disabled, 1);
        break;
    default:
        break;
    }
}

bool enqueueWire(const std::uint8_t *bytes, std::size_t size) {
    Packet packet{};
    if (size > sizeof(packet.data)) {
        atomic_inc(&dropped_packets);
        return false;
    }
    packet.size = size;
    packet.wire = true;
    std::memcpy(packet.data, bytes, size);
    // SirinLink Response frames (kind == 1: wire[2]=0xA5, wire[3]=0x02, wire[4]=1)
    // use a dedicated priority queue so high-rate telemetry cannot starve HELLO/QOS/LIST.
    const bool is_response = size >= 5 && bytes[2] == 0xA5 && bytes[3] == 0x02 && bytes[4] == 1;
    k_msgq *queue = is_response ? &control_queue : &diagnostic_queue;
    if (k_msgq_put(queue, &packet, K_NO_WAIT) != 0) {
        atomic_inc(&dropped_packets);
        return false;
    }
    k_sem_give(&tx_ready);
    return true;
}
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
bool sendWire(const std::uint8_t *wire, std::size_t size, void *) {
    return enqueueWire(wire, size);
}
#endif

bool enqueue(const std::uint8_t *bytes, std::size_t size) {
    Packet packet{};
    if (size > sizeof(packet.data)) {
        atomic_inc(&dropped_packets);
        return false;
    }
    packet.size = size;
    std::memcpy(packet.data, bytes, size);
    if (k_msgq_put(&diagnostic_queue, &packet, K_NO_WAIT) != 0) {
        atomic_inc(&dropped_packets);
        return false;
    }
    k_sem_give(&tx_ready);
    return true;
}
int textOutput(std::uint8_t *bytes, std::size_t size, void *) {
    if (textEnabled())
        enqueue(bytes, size);
    return size;
}
std::uint8_t log_buffer[192];
LOG_OUTPUT_DEFINE(diagnostic_log_output, textOutput, log_buffer, sizeof(log_buffer));
void processLog(const log_backend *, log_msg_generic *message) {
    if (textEnabled())
        log_output_msg_process(&diagnostic_log_output, &message->log,
                               LOG_OUTPUT_FLAG_LEVEL | LOG_OUTPUT_FLAG_TIMESTAMP);
}
void droppedLog(const log_backend *, std::uint32_t count) {
    atomic_add(&dropped_packets, count);
}
void panicLog(const log_backend *) {
    // No synchronous serial writes on a failing execution thread. VOFA never
    // falls back to text; a fatal error may stop the stream entirely.
}
const log_backend_api diagnostic_backend_api{
    .process = processLog,
    .dropped = droppedLog,
    .panic = panicLog,
};
LOG_BACKEND_DEFINE(vehicle_diagnostic_backend, diagnostic_backend_api, true);

bool armRx() {
    atomic_clear(&rx_disabled);
    // Mark buffer 0 in use before uart_rx_enable(): STM32 async UART invokes
    // UART_RX_BUF_REQUEST synchronously inside uart_rx_enable(), so leaving
    // bit 0 clear causes both active and next DMA buffers to alias rx_buffers[0].
    atomic_set(&rx_in_use, BIT(0));
    const int rx = uart_rx_enable(diagnostic_uart, rx_buffers[0], sizeof(rx_buffers[0]), 1000);
    if (rx == 0 || rx == -EBUSY)
        return true;
    atomic_clear(&rx_in_use);
    atomic_set(&rx_disabled, 1);
    return false;
}

int initializeOutput() {
    output_error = device_is_ready(diagnostic_uart) ? 0 : -ENODEV;
    if (output_error != 0)
        return 0;
    // Prefer the async DMA path: uart_tx() hands the frame to the UART DMA and
    // the CPU only waits for the completion event. Drivers without the async
    // API keep the old polled path, which is acceptable on DMA-less boards.
    if (uart_callback_set(diagnostic_uart, diagnosticEvent, nullptr) == 0) {
        async_tx = true;
        (void)armRx();
    }
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
    // The engine only runs in SirinLink mode; feed() checks running().
    (void)sirin_link.start({sendWire, nullptr, applyDiagParameter});
#endif
    return 0;
}
SYS_INIT(initializeOutput, POST_KERNEL, 99);
void outputTask(void *, void *, void *) {
    Packet packet{};
    for (;;) {
        (void)k_sem_take(&tx_ready, K_MSEC(100));
        const auto mode = currentOutput();
        const bool have_packet = (k_msgq_get(&control_queue, &packet, K_NO_WAIT) == 0) ||
                                 (k_msgq_get(&diagnostic_queue, &packet, K_NO_WAIT) == 0);
        if (have_packet && output_error == 0 &&
            (packet.wire || (mode != DiagnosticOutput::Off && mode != DiagnosticOutput::SirinLink))) {
            if (async_tx) {
                k_sem_reset(&tx_done);
                std::memcpy(tx_buffer, packet.data, packet.size);
                const int started = uart_tx(diagnostic_uart, tx_buffer, packet.size, SYS_FOREVER_US);
                if (started == 0) {
                    if (k_sem_take(&tx_done, K_MSEC(250)) != 0) {
                        (void)uart_tx_abort(diagnostic_uart);
                        (void)k_sem_take(&tx_done, K_MSEC(50));
                        atomic_inc(&dropped_packets);
                    }
                }
                else if (started == -ENOSYS || started == -ENOTSUP) {
                    async_tx = false;
                }
                else {
                    atomic_inc(&dropped_packets);
                }
            }
            else {
                for (unsigned i = 0; i < packet.size; ++i)
                    uart_poll_out(diagnostic_uart, packet.data[i]);
            }
        }
        if (atomic_get(&rx_disabled) != 0) {
            (void)armRx();
        }
    }
}
K_THREAD_DEFINE(diagnostic_worker, 2048, outputTask, nullptr, nullptr, nullptr, 12, 0, 0);

template <typename... Args> void textLine(const char *format, Args... args) {
    if (!textEnabled())
        return;
    char line[192];
    const int length = snprintk(line, sizeof(line), format, args...);
    if (length > 0)
        enqueue(reinterpret_cast<const std::uint8_t *>(line), std::min<std::size_t>(length, sizeof(line) - 1));
}
} // namespace

namespace skywalker::robotics::vehicle {
int Diagnostics::start(const char *application, const char *role, const char *limits) {
    application_ = application;
    textLine("app=%s role=%s source=%s protocol=4\n", application, role, SKYWALKER_SOURCE_VERSION);
    textLine("hardware=%s calibration=%s uart=%s baud=%u\n", hardware_revision, calibration_revision,
             diagnostic_uart->name, diagnostic_baudrate);
    textLine("%s", "resources: diagnostic=UART7/PE8-TX,PE7-RX; remote=UART5/PD2; see installed overlays\n");
    textLine("limits=%s\n", limits);
    event("diagnostic", output_error);
    if (layout_ == DiagnosticLayout::GimbalResponse)
        (void)gimbalResponse({.error = output_error});
    else
        status({.reason = output_error ? DiagnosticReason::InitFailed : DiagnosticReason::Boot, .error = output_error});
    return output_error;
}
void Diagnostics::event(const char *step, int result) {
    if (result < 0 && !first_error_)
        first_error_ = result;
    textLine("%s t=%u step=%s result=%d\n", application_, std::uint32_t(k_uptime_get()), step, result);
}
void Diagnostics::status(const DiagnosticStatus &sample) {
    if (layout_ != DiagnosticLayout::Legacy)
        return;
    const auto now = static_cast<std::uint64_t>(k_uptime_get());
    const auto mode = currentOutput();
    if (mode == DiagnosticOutput::Off || mode == DiagnosticOutput::SirinLink)
        return;
    const bool changed = sample.reason != last_reason_;
    if (changed) {
        textLine("%s t=%u reason=%u previous=%u duration_ms=%u seq=%u\n", application_, std::uint32_t(now),
                 unsigned(sample.reason), unsigned(last_reason_), std::uint32_t(now - transition_ms_), sequence_);
        last_reason_ = sample.reason;
        transition_ms_ = now;
    }
    if (now < next_sample_ms_)
        return;
    next_sample_ms_ = now + currentPeriodMs();
    ++sequence_;
    const auto dropped = static_cast<std::uint32_t>(atomic_get(&dropped_packets));
    if (mode == DiagnosticOutput::Vofa) {
        const auto time = static_cast<std::uint32_t>(now);
        const float values[] = {1,
                                float(sequence_ & 0xffff),
                                float(sequence_ >> 16),
                                float(time & 0xffff),
                                float(time >> 16),
                                float(unsigned(sample.reason)),
                                float(sample.valid),
                                float(sample.enabled),
                                sample.target,
                                sample.valid ? sample.feedback : std::numeric_limits<float>::quiet_NaN(),
                                sample.age_ms == UINT32_MAX ? -1.0f : float(sample.age_ms),
                                sample.dt_us,
                                sample.effort,
                                sample.detail,
                                float(sample.error ? sample.error : first_error_),
                                float(dropped & 0xffff),
                                float(dropped >> 16),
                                sample.extra0,
                                sample.extra1};
        std::uint8_t bytes[sizeof(values) + sizeof(sample.extension) + 4];
        static_assert(sizeof(float) == 4);
        static_assert(sizeof(bytes) <= sizeof(Packet{}.data));
        for (unsigned i = 0; i < ARRAY_SIZE(values); ++i) {
            std::uint32_t bits;
            std::memcpy(&bits, &values[i], sizeof(bits));
            sys_put_le32(bits, bytes + 4 * i);
        }
        std::size_t size = sizeof(values);
        if (sample.extended) {
            for (const float value : sample.extension) {
                std::uint32_t bits;
                std::memcpy(&bits, &value, sizeof(bits));
                sys_put_le32(bits, bytes + size);
                size += sizeof(float);
            }
        }
        sys_put_le32(0x7f800000, bytes + size);
        enqueue(bytes, size + 4);
    }
    else if (changed || now >= next_log_ms_) {
        next_log_ms_ = now + 1000;
        textLine("%s t=%u seq=%u reason=%u valid=%u enabled=%u age_ms=%u error=%d dropped=%u\n", application_,
                 std::uint32_t(now), sequence_, unsigned(sample.reason), sample.valid, sample.enabled, sample.age_ms,
                 sample.error ? sample.error : first_error_, dropped);
        textLine("target=%f feedback=%f effort=%f dt_us=%f detail=%f extra=%f,%f\n", double(sample.target),
                 sample.valid ? double(sample.feedback) : double(NAN), double(sample.effort), double(sample.dt_us),
                 double(sample.detail), double(sample.extra0), double(sample.extra1));
        if (sample.extended)
            for (std::size_t i = 0; i < sample.extension.size(); i += 3)
                textLine("diag I%u=%f I%u=%f I%u=%f\n", unsigned(19 + i), double(sample.extension[i]), unsigned(20 + i),
                         double(sample.extension[i + 1]), unsigned(21 + i), double(sample.extension[i + 2]));
    }
}

bool Diagnostics::gimbalResponse(const GimbalResponseStatus &sample) {
    if (layout_ != DiagnosticLayout::GimbalResponse)
        return false;
    const auto now = static_cast<std::uint64_t>(k_uptime_get());
    const auto mode = currentOutput();
    if (mode == DiagnosticOutput::Off || mode == DiagnosticOutput::SirinLink)
        return false;
    if (now < next_sample_ms_)
        return false;
    if (mode == DiagnosticOutput::Log) {
        if (now < next_log_ms_)
            return false;
        next_log_ms_ = now + 1000;
    }
    next_sample_ms_ = now + currentPeriodMs();
    ++sequence_;
    const auto time = static_cast<std::uint32_t>(sample.time_ms == UINT64_MAX ? now : sample.time_ms);
    const auto dropped = static_cast<std::uint32_t>(atomic_get(&dropped_packets));
    std::array<float, 32> values{};
    values[0] = gimbal_response_schema;
    values[1] = float(sequence_ & 0xffff);
    values[2] = float(sequence_ >> 16);
    values[3] = float(time & 0xffff);
    values[4] = float(time >> 16);
    values[5] = float(dropped & 0xffff);
    values[6] = float(dropped >> 16);
    values[7] = float(sample.state);
    values[8] = float(sample.error);
    std::copy(sample.signals.begin(), sample.signals.end(), values.begin() + 9);
    values[30] = sample.max_dt_us;
    values[31] = float(sample.events);
    if (mode == DiagnosticOutput::Vofa) {
        std::uint8_t bytes[32 * sizeof(float) + 4];
        static_assert(sizeof(float) == 4);
        static_assert(sizeof(bytes) == 132 && sizeof(bytes) <= sizeof(Packet{}.data));
        for (std::size_t i = 0; i < values.size(); ++i) {
            std::uint32_t bits;
            std::memcpy(&bits, &values[i], sizeof(bits));
            sys_put_le32(bits, bytes + sizeof(float) * i);
        }
        sys_put_le32(0x7f800000, bytes + sizeof(float) * values.size());
        return enqueue(bytes, sizeof(bytes));
    }
    else {
        for (std::size_t i = 0; i + 2 < values.size(); i += 3)
            textLine("gimbal I%u=%f I%u=%f I%u=%f\n", unsigned(i), double(values[i]), unsigned(i + 1),
                     double(values[i + 1]), unsigned(i + 2), double(values[i + 2]));
        textLine("gimbal I30=%f I31=%f\n", double(values[30]), double(values[31]));
        return true;
    }
}
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, float value,
                          std::uint64_t sample_time_us, bool valid) {
    sirin_link.publish(variable, value, sample_time_us, valid);
}
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, std::int32_t value,
                          std::uint64_t sample_time_us, bool valid) {
    sirin_link.publish(variable, value, sample_time_us, valid);
}
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, std::uint32_t value,
                          std::uint64_t sample_time_us, bool valid) {
    sirin_link.publish(variable, value, sample_time_us, valid);
}
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, bool value,
                          std::uint64_t sample_time_us, bool valid) {
    sirin_link.publish(variable, value, sample_time_us, valid);
}
std::uint32_t Diagnostics::linkRxErrors() const {
    return sirin_link.rxErrors();
}
std::uint32_t Diagnostics::linkTxDrops() const {
    return sirin_link.txDrops();
}
#endif

} // namespace skywalker::robotics::vehicle
