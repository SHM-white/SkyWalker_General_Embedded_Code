#include <robotics/vehicle/diagnostics.hpp>
#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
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
    std::array<std::uint8_t, 512> data{};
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
alignas(32) std::array<std::uint8_t, 512> tx_buffer __nocache;
alignas(32) std::array<std::array<std::uint8_t, 256>, 2> rx_buffers __nocache;
K_SEM_DEFINE(tx_done, 0, 1);
atomic_t tx_result = 0; // 0 = pending, 1 = done, 2 = aborted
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
        static constexpr std::array modes{DiagnosticOutput::Vofa, DiagnosticOutput::Log, DiagnosticOutput::Off,
                                          DiagnosticOutput::SirinLink};
        if (value < modes.size()) {
            atomic_set(&output_mode, static_cast<atomic_val_t>(modes[value]));
            if (value != 3) {
                sirin_link.clearSubscriptions();
            }
        }
    }
    else if (index == 1 && value >= 5 && value <= 1000) {
        atomic_set(&output_period_ms, static_cast<atomic_val_t>(value));
    }
}
#endif
std::array<char, 96> command_line{};
std::size_t command_length = 0;

std::string_view trimWhitespace(std::string_view text) {
    const auto first = text.find_first_not_of(" \t");
    if (first == std::string_view::npos)
        return {};
    return text.substr(first, text.find_last_not_of(" \t") - first + 1);
}

std::optional<std::uint32_t> parseUint32(std::string_view text) {
    if (text.empty())
        return std::nullopt;
    std::uint32_t value = 0;
    for (const char ch : text) {
        if (ch < '0' || ch > '9')
            return std::nullopt;
        const auto digit = static_cast<std::uint32_t>(ch - '0');
        if (value > (UINT32_MAX - digit) / 10)
            return std::nullopt;
        value = value * 10 + digit;
    }
    return value;
}

void applyCommand(std::string_view line) {
    // Only the outside of a command may be padded. Spaces next to '=' are significant.
    line = trimWhitespace(line);
    const auto equals = line.find('=');
    if (equals == std::string_view::npos)
        return;
    const auto key = line.substr(0, equals);
    const auto value = line.substr(equals + 1);
    if (key == "mode") {
        if (value == "vofa")
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Vofa));
        else if (value == "log")
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Log));
        else if (value == "off")
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::Off));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        else if (value == "sirinlink")
            atomic_set(&output_mode, static_cast<atomic_val_t>(DiagnosticOutput::SirinLink));
#endif
        else if (value == "default")
            atomic_set(&output_mode, static_cast<atomic_val_t>(diagnostic_output));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        sirin_link.setParameterValue(0, externalMode(currentOutput()));
#endif
    }
    else if (key == "period") {
        const auto period = parseUint32(value);
        if (!period || *period > 1000)
            return;
        const auto clamped = std::max<std::uint32_t>(*period, 5);
        atomic_set(&output_period_ms, static_cast<atomic_val_t>(clamped));
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        sirin_link.setParameterValue(1, clamped);
#endif
    }
}

void diagnosticEvent(const device *dev, uart_event *event, void *) {
    switch (event->type) {
    case UART_TX_DONE:
        atomic_set(&tx_result, 1);
        k_sem_give(&tx_done);
        break;
    case UART_TX_ABORTED:
        atomic_set(&tx_result, 2);
        k_sem_give(&tx_done);
        break;
    case UART_RX_RDY: {
        const auto &rx = event->data.rx;
        const std::span<const std::uint8_t> bytes{rx.buf + rx.offset, rx.len};
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        if (currentOutput() == DiagnosticOutput::SirinLink) {
            (void)sirin_link.feed(bytes.data(), bytes.size());
            break;
        }
#endif
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            const char byte = static_cast<char>(bytes[i]);
            if (byte == '\r')
                continue;
            if (byte == '\n') {
                applyCommand({command_line.data(), command_length});
                command_length = 0;
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
                if (currentOutput() == DiagnosticOutput::SirinLink && i + 1 < bytes.size()) {
                    const auto remaining = bytes.subspan(i + 1);
                    (void)sirin_link.feed(remaining.data(), remaining.size());
                    break;
                }
#endif
            }
            else if (command_length < command_line.size() - 1) {
                command_line[command_length++] = byte;
            }
        }
        break;
    }
    case UART_RX_BUF_REQUEST:
        for (std::size_t i = 0; i < rx_buffers.size(); ++i) {
            if (!atomic_test_and_set_bit(&rx_in_use, i)) {
                if (uart_rx_buf_rsp(dev, rx_buffers[i].data(), rx_buffers[i].size()) < 0)
                    atomic_clear_bit(&rx_in_use, i);
                break;
            }
        }
        break;
    case UART_RX_BUF_RELEASED:
        for (std::size_t i = 0; i < rx_buffers.size(); ++i) {
            if (event->data.rx_buf.buf == rx_buffers[i].data())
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

bool enqueuePacket(const Packet &packet) {
    // SirinLink V2 responses use the priority queue so telemetry cannot starve HELLO/QOS/LIST.
    const auto &bytes = packet.data;
    const bool is_response = packet.wire && packet.size >= 5 && bytes[2] == 0xA5 && bytes[3] == 0x02 && bytes[4] == 1;
    k_msgq *queue = is_response ? &control_queue : &diagnostic_queue;
    if (k_msgq_put(queue, &packet, K_NO_WAIT) != 0) {
        atomic_inc(&dropped_packets);
        return false;
    }
    k_sem_give(&tx_ready);
    return true;
}

bool enqueue(std::span<const std::uint8_t> bytes, bool wire = false) {
    Packet packet{};
    if (bytes.size() > packet.data.size()) {
        atomic_inc(&dropped_packets);
        return false;
    }
    packet.size = static_cast<std::uint16_t>(bytes.size());
    packet.wire = wire;
    std::copy(bytes.begin(), bytes.end(), packet.data.begin());
    return enqueuePacket(packet);
}

#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
bool sendWire(const std::uint8_t *wire, std::size_t size, void *) {
    return enqueue({wire, size}, true);
}
#endif

void encodeFloatLe(std::span<std::uint8_t> dst, float value) {
    static_assert(sizeof(float) == 4);
    sys_put_le32(std::bit_cast<std::uint32_t>(value), dst.data());
}

template <std::size_t N, std::size_t Extra = 0>
Packet encodeVofaFrame(const std::array<float, N> &values, const std::array<float, Extra> &extension = {},
                       bool extended = false) {
    static_assert((N + Extra + 1) * sizeof(float) <= Packet{}.data.size());
    Packet packet{};
    std::span<std::uint8_t> dst{packet.data};
    for (const float value : values) {
        encodeFloatLe(dst, value);
        dst = dst.subspan(sizeof(float));
    }
    if (extended) {
        for (const float value : extension) {
            encodeFloatLe(dst, value);
            dst = dst.subspan(sizeof(float));
        }
    }
    sys_put_le32(0x7f800000, dst.data());
    packet.size = static_cast<std::uint16_t>((N + (extended ? Extra : 0) + 1) * sizeof(float));
    return packet;
}

int textOutput(std::uint8_t *bytes, std::size_t size, void *) {
    if (textEnabled())
        enqueue({bytes, size});
    return static_cast<int>(size);
}
std::array<std::uint8_t, 192> log_buffer;
LOG_OUTPUT_DEFINE(diagnostic_log_output, textOutput, log_buffer.data(), log_buffer.size());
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
    const int rx = uart_rx_enable(diagnostic_uart, rx_buffers[0].data(), rx_buffers[0].size(), 1000);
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
                atomic_set(&tx_result, 0);
                k_sem_reset(&tx_done);
                std::copy_n(packet.data.begin(), packet.size, tx_buffer.begin());
                const int started = uart_tx(diagnostic_uart, tx_buffer.data(), packet.size, SYS_FOREVER_US);
                if (started == 0) {
                    const bool timed_out = k_sem_take(&tx_done, K_MSEC(250)) != 0;
                    if (timed_out) {
                        (void)uart_tx_abort(diagnostic_uart);
                        (void)k_sem_take(&tx_done, K_MSEC(50));
                    }
                    const bool aborted = timed_out || atomic_get(&tx_result) == 2;
                    if (aborted) {
                        atomic_inc(&dropped_packets);
                    }
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
                    if (packet.wire) {
                        if (aborted) {
                            sirin_link.reportTxUartAbort();
                        } else {
                            sirin_link.reportTxCompleted();
                        }
                    }
#endif
                } else if (started == -ENOSYS || started == -ENOTSUP) {
                    async_tx = false;
                } else {
                    atomic_inc(&dropped_packets);
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
                    if (packet.wire) {
                        sirin_link.reportTxUartError();
                    }
#endif
                }
            }
            // Include the packet that first triggered the fallback to polling.
            if (!async_tx) {
                for (unsigned i = 0; i < packet.size; ++i)
                    uart_poll_out(diagnostic_uart, packet.data[i]);
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
                if (packet.wire) {
                    sirin_link.reportTxCompleted();
                }
#endif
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
    std::array<char, 192> line;
    const int length = snprintk(line.data(), line.size(), format, args...);
    if (length > 0) {
        const auto size = std::min<std::size_t>(length, line.size() - 1);
        enqueue({reinterpret_cast<const std::uint8_t *>(line.data()), size});
    }
}
} // namespace

namespace skywalker::robotics::vehicle {
int Diagnostics::start(const char *application, const char *role, const char *limits) {
    application_ = application;
    textLine("app=%s role=%s vehicle=%s source=%s protocol=4\n", application, role, vehicle_name,
             SKYWALKER_SOURCE_VERSION);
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
        const std::array<float, 19> values{
            1,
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
            sample.extra1
        };
        enqueuePacket(encodeVofaFrame(values, sample.extension, sample.extended));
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
        static_assert((values.size() + 1) * sizeof(float) == 132);
        return enqueuePacket(encodeVofaFrame(values));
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
std::uint32_t Diagnostics::linkTxQueueDrops() const {
    return sirin_link.txQueueDrops();
}
std::uint32_t Diagnostics::linkUartTxErrors() const {
    return sirin_link.uartTxErrors();
}
std::uint32_t Diagnostics::linkUartTxAborts() const {
    return sirin_link.uartTxAborts();
}
std::uint32_t Diagnostics::linkUartTxCompleted() const {
    return sirin_link.uartTxCompleted();
}
#endif

} // namespace skywalker::robotics::vehicle
