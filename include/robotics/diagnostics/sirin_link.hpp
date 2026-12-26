#pragma once

#include <cstddef>
#include <cstdint>
#include <zephyr/kernel.h>

#include "robotics/diagnostics/sirin_link_catalog.hpp"
#include "robotics/diagnostics/sirin_link_protocol.hpp"

namespace skywalker::robotics::diagnostics {

class SirinLink {
public:
    // Called by the worker with a complete wire frame, including delimiters.
    // The callback must be thread-safe and consume or copy the bytes before returning.
    using Send = bool (*)(const std::uint8_t *wire, std::size_t size, void *context);
    // Called by the worker for each item after the full WRITE batch is committed.
    using Apply = void (*)(std::uint16_t index, std::uint32_t value, void *context);
    struct Config {
        Send send = nullptr;
        void *context = nullptr;
        Apply apply = nullptr;
    };

    SirinLink() = default;
    SirinLink(const SirinLink &) = delete;
    SirinLink &operator=(const SirinLink &) = delete;

    // Start from thread context. The sole running instance must outlive its worker.
    int start(const Config &config);
    // ISR-safe. A chunk that does not fit is dropped in full.
    bool feed(const std::uint8_t *data, std::size_t size);
    bool running() const;
    std::uint32_t receivedFrames() const;
    std::uint32_t rxErrors() const;
    std::uint32_t txFrames() const;
    std::uint32_t txDrops() const;
    std::uint32_t txQueueDrops() const;
    std::uint32_t uartTxErrors() const;
    std::uint32_t uartTxAborts() const;
    std::uint32_t uartTxCompleted() const;

    // ISR-safe. Report one UART outcome per enqueued wire frame.
    void reportTxCompleted();
    void reportTxUartError();
    void reportTxUartAbort();

    // Call from the SirinLink worker, such as from the apply callback.
    void clearSubscriptions();
    void publish(Variable variable, float value, std::uint64_t sample_time_us, bool valid = true);
    void publish(Variable variable, std::int32_t value, std::uint64_t sample_time_us, bool valid = true);
    void publish(Variable variable, std::uint32_t value, std::uint64_t sample_time_us, bool valid = true);
    void publish(Variable variable, bool value, std::uint64_t sample_time_us, bool valid = true);
    // Keep a CONFIG parameter value in sync with an out-of-band change (e.g. the
    // ASCII mode= command). Does not invoke the apply callback.
    void setParameterValue(std::uint16_t index, std::uint32_t value);

private:
    static constexpr std::size_t kRxCapacity = 512;
    static constexpr std::size_t kCacheSize = 4;
    static constexpr std::size_t kParameterCount = 2;
    static constexpr std::size_t kVariableCount =
        static_cast<std::size_t>(Variable::Count);

    struct Sample {
        std::uint64_t sample_time_us = 0;
        std::uint32_t bits = 0;
        std::uint32_t sequence = 0;
        bool valid = false;
    };

    struct Subscription {
        std::uint64_t next_due_us = 0;
        std::uint32_t remainder = 0; // Fractional microseconds in units of 1 / rate_hz.
        std::uint16_t index = 0;
        std::uint16_t rate_hz = 0;
        bool active = false;
    };

    struct CacheEntry {
        std::uint8_t service = 0;
        std::uint8_t message = 0;
        std::uint32_t sequence = 0;
        std::uint32_t fingerprint = 0;
        std::uint32_t timestamp = 0;
        std::size_t wire_size = 0;
        std::uint8_t wire[kMaxWire]{};
    };

    static void threadEntry(void *self, void *, void *);
    void run();
    std::size_t readRx(std::uint8_t *data, std::size_t capacity);
    void handleRequest(const Header &request, const std::uint8_t *payload);
    Status handleSystem(const Header &request, const std::uint8_t *payload,
                        std::uint8_t *body, std::size_t &body_size);
    Status handleSource(const Header &request, const std::uint8_t *payload,
                        std::uint8_t *body, std::size_t &body_size, std::uint8_t &flags);
    Status handleConfig(const Header &request, const std::uint8_t *payload,
                        std::uint8_t *body, std::size_t &body_size, std::uint8_t &flags);
    Status readParameters(std::uint16_t size, const std::uint8_t *payload,
                          std::uint8_t *body, std::size_t &body_size) const;
    Status writeParameters(std::uint16_t size, const std::uint8_t *payload,
                           std::uint8_t *body, std::size_t &body_size);
    Status listV2(std::uint16_t cursor, std::uint8_t limit, std::uint8_t *body,
                  std::size_t &body_size, std::uint8_t &flags) const;
    Status subscribeV2(const std::uint8_t *items, std::size_t count);
    Status cancelV2(const std::uint8_t *items, std::size_t count);
    void publishBits(Variable variable, std::uint8_t type, std::uint32_t bits,
                     std::uint64_t sample_time_us, bool valid);
    static void advanceDue(Subscription &sub, std::uint64_t now_us);
    k_timeout_t nextWakeTimeout() const;
    void sendDueTelemetry();
    void sendFrame(const std::uint8_t *wire, std::size_t size);

    Config config_{};
    k_thread thread_{};
    k_sem rx_sem_{};
    k_spinlock rx_lock_{};
    std::uint8_t rx_ring_[kRxCapacity]{};
    std::size_t rx_read_ = 0;
    std::size_t rx_size_ = 0;

    StreamDecoder decoder_{};
    CacheEntry cache_[kCacheSize]{};
    std::size_t next_cache_ = 0;

    k_spinlock sample_lock_{};
    Sample samples_[kVariableCount]{};

    // Subscription state belongs to the worker thread.
    Subscription subscriptions_[kVariableCount]{};
    std::uint32_t telemetry_sequence_ = 0;

    // Initialized before starting the worker, which owns all subsequent access.
    std::uint32_t values_[kParameterCount]{};
    std::uint32_t generation_ = 0;

    atomic_t running_ = 0;
    atomic_t rx_frames_ = 0;
    atomic_t rx_errors_ = 0;
    atomic_t tx_frames_ = 0;
    atomic_t tx_drops_ = 0;
    atomic_t tx_queue_drops_ = 0;
    atomic_t tx_encode_drops_ = 0;
    atomic_t uart_tx_errors_ = 0;
    atomic_t uart_tx_aborts_ = 0;
    atomic_t uart_tx_completed_ = 0;
};

} // namespace skywalker::robotics::diagnostics
