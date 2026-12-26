#include "robotics/diagnostics/sirin_link.hpp"
#include "robotics/diagnostics/sirin_link_catalog.hpp"
#include "robotics/diagnostics/sirin_link_params.hpp"
#include "robotics/diagnostics/sirin_link_protocol.hpp"

#include <cerrno>
#include <cstring>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>

namespace skywalker::robotics::diagnostics {
namespace {

constexpr int kThreadPriority = 8;
constexpr std::uint32_t kCacheTtlMs = 2000;
constexpr std::uint8_t kSystemService = 0;
constexpr std::uint8_t kConfigService = 2;
constexpr std::uint8_t kSourceService = 4;
constexpr std::uint8_t kListV2 = 0x10;
constexpr std::uint8_t kSubscribeV2 = 0x11;
constexpr std::uint8_t kDataV2 = 0x12;
constexpr std::uint8_t kCancelV2 = 0x13;
constexpr std::uint8_t kCancelAllV2 = 0x14;
constexpr std::uint8_t kMoreFlag = 0x01;
constexpr std::uint16_t kEndOfCatalog = 0xFFFF;
constexpr std::uint16_t kMaxTotalRateHz = 8000;
constexpr std::size_t kStatusSize = 2;
constexpr std::size_t kDataGroupSize = 16;
constexpr std::size_t kDataHeaderSize = 16;
constexpr std::size_t kDataItemHeaderSize = 16;
constexpr std::size_t kDataMaxSize = kDataHeaderSize + kDataGroupSize * (kDataItemHeaderSize + 4);
static_assert(kDataMaxSize <= kMaxPayload);

constexpr std::size_t kParameterBatchHeaderSize = 5;
constexpr std::size_t kParameterValueItemSize = 8;
enum class ParametersStatus : std::uint8_t {
    Ok = 0,
    Duplicate = 4,
    TypeMismatch = 6,
    OutOfRange = 7,
};

K_THREAD_STACK_DEFINE(sirin_link_stack, 4096);
atomic_t stack_claimed = 0;

std::uint64_t nowUs() {
    return static_cast<std::uint64_t>(k_ticks_to_us_floor64(k_uptime_ticks()));
}

std::uint16_t readLe16(const std::uint8_t *data) {
    return static_cast<std::uint16_t>(data[0] | (static_cast<std::uint16_t>(data[1]) << 8));
}

std::uint32_t readLe32(const std::uint8_t *data) {
    return readLe16(data) | (static_cast<std::uint32_t>(readLe16(data + 2)) << 16);
}

void writeLe16(std::uint8_t *data, std::uint16_t value) {
    data[0] = static_cast<std::uint8_t>(value);
    data[1] = static_cast<std::uint8_t>(value >> 8);
}

void writeLe32(std::uint8_t *data, std::uint32_t value) {
    writeLe16(data, static_cast<std::uint16_t>(value));
    writeLe16(data + 2, static_cast<std::uint16_t>(value >> 16));
}

void writeLe64(std::uint8_t *data, std::uint64_t value) {
    writeLe32(data, static_cast<std::uint32_t>(value));
    writeLe32(data + 4, static_cast<std::uint32_t>(value >> 32));
}

void listParameters(std::uint16_t cursor, std::uint8_t limit, bool stable_ids,
                    std::uint8_t *body, std::size_t &body_size, std::uint8_t &flags) {
    constexpr std::size_t header_size = 9;
    constexpr std::size_t item_header_size = 6;
    const std::size_t total = parameterSize();
    const std::uint8_t page_limit = limit == 0 ? 1 : limit;
    body_size = header_size;
    std::uint8_t count = 0;
    while (cursor < total && count < page_limit) {
        const ParameterEntry &entry = parameterEntry(cursor);
        const std::size_t name_size = stable_ids ? 0 : std::strlen(entry.name);
        const std::size_t item_size = stable_ids ? 6 : item_header_size + name_size + 12;
        if (body_size + item_size > kMaxPayload - kStatusSize) {
            break;
        }

        std::uint8_t *item = body + body_size;
        writeLe16(item, cursor);
        if (stable_ids) {
            writeLe32(item + 2, entry.stable_id);
        } else {
            item[2] = entry.type;
            item[3] = 1; // registered
            item[4] = entry.value_size;
            item[5] = static_cast<std::uint8_t>(name_size);
            std::memcpy(item + item_header_size, entry.name, name_size);
            std::uint8_t *metadata = item + item_header_size + name_size;
            writeLe32(metadata, entry.default_value);
            writeLe32(metadata + 4, entry.minimum);
            writeLe32(metadata + 8, entry.maximum);
        }
        body_size += item_size;
        ++cursor;
        ++count;
    }

    writeLe32(body, parameterHash());
    writeLe16(body + 4, static_cast<std::uint16_t>(total));
    const bool more = cursor < total;
    writeLe16(body + 6, more ? cursor : kEndOfCatalog);
    body[8] = count;
    flags = more ? kMoreFlag : 0;
}

} // namespace

int SirinLink::start(const Config &config) {
    if (config.send == nullptr) {
        return -EINVAL;
    }
    if (!atomic_cas(&stack_claimed, 0, 1)) {
        return -EALREADY;
    }

    config_ = config;
    for (std::size_t i = 0; i < kParameterCount; ++i) {
        values_[i] = parameterEntry(i).default_value;
    }
    k_sem_init(&rx_sem_, 0, 1);
    k_thread_create(&thread_, sirin_link_stack, K_THREAD_STACK_SIZEOF(sirin_link_stack),
                    threadEntry, this, nullptr, nullptr, kThreadPriority, 0, K_FOREVER);
    atomic_set(&running_, 1);
    k_thread_start(&thread_);
    return 0;
}

bool SirinLink::feed(const std::uint8_t *data, std::size_t size) {
    if (!running() || (data == nullptr && size != 0)) {
        return false;
    }
    if (size == 0) {
        return true;
    }

    const auto key = k_spin_lock(&rx_lock_);
    const bool fits = size <= kRxCapacity - rx_size_;
    if (fits) {
        const std::size_t write = (rx_read_ + rx_size_) % kRxCapacity;
        const std::size_t tail = kRxCapacity - write;
        const std::size_t first = size < tail ? size : tail;
        std::memcpy(rx_ring_ + write, data, first);
        std::memcpy(rx_ring_, data + first, size - first);
        rx_size_ += size;
    } else {
        atomic_inc(&rx_errors_);
    }
    k_spin_unlock(&rx_lock_, key);
    k_sem_give(&rx_sem_);
    return fits;
}

bool SirinLink::running() const {
    return atomic_get(&running_) != 0;
}

std::uint32_t SirinLink::receivedFrames() const {
    return static_cast<std::uint32_t>(atomic_get(&rx_frames_));
}

std::uint32_t SirinLink::rxErrors() const {
    return static_cast<std::uint32_t>(atomic_get(&rx_errors_));
}

std::uint32_t SirinLink::txFrames() const {
    return static_cast<std::uint32_t>(atomic_get(&tx_frames_));
}

std::uint32_t SirinLink::txDrops() const {
    return static_cast<std::uint32_t>(atomic_get(&tx_drops_));
}

std::uint32_t SirinLink::txQueueDrops() const {
    return static_cast<std::uint32_t>(atomic_get(&tx_queue_drops_));
}

std::uint32_t SirinLink::uartTxErrors() const {
    return static_cast<std::uint32_t>(atomic_get(&uart_tx_errors_));
}

std::uint32_t SirinLink::uartTxAborts() const {
    return static_cast<std::uint32_t>(atomic_get(&uart_tx_aborts_));
}

std::uint32_t SirinLink::uartTxCompleted() const {
    return static_cast<std::uint32_t>(atomic_get(&uart_tx_completed_));
}

void SirinLink::reportTxCompleted() {
    atomic_inc(&uart_tx_completed_);
}

void SirinLink::reportTxUartError() {
    atomic_inc(&uart_tx_errors_);
    atomic_inc(&tx_drops_);
}

void SirinLink::reportTxUartAbort() {
    atomic_inc(&uart_tx_aborts_);
    atomic_inc(&tx_drops_);
}

void SirinLink::clearSubscriptions() {
    for (auto &subscription : subscriptions_) {
        subscription = {};
    }
}

void SirinLink::publish(Variable variable, float value, std::uint64_t sample_time_us, bool valid) {
    std::uint32_t bits;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    publishBits(variable, 1, bits, sample_time_us, valid);
}

void SirinLink::publish(Variable variable, std::int32_t value, std::uint64_t sample_time_us, bool valid) {
    publishBits(variable, 2, static_cast<std::uint32_t>(value), sample_time_us, valid);
}

void SirinLink::publish(Variable variable, std::uint32_t value, std::uint64_t sample_time_us, bool valid) {
    publishBits(variable, 3, value, sample_time_us, valid);
}

void SirinLink::publish(Variable variable, bool value, std::uint64_t sample_time_us, bool valid) {
    publishBits(variable, 4, value, sample_time_us, valid);
}

void SirinLink::setParameterValue(std::uint16_t index, std::uint32_t value) {
    if (index < parameterSize()) {
        values_[index] = value;
    }
}

void SirinLink::publishBits(Variable variable, std::uint8_t type, std::uint32_t bits,
                           std::uint64_t sample_time_us, bool valid) {
    const auto index = static_cast<std::size_t>(variable);
    if (index >= kVariableCount || catalogEntry(index).type != type) {
        return;
    }

    const auto key = k_spin_lock(&sample_lock_);
    Sample &sample = samples_[index];
    sample.bits = bits;
    sample.sample_time_us = sample_time_us;
    ++sample.sequence;
    sample.valid = valid;
    k_spin_unlock(&sample_lock_, key);
}

std::size_t SirinLink::readRx(std::uint8_t *data, std::size_t capacity) {
    const auto key = k_spin_lock(&rx_lock_);
    const std::size_t size = rx_size_ < capacity ? rx_size_ : capacity;
    const std::size_t tail = kRxCapacity - rx_read_;
    const std::size_t first = size < tail ? size : tail;
    std::memcpy(data, rx_ring_ + rx_read_, first);
    std::memcpy(data + first, rx_ring_, size - first);
    rx_read_ = (rx_read_ + size) % kRxCapacity;
    rx_size_ -= size;
    k_spin_unlock(&rx_lock_, key);
    return size;
}

void SirinLink::threadEntry(void *self, void *, void *) {
    static_cast<SirinLink *>(self)->run();
}

void SirinLink::run() {
    std::uint8_t chunk[64];
    for (;;) {
        k_sem_take(&rx_sem_, nextWakeTimeout());
        for (std::size_t size = readRx(chunk, sizeof(chunk)); size != 0;
             size = readRx(chunk, sizeof(chunk))) {
            for (std::size_t i = 0; i < size; ++i) {
                const std::uint32_t errors_before = decoder_.errors();
                if (!decoder_.feedByte(chunk[i])) {
                    if (decoder_.errors() != errors_before) {
                        atomic_inc(&rx_errors_);
                    }
                    continue;
                }

                Header header{};
                const std::uint8_t *payload = nullptr;
                if (!decodeFrame(decoder_.raw(), decoder_.rawLength(), header, payload)) {
                    atomic_inc(&rx_errors_);
                } else if (header.kind == Kind::Request) {
                    atomic_inc(&rx_frames_);
                    handleRequest(header, payload);
                }
            }
        }
        sendDueTelemetry();
    }
}

void SirinLink::handleRequest(const Header &request, const std::uint8_t *payload) {
    const std::uint32_t fingerprint = crc32(payload, request.payload_size);
    const std::uint32_t now = k_uptime_get_32();
    bool conflict = false;
    for (auto &entry : cache_) {
        if (entry.wire_size != 0 && now - entry.timestamp >= kCacheTtlMs) {
            entry.wire_size = 0;
        }
        if (entry.wire_size == 0 || entry.service != request.service ||
            entry.message != request.message || entry.sequence != request.sequence) {
            continue;
        }
        if (entry.fingerprint == fingerprint) {
            sendFrame(entry.wire, entry.wire_size);
            return;
        }
        conflict = true;
        break;
    }

    std::uint8_t response[kMaxPayload];
    std::size_t body_size = 0;
    std::uint8_t flags = 0;
    Status status = Status::Conflict;
    if (!conflict) {
        std::uint8_t *body = response + kStatusSize;
        switch (request.service) {
        case kSystemService:
            status = handleSystem(request, payload, body, body_size);
            break;
        case kSourceService:
            status = handleSource(request, payload, body, body_size, flags);
            break;
        case kConfigService:
            status = handleConfig(request, payload, body, body_size, flags);
            break;
        default:
            status = Status::UnsupportedService;
            break;
        }
    }
    writeLe16(response, static_cast<std::uint16_t>(status));

    const std::size_t response_size = kStatusSize + body_size;
    const Header header{Kind::Response, flags, request.service, request.message,
                        static_cast<std::uint16_t>(response_size), request.sequence};
    std::uint8_t wire[512];
    const std::size_t wire_size = encodeFrame(header, response, response_size, wire, sizeof(wire));
    if (wire_size == 0) {
        atomic_inc(&tx_encode_drops_);
        atomic_inc(&tx_drops_);
        return;
    }

    if (!conflict) {
        // Replays keep their original age, so the next slot is always the oldest.
        CacheEntry &entry = cache_[next_cache_];
        entry.service = request.service;
        entry.message = request.message;
        entry.sequence = request.sequence;
        entry.fingerprint = fingerprint;
        entry.timestamp = k_uptime_get_32();
        entry.wire_size = wire_size;
        std::memcpy(entry.wire, wire, wire_size);
        next_cache_ = (next_cache_ + 1) % kCacheSize;
    }
    sendFrame(wire, wire_size);
}

Status SirinLink::handleSystem(const Header &request, const std::uint8_t *payload,
                               std::uint8_t *body, std::size_t &body_size) {
    switch (request.message) {
    case 0x01: // HELLO
        if (request.payload_size != 0) {
            return Status::BadLength;
        }
        // Clear any subscriptions left over from a previous session so telemetry
        // does not flood the serial bridge during reconnect/catalog sync.
        clearSubscriptions();
        body[0] = 2;
        body[1] = 0;
        writeLe16(body + 2, kMaxPayload);
        writeLe32(body + 4, 0x3F);
        body[8] = 1;
        body[9] = kCacheSize;
        writeLe16(body + 10, 0x000F);
        body_size = 12;
        return Status::Ok;
    case 0x02: // QOS_GET
        writeLe32(body, receivedFrames());
        writeLe32(body + 4, rxErrors());
        writeLe32(body + 8, txFrames());
        writeLe32(body + 12, txDrops());
        writeLe32(body + 16, txQueueDrops());
        writeLe32(body + 20, uartTxErrors());
        writeLe32(body + 24, uartTxAborts());
        writeLe32(body + 28, uartTxCompleted());
        body_size = 32;
        return Status::Ok;
    case 0x03: // QOS_RESET
        atomic_clear(&rx_frames_);
        atomic_clear(&rx_errors_);
        atomic_clear(&tx_frames_);
        atomic_clear(&tx_drops_);
        atomic_clear(&tx_queue_drops_);
        atomic_clear(&tx_encode_drops_);
        atomic_clear(&uart_tx_errors_);
        atomic_clear(&uart_tx_aborts_);
        atomic_clear(&uart_tx_completed_);
        return Status::Ok;
    case 0x04: // ECHO
        body_size = request.payload_size < kMaxPayload - kStatusSize ?
            request.payload_size : kMaxPayload - kStatusSize;
        std::memcpy(body, payload, body_size);
        return Status::Ok;
    default:
        return Status::UnsupportedMessage;
    }
}

Status SirinLink::handleConfig(const Header &request, const std::uint8_t *payload,
                               std::uint8_t *body, std::size_t &body_size,
                               std::uint8_t &flags) {
    switch (request.message) {
    case 0x01: // SCHEMA
    case 0x08: // STABLE_IDS
        if (request.payload_size != 3) {
            return Status::BadLength;
        }
        listParameters(readLe16(payload), payload[2], request.message == 0x08,
                       body, body_size, flags);
        return Status::Ok;
    case 0x02: // READ
        return readParameters(request.payload_size, payload, body, body_size);
    case 0x03: // WRITE
        return writeParameters(request.payload_size, payload, body, body_size);
    case 0x06: // STATE
        if (request.payload_size != 0) {
            return Status::BadLength;
        }
        body_size = 32;
        std::memset(body, 0, body_size);
        body[0] = 1;
        body[1] = 1; // dirty
        writeLe32(body + 4, 0x534B5931);
        writeLe32(body + 8, generation_);
        writeLe16(body + 26, kParameterCount); // defaulted
        writeLe16(body + 30, kParameterCount);
        return Status::Ok;
    case 0x07: // IDENTITY
        if (request.payload_size != 0) {
            return Status::BadLength;
        }
        body_size = 28;
        std::memset(body, 0, body_size);
        body[0] = 1;
#ifdef CONFIG_HWINFO
        {
            constexpr std::size_t serial_size = 20;
            std::uint8_t *serial = body + 8;
            if (hwinfo_get_device_id(serial, serial_size) < 0) {
                std::memset(serial, 0, serial_size);
            } else {
                body[1] = 1;
            }
        }
#endif
        return Status::Ok;
    case 0x04: // SAVE
    case 0x05: // LOAD
    default:
        return Status::UnsupportedMessage;
    }
}

Status SirinLink::readParameters(std::uint16_t size, const std::uint8_t *payload,
                                 std::uint8_t *body, std::size_t &body_size) const {
    if (size == 0) {
        return Status::BadLength;
    }
    const std::uint8_t count = payload[0];
    if (count == 0 || count > kParameterCount) {
        return Status::InvalidArgument;
    }
    if (size != 1 + count * sizeof(std::uint16_t)) {
        return Status::BadLength;
    }

    for (std::size_t i = 0; i < count; ++i) {
        const std::uint16_t index = readLe16(payload + 1 + i * sizeof(std::uint16_t));
        if (index >= kParameterCount) {
            return Status::NotFound;
        }
        const ParameterEntry &entry = parameterEntry(index);
        std::uint8_t *item = body + kParameterBatchHeaderSize + i * kParameterValueItemSize;
        writeLe16(item, index);
        item[2] = entry.type;
        item[3] = entry.value_size;
        writeLe32(item + 4, values_[index]);
    }
    writeLe32(body, parameterHash());
    body[4] = count;
    body_size = kParameterBatchHeaderSize + count * kParameterValueItemSize;
    return Status::Ok;
}

Status SirinLink::writeParameters(std::uint16_t size, const std::uint8_t *payload,
                                  std::uint8_t *body, std::size_t &body_size) {
    const std::uint32_t hash = parameterHash();
    if (size < kParameterBatchHeaderSize || readLe32(payload) != hash) {
        return Status::InvalidArgument;
    }
    const std::uint8_t count = payload[4];
    if (count == 0 || count > kParameterCount ||
        size != kParameterBatchHeaderSize + count * kParameterValueItemSize) {
        return Status::InvalidArgument;
    }

    struct PendingWrite {
        std::uint16_t index;
        std::uint32_t value;
    };
    PendingWrite pending[kParameterCount];
    bool seen[kParameterCount]{};
    ParametersStatus status = ParametersStatus::Ok;
    std::uint8_t failed_item = 0;
    for (; failed_item < count; ++failed_item) {
        const std::uint8_t *item = payload + kParameterBatchHeaderSize +
            failed_item * kParameterValueItemSize;
        const std::uint16_t index = readLe16(item);
        if (index >= kParameterCount) {
            status = ParametersStatus::OutOfRange;
            break;
        }
        const ParameterEntry &entry = parameterEntry(index);
        if (item[2] != entry.type || item[3] != entry.value_size) {
            status = ParametersStatus::TypeMismatch;
            break;
        }
        if (seen[index]) {
            status = ParametersStatus::Duplicate;
            break;
        }
        const std::uint32_t value = readLe32(item + 4);
        if (value < entry.minimum || value > entry.maximum) {
            status = ParametersStatus::OutOfRange;
            break;
        }
        seen[index] = true;
        pending[failed_item] = {index, value};
    }

    if (status == ParametersStatus::Ok) {
        for (std::size_t i = 0; i < count; ++i) {
            values_[pending[i].index] = pending[i].value;
        }
        ++generation_;
        if (config_.apply != nullptr) {
            for (std::size_t i = 0; i < count; ++i) {
                const std::uint16_t index = pending[i].index;
                config_.apply(index, values_[index], config_.context);
            }
        }
        failed_item = 0xFF;
    }

    writeLe32(body, hash);
    body[4] = count;
    body[5] = failed_item;
    body[6] = static_cast<std::uint8_t>(status);
    body[7] = 0;
    body_size = 8;
    return Status::Ok;
}

Status SirinLink::handleSource(const Header &request, const std::uint8_t *payload,
                               std::uint8_t *body, std::size_t &body_size,
                               std::uint8_t &flags) {
    constexpr std::size_t hash_size = 4;
    constexpr std::size_t batch_header_size = hash_size + 1;
    if (request.message == kListV2) {
        if (request.payload_size != 3) {
            return Status::BadLength;
        }
        return listV2(readLe16(payload), payload[2], body, body_size, flags);
    }
    if (request.message != kSubscribeV2 && request.message != kCancelV2 &&
        request.message != kCancelAllV2) {
        return Status::UnsupportedMessage;
    }
    if (request.payload_size < hash_size) {
        return Status::BadLength;
    }
    if (readLe32(payload) != catalogHash()) {
        return Status::InvalidArgument;
    }

    if (request.message == kCancelAllV2) {
        if (request.payload_size != hash_size) {
            return Status::BadLength;
        }
        clearSubscriptions();
    } else {
        if (request.payload_size < batch_header_size) {
            return Status::BadLength;
        }
        const bool subscribing = request.message == kSubscribeV2;
        const std::size_t count = payload[hash_size];
        const std::size_t item_size = subscribing ? 4 : 2;
        if (request.payload_size != batch_header_size + count * item_size) {
            return Status::BadLength;
        }
        const std::uint8_t *items = payload + batch_header_size;
        const Status status = subscribing ? subscribeV2(items, count) : cancelV2(items, count);
        if (status != Status::Ok) {
            return status;
        }
    }

    std::uint8_t active_count = 0;
    std::uint16_t total_rate_hz = 0;
    for (const auto &subscription : subscriptions_) {
        if (subscription.active) {
            ++active_count;
            total_rate_hz += subscription.rate_hz;
        }
    }
    writeLe32(body, catalogHash());
    body[4] = active_count;
    writeLe16(body + 5, total_rate_hz);
    body_size = 7;
    return Status::Ok;
}

Status SirinLink::listV2(std::uint16_t cursor, std::uint8_t limit, std::uint8_t *body,
                         std::size_t &body_size, std::uint8_t &flags) const {
    constexpr std::size_t header_size = 9;
    constexpr std::size_t item_header_size = 11;
    const std::size_t total = catalogSize();
    const std::uint8_t page_limit = limit == 0 ? 1 : limit;
    body_size = header_size;
    std::uint8_t count = 0;
    while (cursor < total && count < page_limit) {
        const CatalogEntry &entry = catalogEntry(cursor);
        const std::size_t name_size = std::strlen(entry.name);
        const std::size_t unit_size = std::strlen(entry.unit);
        const std::size_t item_size = item_header_size + name_size + unit_size;
        if (body_size + item_size > kMaxPayload - kStatusSize) {
            break;
        }

        const Subscription &subscription = subscriptions_[cursor];
        std::uint8_t *item = body + body_size;
        writeLe16(item, cursor);
        item[2] = entry.type;
        item[3] = entry.value_size;
        writeLe16(item + 4, entry.max_hz);
        writeLe16(item + 6, subscription.active ? subscription.rate_hz : 0);
        item[8] = subscription.active ? 2 : 0;
        item[9] = static_cast<std::uint8_t>(name_size);
        item[10] = static_cast<std::uint8_t>(unit_size);
        std::memcpy(item + item_header_size, entry.name, name_size);
        std::memcpy(item + item_header_size + name_size, entry.unit, unit_size);
        body_size += item_size;
        ++cursor;
        ++count;
    }

    writeLe32(body, catalogHash());
    writeLe16(body + 4, static_cast<std::uint16_t>(total));
    const bool more = cursor < total;
    writeLe16(body + 6, more ? cursor : kEndOfCatalog);
    body[8] = count;
    flags = more ? kMoreFlag : 0;
    return Status::Ok;
}

Status SirinLink::subscribeV2(const std::uint8_t *items, std::size_t count) {
    Subscription pending[kVariableCount];
    std::memcpy(pending, subscriptions_, sizeof(pending));
    const std::uint64_t now_us = nowUs();
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint16_t index = readLe16(items + i * 4);
        const std::uint16_t rate_hz = readLe16(items + i * 4 + 2);
        if (index >= kVariableCount || rate_hz < 5 || rate_hz > 1000 ||
            rate_hz % 5 != 0 || rate_hz > catalogEntry(index).max_hz) {
            return Status::InvalidArgument;
        }
        const std::uint64_t step_q = 1000000ULL / rate_hz;
        const std::uint32_t step_r = static_cast<std::uint32_t>(1000000ULL % rate_hz);
        pending[index] = {now_us + step_q, step_r, index, rate_hz, true};
    }

    std::uint32_t total_rate_hz = 0;
    for (const auto &subscription : pending) {
        if (subscription.active) {
            total_rate_hz += subscription.rate_hz;
        }
    }
    if (total_rate_hz > kMaxTotalRateHz) {
        return Status::InvalidArgument;
    }
    std::memcpy(subscriptions_, pending, sizeof(pending));
    return Status::Ok;
}

Status SirinLink::cancelV2(const std::uint8_t *items, std::size_t count) {
    bool removed = false;
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint16_t index = readLe16(items + i * 2);
        if (index < kVariableCount && subscriptions_[index].active) {
            subscriptions_[index] = {};
            removed = true;
        }
    }
    return removed ? Status::Ok : Status::NotFound;
}

void SirinLink::advanceDue(Subscription &sub, std::uint64_t now_us) {
    const std::uint64_t rate = sub.rate_hz;
    const std::uint64_t step_q = 1000000ULL / rate;
    const std::uint64_t step_r = 1000000ULL % rate;
    const std::uint64_t rem = sub.remainder + step_r;
    sub.next_due_us += step_q + rem / rate;
    sub.remainder = static_cast<std::uint32_t>(rem % rate);
    if (sub.next_due_us <= now_us) {
        // Skip missed intervals without shifting the subscription's phase.
        const std::uint64_t behind_us = now_us - sub.next_due_us;
        const std::uint64_t skip = (behind_us * rate) / 1000000ULL + 1;
        const std::uint64_t skip_rem = sub.remainder + skip * step_r;
        sub.next_due_us += skip * step_q + skip_rem / rate;
        sub.remainder = static_cast<std::uint32_t>(skip_rem % rate);
        if (sub.next_due_us <= now_us) {
            const std::uint64_t extra_rem = sub.remainder + step_r;
            sub.next_due_us += step_q + extra_rem / rate;
            sub.remainder = static_cast<std::uint32_t>(extra_rem % rate);
        }
    }
}

k_timeout_t SirinLink::nextWakeTimeout() const {
    bool has_active = false;
    std::uint64_t earliest_us = 0;
    for (const auto &subscription : subscriptions_) {
        if (subscription.active && (!has_active || subscription.next_due_us < earliest_us)) {
            earliest_us = subscription.next_due_us;
            has_active = true;
        }
    }
    if (!has_active) {
        return K_FOREVER;
    }
    const std::uint64_t now_us = nowUs();
    if (earliest_us <= now_us) {
        return K_NO_WAIT;
    }
    return K_USEC(earliest_us - now_us);
}

void SirinLink::sendDueTelemetry() {
    const std::uint64_t now_us = nowUs();
    for (std::size_t first = 0; first < kVariableCount; first += kDataGroupSize) {
        std::uint8_t payload[kDataMaxSize];
        std::size_t size = kDataHeaderSize;
        std::uint8_t count = 0;
        for (std::size_t index = first; index < first + kDataGroupSize && index < kVariableCount;
             ++index) {
            Subscription &subscription = subscriptions_[index];
            if (!subscription.active || subscription.next_due_us > now_us) {
                continue;
            }

            advanceDue(subscription, now_us);

            const auto key = k_spin_lock(&sample_lock_);
            const Sample sample = samples_[index];
            k_spin_unlock(&sample_lock_, key);

            const CatalogEntry &entry = catalogEntry(index);
            std::uint8_t *item = payload + size;
            writeLe16(item, subscription.index);
            item[2] = entry.type;
            item[3] = sample.valid;
            writeLe32(item + 4, sample.sequence);
            writeLe64(item + 8, sample.sample_time_us);
            if (entry.value_size == 1) {
                item[kDataItemHeaderSize] = static_cast<std::uint8_t>(sample.bits);
            } else {
                writeLe32(item + kDataItemHeaderSize, sample.bits);
            }
            size += kDataItemHeaderSize + entry.value_size;
            ++count;
        }
        if (count == 0) {
            continue;
        }

        writeLe32(payload, catalogHash());
        writeLe64(payload + 4, now_us);
        payload[12] = count;
        std::memset(payload + 13, 0, 3);
        const Header header{Kind::Event, 0, kSourceService, kDataV2,
                            static_cast<std::uint16_t>(size), ++telemetry_sequence_};
        std::uint8_t wire[kMaxWire];
        const std::size_t wire_size = encodeFrame(header, payload, size, wire, sizeof(wire));
        if (wire_size == 0) {
            atomic_inc(&tx_encode_drops_);
            atomic_inc(&tx_drops_);
        } else {
            sendFrame(wire, wire_size);
        }
    }
}

void SirinLink::sendFrame(const std::uint8_t *wire, std::size_t size) {
    if (config_.send(wire, size, config_.context)) {
        atomic_inc(&tx_frames_);
    } else {
        atomic_inc(&tx_queue_drops_);
        atomic_inc(&tx_drops_);
    }
}

} // namespace skywalker::robotics::diagnostics
