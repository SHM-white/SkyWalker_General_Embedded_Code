#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <cstdint>
#include <vector>

#include "robotics/diagnostics/sirin_link.hpp"
#include "robotics/diagnostics/sirin_link_catalog.hpp"
#include "robotics/diagnostics/sirin_link_protocol.hpp"

using namespace skywalker::robotics::diagnostics;

namespace {

constexpr std::uint8_t kTestSystemService = 0x00;
constexpr std::uint8_t kTestSourceService = 0x04;

struct Capture {
    std::vector<std::vector<std::uint8_t>> frames;
    bool fail_send = false;
    k_spinlock lock{};
};

std::uint32_t readLe32(const std::uint8_t *p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

void writeLe16(std::uint8_t *p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xffu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
}

void writeLe32(std::uint8_t *p, std::uint32_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xffu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<std::uint8_t>((v >> 24) & 0xffu);
}

bool captureSend(const std::uint8_t *wire, std::size_t size, void *context) {
    auto *cap = static_cast<Capture *>(context);
    if (cap->fail_send) {
        return false;
    }
    const auto key = k_spin_lock(&cap->lock);
    cap->frames.emplace_back(wire, wire + size);
    k_spin_unlock(&cap->lock, key);
    return true;
}

std::vector<std::pair<Header, std::vector<std::uint8_t>>> decodeAll(Capture &cap) {
    std::vector<std::vector<std::uint8_t>> raw_frames;
    const auto key = k_spin_lock(&cap.lock);
    raw_frames.swap(cap.frames);
    k_spin_unlock(&cap.lock, key);

    std::vector<std::pair<Header, std::vector<std::uint8_t>>> out;
    StreamDecoder decoder;
    for (const auto &wire : raw_frames) {
        for (std::uint8_t b : wire) {
            if (!decoder.feedByte(b)) {
                continue;
            }
            Header h{};
            const std::uint8_t *payload = nullptr;
            if (decodeFrame(decoder.raw(), decoder.rawLength(), h, payload)) {
                out.emplace_back(h, std::vector<std::uint8_t>(payload, payload + h.payload_size));
            }
        }
    }
    return out;
}

void sendRequest(SirinLink &link, std::uint8_t service, std::uint8_t message,
                 std::uint32_t seq, const std::uint8_t *payload, std::size_t size) {
    Header h{Kind::Request, 0, service, message, static_cast<std::uint16_t>(size), seq};
    std::uint8_t wire[kMaxWire];
    const std::size_t wire_size = encodeFrame(h, payload, size, wire, sizeof(wire));
    zassert_true(wire_size > 0);
    zassert_true(link.feed(wire, wire_size));
}

bool waitForResponse(Capture &cap, std::uint32_t seq, Header &out_h,
                     std::vector<std::uint8_t> &out_payload, int timeout_ms = 500) {
    const std::int64_t deadline = k_uptime_get() + timeout_ms;
    while (k_uptime_get() < deadline) {
        auto frames = decodeAll(cap);
        for (auto &f : frames) {
            if (f.first.kind == Kind::Response && f.first.sequence == seq) {
                out_h = f.first;
                out_payload = std::move(f.second);
                return true;
            }
        }
        k_msleep(5);
    }
    return false;
}

static Capture g_cap;
static SirinLink g_link;
static bool g_started = false;

static void *suiteSetup(void) {
    if (!g_started) {
        zassert_equal(g_link.start({captureSend, &g_cap, nullptr}), 0);
        g_started = true;
    }
    return nullptr;
}

static void resetState(void *) {
    sendRequest(g_link, kTestSystemService, 0x03, 9000, nullptr, 0); // QOS_RESET
    Header h{};
    std::vector<std::uint8_t> p;
    (void)waitForResponse(g_cap, 9000, h, p);
    sendRequest(g_link, kTestSystemService, 0x01, 9001, nullptr, 0); // HELLO (clears subs)
    (void)waitForResponse(g_cap, 9001, h, p);
    g_cap.fail_send = false;
    (void)decodeAll(g_cap);
}

ZTEST_SUITE(sirin_link_tests, nullptr, suiteSetup, resetState, nullptr, nullptr);

ZTEST(sirin_link_tests, test_extended_qos_counters_and_reset) {
    // Queue drop
    g_cap.fail_send = true;
    sendRequest(g_link, kTestSystemService, 0x04, 10, nullptr, 0);
    k_msleep(20);
    g_cap.fail_send = false;

    // UART outcomes reported externally
    g_link.reportTxCompleted();
    g_link.reportTxCompleted();
    g_link.reportTxUartError();
    g_link.reportTxUartAbort();

    // Verify QOS_GET returns 2-byte status + 32-byte body (8 u32s)
    sendRequest(g_link, kTestSystemService, 0x02, 11, nullptr, 0);
    Header h{};
    std::vector<std::uint8_t> body;
    zassert_true(waitForResponse(g_cap, 11, h, body));
    zassert_equal(body.size(), 34u, "expected 2B status + 32B QoS payload, got %zu", body.size());
    const std::uint8_t *q = body.data() + 2;
    const std::uint32_t tx_drops = readLe32(q + 12);
    const std::uint32_t tx_queue_drops = readLe32(q + 16);
    const std::uint32_t uart_tx_errors = readLe32(q + 20);
    const std::uint32_t uart_tx_aborts = readLe32(q + 24);
    const std::uint32_t uart_tx_completed = readLe32(q + 28);

    zassert_equal(tx_queue_drops, 1u);
    zassert_equal(uart_tx_errors, 1u);
    zassert_equal(uart_tx_aborts, 1u);
    zassert_equal(uart_tx_completed, 2u);
    zassert_equal(tx_drops, 3u, "tx_drops must sum queue + uart error + uart abort");

    // Reset clears all counters
    sendRequest(g_link, kTestSystemService, 0x03, 12, nullptr, 0);
    zassert_true(waitForResponse(g_cap, 12, h, body));
    zassert_equal(g_link.txDrops(), 0u);
    zassert_equal(g_link.txQueueDrops(), 0u);
    zassert_equal(g_link.uartTxErrors(), 0u);
    zassert_equal(g_link.uartTxAborts(), 0u);
    zassert_equal(g_link.uartTxCompleted(), 0u);
}

ZTEST(sirin_link_tests, test_rational_scheduler_non_divisor_rates) {
    // Pick the first catalog variable supporting >= 60 Hz.
    std::uint16_t target_idx = 0;
    bool found = false;
    for (std::size_t i = 0; i < catalogSize(); ++i) {
        if (catalogEntry(i).max_hz >= 60) {
            target_idx = static_cast<std::uint16_t>(i);
            found = true;
            break;
        }
    }
    zassert_true(found, "no catalog entry supports >= 60 Hz");

    // 60 Hz (non-divisor of 1000 ms): old integer ms gave 16 ms = 62.5 Hz.
    // Exact microsecond rational accumulator must yield ~60 events/s.
    std::uint8_t sub[9]{};
    writeLe32(sub, catalogHash());
    sub[4] = 1;
    writeLe16(sub + 5, target_idx);
    writeLe16(sub + 7, 60);
    sendRequest(g_link, kTestSourceService, 0x11, 20, sub, sizeof(sub));
    Header h{};
    std::vector<std::uint8_t> body;
    zassert_true(waitForResponse(g_cap, 20, h, body));
    (void)decodeAll(g_cap);

    std::int64_t end_ms = k_uptime_get() + 1000;
    int events_60 = 0;
    while (k_uptime_get() < end_ms) {
        k_msleep(20);
        for (const auto &f : decodeAll(g_cap)) {
            if (f.first.kind == Kind::Event && f.first.service == kTestSourceService && f.first.message == 0x12) {
                ++events_60;
            }
        }
    }
    zassert_true(events_60 >= 58 && events_60 <= 61, "expected ~60 events/s at 60 Hz, got %d", events_60);

    // 35 Hz (non-divisor of 1000 ms): old integer ms gave 28 ms = 35.71 Hz (~36-37 over 1 s).
    writeLe16(sub + 7, 35);
    sendRequest(g_link, kTestSourceService, 0x11, 21, sub, sizeof(sub));
    zassert_true(waitForResponse(g_cap, 21, h, body));
    (void)decodeAll(g_cap);

    end_ms = k_uptime_get() + 1000;
    int events_35 = 0;
    while (k_uptime_get() < end_ms) {
        k_msleep(20);
        for (const auto &f : decodeAll(g_cap)) {
            if (f.first.kind == Kind::Event && f.first.service == kTestSourceService && f.first.message == 0x12) {
                ++events_35;
            }
        }
    }
    zassert_true(events_35 >= 33 && events_35 <= 36, "expected ~35 events/s at 35 Hz, got %d", events_35);
}

} // namespace

