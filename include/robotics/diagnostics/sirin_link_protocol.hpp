#pragma once

#include <cstddef>
#include <cstdint>

namespace skywalker::robotics::diagnostics {

constexpr std::size_t kMaxPayload = 480;
constexpr std::size_t kMaxRaw = 496;
constexpr std::size_t kMaxEncoded = 498;
constexpr std::size_t kMaxWire = 500;

enum class Kind : std::uint8_t { Request = 0, Response = 1, Event = 2 };

enum class Status : std::uint16_t {
    Ok = 0x0000,
    Accepted = 0x0001,
    BadLength = 0x0101,
    BadKind = 0x0102,
    BadFlags = 0x0103,
    UnsupportedService = 0x0104,
    UnsupportedMessage = 0x0105,
    Busy = 0x0106,
    Conflict = 0x0107,
    InvalidArgument = 0x0108,
    NotFound = 0x0109,
    TypeMismatch = 0x010A,
    OutOfRange = 0x010B,
    StorageError = 0x010C,
    CalibrationError = 0x010D,
    InternalError = 0x01FF,
};

struct Header {
    Kind kind;
    std::uint8_t flags;
    std::uint8_t service;
    std::uint8_t message;
    std::uint16_t payload_size;
    std::uint32_t sequence;
};

// 输入指针仅在 size == 0 时可以为空。CRC 与 zlib.crc32 一致。
std::uint32_t crc32(const std::uint8_t *data, std::size_t size) noexcept;

// 返回编码长度；参数非法或容量不足返回 0。输入输出不得重叠。
std::size_t cobsEncode(const std::uint8_t *in, std::size_t size,
                       std::uint8_t *out, std::size_t capacity) noexcept;

// 拒绝空输入、零字节、截断块或容量不足；失败返回 0。
// 合法空内容（编码为 0x01）的解码长度也是 0；支持原地解码。
std::size_t cobsDecode(const std::uint8_t *in, std::size_t size,
                       std::uint8_t *out, std::size_t capacity) noexcept;

// size 为实际 payload 长度，必须与 header.payload_size 相等。
// 生成含两端 0x00 的完整线帧；失败返回 0。payload 可在 size == 0 时为空。
std::size_t encodeFrame(const Header &header, const std::uint8_t *payload,
                        std::size_t size, std::uint8_t *out,
                        std::size_t capacity) noexcept;

// 成功时才更新输出；payload 借用 raw 的存储，长度为 header.payload_size。
bool decodeFrame(const std::uint8_t *raw, std::size_t raw_size,
                 Header &header, const std::uint8_t *&payload) noexcept;

class StreamDecoder {
public:
    // 消费全部输入；至少解出一帧非空 raw 时返回 true。
    // 同一次 feed 内有多帧时保留最后一帧；需要逐帧处理时使用 feedByte。
    // 空指针仅允许 size == 0；非法参数返回 false 且不改变状态。
    bool feed(const std::uint8_t *data, std::size_t size) noexcept;
    bool feedByte(std::uint8_t byte) noexcept;

    // 最近一次成功 COBS 解码的 raw，保留到下次成功解码或 reset。
    // 此处不校验 SirinLink 字段或 CRC，调用方须使用 decodeFrame。
    const std::uint8_t *raw() const noexcept;
    std::size_t rawLength() const noexcept;

    // 清除当前输入、已解码长度和全部计数。
    void reset() noexcept;
    // frames 统计非空 COBS 解码成功次数；errors 统计非法 COBS 和超长段。
    // oversize 是 errors 的子集，每个超长段只计一次；计数按 u32 回绕。
    std::uint32_t frames() const noexcept;
    std::uint32_t errors() const noexcept;
    std::uint32_t oversize() const noexcept;

private:
    std::uint8_t encoded_[kMaxEncoded]{};
    std::uint8_t raw_[kMaxRaw]{};
    std::size_t encoded_size_ = 0;
    std::size_t raw_size_ = 0;
    bool discarding_ = false;
    std::uint32_t frames_ = 0;
    std::uint32_t errors_ = 0;
    std::uint32_t oversize_ = 0;
};

} // namespace skywalker::robotics::diagnostics
