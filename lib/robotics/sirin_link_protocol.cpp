#include "robotics/diagnostics/sirin_link_protocol.hpp"

#include <cstring>

namespace skywalker::robotics::diagnostics {
namespace {

constexpr std::uint8_t kMagic = 0xA5;
constexpr std::uint8_t kVersion = 2;
constexpr std::size_t kHeaderSize = 12;
constexpr std::size_t kCrcSize = 4;

std::uint16_t readLe16(const std::uint8_t *data) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(data[0]) |
        (static_cast<std::uint16_t>(data[1]) << 8));
}

std::uint32_t readLe32(const std::uint8_t *data) noexcept {
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) |
           (static_cast<std::uint32_t>(data[3]) << 24);
}

void writeLe16(std::uint8_t *data, std::uint16_t value) noexcept {
    data[0] = static_cast<std::uint8_t>(value);
    data[1] = static_cast<std::uint8_t>(value >> 8);
}

void writeLe32(std::uint8_t *data, std::uint32_t value) noexcept {
    data[0] = static_cast<std::uint8_t>(value);
    data[1] = static_cast<std::uint8_t>(value >> 8);
    data[2] = static_cast<std::uint8_t>(value >> 16);
    data[3] = static_cast<std::uint8_t>(value >> 24);
}

bool validKindAndFlags(Kind kind, std::uint8_t flags) noexcept {
    return static_cast<std::uint8_t>(kind) <= 2 && (flags & 0xFEu) == 0;
}

} // namespace

std::uint32_t crc32(const std::uint8_t *data, std::size_t size) noexcept {
    if (data == nullptr && size != 0) {
        return 0;
    }
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) != 0 ? 0xEDB88320u : 0u);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

std::size_t cobsEncode(const std::uint8_t *in, std::size_t size,
                       std::uint8_t *out, std::size_t capacity) noexcept {
    if ((in == nullptr && size != 0) || out == nullptr || capacity == 0) {
        return 0;
    }

    std::size_t code_index = 0;
    std::size_t write_index = 1;
    std::uint8_t code = 1;
    for (std::size_t i = 0; i < size; ++i) {
        if (in[i] == 0) {
            out[code_index] = code;
            if (write_index >= capacity) {
                return 0;
            }
            code_index = write_index++;
            code = 1;
        } else {
            if (write_index >= capacity) {
                return 0;
            }
            out[write_index++] = in[i];
            ++code;
            if (code == 0xFF) {
                out[code_index] = code;
                if (write_index >= capacity) {
                    return 0;
                }
                code_index = write_index++;
                code = 1;
            }
        }
    }
    out[code_index] = code;
    return write_index;
}

std::size_t cobsDecode(const std::uint8_t *in, std::size_t size,
                       std::uint8_t *out, std::size_t capacity) noexcept {
    if (in == nullptr || size == 0) {
        return 0;
    }

    // 先验证整段输入和长度，失败时不破坏 StreamDecoder 中上一帧 raw。
    std::size_t read_index = 0;
    std::size_t decoded_size = 0;
    while (read_index < size) {
        const std::uint8_t code = in[read_index++];
        if (code == 0) {
            return 0;
        }
        const std::size_t count = static_cast<std::size_t>(code) - 1;
        if (count > size - read_index || count > capacity - decoded_size) {
            return 0;
        }
        for (std::size_t i = 0; i < count; ++i) {
            if (in[read_index + i] == 0) {
                return 0;
            }
        }
        read_index += count;
        decoded_size += count;
        if (code != 0xFF && read_index < size) {
            if (decoded_size == capacity) {
                return 0;
            }
            ++decoded_size;
        }
    }
    if (decoded_size == 0 || out == nullptr) {
        return 0;
    }

    read_index = 0;
    std::size_t write_index = 0;
    while (read_index < size) {
        const std::uint8_t code = in[read_index++];
        const std::size_t count = static_cast<std::size_t>(code) - 1;
        for (std::size_t i = 0; i < count; ++i) {
            out[write_index++] = in[read_index++];
        }
        if (code != 0xFF && read_index < size) {
            out[write_index++] = 0;
        }
    }
    return decoded_size;
}

std::size_t encodeFrame(const Header &header, const std::uint8_t *payload,
                        std::size_t size, std::uint8_t *out,
                        std::size_t capacity) noexcept {
    if (!validKindAndFlags(header.kind, header.flags) || size > kMaxPayload ||
        size != header.payload_size || (payload == nullptr && size != 0) ||
        out == nullptr || capacity < 2) {
        return 0;
    }

    std::uint8_t raw[kMaxRaw];
    raw[0] = kMagic;
    raw[1] = kVersion;
    raw[2] = static_cast<std::uint8_t>(header.kind);
    raw[3] = header.flags;
    raw[4] = header.service;
    raw[5] = header.message;
    writeLe16(raw + 6, header.payload_size);
    writeLe32(raw + 8, header.sequence);
    if (size != 0) {
        std::memcpy(raw + kHeaderSize, payload, size);
    }
    const std::size_t crc_offset = kHeaderSize + size;
    writeLe32(raw + crc_offset, crc32(raw, crc_offset));

    const std::size_t encoded_capacity =
        capacity - 2 < kMaxEncoded ? capacity - 2 : kMaxEncoded;
    const std::size_t encoded_size =
        cobsEncode(raw, crc_offset + kCrcSize, out + 1, encoded_capacity);
    if (encoded_size == 0) {
        return 0;
    }
    out[0] = 0;
    out[encoded_size + 1] = 0;
    return encoded_size + 2;
}

bool decodeFrame(const std::uint8_t *raw, std::size_t raw_size,
                 Header &header, const std::uint8_t *&payload) noexcept {
    if (raw == nullptr || raw_size < kHeaderSize + kCrcSize ||
        raw_size > kMaxRaw || raw[0] != kMagic || raw[1] != kVersion) {
        return false;
    }

    Header decoded{};
    decoded.kind = static_cast<Kind>(raw[2]);
    decoded.flags = raw[3];
    decoded.service = raw[4];
    decoded.message = raw[5];
    decoded.payload_size = readLe16(raw + 6);
    decoded.sequence = readLe32(raw + 8);
    if (!validKindAndFlags(decoded.kind, decoded.flags) ||
        decoded.payload_size > kMaxPayload ||
        raw_size != kHeaderSize + decoded.payload_size + kCrcSize) {
        return false;
    }
    const std::size_t crc_offset = kHeaderSize + decoded.payload_size;
    if (readLe32(raw + crc_offset) != crc32(raw, crc_offset)) {
        return false;
    }
    header = decoded;
    payload = raw + kHeaderSize;
    return true;
}

bool StreamDecoder::feed(const std::uint8_t *data, std::size_t size) noexcept {
    if (data == nullptr && size != 0) {
        return false;
    }
    bool ready = false;
    for (std::size_t i = 0; i < size; ++i) {
        if (feedByte(data[i])) {
            ready = true;
        }
    }
    return ready;
}

bool StreamDecoder::feedByte(std::uint8_t byte) noexcept {
    if (byte == 0) {
        if (discarding_) {
            discarding_ = false;
            encoded_size_ = 0;
            return false;
        }
        if (encoded_size_ == 0) {
            return false;
        }
        const std::size_t decoded_size =
            cobsDecode(encoded_, encoded_size_, raw_, kMaxRaw);
        encoded_size_ = 0;
        if (decoded_size == 0) {
            ++errors_;
            return false;
        }
        raw_size_ = decoded_size;
        ++frames_;
        return true;
    }
    if (discarding_) {
        return false;
    }
    if (encoded_size_ == kMaxEncoded) {
        discarding_ = true;
        encoded_size_ = 0;
        ++oversize_;
        ++errors_;
        return false;
    }
    encoded_[encoded_size_++] = byte;
    return false;
}

const std::uint8_t *StreamDecoder::raw() const noexcept {
    return raw_;
}

std::size_t StreamDecoder::rawLength() const noexcept {
    return raw_size_;
}

void StreamDecoder::reset() noexcept {
    encoded_size_ = 0;
    raw_size_ = 0;
    discarding_ = false;
    frames_ = 0;
    errors_ = 0;
    oversize_ = 0;
}

std::uint32_t StreamDecoder::frames() const noexcept {
    return frames_;
}

std::uint32_t StreamDecoder::errors() const noexcept {
    return errors_;
}

std::uint32_t StreamDecoder::oversize() const noexcept {
    return oversize_;
}

} // namespace skywalker::robotics::diagnostics
