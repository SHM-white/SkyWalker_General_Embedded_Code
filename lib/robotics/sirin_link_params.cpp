#include "robotics/diagnostics/sirin_link_params.hpp"

namespace skywalker::robotics::diagnostics {
namespace {

constexpr std::uint8_t kUint32 = 3;
constexpr ParameterEntry kParameters[] = {
    {"diag.mode",      kUint32, 4,  0, 0,    3, 1},
    {"diag.period_ms", kUint32, 4, 20, 5, 1000, 2},
};
constexpr std::size_t kParameterSize = sizeof(kParameters) / sizeof(kParameters[0]);
static_assert(kParameterSize == static_cast<std::size_t>(Parameter::DiagPeriodMs) + 1);

constexpr std::uint32_t hashParameters() {
    std::uint32_t hash = 2166136261u;
    const auto mix = [&hash](std::uint8_t byte) { hash = (hash ^ byte) * 16777619u; };
    const auto mixUint32 = [&mix](std::uint32_t value) {
        for (unsigned shift = 0; shift < 32; shift += 8) {
            mix(static_cast<std::uint8_t>(value >> shift));
        }
    };
    for (std::size_t index = 0; index < kParameterSize; ++index) {
        const ParameterEntry &entry = kParameters[index];
        mix(static_cast<std::uint8_t>(index));
        mix(static_cast<std::uint8_t>(index >> 8));
        for (const char *byte = entry.name; *byte != '\0'; ++byte) {
            mix(static_cast<std::uint8_t>(*byte));
        }
        mix(entry.type);
        mix(entry.value_size);
        mixUint32(entry.default_value);
        mixUint32(entry.minimum);
        mixUint32(entry.maximum);
    }
    return hash;
}

constexpr std::uint32_t kParameterHash = hashParameters();

} // namespace

std::size_t parameterSize() {
    return kParameterSize;
}

const ParameterEntry &parameterEntry(std::size_t index) {
    return kParameters[index];
}

std::uint32_t parameterHash() {
    return kParameterHash;
}

} // namespace skywalker::robotics::diagnostics
