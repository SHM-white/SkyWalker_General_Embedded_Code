#pragma once

#include <cstddef>
#include <cstdint>

namespace skywalker::robotics::diagnostics {

enum class Parameter : std::uint16_t { DiagMode = 0, DiagPeriodMs };

struct ParameterEntry {
    const char *name;
    std::uint8_t type;
    std::uint8_t value_size;
    std::uint32_t default_value;
    std::uint32_t minimum;
    std::uint32_t maximum;
    std::uint32_t stable_id;
};

std::size_t parameterSize();
const ParameterEntry &parameterEntry(std::size_t index);
std::uint32_t parameterHash();

} // namespace skywalker::robotics::diagnostics
