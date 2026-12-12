#pragma once
#include <cstdint>

namespace skywalker::robotics::vehicle {
enum class DiagnosticOutput { Log, Vofa, Off, SirinLink };
// Compile-time defaults. The application may override mode and period at runtime
// from the host over the diagnostic UART; see the command parser in
// vehicle_diagnostics.cpp. Tune the constants here for the power-on default.
inline constexpr DiagnosticOutput diagnostic_output = DiagnosticOutput::Vofa;
inline constexpr std::uint32_t diagnostic_baudrate = 115200;
inline constexpr std::uint32_t diagnostic_period_ms = 20;
inline constexpr const char *hardware_revision = "mc02-installed-20261025-candidate";
inline constexpr const char *calibration_revision = "vehicle-20261025-unverified";
} // namespace skywalker::robotics::vehicle
