#pragma once
#include <cstdint>
#include <robotics/vehicle/active_vehicle.hpp>

namespace skywalker::robotics::vehicle {
enum class DiagnosticOutput { Log, Vofa, Off, SirinLink };
// Compile-time defaults. The application may override mode and period at runtime
// from the host over the diagnostic UART; see the command parser in
// vehicle_diagnostics.cpp. Tune the constants here for the power-on default.
inline constexpr DiagnosticOutput diagnostic_output = DiagnosticOutput::Vofa;
inline constexpr std::uint32_t diagnostic_baudrate = 921600;
inline constexpr std::uint32_t diagnostic_period_ms = 20;
inline constexpr const char *vehicle_name = kActiveCalibration.identity.vehicle_name;
inline constexpr const char *hardware_revision = kActiveCalibration.identity.hardware_revision;
inline constexpr const char *calibration_revision = kActiveCalibration.identity.calibration_revision;
} // namespace skywalker::robotics::vehicle
