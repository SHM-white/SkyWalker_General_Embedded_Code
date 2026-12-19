#pragma once

#include <robotics/vehicle/vehicle_calibration.hpp>
#if defined(CONFIG_SKYWALKER_VEHICLE_TEMPLATE)
#include <robotics/vehicle/profiles/template_vehicle.hpp>
#elif defined(CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER)
#include CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER
#else
#include <robotics/vehicle/profiles/sentry.hpp>
#endif

namespace skywalker::robotics::vehicle {

inline constexpr const VehicleCalibration &activeCalibration() noexcept {
#if defined(CONFIG_SKYWALKER_VEHICLE_TEMPLATE)
    return profiles::kTemplateCalibration;
#elif defined(CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER)
    return profiles::kCustomCalibration;
#else
    return profiles::kSentryCalibration;
#endif
}

inline constexpr VehicleCalibration kActiveCalibration = activeCalibration();
static_assert(kActiveCalibration.isValid());

} // namespace skywalker::robotics::vehicle
