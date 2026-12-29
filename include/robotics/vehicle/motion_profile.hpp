#pragma once
#include <robotics/chassis/imu_heading.hpp>
#include <robotics/vehicle/calibration.hpp>
namespace skywalker::robotics::vehicle {
// Bench-only opt-ins. Confirm common forward startup pose and both IMU mounting transforms.
inline constexpr bool startup_heading_alignment_confirmed = false;
// One compile-time backend choice. The wire mode is always a world-rate intent;
// this enum only selects which local motor backend executes it.
enum class BigYawBackend { NativeVelocity, MitVelocity, MitHeading };
#ifdef SKYWALKER_BIG_YAW_BACKEND_OVERRIDE
inline constexpr auto big_yaw_backend = SKYWALKER_BIG_YAW_BACKEND_OVERRIDE;
#elif defined(SKYWALKER_BIG_YAW_BACKEND_MODE)
#if SKYWALKER_BIG_YAW_BACKEND_MODE == 0
inline constexpr auto big_yaw_backend = BigYawBackend::NativeVelocity;
#elif SKYWALKER_BIG_YAW_BACKEND_MODE == 1
inline constexpr auto big_yaw_backend = BigYawBackend::MitVelocity;
#elif SKYWALKER_BIG_YAW_BACKEND_MODE == 2
inline constexpr auto big_yaw_backend = BigYawBackend::MitHeading;
#else
#error "SKYWALKER_BIG_YAW_BACKEND_MODE must be 0 (NativeVelocity), 1 (MitVelocity), or 2 (MitHeading)"
#endif
#else
inline constexpr auto big_yaw_backend = BigYawBackend::NativeVelocity;
#endif
inline constexpr bool big_yaw_native_velocity_profile_confirmed = big_yaw_backend == BigYawBackend::NativeVelocity;
inline constexpr bool big_yaw_mit_mode_confirmed = big_yaw_backend == BigYawBackend::MitVelocity ||
                                                   big_yaw_backend == BigYawBackend::MitHeading;
inline constexpr bool big_yaw_heading_lock_enabled = big_yaw_backend == BigYawBackend::MitHeading;
inline constexpr ChassisMotionAdapter::Config chassisMotionConfig(const VehicleCalibration &cal = kActiveCalibration) {
    ChassisMotionAdapter::Config c{};
    c.frame = ChassisMotionAdapter::Frame::Body;
    c.compensation_enabled = false;
    c.startup_alignment_confirmed = startup_heading_alignment_confirmed;
    c.spin_forward_scale = cal.chassis.spin_forward_scale;
    c.spin_lateral_scale = cal.chassis.spin_lateral_scale;
    c.max_wz_rad_s = cal.chassis.max_wz_rad_s;
    return c;
}
static_assert(chassisMotionConfig().max_wz_rad_s > 0);
}
