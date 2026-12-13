#include "robotics/diagnostics/sirin_link_catalog.hpp"

namespace skywalker::robotics::diagnostics {
namespace {

constexpr std::uint8_t kFloat32 = 1;
constexpr std::uint8_t kInt32 = 2;
constexpr std::uint8_t kUint32 = 3;
constexpr std::uint8_t kBool = 4;
constexpr CatalogEntry kCatalog[] = {
    {"gimbal.mode",          "-",     kUint32,  4,   50},
    {"gimbal.state",         "-",     kUint32,  4,   50},
    {"gimbal.dt_us",         "us",    kFloat32, 4, 1000},
    {"gimbal.yaw_angle",     "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_target",    "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_rate",      "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_angle",   "rad",   kFloat32, 4, 1000},
    {"gimbal.pitch_target",  "rad",   kFloat32, 4, 1000},
    {"gimbal.joint_angle",   "rad",   kFloat32, 4, 1000},
    {"gimbal.joint_rate",    "rad/s", kFloat32, 4, 1000},
    {"bigyaw.world_rate",    "rad/s", kFloat32, 4, 1000},
    {"carrier.heading",      "rad",   kFloat32, 4,  500},
    {"carrier.rate",         "rad/s", kFloat32, 4,  500},
    {"imu.accel_norm",       "m/s^2", kFloat32, 4,  500},
    {"link.rx_errors",       "-",     kUint32,  4,   50},
    {"link.tx_drops",        "-",     kUint32,  4,   50},

    {"gimbal.pitch_rate",    "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_vel_req",   "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_vel_ref",   "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_effort",    "A",     kFloat32, 4, 1000},
    {"gimbal.pitch_joint",   "rad",   kFloat32, 4, 1000},
    {"gimbal.pitch_vel_req", "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_vel_ref", "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_effort",  "Nm",    kFloat32, 4, 1000},

    {"motor.yaw_vel",        "rad/s", kFloat32, 4, 1000},
    {"motor.yaw_current",    "A",     kFloat32, 4,  500},
    {"motor.yaw_temp",       "degC",  kFloat32, 4,   50},
    {"motor.pitch_vel",      "rad/s", kFloat32, 4, 1000},
    {"motor.pitch_torque",   "Nm",    kFloat32, 4,  500},
    {"motor.pitch_temp",     "degC",  kFloat32, 4,   50},

    {"bigyaw.target_rate",   "rad/s", kFloat32, 4,  500},
    {"bigyaw.actual_rate",   "rad/s", kFloat32, 4,  500},
    {"dual_yaw.center_err",  "rad",   kFloat32, 4,  500},
    {"dual_yaw.center_rate", "rad/s", kFloat32, 4,  500},
    {"dual_yaw.slow_rate",   "rad/s", kFloat32, 4,  500},

    {"gimbal.source",        "-",     kUint32,  4,   50},
    {"gimbal.reason",        "-",     kUint32,  4,   50},
    {"gimbal.error",         "-",     kInt32,   4,   50},
    {"gimbal.flags",         "-",     kUint32,  4,  200},
    {"gimbal.events",        "-",     kUint32,  4,  200},
    {"head_imu.reason",      "-",     kUint32,  4,   50},
    {"peer.online",          "-",     kBool,    1,   50},

    {"shooter.fric_l_vel",   "rad/s", kFloat32, 4,  200},
    {"shooter.fric_r_vel",   "rad/s", kFloat32, 4,  200},
    {"shooter.dial_vel",     "rad/s", kFloat32, 4,  200},
    {"vision.active",        "-",     kBool,    1,  100},
};
constexpr std::size_t kCatalogSize = sizeof(kCatalog) / sizeof(kCatalog[0]);
static_assert(kCatalogSize == static_cast<std::size_t>(Variable::Count));

constexpr std::uint32_t hashCatalog() {
    std::uint32_t hash = 2166136261u;
    const auto mix = [&hash](std::uint8_t byte) { hash = (hash ^ byte) * 16777619u; };
    for (std::size_t index = 0; index < kCatalogSize; ++index) {
        const CatalogEntry &entry = kCatalog[index];
        mix(static_cast<std::uint8_t>(index));
        mix(static_cast<std::uint8_t>(index >> 8));
        for (const char *byte = entry.name; *byte != '\0'; ++byte) {
            mix(static_cast<std::uint8_t>(*byte));
        }
        for (const char *byte = entry.unit; *byte != '\0'; ++byte) {
            mix(static_cast<std::uint8_t>(*byte));
        }
        mix(entry.type);
    }
    return hash;
}

constexpr std::uint32_t kCatalogHash = hashCatalog();

} // namespace

std::size_t catalogSize() {
    return kCatalogSize;
}

const CatalogEntry &catalogEntry(std::size_t index) {
    return kCatalog[index];
}

std::uint32_t catalogHash() {
    return kCatalogHash;
}

} // namespace skywalker::robotics::diagnostics
