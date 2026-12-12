#include "robotics/diagnostics/sirin_link_catalog.hpp"

namespace skywalker::robotics::diagnostics {
namespace {

constexpr std::uint8_t kFloat32 = 1;
constexpr std::uint8_t kUint32 = 3;
constexpr CatalogEntry kCatalog[] = {
    {"gimbal.mode",        "-",     kUint32,  4,   50},
    {"gimbal.state",       "-",     kUint32,  4,   50},
    {"gimbal.dt_us",       "us",    kFloat32, 4, 1000},
    {"gimbal.yaw_angle",   "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_target",  "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_rate",    "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_angle", "rad",   kFloat32, 4, 1000},
    {"gimbal.pitch_target","rad",   kFloat32, 4, 1000},
    {"gimbal.joint_angle", "rad",   kFloat32, 4, 1000},
    {"gimbal.joint_rate",  "rad/s", kFloat32, 4, 1000},
    {"bigyaw.world_rate",  "rad/s", kFloat32, 4, 1000},
    {"carrier.heading",    "rad",   kFloat32, 4,  500},
    {"carrier.rate",       "rad/s", kFloat32, 4,  500},
    {"imu.accel_norm",     "m/s^2", kFloat32, 4,  500},
    {"link.rx_errors",     "-",     kUint32,  4,   50},
    {"link.tx_drops",      "-",     kUint32,  4,   50},
};
constexpr std::size_t kCatalogSize = sizeof(kCatalog) / sizeof(kCatalog[0]);
static_assert(kCatalogSize == static_cast<std::size_t>(Variable::LinkTxDrops) + 1);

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
