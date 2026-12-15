#pragma once

#include <cstddef>
#include <cstdint>

namespace skywalker::robotics::diagnostics {

#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)
enum class Variable : std::uint16_t {
    ChassisMode = 0,
    ChassisState,
    ChassisReason,
    ChassisError,
    ChassisDtUs,
    ChassisVxCmd,
    ChassisVyCmd,
    ChassisWzCmd,

    BigYawState,
    BigYawReason,
    BigYawGate,
    BigYawArmed,
    BigYawWorldTarget,
    BigYawJointTarget,
    BigYawStagedRate,
    BigYawActualRate,
    BigYawHeadingTarget,
    BigYawHeadingErr,
    BigYawRateIntegral,
    BigYawEncoderRaw,
    BigYawEncoderUnwrapped,
    BigYawStopCount,
    BigYawCaptureCount,

    MotorBigYawTorque,
    MotorBigYawTemp,
    MotorBigYawState,
    MotorBigYawDriveStatus,
    MotorBigYawFault,

    SwerveSteer0Angle,
    SwerveSteer1Angle,
    SwerveSteer2Angle,
    SwerveSteer3Angle,
    SwerveDrive0Vel,
    SwerveDrive1Vel,
    SwerveDrive2Vel,
    SwerveDrive3Vel,
    SwerveDrive0Curr,
    SwerveDrive1Curr,
    SwerveDrive2Curr,
    SwerveDrive3Curr,

    ImuBodyGyroZ,
    ImuBodyAccelNorm,
    PeerOnline,
    PeerGimbalYaw,
    PeerGimbalRate,
    PeerReqAgeMs,
    RefereeOnline,
    RefereeChassisPower,
    RefereePowerLimit,
    RefereeBufferEnergy,
    LinkRxErrors,
    LinkTxDrops,
    PeerCrcErrors,
    PeerRejectedFrames,
    VehicleMotorStatus,

    Count,
};
#else
enum class Variable : std::uint16_t {
    GimbalMode = 0,
    GimbalState,
    GimbalDtUs,
    YawAngle,
    YawTarget,
    YawRate,
    PitchAngle,
    PitchTarget,
    JointAngle,
    JointRate,
    BigYawWorldRate,
    CarrierHeading,
    CarrierRate,
    ImuAccelNorm,
    LinkRxErrors,
    LinkTxDrops,

    PitchRate,
    YawVelReq,
    YawVelRef,
    YawEffort,
    PitchJoint,
    PitchVelReq,
    PitchVelRef,
    PitchEffort,

    MotorYawVel,
    MotorYawCurrent,
    MotorYawTemp,
    MotorPitchVel,
    MotorPitchTorque,
    MotorPitchTemp,

    BigYawTargetRate,
    BigYawActualRate,
    DualYawCenterErr,
    DualYawCenterRate,
    DualYawSlowRate,

    GimbalSource,
    GimbalReason,
    GimbalError,
    GimbalFlags,
    GimbalEvents,
    HeadImuReason,
    PeerOnline,

    ShooterFricLVel,
    ShooterFricRVel,
    ShooterDialVel,
    VisionActive,
    PeerCrcErrors,
    PeerRejectedFrames,
    VehicleMotorStatus,

    Count,
};
#endif

struct CatalogEntry {
    const char *name;
    const char *unit;
    std::uint8_t type;       // 1=float32, 2=int32, 3=uint32, 4=bool
    std::uint8_t value_size;
    std::uint16_t max_hz;
};

std::size_t catalogSize();
const CatalogEntry &catalogEntry(std::size_t index);
std::uint32_t catalogHash();

} // namespace skywalker::robotics::diagnostics
