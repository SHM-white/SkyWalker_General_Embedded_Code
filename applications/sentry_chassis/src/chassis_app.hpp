#pragma once

#include "chassis_telemetry.hpp"

#include <array>
#include <cstdint>
#include <communication/interboard/configured_interboard_transport.hpp>
#include <drivers/imu/bmi088_imu.hpp>
#include <robotics/vehicle/big_yaw_profile.hpp>
#include <robotics/vehicle/board_indicator.hpp>
#include <robotics/vehicle/chassis_profile.hpp>
#include <robotics/vehicle/motion_profile.hpp>

namespace skywalker::app {

class ChassisApp {
public:
    explicit ChassisApp(const robotics::vehicle::VehicleCalibration &cal);
    ChassisApp(const ChassisApp &) = delete;
    ChassisApp &operator=(const ChassisApp &) = delete;

    void init();
    [[noreturn]] void run();

private:
    struct InitStatus {
        int body = 0;
        int link = 0;
        int referee = 0;
        int steer_bus = 0;
        int drive_bus = 0;
        int big_bus = 0;
        int chassis = 0;
        int big_yaw = 0;
        int power = 0;

        bool steerStarted() const {
            return steer_bus == 0;
        }
        bool driveStarted() const {
            return drive_bus == 0;
        }
        bool bigStarted() const {
            return big_bus == 0;
        }
        bool hasFatalInitError() const {
            return link || referee || chassis || big_yaw || power;
        }
        bool chassisTransportReady(bool peer_online) const {
            return steerStarted() && driveStarted() && !chassis && !power && peer_online;
        }
        bool bigYawTransportReady(bool peer_online) const {
            return !big_yaw && !power && peer_online;
        }
    };

    struct CycleInputs {
        PeerSnapshot rx;
        RefereeState referee;
        BodyImuSnapshot body;
        motor::MotorSnapshot yaw_encoder;
    };

    struct ChassisStepResult {
        decltype(robotics::ChassisExecutionInputs::command) command;
        robotics::RunStatus status;
    };

    struct BigYawStepResult {
        decltype(robotics::BigYawExecutionInputs::request) request;
        robotics::RunStatus status;
        BigYawGate gate;
        bool heading_hold;
    };

    struct MotorSnapshots {
        robotics::BigYawFeedback feedback;
        motor::MotorSnapshot big;
        WheelSnapshots steer;
        WheelSnapshots drive;
        std::uint32_t local_motor_online = 0;
    };

    void step(core::PeriodicLoop &loop);
    CycleInputs acquireSnapshots() const;
    void syncPeerSession(const CycleInputs &inputs, const core::CycleTick &tick);
    ChassisStepResult stepChassis(const CycleInputs &inputs, const core::CycleTick &tick);
    BigYawStepResult stepBigYaw(const CycleInputs &inputs, const core::CycleTick &tick);
    void commitBuses(robotics::RunStatus &chassis_status);
    MotorSnapshots publishPeerState(const robotics::RunStatus &chassis_status);
    void updateIndicatorsAndTelemetry(const CycleInputs &inputs, const ChassisStepResult &chassis,
                                      const BigYawStepResult &big, const MotorSnapshots &motors,
                                      const core::CycleTick &tick);
    robotics::vehicle::DiagnosticReason classifyBoardReason(bool peer_online, const robotics::RunStatus &chassis,
                                                           const BigYawStepResult &big, bool active) const;

    const robotics::vehicle::VehicleCalibration &cal_;
    InitStatus init_{};
    robotics::vehicle::Diagnostics diagnostics_{};
    robotics::vehicle::BoardIndicator indicator_{};
    ChassisTelemetry telemetry_{};

    communication::ConfiguredInterBoardTransport transport_;
    communication::InterBoardEndpoint endpoint_;
    communication::RefereeReceiver referee_;
    std::uint64_t peer_boot_ = 0;

    std::array<motor::Motor, 4> steer_;
    std::array<motor::Motor, 4> drive_;
    motor::Motor big_drive_;
    const std::uint32_t feedback_timeout_ms_;
    const std::uint32_t disabled_encoder_timeout_ms_;
    motor::Group wheels_;
    motor::CanBus steer_bus_;
    motor::CanBus drive_bus_;
    motor::CanBus big_bus_;
    robotics::SwerveHardware hardware_;
    robotics::ChassisExecutor chassis_;

    control::QuaternionEkf estimator_;
    imu::Bmi088Imu body_source_;
    imu::ImuReceiver body_;
    robotics::ImuHeadingReference body_heading_{};
    robotics::ChassisMotionAdapter motion_;

    const robotics::BigYawExecutor::Config big_yaw_config_;
    robotics::BigYawWorldHeadingFollower heading_follower_;
    robotics::BigYawExecutor big_yaw_axis_;
};

} // namespace skywalker::app
