#pragma once

#include "gimbal_telemetry.hpp"
#include "head_imu_tracker.hpp"

#include <cstdint>
#include <communication/interboard/configured_interboard_transport.hpp>
#include <drivers/imu/bmi088_imu.hpp>
#include <drivers/motor/can_bus.hpp>
#include <robotics/command/rc_control_adapter.hpp>
#include <robotics/command/receiver_sources.hpp>
#include <robotics/vehicle/board_indicator.hpp>
#include <robotics/vehicle/gimbal_profile.hpp>
#include <robotics/vehicle/manual_profile.hpp>
#include <robotics/vehicle/shooter_profile.hpp>
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
#include <communication/vision/ab_protocol.hpp>
#include <communication/vision/vision_receiver.hpp>
#endif

namespace skywalker::app {

class GimbalApp {
public:
    explicit GimbalApp(const robotics::vehicle::VehicleCalibration &cal);
    GimbalApp(const GimbalApp &) = delete;
    GimbalApp &operator=(const GimbalApp &) = delete;

    void init();
    [[noreturn]] void run();

private:
    struct InitStatus {
        int link = 0;
        int command = 0;
        int carrier_imu = 0;
        int head_imu = 0;
        int yaw_bus = 0;
        int pitch_bus = 0;
        int vision_imu = 0;
        int gimbal = 0;
        int dual_yaw = 0;
        int shooter = 0;
        int power = 0;

        bool yawStarted() const {
            return yaw_bus == 0;
        }
        bool pitchStarted() const {
            return pitch_bus == 0;
        }
        bool setupReady() const {
            // Carrier and head IMU readiness gate their respective paths independently.
            return !command && yawStarted() && pitchStarted() && !gimbal && !vision_imu && !power;
        }
    };

    struct CycleSnapshots {
        imu::Snapshot carrier;
        imu::Snapshot head;
        GimbalPeerSnapshot peer;
        motor::MotorSnapshot yaw;
        motor::MotorSnapshot pitch;
        bool have_action_snapshot;
        const communication::RemoteReceiver::Snapshot &remote;
    };

    struct OperatorAuthority {
        robotics::RcControlState state;
        std::uint32_t startup_reasons;
        std::uint32_t session;
        bool operator_authorized;
        bool autonomous_allowed;
        bool gimbal_allowed;
        robotics::AutonomousMode effective_autonomous = robotics::AutonomousMode::None;
        float cruise_spin_rate_rad_s = 0;
        bool cruise_spin_rate_override = false;
        bool cruise_selected;
        bool have_decision;
        bool decision_matches;
        bool chassis_command_fresh;
        bool chassis_permission_ok;
    };

    struct SensorState {
        const CycleSnapshots &snap;
        GimbalCarrierHeading heading;
        HeadImuState head;
        bool heading_fresh;
        bool pitch_valid;
        bool joint_valid;
        bool peer_feedback_valid;
    };

    struct ResolvedGimbalCommand {
        robotics::GimbalExecutionInputs input{};
        float raw_head_rate_rad_s = 0;
        float raw_pitch_rate_rad_s = 0;
        bool head_source_changed = false;
        bool scan_entered = false;
        bool vision_selected = false;
        bool vision_active = false;
        float vision_angle_rad = 0;
        float vision_rate_rad_s = 0;
        float vision_acceleration_rad_s2 = 0;
        float vision_pitch_rad = 0;
        float vision_pitch_rate_rad_s = 0;
        float vision_pitch_acceleration_rad_s2 = 0;
    };

    struct GimbalStepResult {
        robotics::GimbalExecutionInputs input;
        robotics::DualYawAllocatorInputs alloc_input;
        GimbalAllocation allocation;
        robotics::RunStatus status;
        float head_yaw_target_rad;
        float head_pitch_target_rad;
        bool head_direct_active;
        bool yaw_limit_clamped;
        bool rate_session_changed;
        bool yaw_running;
        bool big_channel_authorized;
        bool big_channel_ready;
    };

    struct PublishedCycleState {
        motor::MotorSnapshot friction_left;
        motor::MotorSnapshot friction_right;
        motor::MotorSnapshot dial;
        std::uint32_t local_motor_online = 0;
    };

    void step(core::PeriodicLoop &loop);
    CycleSnapshots acquireSnapshots();
    OperatorAuthority updateOperatorAuthority(const CycleSnapshots &snap, const core::CycleTick &tick);
    robotics::SpinSpeedProfile::Output updateSpin(const OperatorAuthority &auth, const core::CycleTick &tick);
    SensorState evaluateSensors(const CycleSnapshots &snap, const core::CycleTick &tick);
    ResolvedGimbalCommand resolveGimbalCommand(const OperatorAuthority &auth, const SensorState &sensors,
                                              const CycleSnapshots &snap, const core::CycleTick &tick);
    GimbalStepResult stepDualYawAndGimbal(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                         const SensorState &sensors, const CycleSnapshots &snap,
                                         const core::CycleTick &tick);
    void stepVisionFeedbackAndFeeder(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                     const SensorState &sensors, const GimbalStepResult &gimbal_res,
                                     const core::CycleTick &tick);
    PublishedCycleState publishInterboardAndCommit(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                                  const SensorState &sensors, GimbalStepResult &gimbal_res,
                                                  const robotics::SpinSpeedProfile::Output &spin_out,
                                                  const core::CycleTick &tick);
    void updateIndicatorsAndTelemetry(const ResolvedGimbalCommand &cmd, const OperatorAuthority &auth,
                                      const SensorState &sensors, const GimbalStepResult &gimbal_res,
                                      const PublishedCycleState &published, const core::CycleTick &tick);
    robotics::vehicle::DiagnosticReason classifyBoardReason(const ResolvedGimbalCommand &cmd,
                                                           const OperatorAuthority &auth, const SensorState &sensors,
                                                           const GimbalStepResult &gimbal_res) const;

    const robotics::vehicle::VehicleCalibration &cal_;
    InitStatus init_{};
    robotics::vehicle::Diagnostics diagnostics_{robotics::vehicle::DiagnosticLayout::GimbalResponse};
    robotics::vehicle::BoardIndicator indicator_{};
    GimbalTelemetry telemetry_{};

    communication::ConfiguredInterBoardTransport transport_;
    communication::InterBoardEndpoint endpoint_;
    communication::RemoteReceiver remote_;
    robotics::RemoteSource remote_source_;
#if DT_HAS_ALIAS(vision_uart) && IS_ENABLED(CONFIG_SKYWALKER_VISION_RECEIVER)
    communication::vision::AbProtocol vision_protocol_;
    communication::vision::VisionReceiver vision_;
    robotics::VisionSource vision_source_;
#endif
#if DT_HAS_ALIAS(navigation_uart) && IS_ENABLED(CONFIG_SKYWALKER_NAVIGATION_RECEIVER)
    communication::navigation::NavigationReceiver navigation_;
    robotics::NavigationSource navigation_source_;
#endif
#if IS_ENABLED(CONFIG_SKYWALKER_REFEREE) && IS_ENABLED(CONFIG_SKYWALKER_INTERBOARD_ENDPOINT)
    robotics::InterBoardRefereeSource referee_source_;
#endif

    const robotics::CommandManager::Config command_config_;
    robotics::CommandManager commands_;
    robotics::RcControlAdapter controls_;
    communication::RemoteReceiver::Snapshot remote_frame_{};
    robotics::CommandSnapshot frame_{};
    std::uint64_t last_peer_boot_ = 0;
    bool was_peer_online_ = false;
    std::uint64_t next_send_ms_ = 0;
    std::uint32_t request_sequence_ = 0;

    control::QuaternionEkf onboard_estimator_;
    imu::Bmi088Imu onboard_source_;
    imu::ImuReceiver onboard_;
    imu::DmImuCanSource head_source_;
    imu::ImuReceiver head_;
    HeadImuTracker head_tracker_{};
    ManualHeadTarget manual_target_{};
    const robotics::HeadImuVisionController::Config vision_imu_config_;
    robotics::HeadImuVisionController vision_control_;
    robotics::DualYawMotionAllocator dual_yaw_;
    const robotics::SpinSpeedProfile::Config spin_config_;
    SpinController spin_;

    motor::Motor yaw_;
    motor::Motor pitch_;
    motor::CanBus yaw_bus_;
    motor::CanBus pitch_bus_;
    motor::Group group_;
    const control::PositionMotor::Config yaw_motor_config_;
    const control::PositionMotor::Config pitch_motor_config_;
    robotics::GimbalExecutor gimbal_;
    motor::Motor friction_left_;
    motor::Motor friction_right_;
    motor::Motor dial_;
    motor::Group friction_group_;
    motor::Group dial_group_;
    robotics::ShooterExecutor shooter_;

    bool head_direct_session_previous_ = false;
    bool scan_entry_pending_ = false;
    bool scan_was_selected_ = false;
    bool gimbal_was_active_ = false;
    robotics::ControlSource last_head_source_ = robotics::ControlSource::None;
    std::uint64_t last_big_local_ready_ms_ = 0;
};

} // namespace skywalker::app
