#pragma once
#include <control/planar_yaw.hpp>
#include <drivers/imu/imu.hpp>
#include <drivers/imu/imu_state.hpp>
#include <control/attitude_ekf.hpp>
#include <zephyr/device.h>
namespace skywalker::imu {
class Bmi088Imu final : public ImuSource {
public:
    struct Config {
        core::TimeUs sample_period_us = 1000, temperature_period_us = 10000, max_input_skew_us = 2000;
        core::OrientationReference reference{1, 1};
        core::Quaternion sensor_to_body{};
        Freshness freshness{};
        // EKF provides attitude and bias. Raw accel/gyro publish independently;
        // before the estimator is initialized, gyro is published without bias.
        bool correct_gyro_bias = false;
        // Opt-in independent yaw, calibrated/integrated at the gyro acquisition rate.
        // Mutually exclusive with EKF bias correction of the published raw gyro.
        bool planar_yaw_enabled = false;
        // Sensor offset from the carrier rotation center in body frame (meters).
        // Non-zero removes centripetal acceleration w x (w x r) before publishing/EKF.
        core::Vec3 lever_arm_m{};
    };
    Bmi088Imu(const device *accel, const device *gyro, const Config &c, control::QuaternionEkf *estimator = nullptr)
        : accel_(accel), gyro_(gyro), config_(c), estimator_(estimator), state_(c.freshness) {
    }
    int init() override;
    int service() override;
    Snapshot snapshot() const override {
        return state_.snapshot();
    }

private:
    const device *accel_, *gyro_;
    Config config_;
    control::QuaternionEkf *estimator_;
    ImuState state_;
    control::PlanarYawIntegrator planar_yaw_;
    core::TimeUs next_sample_ = 0, next_temperature_ = 0;
    bool initialized_ = false;
};
}
