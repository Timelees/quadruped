#pragma once
#include <sophus/so3.hpp>
#include <stdexcept>

namespace ocs2::legged_robot {
// Read only once the first valid acceleration sample has arrived.
template<class Interfaces>
double startupYaw(const Interfaces& imu) {
    if (imu.empty() || imu.back().get().get_interface_name() != "startup_yaw")
        throw std::invalid_argument("startupHeading requires the IMU startup_yaw interface");
    return imu.back().get().get_value();
}

// Gazebo only. Estimate a single missing IMU tick from two consecutive raw
// samples. Never feed a corrected orientation back into the timing detector.
struct ImuAlignment {
    double period = 0.;
    Eigen::Quaterniond previous = Eigen::Quaterniond::Identity();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();

    void apply(double dt, bool initialized, Eigen::Quaterniond &q, const Eigen::Vector3d &rate) {
        if (!(period > 0.))
            return;
        const Eigen::Quaterniond sample = q.normalized();
        if (initialized && dt > period) {
            const Eigen::Vector3d observed = Sophus::SO3d(previous.conjugate() * sample).log();
            const Eigen::Vector3d mean = .5 * (gyro + rate);
            const Eigen::Vector3d missing = (dt - period) * mean - observed;
            const double tick = period * mean.norm();
            if (tick > .00015 && missing.norm() < .16 * tick)
                q = sample * Sophus::SO3d::exp(period * rate).unit_quaternion();
        }
        previous = sample;
        gyro = rate;
    }
};
} // namespace ocs2::legged_robot
