#pragma once

#include <cmath>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gz_quadruped_hardware
{
// Six-axis complementary attitude estimate. No simulator orientation input.
// Gravity constrains tilt only. Heading starts at zero and remains relative.
class ImuAttitude
{
public:
    double tilt_gain = 0.5;        // s^-1, engineering default, not calibrated
    double gravity_tolerance = 0.15; // relative acceleration-norm gate

    bool update(double stamp, const gz::math::Vector3d& gyro,
                const gz::math::Vector3d& acceleration)
    {
        if (!std::isfinite(stamp) || !gyro.IsFinite() || !acceleration.IsFinite())
            return false;
        const double norm = acceleration.Length();
        const bool gravity_valid = std::abs(norm - 9.81) < gravity_tolerance * 9.81;
        if (have_stamp_ && stamp < previous_stamp_) {
            initialized_ = false;
            initialization_samples_ = 0;
            orientation_ = gz::math::Quaterniond(1, 0, 0, 0);
            startup_delta_ = orientation_;
            startup_yaw_ = 0.;
        } else if (have_stamp_ && stamp == previous_stamp_) {
            return false;
        }
        const double dt = have_stamp_ ? stamp - previous_stamp_ : 0.0;
        previous_stamp_ = stamp;
        have_stamp_ = true;
        if (!initialized_) {
            // Preserve relative motion while waiting for the gravity gate.
            // A gap breaks the gyro chain, so restart the relative frame.
            if (dt > 0.02) {
                startup_delta_ = gz::math::Quaterniond(1, 0, 0, 0);
            } else if (dt > 0. && gyro.SquaredLength() > 0.) {
                startup_delta_ = startup_delta_ * gz::math::Quaterniond(gyro, gyro.Length() * dt);
                startup_delta_.Normalize();
            }
            // Require a continuous quiet window. A single impact sample can
            // have a gravity-like norm while pointing far from vertical.
            if (!gravity_valid || gyro.Length() > 0.1) {
                initialization_samples_ = 0;
                return false;
            }
            if (initialization_samples_ == 0 || dt > 0.02 ||
                (acceleration - initialization_sum_ / initialization_samples_).Length() > 0.3) {
                initialization_start_ = stamp;
                initialization_sum_ = acceleration;
                initialization_samples_ = 1;
                return false;
            }
            initialization_sum_ += acceleration;
            ++initialization_samples_;
            if (stamp - initialization_start_ < 0.2 || initialization_samples_ < 20)
                return false;
            // Stationary start required. Specific force points upwards at rest.
            const auto mean = initialization_sum_ / initialization_samples_;
            const double roll = std::atan2(mean.Y(), mean.Z());
            const double pitch = std::atan2(-mean.X(),
                std::hypot(mean.Y(), mean.Z()));
            orientation_ = gz::math::Quaterniond(roll, pitch, 0.0);
            // D = R_first^T R_quiet. Choose zero heading at the first gyro
            // sample instead of the quiet sample, without changing the AHRS.
            startup_yaw_ = -(orientation_ * startup_delta_.Inverse()).Yaw();
            initialized_ = true;
            return true;
        }
        if (!(dt > 0.0))
            return false; // Do not integrate duplicate/out-of-order samples.
        if (dt > 0.1)
            return false; // Hold attitude across missing data, never query truth.
        gz::math::Vector3d rate = gyro;
        if (gravity_valid) {
            const auto up = orientation_.RotateVectorReverse(gz::math::Vector3d(0, 0, 1));
            rate += tilt_gain * (acceleration / norm).Cross(up);
        }
        const double speed = rate.Length();
        if (speed > 1e-12)
            orientation_ = orientation_ * gz::math::Quaterniond(rate / speed, speed * dt);
        orientation_.Normalize();
        return true;
    }

    double startupYaw() const { return startup_yaw_; }

    const gz::math::Quaterniond& orientation() const { return orientation_; }

private:
    gz::math::Quaterniond startup_delta_{1, 0, 0, 0};
    double startup_yaw_ = 0.;
    bool initialized_ = false;
    bool have_stamp_ = false;
    double previous_stamp_ = 0.0;
    double initialization_start_ = 0.0;
    unsigned int initialization_samples_ = 0;
    gz::math::Vector3d initialization_sum_{0, 0, 0};
    gz::math::Quaterniond orientation_{1, 0, 0, 0};
};
} // namespace gz_quadruped_hardware
