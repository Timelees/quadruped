#pragma once
#include <Eigen/Core>
#include <array>

namespace ocs2::legged_robot
{
// D: kinematic velocity, E: adaptive gains, F: relative slip, G: momentum consistency.
struct KinematicSTA
{
    using Vec = Eigen::Vector3d;
    using Six = Eigen::Matrix<double,6,1>;
    using Feet = Eigen::Matrix<double,3,4>;
    Vec velocity = Vec::Zero(), integral = Vec::Zero(), output = Vec::Zero();
    Vec mean = Vec::Zero(), variance = Vec::Zero();
    Feet slip = Feet::Zero(), slipRate = Feet::Zero();
    Six momentum = Six::Zero(), wrench = Six::Zero();
    double nis = 0., multiplier = 1., consistency = 1.;
    bool ready = false, momentumReady = false, learning = false;

    void updateMomentum(double dt, const Six& measured, const Six& rate, double mass);
    void update(double dt, char variant, const Vec& predicted, const Vec& imuAcceleration,
                const Eigen::Matrix3d& velocityCov, const Feet& contactVelocity,
                const Eigen::Vector4d& weights, const Eigen::Vector4d& frictionUsage,
                double sigma, double bandwidth, double limit, double gain, double lpf);
};
}
