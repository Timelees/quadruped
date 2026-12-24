#pragma once
#include <Eigen/Core>
#include <cmath>

namespace ocs2::legged_robot::invariant {

// Conditional factorization of two velocity predictions from one prior.
// Density squared, per body axis. Difference noise is orthogonal to blend noise.
struct DualNoise {
    double difference, weight, fused;
    DualNoise(double imu, double force, double cross)
        : difference(imu + force - 2.*cross), weight((imu - cross)/difference),
          fused((imu*force - cross*cross)/difference) {}
};

struct AccelerationInput {
    Eigen::Vector3d body;
    double density2;
    double imuWeight;
};
} // namespace ocs2::legged_robot::invariant
