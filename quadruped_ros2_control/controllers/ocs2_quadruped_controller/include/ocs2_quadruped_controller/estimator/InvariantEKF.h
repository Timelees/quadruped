#pragma once
#include "NonlinearFilterBase.h"
#include "MomentumPrediction.h"

namespace ocs2::legged_robot {
// Right error X_true X_hat^-1 on SE_6(3), additive IMU biases, patch heights
// and held angular rate. Only the shared support and odometry APIs use local P.
class InvariantEKF final : public NonlinearFilterBase {
  public:
    using NonlinearFilterBase::NonlinearFilterBase;
    void init() override;
    vector_t update(const rclcpp::Time &, const rclcpp::Duration &) override;

  private:
    double stableTime_ = 0.;
    double accelerationVariance_ = 0.;
    void updateFeet(const std::vector<int>& rows, double dt);
    void refineFeet(const StateVec& d);
    void injectCorrection(const StateVec& d);
    bool previousImuValid_ = false;
    Eigen::Quaterniond previousImu_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d previousGyro_ = Eigen::Vector3d::Zero();
    void fuseMomentum(double dt, invariant::AccelerationInput& input);
    void predict(double dt, const ESKFInput &u);
    void setCovarianceQ(ProcessNoiseCov &, double, double accelDensity2);
    void observeFeet();
    void correct(const Eigen::VectorXd &innovation, const Eigen::MatrixXd &H, const Eigen::MatrixXd &noise);
};
} // namespace ocs2::legged_robot
