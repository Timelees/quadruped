#pragma once
#include "NonlinearFilterBase.h"

namespace ocs2::legged_robot {
class OPESKF final : public NonlinearFilterBase {
  public:
    using NonlinearFilterBase::NonlinearFilterBase;
    void init() override;
    vector_t update(const rclcpp::Time &, const rclcpp::Duration &) override;

    void configureImu(double samplePeriod, double sigma);

  private:
    double imuPeriod_ = 0.;
    Eigen::Quaterniond previousImu_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d previousGyro_ = Eigen::Vector3d::Zero();
    void alignImu(double dt);
    void predict(double dt, const ESKFInput &u);
    void setCovarianceQ(ProcessNoiseCov &, double);
    void observeFeet();
    void injectErrorState(const StateVec &);
    void resetErrorState(const StateVec &);
    void fuseImuAttitude();
    void correctLinearized(const MeasVec &, const MeasJacobian &, const MeasCov &);
    void predictDistribution(const ESKFNominalState &prior, const ESKFInput &u, double dt, const StateCov &process);
    void updateDistribution(const MeasVec &innovation, const MeasJacobian &H, const MeasCov &noise);
    bool needsDynamics() const override { return true; }
};
} // namespace ocs2::legged_robot
