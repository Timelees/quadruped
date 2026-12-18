#pragma once
#include "NonlinearFilterBase.h"

namespace ocs2::legged_robot {
class MeanESKF final : public NonlinearFilterBase {
  public:
    using NonlinearFilterBase::NonlinearFilterBase;
    void init() override;
    vector_t update(const rclcpp::Time &, const rclcpp::Duration &) override;

  private:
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
