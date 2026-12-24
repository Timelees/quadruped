#pragma once
#include "NonlinearFilterBase.h"

namespace ocs2::legged_robot {
class IteratedEKF final : public NonlinearFilterBase {
  public:
    using NonlinearFilterBase::NonlinearFilterBase;
    void init() override;
    vector_t update(const rclcpp::Time &, const rclcpp::Duration &) override;

  private:
    static constexpr int iterationLimit_ = 6;
    void predict(double dt, const ESKFInput &u);
    void setCovarianceQ(ProcessNoiseCov &, double);
    void observeFeet();
    void injectErrorState(const StateVec &);
    void resetErrorState(const StateVec &);
    MeasVec observationChange(const StateVec &, const MeasJacobian &) const;
    void correctLinearized(const MeasVec &, const MeasJacobian &, const MeasCov &);
    void predictDistribution(const ESKFNominalState &prior, const ESKFInput &u, double dt, const StateCov &process);
    void updateDistribution(const MeasVec &innovation, const MeasJacobian &H, const MeasCov &noise);
};
} // namespace ocs2::legged_robot
