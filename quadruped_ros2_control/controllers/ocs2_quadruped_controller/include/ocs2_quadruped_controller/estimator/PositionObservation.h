#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace ocs2::legged_robot {

// The position sensor observes the first three KF states. Conditioning the
// whole state retains its velocity/foot correlations and updates uncertainty
// together with the mean. No velocity observation is inferred from the topic.
inline bool fuseExternalPosition(Eigen::VectorXd& state, Eigen::MatrixXd& covariance,
                                 const Eigen::Vector3d& position,
                                 const Eigen::Matrix3d& observationCovariance) {
    if (state.size()<3 || covariance.rows()!=state.size() || covariance.cols()!=state.size() ||
        !state.allFinite() || !covariance.allFinite() || !position.allFinite() ||
        !observationCovariance.allFinite()) return false;
    const Eigen::Matrix3d noise=.5*(observationCovariance+observationCovariance.transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(noise);
    if (eigen.info()!=Eigen::Success || eigen.eigenvalues().minCoeff()<0.) return false;
    const Eigen::Matrix3d innovation=covariance.topLeftCorner<3,3>()+noise;
    const Eigen::LDLT<Eigen::Matrix3d> solver(innovation);
    if (solver.info()!=Eigen::Success || !solver.isPositive() || solver.vectorD().minCoeff()<=0.) return false;
    const Eigen::MatrixXd gain=solver.solve(covariance.leftCols<3>().transpose()).transpose();
    const Eigen::VectorXd corrected=state+gain*(position-state.head<3>());
    Eigen::MatrixXd residual=Eigen::MatrixXd::Identity(state.size(),state.size());
    residual.leftCols<3>()-=gain;
    Eigen::MatrixXd posterior=residual*covariance*residual.transpose()+gain*noise*gain.transpose();
    if (!corrected.allFinite() || !posterior.allFinite()) return false;
    state=corrected;
    covariance=.5*(posterior+posterior.transpose()).eval();
    return true;
}
} // namespace ocs2::legged_robot
