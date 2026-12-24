#pragma once

#include <Eigen/Core>

namespace ocs2::legged_robot {

// Compute X F^T without constructing a sparse matrix. Each retained coefficient
// adds one contiguous column. Only exact zeros are skipped.
template <typename Matrix, typename Jacobian>
auto multiplySparseTranspose(const Matrix& x, const Jacobian& F) {
    Eigen::Matrix<double, Matrix::RowsAtCompileTime, Jacobian::RowsAtCompileTime> result(x.rows(), F.rows());
    result.setZero();
    for (Eigen::Index k = 0; k < F.cols(); ++k) {
        for (Eigen::Index i = 0; i < F.rows(); ++i) {
            const double coefficient = F(i, k);
            if (coefficient != 0.) result.col(i) += coefficient * x.col(k);
        }
    }
    return result;
}

// F P F^T, preserving all cross terms even before symmetrization.
template <typename Jacobian, typename Covariance>
auto propagateCovariance(const Jacobian& F, const Covariance& P) {
    const Covariance pt = P.transpose();
    const Eigen::Matrix<double, Jacobian::RowsAtCompileTime, Covariance::RowsAtCompileTime> fp =
        multiplySparseTranspose(pt, F).transpose();
    return multiplySparseTranspose(fp, F);
}

} // namespace ocs2::legged_robot
