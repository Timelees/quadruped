#pragma once
#include <sophus/se3.hpp>

namespace ocs2::legged_robot::invariant {
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Sophus::SO3d;

// Columns of [R p v f1 ... f4]. The tangent ordering is p,v,phi,f1,...,f4.
template <class State, class Fn> void translations(State &s, Fn fn) {
    fn(0, s.p);
    fn(3, s.v);
    for (int i = 0; i < 4; ++i)
        fn(9 + 3 * i, s.f[i]);
}

// World yaw change for a live state in the local chart. Body attitude
// errors, biases, held rates and patch heights do not change coordinates.
template <class State, class Cov>
void rotateWorld(State &s, Cov &P, const Matrix3d &turn, const Vector3d &origin) {
    s.q = Eigen::Quaterniond(turn) * s.q;
    translations(s, [&](int j, Vector3d &a) {
        if (j == 3) a = turn * a;
        else a = origin + turn * (a - origin);
        P.template middleRows<3>(j) = (turn * P.template middleRows<3>(j)).eval();
        P.template middleCols<3>(j) = (P.template middleCols<3>(j) * turn.transpose()).eval();
    });
}

// Change the entire covariance, including correlations with the Euclidean tail.
// phi=R theta_body, rho_a=da+[a]x phi. Use block shears to avoid dense products.
template <class State, class Cov> void changeChart(const State &s, Cov &P, bool toInvariant) {
    const Matrix3d rotation = s.q.toRotationMatrix();
    auto rotate = [&](const Matrix3d &r) {
        P.template middleRows<3>(6) = (r * P.template middleRows<3>(6)).eval();
        P.template middleCols<3>(6) = (P.template middleCols<3>(6) * r.transpose()).eval();
    };
    if (toInvariant)
        rotate(rotation);
    translations(s, [&](int j, const Vector3d &a) {
        const Matrix3d m = (toInvariant ? 1. : -1.) * SO3d::hat(a);
        P.template middleRows<3>(j).noalias() += m * P.template middleRows<3>(6);
        P.template middleCols<3>(j).noalias() += P.template middleCols<3>(6) * m.transpose();
    });
    if (!toInvariant)
        rotate(rotation.transpose());
}

// Integrate the old and new body rates by the trapezoidal rule. A gyro
// sample affects both the group increment and the stored endpoint rate.
template <class State, class Cov>
void transition(Cov &A, const State &next, const Matrix3d &r, const Vector3d &angle,
                const Vector3d &externalAcceleration, double dt, double imuWeight = 1.) {
    A.setIdentity();
    const Matrix3d g = SO3d::hat(externalAcceleration);
    const Matrix3d D = r * SO3d::leftJacobian(angle) * (.5 * dt);
    A.template block<3, 3>(0, 3) = dt * Matrix3d::Identity();
    A.template block<3, 3>(3, 6) = dt * g;
    A.template block<3, 3>(0, 6) = .5 * dt * dt * g;
    A.template block<3, 3>(3, 21) = -dt * imuWeight * r;
    A.template block<3, 3>(0, 21) = -.5 * dt * dt * imuWeight * r;
    A.template block<3, 3>(6, 31) = D;
    translations(next, [&](int j, const Vector3d &a) { A.template block<3, 3>(j, 31) = SO3d::hat(a) * D; });
    A.template block<21, 3>(0, 24) = -A.template block<21, 3>(0, 31);
    A.template block<3, 3>(31, 31).setZero();
    A.template block<3, 3>(31, 24) = -Matrix3d::Identity();
}

// d Log(Exp(d+epsilon) Exp(-d)) / d epsilon = J_l(d). Each translation
// shares phi. Use the ad series near zero to avoid cancellation in theta^-4.
inline Matrix3d crossJacobian(const Vector3d &rho, const Vector3d &phi) {
    if (phi.squaredNorm() >= 1e-4)
        return Sophus::SE3d::jacobianUpperRightBlock(rho, phi);
    const Matrix3d W = SO3d::hat(phi), U = SO3d::hat(rho);
    const Matrix3d W2 = W * W, second = W * U + U * W;
    return .5 * U + second / 6. + (W2 * U + second * W) / 24. + (W2 * second + second * W2) / 120.;
}

// Preserve the two unobservable global translation directions N in the
// reset. The closest reset to J satisfying G*N=N is G=J+(I-J)*N*N^T/5.
// Factor G=J*(I+(J^-1-I)*N*N^T/5) so the full group reset stays sparse.
template <class Cov> void preserveOrigin(const Vector3d &phi, Cov &P) {
    constexpr int anchors[] = {0, 9, 12, 15, 18};
    const Eigen::Matrix<double, 3, 2> delta =
        (SO3d::leftJacobianInverse(phi) - Matrix3d::Identity()).leftCols<2>() / 5.;
    auto rows = P.template topRows<2>().eval();
    for (int i = 1; i < 5; ++i)
        rows += P.template middleRows<2>(anchors[i]);
    for (int j : anchors)
        P.template middleRows<3>(j).noalias() += delta * rows;
    auto cols = P.template leftCols<2>().eval();
    for (int i = 1; i < 5; ++i)
        cols += P.template middleCols<2>(anchors[i]);
    for (int j : anchors)
        P.template middleCols<3>(j).noalias() += cols * delta.transpose();
}

template <class State, class Vec, class Cov> void retract(State &s, const Vec &d, Cov &P) {
    const Vector3d phi = d.template segment<3>(6);
    const auto turn = SO3d::exp(phi);
    const Matrix3d J = SO3d::leftJacobian(phi);
    s.q = (turn.unit_quaternion() * s.q).normalized();
    translations(s, [&](int j, Vector3d &a) {
        const Vector3d rho = d.template segment<3>(j);
        a = turn * a + J * rho;
        const Matrix3d Q = crossJacobian(rho, phi);
        auto rows = P.template middleRows<3>(j);
        auto cols = P.template middleCols<3>(j);
        rows = (J * rows + Q * P.template middleRows<3>(6)).eval();
        cols = (cols * J.transpose() + P.template middleCols<3>(6) * Q.transpose()).eval();
    });
    P.template middleRows<3>(6) = (J * P.template middleRows<3>(6)).eval();
    P.template middleCols<3>(6) = (P.template middleCols<3>(6) * J.transpose()).eval();
    s.ba += d.template segment<3>(21);
    s.bg += d.template segment<3>(24);
    s.terrain += d.template segment<4>(27);
    s.omega += d.template segment<3>(31);
}
} // namespace ocs2::legged_robot::invariant
