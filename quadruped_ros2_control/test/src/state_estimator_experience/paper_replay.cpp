#include "legacy35/Legacy35.h"
#include <iostream>
#include <stdexcept>
using namespace ocs2::legged_robot::legacy35;

static constexpr Method methods[] = {Method::ESKF, Method::Invariant, Method::Iterated,
                                     Method::UKF,  Method::Mean,      Method::OPESKF};

static void test() {
    Input u{.005,
            9.,
            V(.2, .1, 9.81),
            V(.12, -.23, .02),
            Feet::Random(),
            Feet::Zero(),
            R3::Identity(),
            {true, true, true, true},
            true};
    u.force.row(2).setConstant(9. * 9.81 / 4);
    Filter f(Method::OPESKF, u, expSO3(V(.1, .2, -.1)), .019);
    Mat A = Mat::Random(36, 36), Pm = A * A.transpose() + Mat::Identity(36, 36);
    Mat M = Mat::Identity(36, 30);
    M.block<3, 3>(30, 6).setIdentity();
    M.block<3, 3>(33, 15).setIdentity();
    Vec phi = Vec::Zero(36);
    phi.tail(6) = Vec::Random(6) * .04;
    Mat W = Pm.ldlt().solve(M);
    Mat gls = (M.transpose() * W).inverse();
    Filter ref = f;
    ref.inject(gls * W.transpose() * phi, gls);
    fuse(f, Pm, phi.tail(6));
    if ((ref.P - f.P).norm() > 1e-10 || ref.x.minus(f.x).norm() > 1e-10)
        throw std::runtime_error("GLS mismatch");
    for (int k = 0; k < 30; k++) {
        Vec d = Vec::Unit(30, k) * 1e-7;
        auto a = f.x.plus(d), b = f.x.plus(-d);
        if (((a.measurement() - b.measurement()) / 2e-7 - observation(f.x).col(k)).norm() > 1e-6 ||
            (a.propagate(u).minus(b.propagate(u)) / 2e-7 - transition(f.x, u).col(k)).norm() > 1e-6)
            throw std::runtime_error("Jacobian mismatch");
    }
    u.gyro.setZero();
    u.acceleration = V(0, 0, 9.81);
    u.feet << .2, .2, -.2, -.2, .1, -.1, .1, -.1, -.25, -.25, -.25, -.25;
    for (auto m : methods) {
        Filter t(m, u, R3::Identity(), .019);
        for (int k = 0; k < 100; k++)
            t.step(u);
        if (!t.P.allFinite() || t.P.llt().info() != Eigen::Success || t.x.y.segment<3>(6).norm() > 1e-4)
            throw std::runtime_error("stationary test failed");
    }
    std::cerr << "GLS, Jacobians and stationary tests passed\n";
}

int main(int argc, char **) {
    if (argc == 1) {
        test();
        return 0;
    }
    std::vector<Filter> filters;
    // Binary stream: dt, 49 sensor/model fields, foot radius. No evaluation poses.
    double a[51];
    while (std::cin.read(reinterpret_cast<char *>(a), sizeof a)) {
        Input u;
        u.dt = a[0];
        u.acceleration = Eigen::Map<V>(a + 1);
        u.gyro = Eigen::Map<V>(a + 4);
        u.feet = Eigen::Map<Feet>(a + 7);
        for (int i = 0; i < 4; i++)
            u.stance[i] = a[19 + i] != 0.;
        u.force = Eigen::Map<Feet>(a + 23);
        u.inertia = Eigen::Map<R3>(a + 35);
        u.mass = a[44];
        u.hasForce = a[45] != 0.;
        if (filters.empty()) {
            R3 R = Eigen::Map<Eigen::Quaterniond>(a + 46).normalized().toRotationMatrix();
            for (auto m : methods)
                filters.emplace_back(m, u, R, a[50]);
        } else
            for (auto &f : filters)
                f.step(u);
        for (const auto &f : filters) {
            Eigen::Quaterniond q(f.x.R);
            std::cout.write(reinterpret_cast<const char *>(f.x.y.data() + 3), 3 * sizeof(double));
            std::cout.write(reinterpret_cast<const char *>(q.coeffs().data()), 4 * sizeof(double));
        }
    }
    return std::cin.gcount() != 0;
}
