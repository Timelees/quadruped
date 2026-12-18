#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <algorithm>

namespace ocs2::legged_robot {
// One independent contact patch per foot. Indices are appended after gyro bias.
struct TerrainState {
    static constexpr int first = 27, noise = 24;
    bool enabled = false;
    bool robust = false;
    bool follow = false;
    double supportZ = 0.;
    double noSupport = 0.;

    // A trot diagonal does not define a plane. Use only the observable
    // central height, with confidence weighting and a limited slew rate.
    template<class Trust>
    void updateSupport(const Eigen::Vector4d& heights, const Trust& trust, double dt) {
        if (!enabled || !follow || !(dt>0. && dt<.05)) {
            noSupport = supportZ = 0.;
            return;
        }
        double sum=0., weight=0.;
        int contacts=0;
        for (int i=0;i<4;++i) {
            if (age[i]<5 || !(trust[i]>=.55 && trust[i]<=1.) ||
                !std::isfinite(heights[i]) || std::abs(heights[i])>.025) continue;
            sum += trust[i]*heights[i];
            weight += trust[i];
            ++contacts;
        }
        if (contacts<2) {
            noSupport += dt;
            if (noSupport<.08) return;
        } else noSupport = 0.;
        double target = contacts>=2 ? sum/weight : 0.;
        if (std::abs(target)<.001) target=0.;
        const double step = (target-supportZ)*(1.-std::exp(-dt/.10));
        supportZ += std::clamp(step,-.06*dt,.06*dt);
    }

    double tangentInflation(double vz, int foot) const {
        if (!enabled || !robust) return 0.;
        const double impact=std::clamp((std::abs(vz)-.025)/.075,0.,1.);
        return 8.*impact*impact + (age[foot]<5 ? 2. : 0.);
    }

    double walk = .0005;        // m / sqrt(s)
    double floorSigma = .0005;  // soft starting-plane prior, m
    double patchSigma = .001;   // uncertainty in f_z - radius at activation, m
    std::array<unsigned,4> age{};

    template<class Cov>
    void prepare(int i, bool contact, double trust, double ground, double threshold,
                 int footZ, double& height, Cov& P) {
        const int h = first+i;
        if (!contact || age[i]==0) {
            // Marginalize the old patch, without conditioning the base on h=0.
            P.row(h).setZero();
            P.col(h).setZero();
            P(h,h) = floorSigma*floorSigma;
            height = 0.;
            age[i] = 0;
        }
        if (!contact || age[i]>=4) return;
        if (!std::isfinite(trust) || trust<.45 || !std::isfinite(ground) ||
            std::abs(ground)>.025) {
            age[i] = 0;
            return;
        }
        if (++age[i]==4 && std::abs(ground)>threshold) {
            // h = f_z - r + epsilon. Clone ALL correlations, including other feet.
            height = ground;
            P.row(h) = P.row(footZ).eval();
            P.col(h) = P.col(footZ).eval();
            P(h,h) = P(footZ,footZ) + patchSigma*patchSigma;
        }
    }
};
}
