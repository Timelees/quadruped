#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <boost/property_tree/ptree.hpp>

namespace ocs2::legged_robot {
// Heights relative to the starting support plane. Never use simulator pose.
struct SupportHeight {
    bool enabled = false;
    double threshold = .004;
    double initialX = 0., initialY = 0.;
    std::array<double,4> height{};
    std::array<int,4> samples{};

    void configure(const boost::property_tree::ptree& pt) {
        enabled = pt.get<bool>("odometry.localHeight", false);
        threshold = pt.get<double>("odometry.heightThreshold", .004);
        initialX = pt.get<double>("odometry.initialX", 0.);
        initialY = pt.get<double>("odometry.initialY", 0.);
        if (!std::isfinite(initialX) || !std::isfinite(initialY) ||
            !std::isfinite(threshold) || threshold <= 0.)
            throw std::invalid_argument("Invalid odometry parameters");
    }

    // Wait for impact to settle. Latch once per stance to avoid integrating
    // the filter's own vertical correction back into the reference.
    double observe(int i, bool contact, double z, double trust) {
        if (!enabled || !contact) {
            height[i] = 0.;
            samples[i] = 0;
            return 1.;
        }
        if (samples[i] < 4) {
            if (!std::isfinite(z) || !std::isfinite(trust) || trust < .45 || std::abs(z) > .025) {
                samples[i] = 0;
                return 100.;
            }
            if (++samples[i] < 4) return std::abs(z) > threshold ? 100. : 1.;
            if (std::abs(z) > threshold) height[i] = z;
        }
        // A kinematically inferred anchor is weaker than the known floor.
        return height[i] == 0. ? 1. : 16.;
    }
};
}
