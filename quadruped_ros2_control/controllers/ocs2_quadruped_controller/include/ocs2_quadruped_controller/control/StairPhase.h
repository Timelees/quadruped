#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ocs2::legged_robot {

// Synchronize successive diagonal lift-offs with regularly spaced risers.
// Distances are in the moving heading frame. No absolute course coordinates.
template<class Height>
double stairPhaseLead(double timeToLift, double interval, double speed, Height height, double pitch = 0.) {
    if (!(std::isfinite(speed) && std::isfinite(pitch) && speed > .08 && interval > .35 && interval < .55 &&
          timeToLift >= 0. && timeToLift <= interval + 1e-6)) return 0.;
    // Locate sharp rises on the centre line and both foot tracks.
    constexpr double dx = .01;
    std::array<double, 6> edges{};
    size_t count = 0;
    double last = std::numeric_limits<double>::quiet_NaN();
    double sum = 0., mass = 0., lastRise = 0.;
    for (int i = -50; i <= 85; ++i) {
        const double x = i * dx;
        std::array<double, 3> h{height(x, -.12), height(x, 0.), height(x, .12)};
        for (double v : h) if (!std::isfinite(v)) return 0.;
        std::sort(h.begin(), h.end());
        const double rise = h[1] - last;
        last = h[1];
        if (rise > .008) {
            sum += (x - .5 * dx) * rise;
            mass += rise;
            lastRise = x;
        } else if (mass > 0. && x - lastRise > .04) {
            if (mass > .055 && mass < .135) {
                if (count == edges.size()) return 0.;
                edges[count++] = sum / mass;
            }
            sum = mass = 0.;
        }
    }
    if (count < 2) return 0.;
    const double depth = (edges[count-1] - edges[0]) / (count-1);
    if (depth < .27 || depth > .33) return 0.;
    double centre = 0.;
    for (size_t i = 0; i < count; ++i) {
        if (std::abs(edges[i] - edges[0] - i*depth) > .022) return 0.;
        centre += edges[i];
    }
    // Four diagonal swings per tread. Phase wraps continuously, even when
    // the closest riser changes. Keep lift-off just before the supporting
    // rear leg reaches full extension on the lower tread.
    const double stride = depth / 4.;
    // A 14 mm offset in the elevation grid leaves room for the first
    // diagonal to start its rise before the other hind leg trails too far.
    constexpr double phaseOffset = .014;
    const double phase = (centre/count - phaseOffset) / stride - timeToLift / interval;
    const double correction = .015 * std::sin(2.*M_PI*phase);
    // At the stair toe the pitch-dependent preview in TargetManager has
    // not built up yet. Supply part of it until the base tilts up.
    const double slow = std::clamp((.135 - speed) / .030, 0., 1.);
    const double slope = std::clamp((-pitch - .08) / .12, 0., 1.);
    const double approach = .012 * slow * (1. - slope);
    return std::clamp((speed - .08) / .025, 0., 1.) * (.006 + approach + correction);
}
}  // namespace ocs2::legged_robot
