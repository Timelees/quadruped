#pragma once

#include <cmath>

namespace ocs2::legged_robot {

enum class TouchdownAdjustment { None, Early, Late, Hold, Probe };

// Force magnitude alone cannot distinguish a tread from a riser.
// Restrict the correction to the landing transition of a step.
class TouchdownState {
public:
    TouchdownAdjustment update(double now, bool stance, bool landingStep, double heightError,
                               double force, double threshold) {
        using A = TouchdownAdjustment;
        if (!std::isfinite(force) || !std::isfinite(heightError)) {
            *this = {};
            return A::None;
        }
        if (!stance) {
            touchdown_ = -1.;
            if (!landingStep) {
                *this = {};
                return A::None;
            }
            pending_ = true;
            // Latch until scheduled touchdown. Otherwise a rebound can
            // immediately re-enable the downward swing command.
            const bool nearGround = std::abs(heightError) <= .025 && force >= threshold;
            const bool impact = heightError > .025 && force >= 4. * threshold;
            if (nearGround || impact) {
                if (loadedSince_ < 0.) loadedSince_ = now;
                if (now - loadedSince_ >= .004) early_ = true;
            } else loadedSince_ = -1.;
            return early_ ? A::Early : A::None;
        }
        if (pending_ && !early_ && heightError > .012) touchdown_ = now;
        pending_ = early_ = false;
        loadedSince_ = -1.;
        if (force >= .4 * threshold) touchdown_ = -1.;
        // Let normal load transfer settle before probing during overlap.
        const double elapsed = now - touchdown_;
        return touchdown_ >= 0. && elapsed >= .020 && elapsed < .055 ? A::Late : A::None;
    }

private:
    bool pending_ = false, early_ = false;
    double loadedSince_ = -1., touchdown_ = -1.;
};

}
