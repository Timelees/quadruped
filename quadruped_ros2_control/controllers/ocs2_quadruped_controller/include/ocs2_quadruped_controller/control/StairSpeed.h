#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>

namespace ocs2::legged_robot {

// Single writer (MPC), single reader (control). Distances are relative to
// the estimated base, independent of the scene and world heading.
class StairSpeed {
public:
    enum class Grade { Unknown, Level, Up, Down };

    template<class Sample>
    void observe(double time, bool fresh, Sample height) {
        if (!fresh || time < lastTime_) {
            releaseAfter_ = time;
            lastTime_ = time;
            grade_.store(Grade::Unknown);
            return;
        }
        lastTime_ = time;
        double rise = 0., drop = 0.;
        // Two foot tracks and the centre. Compare short spans so alternating
        // steps cannot cancel out. Median rejects isolated edge pixels.
        auto section = [&](double x) {
            double h[3] = {height(x,-.12),height(x,0.),height(x,.12)};
            for (double v : h) if (!std::isfinite(v)) return std::numeric_limits<double>::quiet_NaN();
            std::sort(h,h+3);
            return h[1];
        };
        double samples[15];
        for (int i=0;i<15;++i) {
            samples[i] = section((i-5)*.1); // hind-foot clearance to braking preview
            if (!std::isfinite(samples[i])) {
                grade_.store(Grade::Unknown);
                releaseAfter_ = time + .35;
                return;
            }
            if (i<3) continue;
            const double delta = samples[i]-samples[i-3];
            rise = std::max(rise, delta);
            drop = std::max(drop, -delta);
        }
        if (std::max(rise,drop) > .045) {
            grade_.store(drop >= rise ? Grade::Down : Grade::Up);
            releaseAfter_ = time + .35;
        } else if (time >= releaseAfter_ && std::max(rise,drop) < .03) {
            grade_.store(Grade::Level);
        }
    }

    bool uphillActive() const { return grade_.load() == Grade::Up; }

    double forward(double request) const {
        if (request <= 0.) return request;
        switch (grade_.load()) {
            case Grade::Level: return request;
            case Grade::Up: return std::min(request, uphill);
            case Grade::Down: return std::min(request, downhill);
            default: return 0.;
        }
    }

    // Configured before either thread starts.
    double uphill = .165, downhill = .14;
private:
    std::atomic<Grade> grade_{Grade::Unknown};
    double lastTime_ = -1., releaseAfter_ = 0.;
};
}
