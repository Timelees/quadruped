#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

namespace ocs2::legged_robot {

// Control thread publishes one event time. Only the solver edits the schedule.
class StairHandoff {
public:
    using Sample = std::array<double,4>;

    void reset() {
        count_ = 0;
        lastEvent_ = -1.;
        request_.store(-1.);
    }

    void observe(double now, const ModeSchedule& plan, const Sample& force, const Sample& gap) {
        samples_[count_++ % 4] = force;
        if (count_ < 4) return;
        const auto& t = plan.eventTimes;
        const auto& m = plan.modeSequence;
        const size_t k = std::upper_bound(t.begin(),t.end(),now)-t.begin();
        if (k == 0 || k >= t.size() || m[k] != STANCE ||
            t[k] <= lastEvent_ || t[k]-now > .020001 || t[k]-now < .014999) return;
        if (!diagonal(m[k+1]) || m[k-1] + m[k+1] != STANCE) return;
        lastEvent_ = t[k];
        const auto incoming = modeNumber2StanceLeg(m[k+1]);
        bool weak = false, loaded = false;
        for (size_t leg=0; leg<4; ++leg) {
            Sample values{};
            for (size_t j=0; j<4; ++j) values[j]=samples_[j][leg];
            if (!std::all_of(values.begin(), values.end(), [](double v){return std::isfinite(v);})) return;
            std::sort(values.begin(), values.end());
            const double f = .5*(values[1]+values[2]);
            if (incoming[leg]) weak |= f < 6. && gap[leg] > .005;
            else loaded |= f >= 15.;
        }
        if (weak && loaded) request_.store(t[k]);
    }

    // Never retime the imminent switch or a swing already in flight.
    bool extendNext(double now, ModeSchedule& plan) {
        const double event = request_.exchange(-1.);
        if (event < 0.) return false;
        auto& t = plan.eventTimes;
        const auto& m = plan.modeSequence;
        for (size_t k=0; k+2<t.size(); ++k) {
            if (std::abs(t[k]-event)>1e-6 || !diagonal(m[k+1]) || m[k+2]!=STANCE ||
                m[k+3]+m[k+1]!=STANCE || t[k+2]-now < .20 ||
                std::abs(t[k+2]-t[k+1]-.12)>1e-6) continue;
            for (size_t j=k+2; j<t.size(); ++j) t[j]+=.04;
            return true;
        }
        return false;
    }

private:
    static bool diagonal(size_t mode) { return mode==LF_RH || mode==RF_LH; }
    std::array<Sample,4> samples_{};
    size_t count_ = 0;
    double lastEvent_ = -1.;
    std::atomic<double> request_{-1.};
};
}
