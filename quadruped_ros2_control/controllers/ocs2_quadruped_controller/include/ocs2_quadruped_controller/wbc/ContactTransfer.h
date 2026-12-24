#pragma once

#include "TouchdownAdjustment.h"
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace ocs2::legged_robot {

// Resolve one late foot while a measured old support can bridge the switch.
// Never add a contact once its scheduled swing has already started.
class ContactTransfer {
public:
    using Feet = std::array<double,4>;
    using Adjustments = std::array<TouchdownAdjustment,4>;

    size_t update(double now, size_t mode, const ModeSchedule& plan, double transition,
                  const Feet& force, const Feet& gap, Adjustments& adjustment) {
        const auto& t = plan.eventTimes;
        const auto& m = plan.modeSequence;
        const size_t k = std::lower_bound(t.begin(),t.end(),now)-t.begin();
        const auto previous = last_;
        last_ = force;
        if (mode == STANCE && k>0 && k+1<t.size() && m[k]==STANCE &&
            (m[k+1]==LF_RH || m[k+1]==RF_LH) && m[k-1]+m[k+1]==STANCE &&
            now-t[k-1] >= .019999 && t[k]-now <= .100001) {
            if (event_ != t[k]) {
                event_=t[k];
                done_=false;
                active_=false;
            }
            if (!active_ && !done_) {
                const auto incoming=modeNumber2StanceLeg(m[k+1]);
                size_t weak=4;
                size_t loaded=0;
                bool partner=false;
                for (size_t i=0;i<4;++i) {
                    if (incoming[i]) {
                        // A missed tread can put the foot below its reference
                        // while it is still falling without support.
                        const bool missed = gap[i] < -.018 && force[i]<3. && previous[i]<3.;
                        if (missed || (gap[i]>.008 && force[i]<6. && previous[i]<6.)) weak=i;
                        // Early in the overlap, require clear load concentration.
                        const double threshold = t[k]-now > .065 ? 40. : 15.;
                        if (force[i]>=threshold && previous[i]>=threshold) partner=true;
                    } else if (force[i]>=10. && previous[i]>=10.) loaded |= 8u >> i;
                }
                if (weak!=4 && partner && loaded) {
                    probe_=weak;
                    keep_=loaded;
                    diagonal_=m[k+1];
                    active_=true;
                }
            }
        }
        if (!active_) return mode;
        const bool overlap=mode==STANCE && k<t.size() && t[k]==event_;
        const bool lifting=mode==diagonal_ && k>0 && k<t.size() && t[k-1]==event_ &&
            now-event_ < std::min(.025,transition*(t[k]-event_))-1e-9;
        // Never reacquire an unloaded old foot in the same transfer.
        for (size_t i=0;i<4;++i)
            if (!(force[i]>=6.)) keep_ &= ~(8u >> i);
        if ((!overlap && !lifting) || !(force[probe_]<8.) || !keep_ ||
            !std::isfinite(gap[probe_])) {
            active_=false;
            done_=true;
            return mode;
        }
        auto contacts=modeNumber2StanceLeg(mode);
        contacts[probe_]=false;
        adjustment[probe_]=TouchdownAdjustment::Probe;
        if (lifting) {
            for (size_t i=0;i<4;++i) if (keep_ & (8u >> i)) {
                contacts[i]=true;
                adjustment[i]=TouchdownAdjustment::Hold;
            }
        }
        return stanceLeg2ModeNumber(contacts);
    }

private:
    Feet last_{};
    double event_=-1.;
    size_t probe_=0, keep_=0, diagonal_=0;
    bool active_=false, done_=false;
};
}
