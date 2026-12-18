#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace ocs2::legged_robot {
// The force interface reports the magnitude (N), not signed normal force.
// Never use a planned mode change as evidence of a physical touchdown.
struct SupportTransition {
    struct Foot {
        bool loaded=false;
        double age=0., rising=0., unloaded=0., confidence=0.;
        void update(double dt,double force) {
            if (!(dt>0. && dt<.05 && std::isfinite(force) && force>=0.)) {
                *this=Foot{};
                return;
            }
            if (!loaded) {
                rising=force>=8. ? rising+dt : 0.;
                if (rising<.0099) return;
                loaded=true;
            }
            unloaded=force<3. ? unloaded+dt : 0.;
            if (unloaded>=.0099) {
                *this=Foot{};
                return;
            }
            age+=dt;
            // Keep the anchor across a one-tick dropout but discard its observations.
            confidence=unloaded>0. ? 0. : std::clamp(force/18.,.35,1.)*
                std::clamp(age/.020,.25,1.);
        }
    };
    // Guard a kinematic anchor separately from the mechanical load latch.
    // A released anchor is cloned again when the contact becomes credible.
    static double trust(int strategy,bool classified,double probability,const Foot& foot,
                        double force,double horizontal,double vertical) {
        if (strategy==3)
            return classified && force>=6. ? probability : 0.;
        if (!foot.loaded || foot.confidence<=0.) return 0.;
        if (strategy==4 && !classified) return 0.;
        const double scale=foot.age<=.030 ? .10 : .16;
        const double r=std::hypot(horizontal,.5*vertical)/scale;
        if (!std::isfinite(r)) return 0.;
        if (r>3.) {
            // Reacquire after a large inertial error only on sustained support.
            return classified && foot.age>=.060 && force>20. && std::abs(vertical)<.15 ? .2 : 0.;
        }
        // Near touchdown an impact cannot establish a new static anchor.
        const double prior=strategy==4 ? probability : (classified ? 1. : .75);
        return foot.confidence*prior/std::sqrt(1.+r*r*r*r);
    }
    int mode=0;
    bool record=false;
    std::array<Foot,4> feet{};
    std::array<double,4> load{},speed{},prob{};
    double acc=0., correction=0.;
    int classified=0;
};
}
