#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace ocs2::legged_robot {

class SupportLoad {
public:
    using Forces = std::array<double, 4>;
    using Contacts = std::array<bool, 4>;

    void update(const Contacts& contacts, const Forces& force, double dt) {
        for (size_t i = 0; i < force.size(); ++i) {
            if (!contacts[i]) {
                confidence_[i] = 0.;
                age_[i] = 0.;
                continue;
            }
            // Gazebo reports a force magnitude. Use it as evidence, never
            // as a normal force command. The dead band tolerates unloading.
            age_[i] += dt;
            const double c = confidence_[i];
            const double target = !std::isfinite(force[i]) ? c :
                force[i] >= 15. ? 1. : force[i] <= 6. ? 0. : c;
            confidence_[i] = c + std::clamp(target-c, -dt/.035, dt/.060);
        }
    }

    const Forces& confidence() const { return confidence_; }

    using Footprint = std::array<std::array<double,2>,4>;

    Forces target(const Contacts& contacts, const Forces& planned, const Footprint& xy) const {
        Forces nominal{};
        for (size_t i = 0; i < 4; ++i)
            if (contacts[i]) nominal[i] = std::max(0., planned[i]);
        // With fewer than four contacts there is generally no internal
        // vertical force direction preserving both roll and pitch moments.
        if (std::count(contacts.begin(), contacts.end(), true) != 4 ||
            std::count_if(confidence_.begin(), confidence_.end(), [](double c){return c > .5;}) < 2)
            return nominal;

        // Signed minors span the null space of [1; x; y]. A change along
        // this direction preserves total Fz and both horizontal moments.
        Forces direction{};
        double norm2 = 0., projection = 0.;
        for (size_t i = 0; i < 4; ++i) {
            const auto& a = xy[(i+1)%4];
            const auto& b = xy[(i+2)%4];
            const auto& c = xy[(i+3)%4];
            direction[i] = (i%2 ? -1. : 1.) *
                ((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]));
            norm2 += direction[i]*direction[i];
            // Leave a small initial preload so a new foot can establish contact.
            const double seed = .30 * std::max(0., 1. - age_[i]/.060);
            projection -= direction[i] * nominal[i] * (1.-confidence_[i]) * (1.-seed);
        }
        if (norm2 < 1e-10) return nominal;
        double change = projection/norm2;
        for (size_t i = 0; i < 4; ++i) {
            if (nominal[i] + change*direction[i] < 0.) change = -nominal[i]/direction[i];
        }
        for (size_t i = 0; i < 4; ++i) nominal[i] += change*direction[i];
        return nominal;
    }

private:
    Forces age_{}, confidence_{1., 1., 1., 1.};
};

}
