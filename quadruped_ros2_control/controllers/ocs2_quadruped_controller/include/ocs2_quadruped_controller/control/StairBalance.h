#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

namespace ocs2::legged_robot {

// One writer (WBC) and one reader (MPC). No blocking on the control thread.
class StairBalance {
public:
    struct Risk {
        double time = -1., touchdown = -1., age = 0.;
        size_t mode = 0;
        double height = 0., rear = 0., lateral = 0., pitch = 0., roll = 0., frontShare = 0.;
    };

    void reset() {
        count_ = 0;
        std::lock_guard<std::mutex> guard(mutex_);
        latest_ = {};
    }

    void observe(double now, double source, const ModeSchedule& plan,
                 const Eigen::Vector3d& com, const Eigen::Vector3d& ypr,
                 const Eigen::Matrix<double,12,4>& feet, const std::array<double,4>& force) {
        const auto old = history_[count_ % history_.size()];
        history_[count_++ % history_.size()] = {now,com,ypr,force};
        const double dt = now-old.time;
        if (count_ <= history_.size() || dt < .025 || dt > .10 || now < source) return;
        const auto& times = plan.eventTimes;
        const size_t k = std::upper_bound(times.begin(),times.end(),now)-times.begin();
        if (k >= times.size() || plan.modeSequence[k+1] != STANCE) return;
        const auto mode = plan.modeSequence[k];
        const double remaining = times[k]-now;
        if ((mode != LF_RH && mode != RF_LH) || remaining < .065 || remaining > .18) return;

        const size_t a = mode == LF_RH ? 0 : 1, b = 3-a;
        double front = 0., hind = 0.;
        for (size_t j=0; j<4; ++j) {
            const auto& f = history_[(count_-1-j)%history_.size()].force;
            front += .25*f[a];
            hind += .25*f[b];
        }
        if (!(front+hind > 15.)) return;
        const double share = front/(front+hind);
        const auto loadHeight = share*feet(2,a)+(1.-share)*feet(2,b);
        const double height = com.z()-loadHeight;
        if (!(height > .10 && height < .55)) return;
        const Eigen::Vector2d forward(std::cos(ypr.x()),std::sin(ypr.x()));
        const Eigen::Vector2d left(-forward.y(),forward.x());
        const Eigen::Vector2d line = feet.col(a).head<2>()-feet.col(b).head<2>();
        if (!(forward.dot(line) > .10)) return;
        const Eigen::Vector2d velocity = (com-old.com).head<2>()/dt;
        const Eigen::Vector2d cp = com.head<2>()+std::sqrt(height/9.81)*velocity;
        const Eigen::Vector2d delta = cp-feet.col(b).head<2>();
        const double rear = forward.dot(delta);
        // Drop unloaded endpoints from the support segment.
        const double u = std::clamp(rear/forward.dot(line),hind < 8. && front >= 8. ? 1. : 0.,
                                    front < 8. ? 0. : 1.);
        const double lateral = left.dot(delta-u*line);
        const Eigen::Vector3d trend = ypr+std::min(remaining,.08)*(ypr-old.ypr)/dt;
        const bool tipping = trend.y() < -.30 || std::abs(trend.z()) > .075;
        const bool weak = share < .30 || front < 8. || hind < 8.;
        if (!((rear < .09 && (tipping || (weak && std::abs(lateral) > .045))) ||
              (std::abs(lateral) > .09 && (tipping || weak || forward.dot(velocity) < .04)))) return;
        std::unique_lock<std::mutex> guard(mutex_,std::try_to_lock);
        if (guard) latest_ = {now,times[k],now-source,mode,height,rear,lateral,trend.y(),trend.z(),share};
    }

    Risk read() const {
        std::lock_guard<std::mutex> guard(mutex_);
        return latest_;
    }

private:
    struct Sample {
        double time = 0.;
        Eigen::Vector3d com = Eigen::Vector3d::Zero(), ypr = Eigen::Vector3d::Zero();
        std::array<double,4> force{};
    };
    std::array<Sample,10> history_{};
    size_t count_ = 0;
    mutable std::mutex mutex_;
    Risk latest_;
};
}
