#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>

namespace ocs2::legged_robot {
// World frame. No independent velocity reference: only correct short transients.
struct ContactMotion {
    using V = Eigen::Vector3d;
    using Feet = Eigen::Matrix<double,3,4>;
    int mask = 0;
    std::array<double,4> age{}, ttl{}, shock{};
    Feet patches = Feet::Zero();
    V normal = V::UnitZ(), common = V::Zero(), innovation = V::Zero();
    double persistence = 0., usage = 0.;
    double roughness = 0., baseSigma = 0.;

    // Height spread is independent of the absolute odometry origin. React
    // immediately to terrain changes, then release slowly across a trot cycle.
    double sigma(double dt) {
        double low=1., high=-1.;
        int count=0;
        for (int i=0;i<4;++i) if (ttl[i]>0.) {
            low=std::min(low,patches(2,i));
            high=std::max(high,patches(2,i));
            ++count;
        }
        const double level=std::clamp((high-low-.003)/.005,0.,1.);
        roughness=std::max(level,roughness*std::exp(-dt/.35));
        return baseSigma*(count<2 ? 1. : .7+.6*roughness);
    }

    // Cache one recent trusted point per foot. Forget old contacts and reject
    // collinear samples or large plane residuals, e.g. opposite step edges.
    void plane(double dt) {
        V center = V::Zero();
        int count = 0;
        for (int i=0;i<4;++i) {
            ttl[i] = std::max(0.,ttl[i]-dt);
            if (ttl[i]>0.) { center += patches.col(i); ++count; }
        }
        V goal = V::UnitZ();
        if (count>=3) {
            center /= count;
            double xx=0., xy=0., yy=0., xz=0., yz=0., zz=0.;
            for (int i=0;i<4;++i) if (ttl[i]>0.) {
                const V d = patches.col(i)-center;
                xx+=d.x()*d.x(); xy+=d.x()*d.y(); yy+=d.y()*d.y();
                xz+=d.x()*d.z(); yz+=d.y()*d.z(); zz+=d.z()*d.z();
            }
            const double det=xx*yy-xy*xy;
            if (det>.001*(xx+yy)) {
                const double a=(yy*xz-xy*yz)/det, b=(xx*yz-xy*xz)/det;
                if (zz-a*xz-b*yz < count*9e-6 && a*a+b*b<.04)
                    goal=V(-a,-b,1.).normalized();
            }
        }
        normal=(normal+(1.-std::exp(-dt/.045))*(goal-normal)).normalized();
    }

    void contact(int i, double dt, bool active, double vz) {
        age[i]=active ? age[i]+dt : 0.;
        const double impulse=std::clamp((std::abs(vz)-.04)/.12,0.,1.);
        shock[i]=(active && age[i]<=.025) ? impulse*impulse : 0.;
    }

    // residual = inertial velocity minus rolling-corrected no-slip velocity.
    // Use only coherent evidence from loaded, settled contacts. A leaky window
    // and hard timeout prevent fitting persistent IMU bias as slip.
    void update(double dt, const V& predicted, const Feet& velocity, const Feet& force,
                const Eigen::Vector4d& trust, double mu) {
        V residual=V::Zero();
        double weight=0., utilization=0.;
        int count=0;
        for (int i=0;i<4;++i) {
            const double fn=normal.dot(force.col(i));
            if (age[i]<=.025 || !(trust[i]>0.) || !(fn>5.) ||
                !force.col(i).allFinite() || !velocity.col(i).allFinite()) continue;
            const double w=trust[i]*std::min(fn,100.);
            const V tangent=force.col(i)-fn*normal;
            utilization+=w*std::min(1.,tangent.norm()/(mu*fn));
            residual+=w*(predicted-velocity.col(i));
            weight+=w;
            ++count;
        }
        usage=weight>0. ? utilization/weight : 0.;
        if (count<2 || !predicted.allFinite()) {
            common.setZero(); innovation.setZero(); persistence=0.;
            return;
        }
        residual/=weight;
        residual.z()=0.;
        const double speed=residual.norm();
        if (speed>.10) residual*=.10/speed;
        innovation+=(1.-std::exp(-dt/.018))*(residual-innovation);
        const double mag=innovation.norm();
        bool consistent=mag>.002 && usage>.12 && speed<.15;
        for (int i=0;i<4;++i) {
            if (age[i]>.025 && trust[i]>0. && normal.dot(force.col(i))>5.)
                consistent &= (predicted-velocity.col(i)).dot(innovation)>0.;
        }
        persistence=consistent ? persistence+dt : 0.;
        V target=V::Zero();
        if (persistence>=.015 && persistence<=.12)
            target=std::min(.035/mag,.65*usage)*innovation;
        common+=(1.-std::exp(-dt/.012))*(target-common);
    }
};
}
