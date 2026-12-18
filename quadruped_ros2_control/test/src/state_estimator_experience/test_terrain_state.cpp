#include <ocs2_quadruped_controller/estimator/TerrainState.h>
#include <Eigen/Cholesky>
#include <cassert>
#include <iostream>

int main() {
    using ocs2::legged_robot::TerrainState;
    TerrainState t;
    Eigen::MatrixXd M = Eigen::MatrixXd::Random(31,31);
    Eigen::MatrixXd P = M*M.transpose() + Eigen::MatrixXd::Identity(31,31);
    const auto prior = P.topLeftCorner(27,27).eval();
    double h = 0.;
    auto step = [&](bool contact,double z,double trust=1.){
        t.prepare(0,contact,trust,z,.004,11,h,P);
        assert(P.isApprox(P.transpose()));
        assert(P.llt().info()==Eigen::Success);
        assert(P.topLeftCorner(27,27)==prior);
    };
    step(true,.012);
    step(true,.012,.2);
    step(true,.08);
    assert(t.age[0]==0);
    for(int i=0;i<4;++i) step(true,.012);
    assert(h==.012 && P.row(27).head(27)==P.row(11).head(27));
    Eigen::VectorXd H = Eigen::VectorXd::Zero(31);
    H[11]=1.; H[27]=-1.;
    assert(std::abs(H.dot(P*H)-t.patchSigma*t.patchSigma)<1e-12);
    assert((P*H).head(27).norm()<1e-12);
    double other = 0.;
    for(int i=0;i<4;++i) t.prepare(1,true,1.,-.009,.004,14,other,P);
    assert(other==-.009 && P(27,28)==P(11,14));
    step(false,0.);
    assert(h==0. && P.row(27).head(27).isZero() && P(27,28)==0.);
    for(int i=0;i<4;++i) step(true,.002);
    assert(h==0. && P(27,27)==t.floorSigma*t.floorSigma);
    Eigen::Vector4d z(.008,0.,0.,.016);
    std::array<double,4> trust{1.,1.,1.,1.};
    t.age={5,0,0,5};
    t.enabled=true;
    t.updateSupport(z,trust,.005);
    assert(t.supportZ==0. && t.tangentInflation(.1,0)==0.);
    t.follow=t.robust=true;
    for (int k=0;k<200;++k) {
        const double old=t.supportZ;
        t.updateSupport(z,trust,.005);
        assert(std::abs(t.supportZ-old)<=.00030001);
    }
    assert(std::abs(t.supportZ-.012)<1e-5);
    assert(t.tangentInflation(.01,0)==0. && t.tangentInflation(.14,0)==8.);
    assert(t.tangentInflation(-.14,1)==10.);
    const double held=t.supportZ;
    trust[3]=.1;
    t.updateSupport(z,trust,.005);
    assert(t.supportZ==held);
    for(int k=0;k<220;++k) t.updateSupport(z,trust,.005);
    assert(std::abs(t.supportZ)<1e-5);
    std::cout<<"Terrain covariance tests passed\n";
}
