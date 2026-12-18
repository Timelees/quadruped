#include <ocs2_quadruped_controller/estimator/ContactMotion.h>
#include <cassert>
#include <iostream>
using ocs2::legged_robot::ContactMotion;
int main() {
    ContactMotion m;
    m.patches << .2,.2,-.2,-.2, .1,-.1,.1,-.1, .02,.02,-.02,-.02;
    m.ttl.fill(.28);
    m.baseSigma=.02;
    assert(std::abs(m.sigma(.005)-.026)<1e-10);
    auto flat=m;
    flat.patches.row(2).setZero();
    for(int i=0;i<500;++i) flat.sigma(.005);
    assert(std::abs(flat.sigma(.005)-.014)<.00002);
    flat.ttl.fill(0.);
    assert(flat.sigma(.005)==.02);
    for (int k=0;k<50;++k) m.plane(.005);
    assert(std::abs(m.normal.x()+.0995)<.001);
    for (int k=0;k<100;++k) m.plane(.005);
    assert(m.normal.isApprox(Eigen::Vector3d::UnitZ(),.0001));
    m=ContactMotion{};
    m.contact(0,.005,true,.20);
    assert(m.shock[0]>.99);
    for(int i=0;i<4;++i)
        for(int k=0;k<7;++k) m.contact(i,.005,true,.20);
    assert(m.shock[0]==0.);
    ContactMotion::Feet f,v;
    f.colwise()=Eigen::Vector3d(-15.,0.,40.);
    v.setZero();
    auto step=[&]{m.update(.005,{.05,0.,0.},v,f,Eigen::Vector4d::Ones(),.6);};
    step();
    assert(m.common.isZero());
    for(int k=0;k<10;++k) step();
    assert(m.common.x()>.01 && m.common.norm()<=.035);
    for(int k=0;k<60;++k) step();
    assert(m.common.norm()<1e-6);
    f.setZero();
    step();
    assert(m.common.isZero());
    f.colwise()=Eigen::Vector3d(-15.,0.,40.);
    v(0,1)=.08;
    for(int k=0;k<15;++k) step();
    assert(m.common.isZero());
    std::cout<<"Contact motion tests passed\n";
}
