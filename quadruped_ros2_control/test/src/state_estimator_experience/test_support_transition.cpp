#include <ocs2_quadruped_controller/estimator/SupportTransition.h>
#include <cassert>
#include <limits>
int main() {
    ocs2::legged_robot::SupportTransition::Foot f;
    auto tick=[&](double load){ f.update(.005,load); };
    tick(200.); tick(0.);
    assert(!f.loaded);
    tick(9.); tick(18.);
    assert(f.loaded && f.confidence==.25);
    tick(18.); tick(20.); tick(20.);
    assert(f.confidence==1.);
    using Switch=ocs2::legged_robot::SupportTransition;
    assert(Switch::trust(3,true,.9,f,1.,0.,0.)==0.);
    assert(Switch::trust(4,false,.4,f,20.,0.,0.)==0.);
    assert(Switch::trust(5,false,.4,f,20.,0.,0.)==.75);
    assert(Switch::trust(5,true,.9,f,20.,1.,0.)==0.);
    tick(1.);
    assert(f.loaded && f.confidence==0.);
    tick(6.);
    assert(f.loaded && f.confidence>0.);
    tick(0.); tick(0.);
    assert(!f.loaded && f.age==0.);
    tick(20.); tick(20.); tick(std::numeric_limits<double>::quiet_NaN());
    assert(!f.loaded);
}
