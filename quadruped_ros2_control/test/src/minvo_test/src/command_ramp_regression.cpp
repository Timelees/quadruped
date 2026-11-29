#include <ocs2_quadruped_controller/control/CommandRamp.h>
#include <ocs2_quadruped_controller/control/SupportRecovery.h>
#include <ocs2_quadruped_controller/control/ExecutionResidual.h>
#include <cmath>
#include <limits>
#include <ocs2_quadruped_controller/control/TargetManager.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <stdexcept>
#include <iostream>
using ocs2::legged_robot::sampleCommandRamp;
void check(bool ok) { if (!ok) { throw std::runtime_error("Command braking regression failed"); } }
int main(int argc, char** argv) {
    {
        using ocs2::legged_robot::executionResidualLower;
        const Eigen::Vector3d zero=Eigen::Vector3d::Zero(), velocity(.05,0.,0.);
        // No corridor/filter-active input: an uncertified noncontact hold
        // must still falsify an acceleration budget when its prediction fails.
        check(std::abs(executionResidualLower(true,true,zero,velocity,zero,.005,.01,.005)-8.)<1e-12);
        check(executionResidualLower(true,true,zero,velocity,{10.,0.,0.},.005,.01,.005)==0.);
        for (const auto valid: {std::pair<bool,bool>{false,true},{true,false}})
            check(std::isnan(executionResidualLower(valid.first,valid.second,zero,velocity,zero,.005,.01,.005)));
        for (double dt:{0.,-.005,.02,std::numeric_limits<double>::quiet_NaN()})
            check(std::isnan(executionResidualLower(true,true,zero,velocity,zero,dt,.01,.005)));
        auto missing=zero;missing.x()=std::numeric_limits<double>::quiet_NaN();
        check(std::isnan(executionResidualLower(true,true,zero,velocity,missing,.005,.01,.005)));
    }
    {
        using ocs2::legged_robot::recoveryPathOffset;
        const Eigen::Vector2d measured(2.,.2),path(3.,.16);
        check((recoveryPathOffset(measured,path,{1.,0.})-Eigen::Vector2d(-1.,0.)).norm()<1e-12);
        const auto offset=recoveryPathOffset(measured,path,{2.,2.});
        check(std::abs(offset.x()-offset.y())<1e-12);
        check(std::abs(Eigen::Vector2d(1.,-1.).dot(path+offset-measured)-
                       Eigen::Vector2d(1.,-1.).dot(path-measured))<1e-12);
        check(recoveryPathOffset(measured,path,{0.,0.}).isZero());
    }
    {
        using ocs2::legged_robot::obstacleInSupportEnvelope;
        const Eigen::Vector2d origin(0.,0.), forward(1.,0.);
        check(obstacleInSupportEnvelope(origin,forward,{.70,-.5},{.73,.5}));
        check(obstacleInSupportEnvelope(origin,forward,{-.60,-.5},{-.57,.5}));
        check(!obstacleInSupportEnvelope(origin,forward,{-.72,-.5},{-.70,.5}));
        check(!obstacleInSupportEnvelope(origin,forward,{.2,.4},{.3,.5}));
        check(obstacleInSupportEnvelope(origin,{-1.,0.},{-.73,-.5},{-.70,.5}));
        check(obstacleInSupportEnvelope(origin,{0.,1.},{-.5,.70},{.5,.73}));
        using ocs2::legged_robot::raisedObstacleInSupportEnvelope;
        // Small bars need braking as well, at any world elevation. Flat floor,
        // floor noise and unknown columns must not be classified as obstacles.
        for (double floor:{0.,.3}) {
            for (double height:{.02,.04,.06,.08,.10,.12})
                check(raisedObstacleInSupportEnvelope(origin,forward,{.70,-.5},{.73,.5},floor+height,floor));
            for (double height:{0.,.005})
                check(!raisedObstacleInSupportEnvelope(origin,forward,{.70,-.5},{.73,.5},floor+height,floor));
            check(!raisedObstacleInSupportEnvelope(origin,forward,{.70,-.5},{.73,.5},
                std::numeric_limits<double>::quiet_NaN(),floor));
            check(!raisedObstacleInSupportEnvelope(origin,forward,{.2,.4},{.3,.5},floor+.04,floor));
        }
    }
    {
        ocs2::ModeSchedule schedule;
        schedule.eventTimes={1.,1.4,1.8,2.2,2.6};
        schedule.modeSequence={15,9,6,9,6,15};
        ocs2::legged_robot::retainSupport(schedule,1.4,2.2);
        check(schedule.modeAtTime(1.2)==9); // airborne feet still land at 1.4
        check(schedule.modeAtTime(1.5)==15 && schedule.modeAtTime(2.)==15);
        check(schedule.modeAtTime(2.3)==6); // full swing starts on a real event
        check(schedule.eventTimes==ocs2::scalar_array_t({1.,1.4,1.8,2.2,2.6}));
        ocs2::ModeSchedule selective;
        selective.eventTimes={1.,1.4,1.8,2.2,2.6};
        selective.modeSequence={15,9,6,9,6,15};
        ocs2::legged_robot::retainSupport(selective,1.4,2.2,8);
        check(selective.modeAtTime(1.2)==9);
        check(selective.modeAtTime(1.5)==14 && selective.modeAtTime(2.)==9);
        check(selective.modeAtTime(2.3)==6); // unaffected legs keep their scheduled steps
        auto overlapping=ocs2::ModeSchedule({1.,1.4,1.8,2.2,2.6},{15,9,6,9,6,15});
        ocs2::legged_robot::retainSupport(overlapping,1.4,2.2,8);
        ocs2::legged_robot::retainSupport(overlapping,1.8,2.6,4);
        check(overlapping.modeAtTime(2.)==13);
        check(overlapping.modeAtTime(2.3)==6); // one hold expires while another remains
        auto airborne=ocs2::ModeSchedule({1.,1.4,1.8,2.2,2.6},{15,9,6,9,6,15});
        ocs2::legged_robot::retainSupport(airborne,1.2,2.2,2);
        check(airborne.modeAtTime(1.3)==9); // never invent contact on an airborne leg
        check(airborne.modeAtTime(1.5)==6 && airborne.modeAtTime(2.)==11);
        // Recovery arrives after lift-off, with an event inside the old swing.
        // The airborne leg must stay noncontact until its original touchdown.
        auto delayed=ocs2::ModeSchedule({1.,1.4,1.8,2.2},{15,9,15,6,15});
        using ocs2::legged_robot::preservesExecutingSwing;
        using ocs2::legged_robot::preserveSwingContact;
        check(!preservesExecutingSwing(delayed,1.2,1.,1.6,2));
        preserveSwingContact(delayed,1.,1.6,2);
        check(preservesExecutingSwing(delayed,1.2,1.,1.6,2));
        check(delayed.modeAtTime(1.5)==13 && delayed.modeAtTime(1.7)==15);
        check(delayed.modeAtTime(.9)==15 && delayed.modeAtTime(1.9)==6);
        auto tooEarly=ocs2::ModeSchedule({1.,1.3},{15,9,15});
        check(!preservesExecutingSwing(tooEarly,1.2,1.,1.6,2));
        check(preservesExecutingSwing(tooEarly,1.6,1.,1.6,2));
        const auto originalEvents=delayed.eventTimes;
        preserveSwingContact(delayed,1.+1e-12,1.6-1e-12,2);
        check(delayed.eventTimes==originalEvents); // no near-zero integration step
        auto state=ocs2::vector_t::Zero(24).eval();state[0]=.14;state[6]=2.;
        ocs2::TargetTrajectories targets({0.,.2,.4,.8},{state,state,state,state},{});
        ocs2::legged_robot::recoveryTranslation(targets,state,0.,0.,.35);
        check(std::abs(targets.stateTrajectory.front()[0]-.14)<1e-12);
        check(std::abs(targets.stateTrajectory.back()[0])<1e-12);
        check(std::abs(targets.stateTrajectory.back()[6]-2.-.14*.14/(2*.35))<1e-12);
        auto stopped=state;stopped[0]=0.;
        ocs2::TargetTrajectories restart({0.,.2,.4,.8},{state,state,state,state},{});
        ocs2::legged_robot::recoveryTranslation(restart,stopped,0.,1.,.35);
        check(std::abs(restart.stateTrajectory.front()[0])<1e-12);
        check(std::abs(restart.stateTrajectory[1][0]-.07)<1e-12);
        check(std::abs(restart.stateTrajectory[1][6]-2.-.5*.35*.2*.2)<1e-12);
        check(std::abs(restart.stateTrajectory.back()[0]-.14)<1e-12);
        auto stale=state;stale[6]=3.;stale[7]=.3;
        auto delayedBody=stopped;delayedBody[7]=.2;
        ocs2::TargetTrajectories slowed({0.,.2,.4,.8},{stale,stale,stale,stale},{});
        ocs2::legged_robot::recoveryTranslation(slowed,delayedBody,0.,.5,.35);
        check(std::abs(slowed.stateTrajectory.front()[6]-2.)<1e-12);
        check(std::abs(slowed.stateTrajectory.front()[7]-.3)<1e-12);
        check(std::abs(slowed.stateTrajectory.back()[6]-2.-(.07*.8-.07*.07/(2*.35)))<1e-12);
    }
    if (argc == 3) {
        rclcpp::init(0, nullptr);
        CtrlInterfaces control;
        control.frequency_ = 500;
        auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("command_target_regression");
        auto reference = std::make_shared<ocs2::ReferenceManager>();
        ocs2::legged_robot::TargetManager manager(control, node, reference, argv[1], argv[2]);
        manager.setUseRampedReference(true);
        ocs2::SystemObservation observation;
        observation.state = ocs2::vector_t::Zero(24);
        observation.input = ocs2::vector_t::Zero(24);
        observation.state[6] = 2.0;
        observation.state[8] = 0.28;
        for (int i = 0; i <= 200; ++i) {
            observation.time = 1.0 + i * 0.005;
            control.control_inputs_.ly = 0.5;
            control.control_inputs_.rx = -0.3;
            manager.update(observation);
        }
        control.control_inputs_.ly = 0;
        control.control_inputs_.rx = 0;
        observation.time += 0.005;
        manager.update(observation);
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        const auto& targets = reference->getTargetTrajectories();
        check(targets.stateTrajectory.front()[0] > 0.1);
        check(std::abs(targets.stateTrajectory.back()[0]) < 1e-12);
        check(targets.stateTrajectory.back()[6] > observation.state[6]);
        check(targets.stateTrajectory.back()[9] > observation.state[9]);
        for (size_t i = 1; i < targets.size(); ++i) {
            const double dt = targets.timeTrajectory[i] - targets.timeTrajectory[i - 1];
            const auto& a = targets.stateTrajectory[i - 1];
            const auto& b = targets.stateTrajectory[i];
            check(std::abs((b[6] - a[6]) - 0.5 * dt * (a[0] + b[0])) < 1e-10);
        }
        // A transient measured four-foot contact in planned trot must not
        // move the fixed world hold target to follow estimator/body drift.
        ocs2::ModeSchedule trot;
        trot.eventTimes = {observation.time + .2};
        trot.modeSequence = {9, 6};
        reference->setModeSchedule(trot);
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        for (int i = 0; i < 300; ++i) {
            observation.time += .005;
            observation.mode = 9;
            manager.update(observation);
        }
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        const double heldX = reference->getTargetTrajectories().stateTrajectory.back()[6];
        observation.state[6] += .05;
        observation.mode = 15;
        observation.time += .005;
        manager.update(observation);
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        check(std::abs(reference->getTargetTrajectories().stateTrajectory.back()[6] - heldX) < 1e-10);
        // Pure planned stance still aligns the hold with estimator startup.
        ocs2::ModeSchedule stand;
        stand.modeSequence = {15};
        reference->setModeSchedule(stand);
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        observation.time += .005;
        manager.update(observation);
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        check(std::abs(reference->getTargetTrajectories().stateTrajectory.back()[6] - observation.state[6]) < 1e-10);
        // A tilted body still requests horizontal lateral motion, rotated only
        // by yaw. Test the actual TargetManager rather than a copied formula.
        control.control_inputs_.lx = -0.8;
        observation.state[9] = 0.4;
        observation.state[10] = 0.2;
        observation.state[11] = -0.25;
        for (int i = 0; i < 300; ++i) {
            observation.time += .005;
            manager.update(observation);
        }
        reference->preSolverRun(observation.time, observation.time + 1.0, observation.state);
        const auto& lateral = reference->getTargetTrajectories().stateTrajectory.back();
        check(std::abs(lateral[2]) < 1e-12);
        check(lateral[1] > .1);
        check(std::abs(lateral[0] + std::tan(.4)*lateral[1]) < 1e-10);
        // Continuous forward commands preserve the commanded world line when
        // the measured body drifts sideways. Forward progress stays free.
        control.control_inputs_.lx=0;
        control.control_inputs_.ly=.5;
        observation.time+=1.; // Reset the command ramp and path at this pose.
        observation.state[9]=0.;
        observation.state[10]=observation.state[11]=0.;
        for (int i=0;i<200;++i) {
            observation.time+=.005;
            manager.update(observation);
        }
        reference->preSolverRun(observation.time,observation.time+1.,observation.state);
        const double lineY=reference->getTargetTrajectories().stateTrajectory.back()[7];
        observation.state[6]+=.1;
        observation.state[7]+=.05;
        observation.time+=.005;
        manager.update(observation);
        reference->preSolverRun(observation.time,observation.time+1.,observation.state);
        const auto& restored=reference->getTargetTrajectories().stateTrajectory.back();
        if (std::abs(restored[7]-lineY)>1e-10)
            throw std::runtime_error("Forward target absorbed measured cross-track drift.");
        check(restored[6]>observation.state[6]);
        // A disturbance in heading must not rotate a straight command's world
        // line while the yaw controller is restoring its latched heading.
        observation.state[9]=.12;
        for (int i=0;i<200;++i) {
            observation.time+=.005;
            manager.update(observation);
        }
        reference->preSolverRun(observation.time,observation.time+1.,observation.state);
        const auto& headingRestored=reference->getTargetTrajectories().stateTrajectory.back();
        if (std::abs(headingRestored[7]-lineY)>1e-10 || std::abs(headingRestored[1])>1e-10)
            throw std::runtime_error("Heading drift rotated the held world translation line.");
        observation.state[9]=0.;
        // A new lateral command and a turn establish their own path; the old
        // forward line must not block intentional changes of motion.
        control.control_inputs_.ly=0.;
        control.control_inputs_.lx=-.8;
        for (int i=0;i<300;++i) {
            observation.time+=.005;
            manager.update(observation);
        }
        reference->preSolverRun(observation.time,observation.time+1.,observation.state);
        const auto& side=reference->getTargetTrajectories().stateTrajectory.back();
        check(side[7]>observation.state[7] && std::abs(side[0])<1e-12 && side[1]>.1);
        control.control_inputs_.rx=-.3;
        observation.state[6]+=.1;
        observation.time+=.005;
        manager.update(observation);
        reference->preSolverRun(observation.time,observation.time+1.,observation.state);
        check(std::abs(reference->getTargetTrajectories().stateTrajectory.front()[6]-observation.state[6])<1e-10);
        rclcpp::shutdown();
        std::cout << "Production target braking trajectory checks passed.\n";
    }

    for (double velocity : {-0.35, 0.35, -0.785, 0.785}) {
        const double acceleration = std::abs(velocity) > 0.4 ? 1.5 : 0.6;
        const double duration = std::abs(velocity) / acceleration;
        double previous = velocity;
        for (double t = 0.001; t < duration + 0.2; t += 0.001) {
            const auto sample = sampleCommandRamp(velocity, 0.0, acceleration, t);
            check(std::abs(sample.velocity - previous) <= acceleration * 0.001 + 1e-12);
            check(sample.velocity * velocity >= -1e-12);
            previous = sample.velocity;
        }
        const auto end = sampleCommandRamp(velocity, 0.0, acceleration, duration + 1);
        check(std::abs(end.velocity) < 1e-12);
        check(std::abs(end.displacement - 0.5 * velocity * duration) < 1e-12);
        // Receding-horizon integration preserves the same stopping endpoint.
        const auto first = sampleCommandRamp(velocity, 0.0, acceleration, duration * 0.4);
        const auto rest = sampleCommandRamp(first.velocity, 0.0, acceleration, duration);
        check(std::abs(first.displacement + rest.displacement - end.displacement) < 1e-12);
    }
    const auto reverse = sampleCommandRamp(0.2, -0.2, 0.6, 1.0);
    check(std::abs(reverse.velocity + 0.2) < 1e-12);
    std::cout << "Forward, reverse, and yaw braking checks passed.\n";
}
