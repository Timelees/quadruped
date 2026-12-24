// Exercise the production problem assembly, not just the swing planner switch.
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <Eigen/QR>
#include <Eigen/LU>
#include <ocs2_core/cost/StateInputCostCollection.h>
#include <ocs2_core/cost/StateCostCollection.h>
#include <ocs2_core/constraint/StateInputConstraintCollection.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedInterface.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_quadruped_controller/interface/LeggedRobotPreComputation.h>
#include <ocs2_quadruped_controller/perceptive/constraint/FootPlacementConstraint.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedPrecomputation.h>
#include <ocs2_legged_robot/common/utils.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>
#include <ocs2_quadruped_controller/wbc/WbcBase.h>
#include <ocs2_quadruped_controller/wbc/WeightedWbc.h>
#include <gz_quadruped_hardware/actuator.hpp>
#include <convex_plane_decomposition/GeometryUtils.h>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>

class ObservedCalfTerrain final : public ocs2::legged_robot::TerrainInterface {
public:
    bool obstacle=true;
    bool sustainedRise=false;
    bool downstreamShadow=false;
    double floorHeight=0.;
    double obstacleHeight=.12;
    Eigen::Vector2d obstacleMin{-.5,-.06},obstacleMax{.5,.06};
    double getHeight(double x,double) const override {
        if (downstreamShadow && x>obstacleMax.x()+.12 && x<obstacleMax.x()+.35)
            throw ocs2::legged_robot::TerrainUnavailable("Occluded downstream interpolation cell.");
        return sustainedRise && x>=obstacleMin.x() ? obstacleHeight : floorHeight;
    }
    std::shared_ptr<TerrainInterface> snapshot() const override {
        return std::make_shared<ObservedCalfTerrain>(*this);
    }
    std::vector<ocs2::legged_robot::TerrainPrism> getPrisms(
        const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        std::vector<ocs2::legged_robot::TerrainPrism> prisms{{{-2,-2},{2,2},floorHeight}};
        if (obstacle) prisms.push_back({obstacleMin,obstacleMax,obstacleHeight});
        return prisms;
    }
};

class SwingTaskProbe final : public ocs2::legged_robot::WbcBase {
public:
    using WbcBase::WbcBase;
    using WbcBase::formulateSwingLegTask;
    using WbcBase::formulateBaseAccelTask;
    using WbcBase::formulateFloatingBaseEomTask;
    using WbcBase::formulateNoContactMotionTask;
    using WbcBase::formulateTorqueLimitsTask;
    using WbcBase::formulateFrictionConeTask;
    using WbcBase::predictExecution;
    const auto& safetyRows() const { return swing_safety_constraints_; }
    const auto& jacobian() const { return j_; }
    const auto& accelerationBias() const { return foot_acceleration_bias_; }
    const auto& contactJacobian() const { return contact_jacobian_; }
    const auto& contactBias() const { return contact_acceleration_bias_; }
    const auto& measuredVelocity() const { return v_measured_; }
    const auto& policyJointAcceleration() const { return joint_acceleration_desired_; }
    const auto& nonlinearEffects() const { return pinocchio_interface_measured_.getData().nle; }
    void testFrictionCoefficient(double value) { friction_coeff_=value; }
    void testImpendingFriction(bool enabled,const ocs2::vector_t& velocity) {
        jointStaticFrictionCompensation_=enabled;joint_velocity_command_=velocity;
    }
};

void checkModelConsistency(ocs2::legged_robot::PerceptiveLeggedInterface& interface,
                           const ocs2::vector_t& initial) {
    using namespace ocs2;
    using namespace ocs2::legged_robot;
    const auto& info=interface.getCentroidalModelInfo();
    const auto infoAd=info.toCppAd();
    const CentroidalModelPinocchioMappingCppAd mappingAd(infoAd);
    PinocchioEndEffectorKinematicsCppAd generated(
        interface.getPinocchioInterface(),mappingAd,interface.modelSettings().contactNames3DoF,
        info.stateDim,info.inputDim,
        [&infoAd](const ad_vector_t& state,PinocchioInterfaceCppAd& pinocchio) {
            const ad_vector_t q=centroidal_model::getGeneralizedCoordinates(state,infoAd);
            updateCentroidalDynamics(pinocchio,infoAd,q);
        },"ALL_FOOT",interface.modelSettings().modelFolderCppAd,false,false);
    auto pinocchio=interface.getPinocchioInterface();
    CentroidalModelPinocchioMapping mapping(info);
    mapping.setPinocchioInterface(pinocchio);
    PinocchioEndEffectorKinematics numerical(pinocchio,mapping,interface.modelSettings().contactNames3DoF);
    numerical.setPinocchioInterface(pinocchio);
    SwingTaskProbe wbc(interface.getPinocchioInterface(),info,numerical);
    wbc.testFrictionCoefficient(.5);
    const auto& problem=interface.getOptimalControlProblem();
    {
        // A free-falling articulated robot with zero joint commands keeps its
        // internal pose. Every world foot has exactly gravity acceleration,
        // independently of base orientation and hold subdivision.
        vector_t resting=initial;resting.head<6>().setZero();
        const vector_t freeQ=mapping.getPinocchioJointPosition(resting);
        vector_t measured=vector_t::Zero(2*info.generalizedCoordinatesNum);
        measured.head<3>()=freeQ.segment<3>(3);measured.segment<3>(3)=freeQ.head<3>();
        measured.segment(6,info.actuatedDofNum)=freeQ.tail(info.actuatedDofNum);
        wbc.update(resting,vector_t::Zero(info.inputDim),measured,0,.005);
        wbc.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),0.,1.5);
        const auto savedQ=wbc.measuredGeneralizedPosition(),savedV=wbc.measuredGeneralizedVelocity();
        Eigen::Matrix<scalar_t,3,4> prediction;
        for (double hold:{.001,.005,.0055}) {
            vector_t motion,forces;
            if (!wbc.predictExecution(vector_t::Zero(12),hold,prediction,&motion,&forces) ||
                (prediction.colwise()-vector3_t(0.,0.,-9.81)).norm()>1e-7 ||
                (motion.head<3>()-vector3_t(0.,0.,-9.81)).norm()>1e-7 || forces.norm()>1e-12)
                throw std::runtime_error("Substep execution prediction lost free-fall gravity.");
        }
        // An internal torque below breakaway is balanced by static friction,
        // including at zero measured velocity. A smoothed sliding force would
        // instead invent joint motion and world foot acceleration here.
        const auto& friction=interface.getPinocchioInterface().getModel().friction;
        if (friction[6]<=0.) throw std::runtime_error("Static friction fixture has no joint friction.");
        wbc.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),0.,0.);
        for (double sign:{-1.,1.}) {
            vector_t internal=vector_t::Zero(12);internal[0]=sign*.5*friction[6];
            vector_t motion;
            if (!wbc.predictExecution(internal,.005,prediction,&motion) ||
                (prediction.colwise()-vector3_t(0.,0.,-9.81)).norm()>1e-7 ||
                motion.tail(12).norm()>1e-7)
                throw std::runtime_error("Execution predictor failed to retain a sticking joint below breakaway.");
            internal[0]=sign*2.*friction[6];
            if (!wbc.predictExecution(internal,.005,prediction,&motion) || sign*motion[6]<=0.)
                throw std::runtime_error("Execution predictor retained a joint above breakaway.");
        }
        if (wbc.predictExecution(vector_t::Zero(12),0.,prediction) ||
            wbc.predictExecution(vector_t::Zero(12),.1,prediction) ||
            (savedQ-wbc.measuredGeneralizedPosition()).norm()>1e-12 ||
            (savedV-wbc.measuredGeneralizedVelocity()).norm()>1e-12)
            throw std::runtime_error("Execution predictor changed measured state or accepted an invalid hold.");
        // Independently balance gravity with support forces, then inverse
        // dynamics gives a held motor command with no motion. This exercises
        // the constrained branch and current-loop initialization as well.
        wbc.update(resting,vector_t::Zero(info.inputDim),measured,15,.005);
        const auto gravity=wbc.nonlinearEffects();
        const matrix_t supportJacobian=wbc.contactJacobian();
        const vector_t supportForce=supportJacobian.leftCols(6).transpose().colPivHouseholderQr().solve(gravity.head(6));
        const vector_t torque=gravity.tail(12)-supportJacobian.rightCols(12).transpose()*supportForce;
        gazebo::Actuator_ motor;
        vector_t current(12);
        for (int joint=0;joint<12;++joint) current[joint]=motor.getActuatorI(torque[joint],0.);
        wbc.setActuatorState(current,torque,0.,1.5);
        vector_t motion,forces;
        if (!wbc.predictExecution(torque,.005,prediction,&motion,&forces) || prediction.norm()>1e-7 ||
            motion.norm()>1e-6 || (supportJacobian.leftCols(6).transpose()*forces-gravity.head(6)).norm()>1e-7)
            throw std::runtime_error("Execution predictor moved a gravity-balanced supported robot.");
        // The equality model can mathematically anchor all four feet while
        // demanding more tangential force than ground friction permits.
        // Such a prediction cannot support an acceleration error tube.
        const vector_t slippingTorque=vector_t::Constant(12,12.);
        for (int joint=0;joint<12;++joint) current[joint]=motor.getActuatorI(slippingTorque[joint],0.);
        wbc.setActuatorState(current,slippingTorque,0.,0.);
        if (wbc.predictExecution(slippingTorque,.005,prediction))
            throw std::runtime_error("Execution predictor certified an infeasible sticking contact.");
    }
    for (double scale : {0.0,.5,1.0}) {
        vector_t state=initial;
        state.head<6>() << .03,-.02,.01,.003,.002,-.001;
        state.segment<3>(9) << .4,-.15,.08;
        state[13]+=.25*scale;state[14]-=.5*scale;
        state[22]+=.15*scale;state[23]-=.3*scale;
        vector_t input=vector_t::Zero(info.inputDim);
        for (int i=0;i<info.actuatedDofNum;++i) input[input.size()-info.actuatedDofNum+i]=.4*std::sin(i+scale);
        const vector_t q=mapping.getPinocchioJointPosition(state);
        updateCentroidalDynamics(pinocchio,info,q);
        const vector_t velocity=mapping.getPinocchioJointVelocity(state,input);
        pinocchio::forwardKinematics(pinocchio.getModel(),pinocchio.getData(),q,velocity);
        pinocchio::updateFramePlacements(pinocchio.getModel(),pinocchio.getData());
        const auto expected=numerical.getVelocity(vector_t(),vector_t());
        const auto actual=generated.getVelocity(state,input);
        for (size_t leg=0;leg<4;++leg)
            if ((expected[leg]-actual[leg]).norm()>1e-8)
                throw std::runtime_error("Cached AD foot velocity differs from the current robot model.");
        vector_t testVelocity=velocity;
        testVelocity.segment<3>(3)<<.7,.4,-.6;
        vector_t measured=vector_t::Zero(2*info.generalizedCoordinatesNum);
        measured.head<3>()=q.segment<3>(3);
        measured.segment<3>(3)=q.head<3>();
        measured.segment(6,info.actuatedDofNum)=q.tail(info.actuatedDofNum);
        measured.segment<3>(info.generalizedCoordinatesNum)=
            getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<scalar_t>(q.segment<3>(3),testVelocity.segment<3>(3));
        measured.segment<3>(info.generalizedCoordinatesNum+3)=testVelocity.head<3>();
        measured.tail(info.actuatedDofNum)=testVelocity.tail(info.actuatedDofNum);
        wbc.update(state,input,measured,9,.005);
        {
            const auto original=wbc.formulateFloatingBaseEomTask();
            const auto execution=wbc.formulateFloatingBaseEomTask(.005,false);
            const auto commands=wbc.jointVelocityCommand();
            const vector_t impending=vector_t::Constant(info.actuatedDofNum,.2);
            wbc.testImpendingFriction(true,impending);
            const auto compensated=wbc.formulateFloatingBaseEomTask();
            const auto unchangedExecution=wbc.formulateFloatingBaseEomTask(.005,false);
            double compensationNorm=0.;
            for (int joint=0;joint<info.actuatedDofNum;++joint) {
                const double delta=original.b_[6+joint]-compensated.b_[6+joint];
                const double friction=pinocchio.getModel().friction[6+joint];
                compensationNorm+=delta*delta;
                if (std::abs(delta)>2.*friction+1e-10 ||
                    delta<-1e-10)
                    throw std::runtime_error("Impending-motion feedforward lost its bounded commanded direction.");
            }
            if (compensationNorm<1e-8 || (unchangedExecution.b_-execution.b_).norm()>1e-12)
                throw std::runtime_error("Command friction compensation changed the measured execution dynamics.");
            wbc.testImpendingFriction(false,commands);
        }
        {
            // A 0.02 rad/s support transfer should receive nearly all Coulomb
            // feedforward at rest; a zero command must not acquire a bias.
            auto restingMeasured=measured;restingMeasured.tail(info.generalizedCoordinatesNum).setZero();
            wbc.update(state,vector_t::Zero(info.inputDim),restingMeasured,15,.005);
            const auto base=wbc.formulateFloatingBaseEomTask();
            for (double command:{-.02,0.,.02}) {
                wbc.testImpendingFriction(true,vector_t::Constant(info.actuatedDofNum,command));
                const auto compensated=wbc.formulateFloatingBaseEomTask();
                for (int joint=0;joint<info.actuatedDofNum;++joint) {
                    const double friction=pinocchio.getModel().friction[6+joint];
                    const double delta=base.b_[6+joint]-compensated.b_[6+joint];
                    if (command==0. ? std::abs(delta)>1e-12 :
                        delta*std::copysign(1.,command)<.95*friction || std::abs(delta)>friction+1e-12)
                        throw std::runtime_error("Low-speed support transfer lost bounded static-friction feedforward.");
                }
            }
            wbc.testImpendingFriction(false,vector_t::Zero(info.actuatedDofNum));
            wbc.update(state,input,measured,9,.005);
        }
        {
            const auto support=wbc.formulateNoContactMotionTask();
            int row=0;
            for (size_t leg : {size_t(0),size_t(3)}) {
                const vector3_t velocity=wbc.contactJacobian().middleRows<3>(3*leg)*wbc.measuredVelocity();
                const vector3_t acceleration=support.b_.segment<3>(3*row++)+
                    wbc.contactBias().segment<3>(3*leg);
                if ((acceleration+20.*velocity).norm()>1e-10 || acceleration.dot(velocity)>1e-10)
                    throw std::runtime_error("Stance acceleration failed to dissipate touchdown/slip velocity.");
            }
        }
        // Independently integrate frozen contact dynamics inside a 5 ms WBC
        // hold. PD samples q_k/v_k at five 1 kHz writes; passive damping
        // acts on v_{k+1}, then semi-implicit position uses v_{k+1}.
        for (double kp : {0.0,50.0}) {
            wbc.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),kp,1.5);
            constexpr double hold=.005;
            const auto instant=wbc.formulateFloatingBaseEomTask();
            const auto averaged=wbc.formulateFloatingBaseEomTask(hold);
            const auto support=wbc.formulateNoContactMotionTask();
            const int n=info.generalizedCoordinatesNum,c=support.b_.size();
            matrix_t kkt=matrix_t::Zero(n+c,n+c);
            kkt.topLeftCorner(n,n)=instant.a_.leftCols(n);
            kkt.topRightCorner(n,c)=-support.a_.leftCols(n).transpose();
            kkt.bottomLeftCorner(c,n)=support.a_.leftCols(n);
            const auto factor=kkt.fullPivLu();
            vector_t rhs(n+c);
            rhs.head(n)=instant.b_;
            rhs.segment(6,12)+=vector_t::LinSpaced(12,-2.0,2.0);
            rhs.tail(c)=support.b_;
            const vector_t initialAcceleration=factor.solve(rhs).head(n);
            matrix_t meanKkt=kkt;
            meanKkt.topLeftCorner(n,n)=averaged.a_.leftCols(n);
            vector_t meanRhs=rhs;
            meanRhs.head(n)+=averaged.b_-instant.b_;
            const vector_t predicted=meanKkt.fullPivLu().solve(meanRhs).head(n);
            const vector_t damping=pinocchio.getModel().damping;
            vector_t x=vector_t::Zero(2*n);
            constexpr int steps=5;
            const double dt=hold/steps;
            matrix_t stepKkt=kkt;
            stepKkt.topLeftCorner(n,n).diagonal().array()+=dt*damping.array();
            const auto stepFactor=stepKkt.fullPivLu();
            for (int tick=0;tick<steps;++tick) {
                vector_t force=rhs;
                force.head(n)-=damping.cwiseProduct(x.tail(n));
                force.segment(6,12)-=kp*x.segment(6,12);
                force.segment(6,12)-=1.5*x.tail(n).segment(6,12);
                const vector_t acceleration=stepFactor.solve(force).head(n);
                x.tail(n)+=dt*acceleration;
                x.head(n)+=dt*(testVelocity+x.tail(n));
            }
            const vector_t integrated=x.tail(n)/hold;
            const double oldError=(integrated-initialAcceleration).norm(),
                newError=(integrated-predicted).norm();
            std::cerr<<"servo_hold scale="<<scale<<" kp="<<kp<<" old_error="<<oldError
                <<" mean_error="<<newError<<'\n';
            if (newError>=.6*oldError)
                throw std::runtime_error("WBC hold acceleration did not improve the evolving-servo integration prediction.");
        }
        auto passive=pinocchio;
        vector_t expectedBias=pinocchio::nonLinearEffects(passive.getModel(),passive.getData(),q,testVelocity);
        for (size_t i=6;i<info.generalizedCoordinatesNum;++i)
            expectedBias[i]+=passive.getModel().damping[i]*testVelocity[i]+
                passive.getModel().friction[i]*std::tanh(testVelocity[i]/.10);
        if ((wbc.nonlinearEffects()-expectedBias).norm()>1e-9)
            throw std::runtime_error("WBC omitted passive joint torque from its execution model.");
        const vector_t acceleration=vector_t::LinSpaced(info.generalizedCoordinatesNum,-.7,1.1);
        pinocchio::forwardKinematics(pinocchio.getModel(),pinocchio.getData(),q,testVelocity,acceleration);
        auto ahead=pinocchio,behind=pinocchio;
        constexpr double dt=1e-5;
        pinocchio::forwardKinematics(ahead.getModel(),ahead.getData(),
            (q+dt*testVelocity+.5*dt*dt*acceleration).eval(),(testVelocity+dt*acceleration).eval());
        pinocchio::forwardKinematics(behind.getModel(),behind.getData(),
            (q-dt*testVelocity+.5*dt*dt*acceleration).eval(),(testVelocity-dt*acceleration).eval());
        for (size_t leg=0;leg<4;++leg) {
            const auto frame=info.endEffectorFrameIndices[leg];
            const vector3_t v=wbc.jacobian().middleRows<3>(3*leg)*wbc.measuredVelocity();
            const vector3_t a=wbc.jacobian().middleRows<3>(3*leg)*acceleration+
                wbc.accelerationBias().segment<3>(3*leg);
            const vector3_t classical=pinocchio::getFrameClassicalAcceleration(
                pinocchio.getModel(),pinocchio.getData(),frame,pinocchio::LOCAL_WORLD_ALIGNED).linear();
            const vector3_t fkVelocity=pinocchio::getFrameVelocity(pinocchio.getModel(),pinocchio.getData(),
                frame,pinocchio::LOCAL_WORLD_ALIGNED).linear();
            const vector3_t difference=(pinocchio::getFrameVelocity(ahead.getModel(),ahead.getData(),
                frame,pinocchio::LOCAL_WORLD_ALIGNED).linear()-pinocchio::getFrameVelocity(
                behind.getModel(),behind.getData(),frame,pinocchio::LOCAL_WORLD_ALIGNED).linear())/(2*dt);
            if ((v-fkVelocity).norm()>1e-10 || (a-classical).norm()>1e-9 || (a-difference).norm()>1e-7) {
                std::cerr<<"kinematics leg="<<leg<<" velocity="<<(v-fkVelocity).norm()
                    <<" classical="<<(a-classical).norm()<<" difference="<<(a-difference).norm()
                    <<" generalized_velocity="<<(wbc.measuredVelocity()-testVelocity).norm()<<'\n';
                throw std::runtime_error("WBC world foot velocity/classical acceleration differs from Pinocchio FK.");
            }
        }
        {
            const auto support=wbc.formulateNoContactMotionTask();
            const auto dynamics=wbc.formulateFloatingBaseEomTask();
            int row=0;
            for (size_t leg:{size_t(0),size_t(3)}) {
                const auto frame=info.endEffectorFrameIndices[leg];
                matrix_t jacobian=matrix_t::Zero(6,info.generalizedCoordinatesNum);
                pinocchio::computeJointJacobians(pinocchio.getModel(),pinocchio.getData(),q);
                pinocchio::getFrameJacobian(pinocchio.getModel(),pinocchio.getData(),frame,
                    pinocchio::LOCAL_WORLD_ALIGNED,jacobian);
                const vector3_t arm(0.,0.,-.019); // actual Cyberdog URDF sphere radius
                matrix_t expected=jacobian.topRows<3>();
                for (int col=0;col<expected.cols();++col)
                    expected.col(col)+=vector3_t(jacobian.bottomRows<3>().col(col)).cross(arm);
                if ((support.a_.block(3*row,0,3,info.generalizedCoordinatesNum)-expected).norm()>1e-10 ||
                    (dynamics.a_.middleCols(info.generalizedCoordinatesNum+3*leg,3)+expected.transpose()).norm()>1e-10)
                    throw std::runtime_error("Sphere support fixed the centre or applied its force at the centre.");
                const auto velocityAt=[&](const PinocchioInterface& model) -> vector3_t {
                    const auto motion=pinocchio::getFrameVelocity(model.getModel(),model.getData(),
                        frame,pinocchio::LOCAL_WORLD_ALIGNED);
                    return motion.linear()+motion.angular().cross(arm);
                };
                const auto motion=pinocchio::getFrameClassicalAcceleration(pinocchio.getModel(),
                    pinocchio.getData(),frame,pinocchio::LOCAL_WORLD_ALIGNED);
                const vector3_t actual=motion.linear()+motion.angular().cross(arm);
                const vector3_t difference=(velocityAt(ahead)-velocityAt(behind))/(2*dt);
                if ((actual-difference).norm()>1e-7)
                    throw std::runtime_error("Rolling contact bias used a material-point centrifugal term.");
                ++row;
            }
        }
        auto calf=pinocchio;
        pinocchio::computeJointJacobians(calf.getModel(),calf.getData(),q);
        pinocchio::updateFramePlacements(calf.getModel(),calf.getData());
        const std::array<std::string,4> kneeNames{"FL_knee","FR_knee","RL_knee","RR_knee"};
        for (size_t leg=0;leg<4;++leg) {
            matrix_t kneeJacobian=matrix_t::Zero(6,info.generalizedCoordinatesNum);
            const auto kneeFrame=calf.getModel().getFrameId(kneeNames[leg]);
            pinocchio::getFrameJacobian(calf.getModel(),calf.getData(),kneeFrame,
                pinocchio::LOCAL_WORLD_ALIGNED,kneeJacobian);
            const matrix_t footJacobian=wbc.jacobian().middleRows<3>(3*leg);
            const matrix3_t inverse=footJacobian.middleCols<3>(6+3*leg).colPivHouseholderQr().solve(matrix3_t::Identity());
            const matrix3_t transfer=kneeJacobian.block<3,3>(0,6+3*leg)*inverse;
            const Eigen::Matrix<double,3,6> base=kneeJacobian.block<3,6>(0,0)-transfer*footJacobian.leftCols<6>();
            const Eigen::Matrix<double,6,1> delta=1e-5*(Eigen::Matrix<double,6,1>()<<.3,-.2,.1,-.4,.5,.2).finished();
            vector_t shifted=q;
            shifted.head<6>()+=delta;
            shifted.segment<3>(6+3*leg)-=inverse*footJacobian.leftCols<6>()*delta;
            auto perturbed=calf;
            pinocchio::forwardKinematics(perturbed.getModel(),perturbed.getData(),shifted);
            pinocchio::updateFramePlacements(perturbed.getModel(),perturbed.getData());
            const vector3_t kneeDelta=perturbed.getData().oMf[kneeFrame].translation()-calf.getData().oMf[kneeFrame].translation();
            if ((kneeDelta-base*delta).norm()>1e-8 || base.norm()<.01)
                throw std::runtime_error("Base-to-knee error pullback lost the anchored-foot response.");
        }
        const auto flow=problem.dynamicsPtr->computeFlowMap(.5,state,input,*problem.preComputationPtr);
        if ((flow.segment<6>(6)-velocity.head<6>()).norm()>1e-8)
            throw std::runtime_error("Cached AD dynamics differs from the current centroidal mapping.");
        if ((flow.tail(info.actuatedDofNum)-input.tail(info.actuatedDofNum)).norm()>1e-10)
            throw std::runtime_error("Joint viability no longer matches the model's held-input joint dynamics.");
    }
}

void checkNominalWbc(ocs2::legged_robot::PerceptiveLeggedInterface& interface,
                     const ocs2::vector_t& state, const std::string& taskFile) {
    using namespace ocs2;
    using namespace ocs2::legged_robot;
    const auto& info = interface.getCentroidalModelInfo();
    CentroidalModelPinocchioMapping mapping(info);
    PinocchioEndEffectorKinematics kinematics(interface.getPinocchioInterface(), mapping,
        interface.modelSettings().contactNames3DoF);
    SwingTaskProbe wbc(interface.getPinocchioInterface(), info, kinematics);
    wbc.loadTasksSetting(taskFile, false);
    boost::property_tree::ptree settings;boost::property_tree::read_info(taskFile,settings);
    const double frictionCoefficient=settings.get<double>("frictionConeTask.frictionCoefficient");
    vector_t measured = vector_t::Zero(2 * info.generalizedCoordinatesNum);
    measured.head<3>() = state.segment<3>(9);
    measured.segment<3>(3) = state.segment<3>(6);
    measured.segment(6, info.actuatedDofNum) = state.tail(info.actuatedDofNum);
    {
        // The primary QP must allocate reachable total torque even when no
        // swing callback is installed. No post-allocation recovery is needed.
        constexpr double actuatorKp=40.,actuatorKd=1.5;
        vector_t stanceInput=vector_t::Zero(info.inputDim);
        for (int leg=0;leg<4;++leg) stanceInput[3*leg+2]=info.robotMass*9.81/4.;
        {
            // Internal contact loads have zero resultant wrench. They must not
            // create a trunk acceleration when the hard QP reallocates them.
            auto geometry=interface.getPinocchioInterface();
            pinocchio::forwardKinematics(geometry.getModel(),geometry.getData(),
                mapping.getPinocchioJointPosition(state));
            pinocchio::updateFramePlacements(geometry.getModel(),geometry.getData());
            const vector3_t direction=(geometry.getData().oMf[info.endEffectorFrameIndices[3]].translation()-
                geometry.getData().oMf[info.endEffectorFrameIndices[0]].translation()).normalized();
            auto internal=stanceInput;
            internal.head<3>()+=80.*direction;
            internal.segment<3>(9)-=80.*direction;
            WeightedWbc allocation(interface.getPinocchioInterface(),info,kinematics);
            allocation.loadTasksSetting(taskFile,false);
            const vector_t equilibrium=allocation.update(state,stanceInput,measured,15,.005);
            if (!allocation.solutionValid()) throw std::runtime_error("Wrench fixture lost equilibrium.");
            const vector_t redistributed=allocation.update(state,internal,measured,15,.005);
            if (!allocation.solutionValid() ||
                (redistributed.head<6>()-equilibrium.head<6>()).norm()>.01)
                throw std::runtime_error("Individual force preprocessing changed a zero-resultant wrench.");
        }
        {
            // The MPC reference can remain legal while a soft body task asks
            // WBC to extend a supporting knee through its mechanical stop.
            // The executed allocation needs its own joint braking constraint.
            auto nearLimit=state;
            const auto& model=interface.getPinocchioInterface().getModel();
            for (int leg=0;leg<4;++leg)
                nearLimit[nearLimit.size()-info.actuatedDofNum+3*leg+2]=model.upperPositionLimit[8+3*leg]-.001;
            auto sensed=measured;
            sensed.segment(6,info.actuatedDofNum)=nearLimit.tail(info.actuatedDofNum);
            auto rising=nearLimit;rising[8]+=.03;
            WeightedWbc allocation(interface.getPinocchioInterface(),info,kinematics);
            allocation.loadTasksSetting(taskFile,false);
            const auto output=allocation.update(rising,stanceInput,sensed,15,.005);
            const double rate=settings.get<double>("swingLegTask.jointMotionLimitRate",30.);
            double extension=-std::numeric_limits<double>::infinity();
            for (int leg=0;leg<4;++leg) extension=std::max(extension,output[8+3*leg]);
            if (!allocation.solutionValid() || extension>rate*rate*.001+1e-6) {
                std::cerr<<"support knee acceleration="<<extension<<" status="<<allocation.solverStatus()<<'\n';
                throw std::runtime_error("WBC body tracking overrode the supporting knee's braking margin.");
            }
        }
        wbc.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),actuatorKp,actuatorKd);
        wbc.update(state,stanceInput,measured,15,.005);
        {
            const auto cone=wbc.formulateFrictionConeTask();
            const auto admissible=[&](const vector3_t& force) {
                vector_t output=vector_t::Zero(cone.d_.cols());
                output.segment<3>(info.generalizedCoordinatesNum)=force;
                return (cone.d_*output-cone.f_).maxCoeff()<=1e-10;
            };
            if (cone.d_.rows()!=9*info.numThreeDofContacts || !admissible(vector3_t::Zero()) ||
                admissible(vector3_t(0.,0.,-1.)) || admissible(vector3_t(.001,0.,0.)) ||
                admissible(vector3_t(frictionCoefficient,frictionCoefficient,1.)))
                throw std::runtime_error("Contact cone accepted pull, zero-load friction or the old square corner.");
            for (int direction=0;direction<8;++direction) {
                const double angle=direction*M_PI/4.;
                const vector3_t vertex(frictionCoefficient*std::cos(angle),
                    frictionCoefficient*std::sin(angle),1.);
                auto outside=vertex;outside.head<2>()*=1.001;
                if (!admissible(vertex) || admissible(outside) ||
                    vertex.head<2>().norm()>frictionCoefficient*vertex.z()+1e-12)
                    throw std::runtime_error("Contact cone lost its circular-boundary vertices or signed directions.");
                const double faceAngle=angle+M_PI/8.;
                const double radius=frictionCoefficient*std::cos(M_PI/8.);
                const vector3_t face(radius*std::cos(faceAngle),radius*std::sin(faceAngle),1.);
                outside=face;outside.head<2>()*=1.001;
                if (!admissible(face) || admissible(outside))
                    throw std::runtime_error("Contact cone lost an inscribed octagon face.");
            }
        }
        wbc.update(state,stanceInput,measured,15,.005);
        const auto hard=wbc.formulateTorqueLimitsTask()+wbc.formulateFrictionConeTask();
        for (bool withCallback:{false,true}) {
            WeightedWbc allocation(interface.getPinocchioInterface(),info,kinematics);
            allocation.loadTasksSetting(taskFile,false);
            allocation.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),actuatorKp,actuatorKd);
            if (withCallback) allocation.setSwingSafetyCallback(
                [](size_t,const vector3_t&,const vector3_t&,const vector3_t&) {return SafetyFilterResult{};});
            const auto output=allocation.update(state,stanceInput,measured,15,.005);
            if (!allocation.solutionValid() || (withCallback && !allocation.actuatorModelValid())) {
                std::cerr<<"current_limited with_callback="<<withCallback
                    <<" solution="<<allocation.solutionValid()<<" prediction="<<allocation.actuatorModelValid()
                    <<" status="<<allocation.solverStatus()<<" violation="<<allocation.constraintViolation()<<'\n';
                throw std::runtime_error("Current-limited primary WBC lost contact feasibility.");
            }
            const vector_t netTorque=output.tail(12)+
                actuatorKp*(allocation.jointPositionCommand()-measured.segment(6,12))+
                actuatorKd*(allocation.jointVelocityCommand()-measured.tail(12));
            auto physical=output;physical.tail(12)=netTorque;
            if (!physical.allFinite() || allocation.constraintViolation()>1e-5 ||
                (hard.d_*physical-hard.f_).maxCoeff()>1e-5)
                throw std::runtime_error("Primary WBC violated contact or reachable total-torque bounds.");
            for (size_t leg=0;leg<info.numThreeDofContacts;++leg) {
                const vector3_t force=output.segment<3>(info.generalizedCoordinatesNum+3*leg);
                if (force.z()<-1e-5 || force.head<2>().norm()>frictionCoefficient*std::max(0.,force.z())+2e-5)
                    throw std::runtime_error("Primary WBC allocated force outside the physical Coulomb cone.");
            }
            gazebo::Actuator_ motor;
            for (int joint=0;joint<12;++joint) {
                motor.CerrentLoopResponse(0.,0.,joint);
                const double actual=motor.CerrentLoopResponse(motor.GetTorque(netTorque[joint],0.),0.,joint);
                if (std::abs(actual-netTorque[joint])>1e-5 || std::abs(motor.current(joint))>3.+1e-5)
                    throw std::runtime_error("Hardware clipped the primary WBC's reconstructed total torque.");
            }
        }
        // At high positive/negative speed, driving torque is unavailable even
        // when its current step is small; braking torque remains admissible.
        for (double speed:{-40.,40.}) {
            auto moving=measured;moving[info.generalizedCoordinatesNum+6]=speed;
            wbc.update(state,stanceInput,moving,15,.005);
            const auto tnBounds=wbc.formulateTorqueLimitsTask();
            const int firstTorque=info.generalizedCoordinatesNum+3*info.numThreeDofContacts;
            vector_t torque=vector_t::Zero(tnBounds.d_.cols());torque[firstTorque]=std::copysign(1.,speed);
            if ((tnBounds.d_*torque-tnBounds.f_).maxCoeff()<.9)
                throw std::runtime_error("Primary torque bounds accepted unavailable TN driving torque.");
            torque[firstTorque]*=-1.;
            if ((tnBounds.d_*torque-tnBounds.f_).maxCoeff()>1e-8)
                throw std::runtime_error("Primary torque bounds rejected reachable TN braking torque.");
        }
    }
    {
        // WBC allocates total joint torque. Hardware adds its own PD after
        // update returns, so the returned feedforward must remove it exactly
        // once, with or without the optional safety/actuator callback.
        auto shifted=measured;shifted[7]+=.01;
        vector_t stanceInput=vector_t::Zero(info.inputDim);
        for (int leg=0;leg<4;++leg) stanceInput[3*leg+2]=info.robotMass*9.81/4.;
        WeightedWbc nominal(interface.getPinocchioInterface(),info,kinematics);
        nominal.loadTasksSetting(taskFile,false);
        nominal.setActuatorState(vector_t::Zero(12),vector_t::Zero(12),0.,0.);
        const vector_t initialOutput=nominal.update(state,stanceInput,shifted,15,.005);
        if (!nominal.solutionValid()) throw std::runtime_error("Net-torque fixture lost nominal support.");
        gazebo::Actuator_ motor;
        vector_t current(12);
        for (int joint=0;joint<12;++joint) current[joint]=motor.getActuatorI(initialOutput.tail(12)[joint],0.);
        wbc.setActuatorState(current,initialOutput.tail(12),0.,0.);
        wbc.update(state,stanceInput,shifted,15,.005);
        const auto bounds=wbc.formulateTorqueLimitsTask();
        for (bool withCallback:{false,true}) {
            for (double kp:{0.,40.}) {
                const double kd=kp==0. ? 0. : 1.5;
                WeightedWbc allocation(interface.getPinocchioInterface(),info,kinematics);
                allocation.loadTasksSetting(taskFile,false);
                allocation.setActuatorState(current,initialOutput.tail(12),kp,kd);
                if (withCallback) allocation.setSwingSafetyCallback(
                    [](size_t,const vector3_t&,const vector3_t&,const vector3_t&) {return SafetyFilterResult{};});
                vector_t output=allocation.update(state,stanceInput,shifted,15,.005);
                if (!allocation.solutionValid() || (withCallback && !allocation.actuatorModelValid()))
                    throw std::runtime_error("Net-torque fixture lost its feasible actuator baseline.");
                const vector_t pd=kp*(allocation.jointPositionCommand()-shifted.segment(6,12))+
                    kd*(allocation.jointVelocityCommand()-shifted.tail(12));
                if (kp>0. && pd.norm()<.1) throw std::runtime_error("Net-torque fixture has no hardware PD.");
                output.tail(12)+=pd;
                if ((bounds.d_*output-bounds.f_).maxCoeff()>1e-5)
                    throw std::runtime_error("Allocated net torque exceeded the WBC torque bounds.");
                if (withCallback) {
                    if ((output.tail(12)-allocation.actuatorPrediction()).norm()>1e-7)
                        throw std::runtime_error("Hardware PD did not reconstruct the predicted net actuator torque.");
                } else {
                    wbc.setActuatorState(current,initialOutput.tail(12),kp,kd);
                    wbc.update(state,stanceInput,shifted,15,.005);
                    const auto dynamics=wbc.formulateFloatingBaseEomTask(.005);
                    if ((dynamics.a_*output-dynamics.b_).norm()>1e-6)
                        throw std::runtime_error("Hardware PD was added twice or omitted from allocated net torque.");
                }
            }
        }
    }
    wbc.setActuatorState(vector_t(),vector_t(),0.,0.);
    wbc.update(state, vector_t::Zero(info.inputDim), measured, 9, .005);
    const auto zeroInput=vector_t::Zero(info.inputDim).eval();
    wbc.resetControlHistory();
    const auto baseNominal=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    measured[3]+=.01;
    wbc.update(state,zeroInput,measured,9,.005);
    wbc.resetControlHistory();
    const auto displaced=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    matrix_t stateCost(info.stateDim,info.stateDim);loadData::loadEigenMatrix(taskFile,"Q",stateCost);
    {
        // A scheduled stance whose foot remains above its support must keep
        // descending even after its touchdown velocity has decayed to zero.
        // Horizontal anchoring and a loaded foot below target stay untouched.
        const double gain=settings.get<double>("swingLegTask.stancePositionGain",0.);
        const double tolerance=settings.get<double>("swingLegTask.stancePositionTolerance",.002);
        for (double offset:{.012,-.012,.001}) {
            auto late=measured;late[3]-=.01;late[5]+=offset;
            wbc.update(state,zeroInput,late,15,.005);
            const auto support=wbc.formulateNoContactMotionTask();
            for (int leg=0;leg<4;++leg) {
                const vector3_t acceleration=support.b_.segment<3>(3*leg)+wbc.contactBias().segment<3>(3*leg);
                const double expectedZ=gain*std::min(0.,-offset+tolerance);
                if (acceleration.head<2>().norm()>1e-10 || std::abs(acceleration.z()-expectedZ)>1e-10 ||
                    acceleration.z()>1e-10)
                    throw std::runtime_error("Late stance froze above ground or lifted/slid a loaded support.");
            }
        }
        wbc.update(state,zeroInput,measured,9,.005);
    }
    const double expected=-.01*std::sqrt(stateCost(6,6)/settings.get<double>("baseAccelTask.accelerationCost",25.0));
    if (std::abs(displaced.b_[0]-baseNominal.b_[0]-expected)>1e-10 ||
        (displaced.b_.tail<5>()-baseNominal.b_.tail<5>()).norm()>1e-10)
        throw std::runtime_error("Base position drift did not receive its Riccati restoring acceleration.");
    measured[3]-=.01;measured[0]+=2*M_PI;
    wbc.update(state,zeroInput,measured,9,.005);wbc.resetControlHistory();
    if ((wbc.formulateBaseAccelTask(state,zeroInput,.005).b_-baseNominal.b_).norm()>1e-8)
        throw std::runtime_error("Base feedback treated equivalent yaw as a full-turn error.");
    measured[0]-=2*M_PI;
    measured.segment<3>(info.generalizedCoordinatesNum+3)<<.02,-.03,.04;
    wbc.update(state,zeroInput,measured,9,.005);wbc.resetControlHistory();
    const auto damped=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    if ((damped.b_.head<3>()-baseNominal.b_.head<3>()).dot(vector3_t(.02,-.03,.04))>=0)
        throw std::runtime_error("Base feedback amplified velocity drift.");
    measured.segment<3>(info.generalizedCoordinatesNum+3).setZero();
    wbc.update(state,zeroInput,measured,9,.005);
    auto revisedInput=zeroInput;
    revisedInput.tail(info.actuatedDofNum).setConstant(.2);
    wbc.resetControlHistory();
    const auto cold=wbc.formulateBaseAccelTask(state,revisedInput,.005);
    wbc.resetControlHistory();
    wbc.formulateBaseAccelTask(state,zeroInput,.005);
    const auto samePolicy=wbc.formulateBaseAccelTask(state,revisedInput,.005);
    if ((cold.a_-samePolicy.a_).norm()>1e-10 || (cold.b_-samePolicy.b_).norm()>1e-10)
        throw std::runtime_error("Joint command history contaminated the trunk task.");
    // Joint feedforward comes from one policy interval, never servo sample
    // differences across a policy replacement or contact transition.
    wbc.resetControlHistory();
    const auto replaced=wbc.formulateBaseAccelTask(state,revisedInput,.005);
    if ((cold.a_-replaced.a_).norm()>1e-10 || (cold.b_-replaced.b_).norm()>1e-10)
        throw std::runtime_error("A policy reset changed zero joint-acceleration feedforward.");
    wbc.update(state,zeroInput,measured,9,.005);
    wbc.resetControlHistory();
    wbc.formulateBaseAccelTask(state,zeroInput,.005);
    wbc.update(state,revisedInput,measured,15,.005);
    const auto touchdown=wbc.formulateBaseAccelTask(state,revisedInput,.005);
    if ((touchdown.b_-cold.b_).norm()>1e-10)
        throw std::runtime_error("Contact-mode input jump became a base acceleration impulse.");
    wbc.update(state,zeroInput,measured,15,.005);
    const auto withinStance=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    wbc.resetControlHistory();
    const auto coldStance=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    if ((withinStance.a_-coldStance.a_).norm()>1e-10 || (withinStance.b_-coldStance.b_).norm()>1e-10)
        throw std::runtime_error("Stance command history contaminated the trunk task.");
    {
        // Duplicate event samples preserve each side's finite slope, without
        // differentiating the finite jump in joint velocity at the event.
        const scalar_array_t times{0.,.5,.5,1.};
        vector_array_t inputs(4,zeroInput);
        inputs[1].tail(info.actuatedDofNum).setConstant(.5);
        inputs[2].tail(info.actuatedDofNum).setConstant(10.);
        inputs[3].tail(info.actuatedDofNum).setConstant(10.5);
        const ModeSchedule schedule({.5},{9,15});
        for (double time:{0.,.25,.5,std::nextafter(.5,1.),.75,1.}) {
            const size_t mode=time<=.5 ? 9 : 15;
            wbc.setJointAccelerationFromPolicy(times,inputs,schedule,time,mode);
            wbc.update(state,zeroInput,measured,mode,.005);
            if ((wbc.policyJointAcceleration()-vector_t::Ones(info.actuatedDofNum)).norm()>1e-10)
                throw std::runtime_error("Policy derivative lost its one-sided mode interval.");
        }
        const auto zeroAcceleration=[&]() {
            if (wbc.policyJointAcceleration().norm()!=0.)
                throw std::runtime_error("Missing/cross-event policy data produced joint acceleration.");
        };
        for (double time:{-.1,1.1}) {
            wbc.setJointAccelerationFromPolicy(times,inputs,schedule,time,9);
            zeroAcceleration();
        }
        wbc.setJointAccelerationFromPolicy(times,inputs,schedule,.25,15);zeroAcceleration();
        wbc.setJointAccelerationFromPolicy({0.,1.},{inputs[0],inputs[3]},schedule,.25,9);zeroAcceleration();
        wbc.setJointAccelerationFromPolicy({.5,.5},{inputs[1],inputs[2]},schedule,.5,9);zeroAcceleration();
        wbc.setJointAccelerationFromPolicy({0.,.5},{inputs[0]},schedule,.25,9);zeroAcceleration();
        wbc.setJointAccelerationFromPolicy({0.,.5},{inputs[0],vector_t()},schedule,.25,9);zeroAcceleration();
        auto nonfinite=inputs[1];nonfinite.tail(info.actuatedDofNum).setConstant(std::numeric_limits<double>::quiet_NaN());
        wbc.setJointAccelerationFromPolicy({0.,.5},{inputs[0],nonfinite},schedule,.25,9);zeroAcceleration();
        wbc.setJointAccelerationFromPolicy(times,inputs,schedule,.25,9);
        wbc.update(state,zeroInput,measured,15,.005);zeroAcceleration();
        wbc.resetControlHistory();
    }
    {
        // Equal vertical forces are only a regularizer during a release hold:
        // an asymmetric footprint must not turn them into a requested body moment.
        auto held=state;held.head<6>().setZero();held[13]+=.2;held[14]-=.3;
        vector_t input=zeroInput;
        const vector3_t force(0.,0.,info.robotMass*9.81/info.numThreeDofContacts);
        for (size_t leg=0;leg<info.numThreeDofContacts;++leg) input.segment<3>(3*leg)=force;
        auto sensed=vector_t::Zero(2*info.generalizedCoordinatesNum).eval();
        sensed.head<3>()=held.segment<3>(9);sensed.segment<3>(3)=held.segment<3>(6);
        sensed.segment(6,info.actuatedDofNum)=held.tail(info.actuatedDofNum);
        wbc.update(held,input,sensed,15,.005);
        auto probe=interface.getPinocchioInterface();
        const vector_t q=wbc.measuredGeneralizedPosition(),v=vector_t::Zero(info.generalizedCoordinatesNum);
        pinocchio::forwardKinematics(probe.getModel(),probe.getData(),q);
        pinocchio::updateFramePlacements(probe.getModel(),probe.getData());
        const matrix_t momentum=pinocchio::ccrba(probe.getModel(),probe.getData(),q,v);
        vector_t external=vector_t::Zero(6);external[2]=-info.robotMass*9.81;
        for (size_t leg=0;leg<info.numThreeDofContacts;++leg) {
            external.head<3>()+=force;
            external.tail<3>()+=(probe.getData().oMf[info.endEffectorFrameIndices[leg]].translation()-
                probe.getData().com[0]).cross(force);
        }
        if (external.tail<3>().norm()<.1)
            throw std::runtime_error("Stance hold fixture lost its asymmetric gravity moment.");
        const auto rate=[&](const Task& task) -> vector_t {
            return momentum*task.a_.leftCols(info.generalizedCoordinatesNum).colPivHouseholderQr().solve(task.b_);
        };
        const auto ordinary=wbc.formulateBaseAccelTask(held,input,.005);
        wbc.setStanceHold(true);
        const auto hold=wbc.formulateBaseAccelTask(held,input,.005);
        wbc.setStanceHold(false);
        const auto restored=wbc.formulateBaseAccelTask(held,input,.005);
        if ((rate(ordinary)-external).norm()>1e-8 || rate(hold).norm()>1e-8 ||
            (ordinary.a_-hold.a_).norm()>1e-10 || (restored.a_-ordinary.a_).norm()>1e-10 ||
            (restored.b_-ordinary.b_).norm()>1e-10)
            throw std::runtime_error("Release hold requested an equal-load moment or changed the ordinary momentum task.");
    }
    {
        // Differentiate the physical momentum itself, independently of the
        // task's bias API. Nonzero Euler rates exercise the root's changing
        // motion subspace. The prescribed joint acceleration must recover the
        // desired trunk acceleration even when the measured state disagrees.
        auto reference=interface.getPinocchioInterface();
        mapping.setPinocchioInterface(reference);
        auto desired=state;desired.segment<3>(9)<<.35,-.16,.11;
        desired.head<6>()<<.04,-.03,.02,.006,-.004,.003;
        const vector_t q=mapping.getPinocchioJointPosition(desired);
        updateCentroidalDynamics(reference,info,q);
        const vector_t velocity=mapping.getPinocchioJointVelocity(desired,revisedInput);
        const vector_t rate=info.robotMass*getNormalizedCentroidalMomentumRate(reference,info,revisedInput);
        auto matched=measured;
        matched.head<3>()=q.segment<3>(3);matched.segment<3>(3)=q.head<3>();
        matched.segment(6,info.actuatedDofNum)=q.tail(info.actuatedDofNum);
        matched.segment<3>(info.generalizedCoordinatesNum)=getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<scalar_t>(
            q.segment<3>(3),velocity.segment<3>(3));
        matched.segment<3>(info.generalizedCoordinatesNum+3)=velocity.head<3>();
        matched.tail(info.actuatedDofNum)=velocity.tail(info.actuatedDofNum);
        const auto momentumAt=[&](const vector_t& position,const vector_t& speed) -> vector_t {
            auto probe=interface.getPinocchioInterface();
            return pinocchio::ccrba(probe.getModel(),probe.getData(),position,speed)*speed;
        };
        for (bool sameState:{true,false}) {
            auto sensed=matched;
            if (!sameState) {
                sensed.head<3>()+=vector3_t(-.12,.07,-.05);
                sensed.segment<3>(3)+=vector3_t(.02,-.01,.015);
                sensed[7]+=.09;sensed[8]-=.14;
                sensed.segment<3>(info.generalizedCoordinatesNum)+=vector3_t(.2,-.15,.1);
                sensed.tail(info.actuatedDofNum)*=.7;
            }
            for (double scale:{-2.,0.,3.}) {
                const vector_t jointAcceleration=scale*vector_t::LinSpaced(info.actuatedDofNum,-1.,1.);
                auto before=revisedInput,after=revisedInput;
                before.tail(info.actuatedDofNum)-=.5*jointAcceleration;
                after.tail(info.actuatedDofNum)+=.5*jointAcceleration;
                wbc.setJointAccelerationFromPolicy({0.,1.},{before,after},ModeSchedule({}, {9}),.5,9);
                wbc.update(desired,revisedInput,sensed,9,.005);
                const auto task=wbc.formulateBaseAccelTask(desired,revisedInput,.005);
                if ((task.a_.leftCols<6>()-matrix_t::Identity(6,6)).norm()>1e-12 ||
                    task.a_.rightCols(task.a_.cols()-6).norm()!=0.)
                    throw std::runtime_error("Trunk task regained a joint-acceleration nullspace.");
                const vector_t qm=wbc.measuredGeneralizedPosition(),vm=wbc.measuredGeneralizedVelocity();
                auto probe=interface.getPinocchioInterface();
                const matrix_t momentum=pinocchio::ccrba(probe.getModel(),probe.getData(),q,velocity);
                vector_t feedback=vector_t::Zero(6);
                for (int axis=0;axis<6;++axis) {
                    const double effort=settings.get<double>("baseAccelTask.accelerationCost",25.);
                    const double kp=std::sqrt(stateCost(6+axis,6+axis)/effort);
                    const double qv=(stateCost.diagonal().head<6>().array()*
                        (momentum.col(axis)/info.robotMass).array().square()).sum();
                    const double kd=std::sqrt(qv/effort+2*kp);
                    const double poseError=axis<3 ? q[axis]-qm[axis] : std::remainder(q[axis]-qm[axis],2*M_PI);
                    feedback[axis]=kp*poseError+kd*(velocity[axis]-vm[axis]);
                }
                vector_t output=vector_t::Zero(task.a_.cols());
                output.segment(6,info.actuatedDofNum)=jointAcceleration;
                output.head<6>()=task.b_;
                vector_t acceleration=output.head(info.generalizedCoordinatesNum);
                acceleration.head<6>()-=feedback;
                constexpr double dt=1e-6;
                const vector_t actualRate=(momentumAt(q+dt*velocity+.5*dt*dt*acceleration,velocity+dt*acceleration)-
                    momentumAt(q-dt*velocity+.5*dt*dt*acceleration,velocity-dt*acceleration))/(2*dt);
                if ((task.a_*output-task.b_).norm()>1e-9 || (actualRate-rate).norm()>2e-7)
                    throw std::runtime_error("Desired trunk feedforward did not reproduce its physical momentum rate.");
            }
        }
    }
    // The base-task probe updates desired Pinocchio velocity caches. Restore
    // the nominal input before checking the independent swing tracking task.
    wbc.update(state,zeroInput,measured,9,.005);
    wbc.resetControlHistory();
    const auto nominal = wbc.formulateSwingLegTask();
    const auto feet = wbc.footTracking();
    {
        // Moderate signed swing accelerations are feasible in both directions.
        // Exercise tracking while retaining the physical torque/friction bounds,
        // without prescribing an artificial priority for an impossible demand.
        const auto hardBounds=wbc.formulateTorqueLimitsTask()+wbc.formulateFrictionConeTask();
        for (double demand : {-2.0, 2.0}) {
            WeightedWbc priority(interface.getPinocchioInterface(),info,kinematics);
            priority.loadTasksSetting(taskFile,false);
            priority.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
                reference.position=feet.col(leg).head<3>();
                reference.velocity=feet.col(leg).segment<3>(3);
                reference.acceleration=vector3_t(demand,-demand,demand);
                reference.trackSpline=true;
                return true;
            });
            const auto output=priority.update(state,zeroInput,measured,9,.005);
            if (!priority.solutionValid() || priority.constraintViolation()>1e-5 ||
                (hardBounds.a_*output-hardBounds.b_).norm()>1e-5 ||
                (hardBounds.d_*output-hardBounds.f_).maxCoeff()>1e-5)
                throw std::runtime_error("Swing demand destroyed feasible support dynamics.");
            for (size_t leg:{size_t(1),size_t(2)}) {
                const vector3_t acceleration=wbc.jacobian().middleRows<3>(3*leg)*
                    output.head(info.generalizedCoordinatesNum)+wbc.accelerationBias().segment<3>(3*leg);
                if ((acceleration-vector3_t(demand,-demand,demand)).norm()>.1)
                    throw std::runtime_error("Feasible signed swing acceleration lost Cartesian tracking.");
            }
        }
    }
    const vector3_t feedforward(3, -4, 5);
    wbc.setSwingReferenceCallback([&](size_t leg, WbcBase::SwingReference& reference) {
        reference.position = feet.col(leg).head<3>()+vector3_t(.05,-.03,.02);
        reference.velocity = feet.col(leg).segment<3>(3);
        reference.acceleration = feedforward;
        return true;
    });
    const auto withReference = wbc.formulateSwingLegTask();
    if ((withReference.b_-nominal.b_).norm()>1e-10)
        throw std::runtime_error("Ordinary swing bypassed the MPC/WBC tracking contract.");
    if ((wbc.footTracking().bottomRows<6>()-feet.bottomRows<6>()).norm()>1e-10)
        throw std::runtime_error("Ordinary swing diagnostics reported a spline target instead of MPC.");
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>()+vector3_t(0,0,.02);
        reference.velocity=feet.col(leg).segment<3>(3)+vector3_t(0,0,.1);
        reference.acceleration=feedforward;reference.verticalErrorGain=20.;return true;
    });
    const auto vertical=wbc.formulateSwingLegTask();
    const double verticalCorrection=feedforward.z()+.02*settings.get<double>("swingLegTask.kp")+
        .1*settings.get<double>("swingLegTask.kd");
    for (Eigen::Index row=0;row<vertical.b_.size();row+=3) {
        const vector3_t delta=vertical.b_.segment<3>(row)-nominal.b_.segment<3>(row);
        if ((delta-vector3_t(0,0,verticalCorrection)).norm()>1e-10)
            throw std::runtime_error("Hard-Z WBC task lost spline position, velocity or acceleration.");
    }
    for (size_t leg:{1,2}) {
        if (std::abs(wbc.footTracking()(8,leg)-feet(8,leg)-.02)>1e-10 ||
            std::abs(wbc.footTracking()(11,leg)-feet(11,leg)-.1)>1e-10)
            throw std::runtime_error("Hard-Z task diagnostics disagree with the executed vertical target.");
    }
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3);
        reference.acceleration=feedforward;reference.onlineUpdate=true;return true;
    });
    const auto onlineReference=wbc.formulateSwingLegTask();
    for (Eigen::Index row=0;row<onlineReference.b_.size();row+=3)
        if ((onlineReference.b_.segment<3>(row)-feedforward).norm()>1e-10)
            throw std::runtime_error("Accepted online swing lost its acceleration feedforward.");
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3);
        reference.acceleration=feedforward;reference.trackSpline=true;return true;
    });
    if ((wbc.formulateSwingLegTask().b_-onlineReference.b_).norm()>1e-10)
        throw std::runtime_error("Retimed future swing lost its full spline feedforward.");
    wbc.setSwingReferenceCallback({});
    if ((wbc.formulateSwingLegTask().b_-nominal.b_).norm()>1e-10)
        throw std::runtime_error("Missing accepted swing changed the MPC fallback task.");
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3);
        reference.acceleration=feedforward;return true;
    });
    bool called = false;
    wbc.setSwingSafetyCallback([&](size_t, const vector3_t&, const vector3_t&, const vector3_t& target) {
        called = true;
        if ((target - feedforward).norm() > 1e-10)
            throw std::runtime_error("Safety projection lost reference acceleration feedforward.");
        SafetyFilterResult result; result.status = SafetyFilterStatus::NoCorridor;
        return result;
    });
    if ((wbc.formulateSwingLegTask().b_ - withReference.b_).norm() > 1e-10)
        throw std::runtime_error("Enabling safety filtering changed the nominal tracking target.");
    const Eigen::Matrix<scalar_t, 3, 4> feasible = Eigen::Matrix<scalar_t, 3, 4>::Constant(2.0);
    const auto unavailable = wbc.formulateSwingLegTask(&feasible);
    if (!called || (unavailable.b_ - vector_t::Constant(unavailable.b_.size(), 2.0)).norm() > 1e-10)
        throw std::runtime_error("Unavailable safety filter changed the nominal WBC task.");
    const vector3_t correction(.5, -.25, .75);
    wbc.setSwingSafetyCallback([&](size_t, const vector3_t&, const vector3_t&, const vector3_t& target) {
        SafetyFilterResult result; result.status = SafetyFilterStatus::Solved;
        result.acceleration = target + correction;
        result.accelerationA = matrix_t::Identity(3, 3);
        result.accelerationB = result.acceleration;
        return result;
    });
    const auto projected = wbc.formulateSwingLegTask(&feasible);
    if ((projected.b_ - unavailable.b_).norm() > 1e-10)
        throw std::runtime_error("Whole-body safety projection changed the feasible nominal tracking objective.");
    if (wbc.safetyRows().f_.size() != projected.b_.size())
        throw std::runtime_error("Safety projection lost its hard acceleration constraints.");
    for (Eigen::Index row = 0; row < wbc.safetyRows().f_.size(); row += 3)
        if ((wbc.safetyRows().f_.segment<3>(row) - feedforward - correction).norm() > 1e-10)
            throw std::runtime_error("Safety projection changed its hard acceleration bounds.");

    // A world foot target and an MPC joint target agree only at the predicted
    // base pose. Rebase the servo target, keeping Cartesian WBC and stance intact.
    wbc.setSwingSafetyCallback({});wbc.setSwingReferenceCallback({});
    measured.head<3>()=state.segment<3>(9);
    measured.segment<3>(3)=state.segment<3>(6);
    measured.tail(info.generalizedCoordinatesNum).setZero();
    measured[1]+=.06;measured[5]-=.008;
    wbc.update(state,zeroInput,measured,9,.005);wbc.formulateSwingLegTask();
    const auto targets=wbc.footTracking().middleRows<3>(6).eval();
    const vector3_t targetVelocity(.10,-.03,.08);
    double blend=1.,blendRate=0.;
    bool touchdownHandoff=false;
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=targets.col(leg);reference.velocity=targetVelocity;
        reference.acceleration.setZero();reference.trackSpline=true;
        reference.jointCommandInContact=touchdownHandoff && leg==1;
        reference.jointCommandBlend=blend;reference.jointCommandBlendRate=blendRate;return true;
    });
    wbc.update(state,zeroInput,measured,9,.005);
    const vector_t fullPosition=wbc.jointPositionCommand(),fullVelocity=wbc.jointVelocityCommand();
    auto numerical=interface.getPinocchioInterface();
    auto q=mapping.getPinocchioJointPosition(state);
    q.head<3>()=measured.segment<3>(3);q.segment<3>(3)=measured.head<3>();q.tail(info.actuatedDofNum)=fullPosition;
    vector_t v=vector_t::Zero(info.generalizedCoordinatesNum);v.tail(info.actuatedDofNum)=fullVelocity;
    pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q,v);
    pinocchio::computeJointJacobians(numerical.getModel(),numerical.getData(),q);
    pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
    const auto original=centroidal_model::getJointAngles(state,info).eval();
    for (size_t leg=0;leg<4;++leg) {
        if (leg==0 || leg==3) {
            if ((fullPosition.segment<3>(3*leg)-original.segment<3>(3*leg)).norm()>1e-12 ||
                fullVelocity.segment<3>(3*leg).norm()>1e-12)
                throw std::runtime_error("Swing servo rebasing changed a supporting joint target.");
            continue;
        }
        const auto frame=info.endEffectorFrameIndices[leg];
        Eigen::Matrix<scalar_t,6,Eigen::Dynamic> jac(6,info.generalizedCoordinatesNum);jac.setZero();
        pinocchio::getFrameJacobian(numerical.getModel(),numerical.getData(),frame,pinocchio::LOCAL_WORLD_ALIGNED,jac);
        if ((numerical.getData().oMf[frame].translation()-targets.col(leg)).norm()>1e-6 ||
            (jac.topRows<3>()*v-targetVelocity).norm()>1e-8)
            throw std::runtime_error("Rebased servo p/v lost the world foot target at the measured base pose.");
    }
    blend=.5;blendRate=2.;wbc.update(state,zeroInput,measured,9,.005);
    if ((wbc.jointPositionCommand()-(original+.5*(fullPosition-original))).norm()>1e-10 ||
        (wbc.jointVelocityCommand()-(.5*fullVelocity+2.*(fullPosition-original))).norm()>1e-10)
        throw std::runtime_error("Servo contact blend lost its analytic joint-velocity term.");
    blend=blendRate=0.;wbc.update(state,zeroInput,measured,9,.005);
    if ((wbc.jointPositionCommand()-original).norm()>1e-12 || wbc.jointVelocityCommand().norm()>1e-12)
        throw std::runtime_error("Zero contact blend changed the committed joint boundary.");
    // RF reaches contact with the same IK p/v; a different MPC joint
    // command must not leak through at entry, or affect the other supports.
    touchdownHandoff=true;blend=1.;
    vector_t contactInput=zeroInput;
    contactInput.segment<3>(info.inputDim-info.actuatedDofNum+3).setConstant(-.4);
    wbc.update(state,contactInput,measured,15,.005);
    const vector_t touchdownPosition=wbc.jointPositionCommand();
    const vector_t touchdownVelocity=wbc.jointVelocityCommand();
    auto expectedPosition=original.eval();
    vector_t expectedVelocity=vector_t::Zero(info.actuatedDofNum);
    expectedPosition.segment<3>(3)=fullPosition.segment<3>(3);
    expectedVelocity.segment<3>(3)=fullVelocity.segment<3>(3);
    if ((touchdownPosition-expectedPosition).norm()>1e-10 ||
        (touchdownVelocity-expectedVelocity).norm()>1e-10)
        throw std::runtime_error("Touchdown changed the terminal servo p/v or modified another supporting leg.");
    blend=.5;blendRate=-2.;wbc.update(state,contactInput,measured,15,.005);
    expectedPosition=original+.5*(touchdownPosition-original);
    expectedVelocity=.5*touchdownVelocity+.5*contactInput.tail(info.actuatedDofNum)-2.*(touchdownPosition-original);
    if ((wbc.jointPositionCommand()-expectedPosition).norm()>1e-10 ||
        (wbc.jointVelocityCommand()-expectedVelocity).norm()>1e-10)
        throw std::runtime_error("Touchdown lost the falling blend or its analytic derivative.");
    blend=blendRate=0.;wbc.update(state,contactInput,measured,15,.005);
    if ((wbc.jointPositionCommand()-original).norm()>1e-12 ||
        (wbc.jointVelocityCommand()-contactInput.tail(info.actuatedDofNum)).norm()>1e-12)
        throw std::runtime_error("Completed touchdown handoff did not restore MPC servo control.");
    // Ordinary hard-Z swings keep the original horizontal command motion,
    // even when the measured and predicted body poses differ.
    q.tail(info.actuatedDofNum)=original;
    pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q);
    pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
    feet_array_t<vector3_t> originalWorld;
    for (size_t leg=0;leg<4;++leg) originalWorld[leg]=numerical.getData().oMf[info.endEffectorFrameIndices[leg]].translation();
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=targets.col(leg);reference.velocity.setZero();reference.acceleration.setZero();
        reference.verticalErrorGain=20.;reference.jointCommandBlend=1.;return true;
    });
    wbc.update(state,zeroInput,measured,9,.005);
    q.tail(info.actuatedDofNum)=wbc.jointPositionCommand();
    pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q);
    pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
    for (size_t leg:{1,2}) {
        const auto actual=numerical.getData().oMf[info.endEffectorFrameIndices[leg]].translation();
        if ((actual.head<2>()-originalWorld[leg].head<2>()).norm()>1e-6 || std::abs(actual.z()-targets(2,leg))>1e-6)
            throw std::runtime_error("Vertical servo correction changed MPC horizontal freedom.");
    }
}

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "Usage: nominal_control_regression TASK URDF REFERENCE\n";
        return 2;
    }
    try {
        ocs2::legged_robot::PerceptiveLeggedInterface interface(argv[1], argv[2], argv[3]);
        const std::vector<std::string> feet{"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
        interface.setupJointNames({"FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"}, feet);
        interface.setupOptimalControlProblem(argv[1], argv[2], argv[3], false);
        const bool terrain = interface.getSwitchedModelReferenceManagerPtr()
            ->getSwingTrajectoryPlanner()->isTerrainPlanningEnabled();
        const auto& problem = interface.getOptimalControlProblem();
        if (!problem.stateInequalityConstraintPtr->empty()) {
            throw std::runtime_error("Unexpected hard state constraints in the production soft-collision path.");
        }
        for (const auto& foot : feet) {
            size_t index;
            auto require = [&](bool ok, const std::string& message) {
                if (!ok) { throw std::runtime_error(foot + ": " + message); }
            };
            require(problem.softConstraintPtr->getTermIndex(foot + "_footPlacementCbf", index) == !terrain,
                    "legacy foothold CBF registration does not match the nominal path");
            require(problem.equalityConstraintPtr->getTermIndex(foot + "_normalVelocity", index) == !terrain,
                    "nominal Z velocity equality registration changed");
            require(problem.softConstraintPtr->getTermIndex(foot + "_swingTracking", index) == terrain,
                    "3D tracking leaked into the nominal path");
            const bool filteredLanding=terrain && interface.getSwitchedModelReferenceManagerPtr()
                ->getSwingTrajectoryPlanner()->getConfig().terrainQpConfig.enableShinSweepConstraint;
            require(problem.preJumpInequalityConstraintPtr->getTermIndex(foot+"_touchdownRegion",index)==filteredLanding,
                    "screened landing region is missing from the fixed touchdown event");
            const bool hardVertical = terrain && interface.getSwitchedModelReferenceManagerPtr()
                ->getSwingTrajectoryPlanner()->getConfig().trackingVerticalHardConstraint;
            require(problem.equalityConstraintPtr->getTermIndex(foot + "_swingVerticalTracking", index) == hardVertical,
                    "vertical swing equality registration does not match configuration");
            for (const auto& suffix : {"_footPlacement", "_footCollision"}) {
                require(problem.stateSoftConstraintPtr->getTermIndex(foot + suffix, index),
                        std::string("missing shared terrain cost ") + suffix);
            }
        }
        auto manager = std::dynamic_pointer_cast<ocs2::legged_robot::PerceptiveLeggedReferenceManager>(
            interface.getSwitchedModelReferenceManagerPtr());
        auto selector = manager->getConvexRegionSelectorPtr();
        ocs2::vector_t state = ocs2::vector_t::Zero(interface.getCentroidalModelInfo().stateDim);
        ocs2::loadData::loadEigenMatrix(argv[1], "initialState", state);
        {
            // Check the initialization exception before any problem evaluation
            // can observe the default walking schedule and latch its workspace.
            const bool enabled=terrain && manager->getSwingTrajectoryPlanner()->getConfig().terrainQpConfig.enableShinSweepConstraint;
            if (enabled) {
                const auto& viability=problem.inequalityConstraintPtr->get<ocs2::StateInputConstraint>("jointPositionViability");
                std::unique_ptr<ocs2::StateInputConstraint> clone(viability.clone());
                // setModeSchedule() writes the next solver-run buffer. Test the
                // active schedule directly, without invoking terrain planning or
                // changing its gait/recovery state in this activation fixture.
                auto& activeSchedule=const_cast<ocs2::ModeSchedule&>(manager->getModeSchedule());
                const auto savedSchedule=activeSchedule;
                activeSchedule=ocs2::ModeSchedule{{},{15}};
                if (viability.isActive(.5) || clone->isActive(.5))
                    throw std::runtime_error("Joint viability blocked the all-stance crouch initializer.");
                activeSchedule=ocs2::ModeSchedule{{.4,.8},{15,9,15}};
                if (!clone->isActive(.5))
                    throw std::runtime_error("Joint viability failed to activate for walking.");
                activeSchedule=ocs2::ModeSchedule{{},{15}};
                std::unique_ptr<ocs2::StateInputConstraint> laterClone(viability.clone());
                if (!viability.isActive(.9) || !clone->isActive(.9) || !laterClone->isActive(.9))
                    throw std::runtime_error("Walking or its solver clone lost joint viability during all-stance hold.");
                activeSchedule=savedSchedule;
            }
        }
        checkNominalWbc(interface, state, argv[1]);
        checkModelConsistency(interface,state);
        {
            // Physical joint bounds belong to the same soft path at ordinary,
            // event and terminal nodes; an observed initial residual is finite.
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            auto& pre=*problem.preComputationPtr;
            pre.request(ocs2::Request::Cost+ocs2::Request::Approximation,.5,state,input);
            const int joints=interface.getCentroidalModelInfo().actuatedDofNum;
            const int first=state.size()-joints;
            const auto& model=interface.getPinocchioInterface().getModel();
            const bool enabled=terrain && manager->getSwingTrajectoryPlanner()->getConfig().terrainQpConfig.enableShinSweepConstraint;
            size_t viabilityIndex;
            if (problem.inequalityConstraintPtr->getTermIndex("jointPositionViability",viabilityIndex)!=enabled)
                throw std::runtime_error("Joint input viability registration differs from the physical workspace.");
            if (enabled) {
                const auto& viability=problem.inequalityConstraintPtr->get<ocs2::StateInputConstraint>("jointPositionViability");
                std::unique_ptr<ocs2::StateInputConstraint> clone(viability.clone());
                const double step=interface.sqpSettings().dt;
                for (int j=0;j<joints;++j) for (bool upper:{false,true}) {
                    auto moved=state,velocity=input;
                    const double limit=upper ? model.upperPositionLimit[model.nq-joints+j] :
                                               model.lowerPositionLimit[model.nq-joints+j];
                    const double sign=upper ? -1.:1.;
                    moved[first+j]=limit+sign*.001;
                    velocity[velocity.size()-joints+j]=-sign*.002/step;
                    if (viability.getValue(.5,moved,velocity,pre).minCoeff()>-.0009)
                        throw std::runtime_error("Joint viability admitted an input crossing the physical limit.");
                    velocity[velocity.size()-joints+j]=-sign*.0005/step;
                    if (viability.getValue(.5,moved,velocity,pre).minCoeff()<-1e-12)
                        throw std::runtime_error("Joint viability rejected a held input remaining inside its interval.");
                    const auto approximation=viability.getLinearApproximation(.5,moved,velocity,pre);
                    for (int axis:{first+j}) {
                        auto plus=moved,minus=moved;plus[axis]+=1e-6;minus[axis]-=1e-6;
                        const ocs2::vector_t difference=(viability.getValue(.5,plus,velocity,pre)-
                            viability.getValue(.5,minus,velocity,pre))/(2e-6);
                        if ((difference-approximation.dfdx.col(axis)).norm()>1e-6)
                            throw std::runtime_error("Joint viability state derivative differs from finite differences.");
                    }
                    const int axis=velocity.size()-joints+j;
                    auto plus=velocity,minus=velocity;plus[axis]+=1e-6;minus[axis]-=1e-6;
                    const ocs2::vector_t difference=(viability.getValue(.5,moved,plus,pre)-
                        viability.getValue(.5,moved,minus,pre))/(2e-6);
                    if ((difference-approximation.dfdu.col(axis)).norm()>1e-6 ||
                        (clone->getValue(.5,moved,velocity,pre)-approximation.f).norm()>1e-12)
                        throw std::runtime_error("Joint viability input derivative or clone is inconsistent.");
                    moved[first+j]=limit-sign*.001;
                    velocity.setZero();
                    if (viability.getValue(.5,moved,velocity,pre).minCoeff()<-1e-12)
                        throw std::runtime_error("Measured joint residual forced an instantaneous state jump.");
                    velocity[axis]=sign*.1;
                    if (viability.getValue(.5,moved,velocity,pre).minCoeff()<-1e-12)
                        throw std::runtime_error("Joint viability rejected recovery from an observed limit residual.");
                    velocity[axis]=-sign*.1;
                    if (viability.getValue(.5,moved,velocity,pre).minCoeff()>-.0001)
                        throw std::runtime_error("Joint viability allowed an observed limit residual to grow.");
                }
            }
            for (auto* costs:{problem.stateSoftConstraintPtr.get(),
                                   problem.preJumpSoftConstraintPtr.get(),problem.finalSoftConstraintPtr.get()}) {
                size_t index;
                if (costs->getTermIndex("jointPositionLimits",index)!=enabled)
                    throw std::runtime_error("MPC joint workspace registration differs between node types.");
                if (!enabled) continue;
                auto& cost=costs->get<ocs2::StateSoftConstraint>("jointPositionLimits");
                const auto& limits=cost.get<ocs2::StateConstraint>();
                const auto nominal=cost.getQuadraticApproximation(.5,state,ocs2::TargetTrajectories{},pre);
                if (std::abs(nominal.f)>1e-10 || nominal.dfdx.norm()>1e-10)
                    throw std::runtime_error("Joint limit penalty perturbed a legal nominal posture.");
                for (int j=0;j<joints;++j) for (bool upper:{false,true}) {
                    auto moved=state;
                    moved[first+j]=(upper ? model.upperPositionLimit[model.nq-joints+j]+.01 :
                                             model.lowerPositionLimit[model.nq-joints+j]-.01);
                    const auto value=limits.getValue(.5,moved,pre);
                    const auto penalty=cost.getQuadraticApproximation(.5,moved,ocs2::TargetTrajectories{},pre);
                    if (value.minCoeff()>-.009 || !std::isfinite(penalty.f) || penalty.f<=0. ||
                        (upper ? penalty.dfdx[first+j]<=0. : penalty.dfdx[first+j]>=0.))
                        throw std::runtime_error("Joint workspace violation lost its finite restoring gradient.");
                }
            }
        }

        ocs2::TargetTrajectories targets({0.0, 3.0}, {state, state},
            {ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
             ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim)});
        ocs2::ModeSchedule schedule;
        schedule.eventTimes = {.5, 1.0, 1.3, 1.6, 1.9, 2.2};
        schedule.modeSequence = {15, 15, 0, 15, 0, 15, 15};
        selector->update(schedule, .95, state, targets);
        {
            // One nominal projection chooses the support plane. A rejected
            // endpoint must report its lift deadline without searching an
            // overlapping higher plane or stationary longitudinal seeds.
            auto testMap=std::make_shared<convex_plane_decomposition::PlanarTerrain>(*selector->getPlanarTerrainPtr());
            testMap->planarRegions.resize(1);
            auto upper=testMap->planarRegions.front();
            upper.transformPlaneToWorld.translation().z()=.04;
            testMap->planarRegions.push_back(upper);
            const auto& info=interface.getCentroidalModelInfo();
            const auto infoAd=info.toCppAd();
            const ocs2::CentroidalModelPinocchioMappingCppAd mappingAd(infoAd);
            ocs2::PinocchioEndEffectorKinematicsCppAd kinematics(
                interface.getPinocchioInterface(),mappingAd,interface.modelSettings().contactNames3DoF,
                info.stateDim,info.inputDim,
                [&infoAd](const ocs2::ad_vector_t& x,ocs2::PinocchioInterfaceCppAd& model) {
                    const ocs2::ad_vector_t q=ocs2::centroidal_model::getGeneralizedCoordinates(x,infoAd);
                    ocs2::updateCentroidalDynamics(model,infoAd,q);
                },"ALL_FOOT",interface.modelSettings().modelFolderCppAd,false,false);
            ocs2::legged_robot::ConvexRegionSelector nominal(info,testMap,kinematics,8);
            nominal.update(schedule,.95,state,targets);
            std::array<ocs2::legged_robot::vector3_t,4> landing;
            for (size_t leg=0;leg<4;++leg)
                landing[leg]=nominal.getProjection(leg,1.4).positionInWorld;
            std::array<int,4> rejectedQueries{};
            ocs2::legged_robot::ConvexRegionSelector rejected(info,testMap,kinematics,8);
            rejected.update(schedule,.95,state,targets,nullptr,
                [&](size_t leg,double start,double,const ocs2::legged_robot::vector3_t&) {
                    if (std::abs(start-1.3)<1e-10) ++rejectedQueries[leg];
                    return false;
                });
            if (std::abs(rejected.firstUnavailableFootholdTime()-1.)>1e-10)
                throw std::runtime_error("Rejected single projection lost its actual lift deadline.");
            for (size_t leg=0;leg<4;++leg)
                if (rejectedQueries[leg]!=1 ||
                    (rejected.getProjection(leg,1.4).positionInWorld-landing[leg]).norm()>1e-12)
                    throw std::runtime_error("Rejected endpoint triggered a neighbouring-plane or radial search.");

            auto shiftedTargets=targets;
            for (auto& target:shiftedTargets.stateTrajectory) target[6]+=.01;
            ocs2::legged_robot::ConvexRegionSelector fresh(info,testMap,kinematics,8);
            fresh.update(schedule,.95,state,shiftedTargets);
            rejected.update(schedule,.95,state,shiftedTargets);
            for (size_t leg=0;leg<4;++leg) {
                const auto next=fresh.getProjection(leg,1.4).positionInWorld;
                if ((next-landing[leg]).norm()<.005 ||
                    (rejected.getProjection(leg,1.4).positionInWorld-next).norm()>1e-12)
                    throw std::runtime_error("Rejected speculative endpoint locked a later feasible projection.");
            }

            // Whole-leg halfspaces clip this same support polygon BEFORE its
            // sole final projection. The filter sees the clipped endpoint once.
            std::array<int,4> regionQueries{},filterQueries{};
            size_t contactPreviewCalls=0;
            ocs2::legged_robot::ConvexRegionSelector clipped(info,testMap,kinematics,8);
            clipped.update(schedule,.95,state,targets,nullptr,
                [&](size_t leg,double start,double,const ocs2::legged_robot::vector3_t& p) {
                    if (contactPreviewCalls!=1) throw std::runtime_error("Stance filter preceded the batched body preview.");
                    if (std::abs(start-1.3)<1e-10) ++filterQueries[leg];
                    return p.x()<=landing[leg].x()-.0203+1e-9;
                },0.,
                [&](size_t leg,double start,double,const ocs2::legged_robot::vector3_t&,
                    const convex_plane_decomposition::CgalPolygon2d&,const Eigen::Isometry3d&) {
                    if (contactPreviewCalls!=1) throw std::runtime_error("Calf region preceded the batched body preview.");
                    if (std::abs(start-1.3)<1e-10) ++regionQueries[leg];
                    ocs2::legged_robot::ConvexRegionSelector::FootholdRegionResult result;
                    result.valid=true;result.footRadius=.019;result.numericalMargin=.0001;
                    ocs2::legged_robot::CorridorHalfSpace plane;
                    plane.normal=Eigen::Vector3d::UnitX();
                    plane.geometricOffset=landing[leg].x()-.02;
                    plane.planningOffset=plane.geometricOffset;plane.basisMargin=.0002;
                    result.halfSpaces.push_back(plane);return result;
                },nullptr,[&](const auto& contacts) {
                    if (++contactPreviewCalls!=1) throw std::runtime_error("Contact preview repeated surface selection.");
                    std::array<bool,4> seen{};
                    for (const auto& contact:contacts) if (std::abs(contact.start-1.3)<1e-10) {
                        if (contact.leg>=4 || seen[contact.leg] ||
                            (contact.position-landing[contact.leg]).norm()>1e-12)
                            throw std::runtime_error("Contact preview changed or duplicated the sole projected endpoint.");
                        seen[contact.leg]=true;
                    }
                    if (!std::all_of(seen.begin(),seen.end(),[](bool value){return value;}))
                        throw std::runtime_error("Contact preview omitted a simultaneous fresh touchdown.");
                });
            for (size_t leg=0;leg<4;++leg) {
                const auto projection=clipped.getProjection(leg,1.4);
                const auto polygon=clipped.getConvexPolygon(leg,1.4);
                if (regionQueries[leg]!=1 || filterQueries[leg]!=1 || polygon.size()<3 ||
                    std::abs(projection.positionInWorld.x()-(landing[leg].x()-.0203))>1e-8 ||
                    std::abs(projection.positionInWorld.z()-landing[leg].z())>1e-10 ||
                    convex_plane_decomposition::squaredDistance(projection.positionInTerrainFrame,polygon)>1e-16) {
                    std::cerr<<"clipped leg="<<leg<<" region_queries="<<regionQueries[leg]
                        <<" filter_queries="<<filterQueries[leg]<<" vertices="<<polygon.size()
                        <<" projection="<<projection.positionInWorld.transpose()
                        <<" nominal="<<landing[leg].transpose()<<" inside="
                        <<convex_plane_decomposition::isInside(projection.positionInTerrainFrame,polygon)<<'\n';
                    throw std::runtime_error("Single clipped projection lost its support plane, bound or query budget.");
                }
                for (const auto& vertex:polygon) {
                    const auto point=convex_plane_decomposition::positionInWorldFrameFromPosition2dInPlane(
                        vertex,projection.regionPtr->transformPlaneToWorld);
                    if (point.x()>landing[leg].x()-.0203+1e-9)
                        throw std::runtime_error("Whole-leg clipping constrained the endpoint but not the support region.");
                }
            }
        }
        {
            // Equivalent constant-velocity commands must produce the same
            // future footholds even when one command horizon ends earlier.
            auto moving=state;moving[0]=.1;
            auto shortEnd=moving,longEnd=moving;
            shortEnd[6]+=.1;longEnd[6]+=.3;
            ocs2::TargetTrajectories shortPreview({0.,1.},{moving,shortEnd},{});
            ocs2::TargetTrajectories longPreview({0.,3.},{moving,longEnd},{});
            selector->update(schedule,.95,moving,shortPreview);
            std::array<ocs2::legged_robot::vector3_t,4> nominal;
            for (size_t leg=0;leg<4;++leg) nominal[leg]=selector->getNominalFootholds(leg,2.0);
            selector->update(schedule,.95,moving,longPreview);
            for (size_t leg=0;leg<4;++leg)
                if ((nominal[leg]-selector->getNominalFootholds(leg,2.0)).norm()>1e-10)
                    throw std::runtime_error("Future foothold depends on a clamped command horizon.");
            const auto before=selector->getNominalFootholds(0,1.4);
            auto longerSupport=schedule;longerSupport.eventTimes[3]=1.8;
            selector->update(longerSupport,.95,moving,longPreview);
            const auto after=selector->getNominalFootholds(0,1.4);
            if (std::abs(after.x()-before.x()-.01)>1e-10 ||
                (after-before).tail<2>().norm()>1e-10)
                throw std::runtime_error("Foothold preview ignored the upcoming support duration.");
            selector->update(schedule,.95,state,targets);
        }
        {
            ocs2::ModeSchedule stance; stance.modeSequence={15};
            manager->getSwingTrajectoryPlanner()->update(stance,0.0);
            auto& pre=*problem.preComputationPtr;
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            const auto request=ocs2::Request::Constraint+ocs2::Request::Approximation;
            for (const auto& foot:feet) {
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>(foot+"_footCollision")
                    .get<ocs2::StateConstraint>();
                pre.request(request,.5,state,input);
                const auto linear=collision.getLinearApproximation(.5,state,pre);
                // A sub-voxel base displacement must agree with the distance
                // gradient used by the MPC, including through a cloned term.
                auto shifted=state; shifted[8]+=.001;
                pre.request(request,.5,shifted,input);
                std::unique_ptr<ocs2::StateConstraint> copy(collision.clone());
                const auto moved=copy->getValue(.5,shifted,pre);
                if (!linear.f.allFinite() || !linear.dfdx.allFinite() ||
                    (moved-linear.f-.001*linear.dfdx.col(8)).norm()>1e-6)
                    throw std::runtime_error("Foot SDF value/gradient disagrees with sub-voxel displacement.");
            }
        }
        if (terrain) {
            // Polygon edge length is an arbitrary halfspace scale. Shrinking
            // a landing region must not change the physical barrier units.
            auto& placementCost=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>(
                interface.modelSettings().contactNames3DoF.front()+"_footPlacement");
            auto& placement=placementCost.get<ocs2::StateConstraint>();
            auto& pre=*problem.preComputationPtr;
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            pre.request(ocs2::Request::Constraint+ocs2::Request::Approximation,1.31,state,input);
            const auto before=placement.getValue(1.31,state,pre);
            const auto beforeLinear=placement.getLinearApproximation(1.31,state,pre);
            auto& parameters=const_cast<std::vector<ocs2::legged_robot::FootPlacementConstraint::Parameter>&>(
                dynamic_cast<ocs2::legged_robot::PerceptiveLeggedPrecomputation&>(pre).getFootPlacementConParameters());
            const auto saved=parameters[0];
            parameters[0].a*=.1;parameters[0].b*=.1;
            const auto after=placement.getValue(1.31,state,pre);
            const auto afterLinear=placement.getLinearApproximation(1.31,state,pre);
            parameters[0]=saved;
            if ((before-after).norm()>1e-10 || (beforeLinear.dfdx-afterLinear.dfdx).norm()>1e-10)
                throw std::runtime_error("Foothold barrier depends on polygon halfspace scale.");
            // A legal support must not be pulled toward the polygon centre.
            // Use unequal interior distances so opposing rows cannot cancel.
            for (int row=0;row<saved.a.rows();++row)
                parameters[0].b[row]+=(.02+.01*row-before[row])*saved.a.row(row).norm();
            const auto inside=placementCost.getQuadraticApproximation(1.31,state,targets,pre);
            parameters[0].b[0]-=.2*saved.a.row(0).norm();
            const auto outside=placementCost.getQuadraticApproximation(1.31,state,targets,pre);
            parameters[0]=saved;
            if (std::abs(inside.f)>1e-12 || inside.dfdx.norm()>1e-12 || inside.dfdxx.norm()>1e-12)
                throw std::runtime_error("Legal foothold receives a polygon-centering force.");
            if (!(outside.f>0.) || !outside.dfdx.allFinite() || outside.dfdx.norm()<1e-6)
                throw std::runtime_error("Foothold violation lacks a finite restoring penalty.");
        }
        {
            const double threshold=selector->getProjection(0,1.31).positionInWorld.x()-.02;
            // A short command is extrapolated for foothold selection. Its
            // next landing must already use the screened local set, even
            // before touchdown enters the command horizon or gets committed.
            auto shortTargets=targets;
            shortTargets.timeTrajectory.back()=1.1;
            selector->update(schedule,.95,state,shortTargets,nullptr,
                [](size_t,double,double,const ocs2::legged_robot::vector3_t&) {
                    return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(true);
                },.02);
            for (size_t leg=0;leg<4;++leg) {
                const auto projection=selector->getProjection(leg,1.31);
                if (!selector->hasLocalFootholdRegion(leg,1.31))
                    throw std::runtime_error("Short command horizon lost the screened future landing set.");
                for (const auto& vertex:selector->getConvexPolygon(leg,1.31)) {
                    const auto point=convex_plane_decomposition::positionInWorldFrameFromPosition2dInPlane(
                        vertex,projection.regionPtr->transformPlaneToWorld);
                    if ((point-projection.positionInWorld).norm()>.02+1e-8)
                        throw std::runtime_error("Extrapolated touchdown escaped its screened local set.");
                }
            }
            selector->update(schedule,.95,state,targets,nullptr,
                [threshold](size_t,double,double,const ocs2::legged_robot::vector3_t& point) {
                    return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(point.x()<threshold);
                },.02);
            if (selector->getProjection(0,1.31).positionInWorld.x()<threshold ||
                selector->hasLocalFootholdRegion(0,1.31) ||
                std::abs(selector->firstUnavailableFootholdTime()-1.)>1e-9)
                throw std::runtime_error("Rejected projection moved its endpoint or acquired a certified landing subset.");
            selector->update(schedule,.95,state,targets,nullptr,
                [](size_t,double,double,const ocs2::legged_robot::vector3_t&) {
                    return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(false);
                },.02);
            if (std::abs(selector->firstUnavailableFootholdTime()-1.)>1e-9)
                throw std::runtime_error("A rejected first landing did not stop before its actual lift-off.");
            selector->update(schedule,.95,state,targets,nullptr,
                [](size_t leg,double,double,const ocs2::legged_robot::vector3_t&) {
                    return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(leg!=0);
                },.02);
            const auto& blocked=selector->unavailableFootholdTimes();
            if (!std::isfinite(blocked[0]) || blocked[0]!=selector->firstUnavailableFootholdTime() ||
                std::isfinite(blocked[1]) || std::isfinite(blocked[2]) || std::isfinite(blocked[3]))
                throw std::runtime_error("Single-leg landing rejection froze otherwise feasible legs.");
            selector->update(schedule,.95,state,targets);
        }
        const auto original = selector->getProjection(0, 1.15).positionInWorld;
        // An accepted policy can differ from the last generated plan. Its
        // endpoint owns both swing tracking and the committed landing region.
        using AcceptedTouchdown=ocs2::legged_robot::ConvexRegionSelector::AcceptedTouchdown;
        std::array<AcceptedTouchdown, 4> acceptedTouchdowns;
        acceptedTouchdowns[0]={1.,1.3,original+ocs2::legged_robot::vector3_t(.10,.03,0.)};
        const auto legalContact=[](size_t,double,double,const ocs2::legged_robot::vector3_t&) {
            return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(true);
        };
        selector->update(schedule,.95,state,targets,&acceptedTouchdowns,legalContact,.02);
        const double pendingPlaneHeight=selector->getProjection(0,1.31).regionPtr->transformPlaneToWorld.translation().z();
        auto pendingMap=selector->getPlanarTerrainPtr();
        pendingMap->planarRegions.front().transformPlaneToWorld.translation().z()+=.03;
        selector->update(schedule,.97,state,targets,&acceptedTouchdowns,legalContact,.02);
        if (std::abs(selector->getProjection(0,1.31).regionPtr->transformPlaneToWorld.translation().z()-
                     pendingPlaneHeight)>1e-12)
            throw std::runtime_error("Accepted pre-lift touchdown changed its owned support plane.");
        pendingMap->planarRegions.front().transformPlaneToWorld.translation().z()-=.03;
        const auto acceptedEndpoint=acceptedTouchdowns[0].position;
        acceptedTouchdowns[0].position.x()+=.01;
        selector->update(schedule,.98,state,targets,&acceptedTouchdowns,legalContact,.02);
        if ((selector->getProjection(0,1.31).positionInWorld-acceptedTouchdowns[0].position).norm()>1e-12)
            throw std::runtime_error("Replaced pre-lift touchdown retained a cancelled endpoint.");
        selector->update(schedule,.985,state,targets,nullptr,legalContact,.02);
        acceptedTouchdowns[0].position=acceptedEndpoint;
        selector->update(schedule,.99,state,targets,&acceptedTouchdowns,legalContact,.02);
        selector->update(schedule,1.02,state,targets,&acceptedTouchdowns,
            [](size_t,double,double,const ocs2::legged_robot::vector3_t&) {
                return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(true);
            },.02);
        const auto accepted = selector->getProjection(0, 1.31);
        const auto landingSet = selector->getConvexPolygon(0, 1.31);
        if ((accepted.positionInWorld - acceptedTouchdowns[0].position).norm() > 1e-12 ||
            !convex_plane_decomposition::isInside(accepted.positionInTerrainFrame, landingSet)) {
            throw std::runtime_error("Committed landing region disagrees with the accepted swing endpoint.");
        }
        if (!selector->hasLocalFootholdRegion(0,1.31))
            throw std::runtime_error("Accepted endpoint lost its screened local touchdown region.");
        for (const auto& vertex:landingSet) {
            const auto point=convex_plane_decomposition::positionInWorldFrameFromPosition2dInPlane(
                vertex,accepted.regionPtr->transformPlaneToWorld);
            if ((point-acceptedTouchdowns[0].position).norm()>.02+1e-8)
                throw std::runtime_error("Accepted endpoint broadened its screened contact set.");
        }
        bool screenedCommitted=false;
        selector->update(schedule,1.1,state,targets,&acceptedTouchdowns,
            [&](size_t leg,double,double,const ocs2::legged_robot::vector3_t& point) {
                const bool fixed=leg==0 && (point-acceptedTouchdowns[0].position).norm()<1e-8;
                screenedCommitted=screenedCommitted || fixed;
                return ocs2::legged_robot::ConvexRegionSelector::FootholdCheck(!fixed);
            },.02);
        if (!screenedCommitted || selector->firstUnavailableFootholdTime()>1.1 ||
            (selector->getProjection(0,1.31).positionInWorld-acceptedTouchdowns[0].position).norm()>1e-12)
            throw std::runtime_error("Committed touchdown hid an infeasible coming stance from support recovery.");
        if (!selector->hasLocalFootholdRegion(0,1.31) || selector->getConvexPolygon(0,1.31).size()<3)
            throw std::runtime_error("Rejected future stance erased the airborne foot's owned landing set.");
        auto map = selector->getPlanarTerrainPtr();
        for (double now : {1.02, 1.1, 1.2, 1.4}) {
            map->planarRegions.front().transformPlaneToWorld.translation().z() += .03;
            selector->update(schedule, now, state, targets);
            const auto retained = selector->getProjection(0, 1.31);
            if ((retained.positionInWorld - acceptedTouchdowns[0].position).norm() > 1e-12 ||
                std::abs(retained.regionPtr->transformPlaneToWorld.translation().z()) > 1e-12) {
                throw std::runtime_error("Committed touchdown changed with map replacement during swing/stance.");
            }
            if (selector->getProjection(0, 2.0).positionInWorld.z() < .02) {
                throw std::runtime_error("Future touchdown was frozen before its swing.");
            }
        }
        auto extendedSupport=schedule;
        extendedSupport.eventTimes[3]=1.8;
        selector->update(extendedSupport,1.7,state,targets);
        if ((selector->getProjection(0,1.7).positionInWorld-acceptedTouchdowns[0].position).norm()>1e-12 ||
            !selector->hasLocalFootholdRegion(0,1.7))
            throw std::runtime_error("Support extension retired its fixed touchdown before actual lift-off.");
        acceptedTouchdowns[0]={1.6,1.9,ocs2::legged_robot::vector3_t::Constant(1000)};
        selector->update(schedule, 1.65, state, targets, &acceptedTouchdowns);
        if (selector->getProjection(0, 2.0).positionInWorld.z() < .1) {
            throw std::runtime_error("Next swing inherited the previous committed foothold.");
        }
        if (selector->getProjection(0, 2.0).positionInWorld.norm() > 10) {
            throw std::runtime_error("Out-of-map endpoint created a committed landing region.");
        }
        if (terrain && manager->getSwingTrajectoryPlanner()->getConfig().trackingVerticalHardConstraint) {
            // Exercise production configuration, row extraction, linearization and clone.
            auto planner = manager->getSwingTrajectoryPlanner();

            ocs2::ModeSchedule stance; stance.modeSequence = {15};
            planner->update(stance, 0.0);
            const auto input = ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim);
            auto& pre = *problem.preComputationPtr;
            pre.request(ocs2::Request::Constraint + ocs2::Request::Approximation, 0.5, state, input);
            for (size_t i = 0; i < feet.size(); ++i) {
                auto& full = problem.softConstraintPtr->get<ocs2::StateInputSoftConstraint>(feet[i] + "_swingTracking")
                    .get<ocs2::StateInputConstraint>();
                auto& vertical = problem.equalityConstraintPtr->get(feet[i] + "_swingVerticalTracking");
                const auto f = full.getLinearApproximation(.5, state, input, pre);
                const auto z = vertical.getLinearApproximation(.5, state, input, pre);
                std::unique_ptr<ocs2::StateInputConstraint> copy(vertical.clone());
                const int rows=planner->getConfig().terrainQpConfig.safetyCorridorEnabled ? 3 : 1;
                if (vertical.getNumConstraints(.5) != static_cast<size_t>(rows) || f.f.size() != 3 ||
                    (z.f - f.f.tail(rows)).norm() > 1e-10 ||
                    (z.dfdx - f.dfdx.bottomRows(rows)).norm() > 1e-10 ||
                    (z.dfdu - f.dfdu.bottomRows(rows)).norm() > 1e-10 ||
                    (copy->getValue(.5, state, input, pre) - z.f).norm() > 1e-10) {
                    throw std::runtime_error("Vertical swing equality row/clone mismatch");
                }
                const auto& config = dynamic_cast<ocs2::legged_robot::LeggedRobotPreComputation&>(pre)
                    .getEeNormalVelocityConstraintConfigs()[i];
                if (std::abs(config.Ax(2,2) - planner->getConfig().trackingVerticalErrorGain) > 1e-12 ||
                    std::abs(config.Ax(0,0) - planner->getConfig().trackingPositionErrorGain) > 1e-12) {
                    throw std::runtime_error("Vertical gain changed horizontal tracking");
                }
            }
            class CloseBar final : public ocs2::legged_robot::TerrainInterface {
             public:
                double getHeight(double x,double) const override { return x>=.025 && x<=.055 ? .12:0.; }
                std::vector<ocs2::legged_robot::TerrainPrism> getPrisms(
                    const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
                    return {{{-2,-2},{2,2},0.},{{.025,-.5},{.055,.5},.12}};
                }
            };
            planner->setTerrainInterface(std::make_shared<CloseBar>());
            ocs2::ModeSchedule crossing;crossing.eventTimes={.4,.8};crossing.modeSequence={15,0,15};
            ocs2::legged_robot::feet_array_t<ocs2::scalar_array_t> heights;heights.fill({0,0,0});
            ocs2::legged_robot::feet_array_t<std::vector<Eigen::Vector3d>> starts,ends;
            starts.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d::Zero()));
            ends.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d(.24,0,0)));
            planner->updateTerrain(crossing,heights,heights,starts,ends,.35,1.);
            for (const auto& leg:*planner->executionSwings())
                if (leg.empty() || !leg.front().highClearanceArc)
                    throw std::runtime_error("High crossing lost its immutable execution motion type.");
            pre.request(ocs2::Request::Constraint+ocs2::Request::Approximation,.6,state,input);
            for (size_t i=0;i<feet.size();++i) {
                auto& hard=problem.equalityConstraintPtr->get(feet[i]+"_swingVerticalTracking");
                auto& full=problem.softConstraintPtr->get<ocs2::StateInputSoftConstraint>(feet[i]+"_swingTracking")
                    .get<ocs2::StateInputConstraint>();
                const auto a=hard.getLinearApproximation(.6,state,input,pre);
                const auto b=full.getLinearApproximation(.6,state,input,pre);
                std::unique_ptr<ocs2::StateInputConstraint> copy(hard.clone());
                if (!planner->tracksSwingProgress(i,.6) || hard.getNumConstraints(.6)!=3 ||
                    (a.f-b.f).norm()>1e-10 || (a.dfdx-b.dfdx).norm()>1e-10 ||
                    (a.dfdu-b.dfdu).norm()>1e-10 || (copy->getValue(.6,state,input,pre)-a.f).norm()>1e-10)
                    throw std::runtime_error("Retimed progress differs between MPC equality, soft tracking or clone");
            }

        }
        // Support follows the measured planted feet, independently of a map
        // slope under the body. Recover that plane geometrically from the two
        // foot diagonals; manual pitch still takes precedence.
        double comHeight=0.;ocs2::loadData::loadCppDataType(argv[3],"comHeight",comHeight);
        struct SupportPose {
            double pitch;
            double height;
            Eigen::Vector2d gradient;
        };
        const auto supportPose=[&](const ocs2::vector_t& sensed,double pitchCommand) {
            const auto& info=interface.getCentroidalModelInfo();
            auto physical=interface.getPinocchioInterface();
            ocs2::CentroidalModelPinocchioMapping mapping(info);
            const auto q=mapping.getPinocchioJointPosition(sensed);
            pinocchio::forwardKinematics(physical.getModel(),physical.getData(),q);
            pinocchio::updateFramePlacements(physical.getModel(),physical.getData());
            std::array<Eigen::Vector3d,4> p;
            Eigen::Vector3d centre=Eigen::Vector3d::Zero();
            for (size_t leg=0;leg<4;++leg) {
                p[leg]=physical.getData().oMf[info.endEffectorFrameIndices[leg]].translation();
                p[leg].z()-=manager->getSwingTrajectoryPlanner()->getConfig().footRadius;
                centre+=.25*p[leg];
            }
            Eigen::Vector3d normal=(p[0]-p[3]).cross(p[1]-p[2]).normalized();
            if (normal.z()<0.) normal=-normal;
            const Eigen::Vector3d heading(std::cos(sensed[9]),std::sin(sensed[9]),0.);
            const double pitch=pitchCommand==0. ? std::clamp(std::atan2(heading.dot(normal),normal.z()),-.2,.2) : pitchCommand;
            const Eigen::Vector2d gradient=-normal.head<2>()/normal.z();
            const double planeHeight=centre.z()+gradient.dot(sensed.segment<2>(6)-centre.head<2>());
            return SupportPose{pitch,planeHeight+comHeight/std::cos(pitch),gradient};
        };
        const auto settledContacts=[&](double now) {
            // Independent fixtures need the same continuous receiving-load
            // evidence as execution; a mode schedule alone cannot release a leg.
            const std::array<double,4> loads{{20.,20.,20.,20.}};
            manager->recordExecutionContacts(std::numeric_limits<double>::quiet_NaN(),15,loads,5.);
            for (int sample=60;sample>=0;--sample)
                manager->recordExecutionContacts(now-.005*sample,15,loads,5.);
        };
        manager->getSwingTrajectoryPlanner()->setActiveExecutionSwings({});
        map->planarRegions.front().transformPlaneToWorld.translation().z() = 0.0;
        for (double yaw : {0.0, 1.5707963267948966}) {
            for (grid_map::GridMapIterator it(map->gridMap); !it.isPastEnd(); ++it) {
                grid_map::Position xy; map->gridMap.getPosition(*it, xy);
                map->gridMap.at("smooth_planar", *it) = 0.5 * (std::cos(yaw)*xy.x() + std::sin(yaw)*xy.y());
            }
            for (double command : {0.0, 0.10}) {
                auto initial = state; initial[9] = yaw; initial[10] = 0.08;
                auto goal = initial; goal[10] = command;
                manager->setTargetTrajectories(ocs2::TargetTrajectories({0.0, 0.3, 2.0},
                    {initial, goal, goal}, {ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
                    ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
                    ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim)}));
                manager->preSolverRun(0.0, 1.0, initial);
                const auto& reference = manager->getTargetTrajectories();
                const double pitch = reference.getDesiredState(0.5)[10];
                if (std::abs(pitch-supportPose(initial,command).pitch) > 1e-7 ||
                    std::abs(reference.getDesiredState(0.0)[10] - initial[10]) > 1e-10) {
                    throw std::runtime_error("Measured support pitch blend, yaw or manual override regression");
                }
            }
        }
        if (terrain) {
            const auto planner=manager->getSwingTrajectoryPlanner();
            auto geometry=std::make_shared<ObservedCalfTerrain>();
            geometry->obstacle=false;
            planner->setTerrainInterface(geometry);planner->setMapTiming({0.,2.});
            // A raised map cell beneath the body is not a raised support while
            // all measured anchors remain on their original plane.
            for (grid_map::GridMapIterator it(map->gridMap); !it.isPastEnd(); ++it)
                map->gridMap.at("smooth_planar",*it)=.12;
            manager->setTargetTrajectories(targets);
            manager->preSolverRun(0.,1.,state);
            const double projectedHeight=manager->getTargetTrajectories().getDesiredState(.5)[8];
            if (!std::isfinite(projectedHeight) || std::abs(projectedHeight-supportPose(state,0.).height)>1e-6)
                throw std::runtime_error("Map height raised the body before any supporting contact.");
            for (grid_map::GridMapIterator it(map->gridMap); !it.isPastEnd(); ++it)
                map->gridMap.at("smooth_planar",*it)=0.;
            ocs2::ModeSchedule standing;
            standing.eventTimes={0.,2.};standing.modeSequence={15,15,15};
            ocs2::ModeSchedule walking;
            walking.eventTimes={.2,.6};walking.modeSequence={15,0,15};
            const auto zeroInput=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            for (double tilt:{0.,.12}) {
                auto sensed=state;sensed[10]=tilt;sensed[11]=tilt;
                const auto support=supportPose(sensed,tilt);
                if (tilt==0. ? support.gradient.norm()>1e-7 : support.gradient.cwiseAbs().minCoeff()<.05)
                    throw std::runtime_error("Invalid flat or sloped support fixture.");
                const auto checkHeight=[&](const ocs2::vector_t& target) {
                    const double dz=support.gradient.dot(target.segment<2>(6)-sensed.segment<2>(6));
                    if (!target.allFinite() || std::abs(target[8]-dz-support.height)>1e-6) {
                        std::cerr<<"support_height tilt="<<tilt<<" target="<<target.segment<6>(6).transpose()
                            <<" expected="<<dz+support.height<<" measured="<<sensed.segment<6>(6).transpose()<<'\n';
                        throw std::runtime_error("Horizontal reference correction changed height above the support plane.");
                    }
                };
                auto start=sensed;start[7]+=.10;
                manager->setModeSchedule(standing);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({0.,1.},{start,start},{zeroInput,zeroInput}));
                manager->preSolverRun(0.,1.,sensed);
                const auto corrected=manager->getTargetTrajectories().getDesiredState(.8);
                if ((corrected.segment<2>(6)-sensed.segment<2>(6)).norm()>1e-10)
                    throw std::runtime_error("An all-stance hold translated the measured support.");
                checkHeight(corrected);

                // Force an unexecutable transfer independently of the selected
                // future clock event; still check braking on the support plane.
                start=sensed;start[0]=1.;
                auto traveling=start;traveling[6]+=1.;
                auto& admissionConfig=const_cast<ocs2::legged_robot::SwingTrajectoryPlanner::Config&>(planner->getConfig());
                const double savedAcceleration=admissionConfig.terrainQpConfig.maxAcceleration;
                admissionConfig.terrainQpConfig.maxAcceleration=.1;
                planner->setTerrainInterface(geometry); // Optimizer owns a copy of the QP configuration.
                manager->setModeSchedule(walking);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({0.,1.},{start,traveling},{zeroInput,zeroInput}));
                settledContacts(0.);
                manager->preSolverRun(0.,1.,sensed);
                admissionConfig.terrainQpConfig.maxAcceleration=savedAcceleration;
                planner->setTerrainInterface(geometry);
                const auto admitted=manager->getTargetTrajectories().getDesiredState(.8);
                // An infeasible transfer must retain the planted contacts and brake within the same plane.
                if (admitted.head<2>().norm()>.01 || manager->getModeSchedule().modeAtTime(.3)!=15 ||
                    (admitted.segment<2>(6)-sensed.segment<2>(6)).norm()>1e-10)
                    throw std::runtime_error("Default terminal admission lost its support hold or shifted its settled stance.");
                checkHeight(admitted);
            }
            // Measured stance at the first riser: RF was loaded on the tread;
            // fitting the mixed support plane alone overextended the LF knee.
            auto stair=state;
            stair.segment<6>(6)<<2.035104569,.016885696,.280822808,.009054859,-.128774112,-.005893227;
            stair.tail<12>()<<-.162948574,.664234465,-.777167274, .019314776,.600233397,-1.565096158,
                -.148703279,.795716535,-1.321501153, .024871011,.980095901,-1.220565232;
            auto stairTarget=stair;
            stairTarget.segment<6>(6)<<2.03443,.0177787,.296921,.00756767,-.158568,-.00482344;
            manager->setModeSchedule(standing);
            manager->setTargetTrajectories(ocs2::TargetTrajectories({0.,1.},{stair,stairTarget},{zeroInput,zeroInput}));
            manager->preSolverRun(0.,1.,stair);
            const auto projectedStair=manager->getTargetTrajectories().getDesiredState(1.);
            if (!projectedStair.allFinite() || projectedStair[8]<.284 || projectedStair[8]>.288 ||
                (projectedStair.segment<2>(6)-stair.segment<2>(6)).norm()>1e-10 ||
                (projectedStair.segment<3>(9)-stairTarget.segment<3>(9)).norm()>1e-10)
                throw std::runtime_error("Mixed-height support projection did not resolve the measured knee overextension.");
            {
                // The actual transfer, including its contact collars, must
                // contribute exact workspace nodes after support admission.
                constexpr double requestedLift=.755;
                constexpr double requestedLand=.955;
                constexpr double retainedEvent=.533;
                const ocs2::ModeSchedule transition({0.,retainedEvent,requestedLift,requestedLand,2.},{15,15,15,7,15,15});
                manager->setModeSchedule(transition);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({0.,1.},{stair,stairTarget},{zeroInput,zeroInput}));
                settledContacts(0.);
                manager->preSolverRun(0.,1.,stair);
                const auto transfer=planner->executionSwings();
                if (!transfer || transfer->at(0).empty())
                    throw std::runtime_error("Mixed-height support did not admit its reachable transfer.");
                const double lift=transfer->at(0).front().start;
                const double land=transfer->at(0).front().end;
                const auto& preview=manager->getTargetTrajectories();
                if ((manager->getModeSchedule().modeAtTime(.5*(lift+land))&8)!=0 ||
                    std::find(preview.timeTrajectory.begin(),preview.timeTrajectory.end(),lift)==preview.timeTrajectory.end()) {
                    std::cerr<<"mixed lift mode="<<manager->getModeSchedule().modeAtTime(.5*(lift+land))
                        <<" node="<<(std::find(preview.timeTrajectory.begin(),preview.timeTrajectory.end(),lift)!=preview.timeTrajectory.end())
                        <<" landing="<<selector->getProjection(0,land+.01).positionInWorld.transpose()
                        <<" unavailable="<<selector->unavailableFootholdTimes()[0]<<'\n';
                    throw std::runtime_error("Mixed-height lift is not an exact height-projection node.");
                }
                if (std::find(preview.timeTrajectory.begin(),preview.timeTrajectory.end(),retainedEvent)==preview.timeTrajectory.end())
                    throw std::runtime_error("Height projection dropped an event with no initial contact change.");
                const auto& info=interface.getCentroidalModelInfo();
                auto physical=interface.getPinocchioInterface();
                ocs2::CentroidalModelPinocchioMapping mapping(info);
                const auto& model=physical.getModel();
                auto& data=physical.getData();
                const auto hip=model.getJointId(interface.modelSettings().jointNames[0]);
                const auto knee=model.getJointId(interface.modelSettings().jointNames[2]);
                const auto frame=info.endEffectorFrameIndices[0];
                ocs2::vector_t straight=ocs2::vector_t::Zero(model.nq);
                straight[model.joints[knee].idx_q()]=model.upperPositionLimit[model.joints[knee].idx_q()];
                pinocchio::forwardKinematics(model,data,straight);
                pinocchio::updateFramePlacements(model,data);
                const double radius=(data.oMf[frame].translation()-data.oMi[hip].translation()).norm();
                pinocchio::forwardKinematics(model,data,mapping.getPinocchioJointPosition(stair));
                pinocchio::updateFramePlacements(model,data);
                const Eigen::Vector3d planted=data.oMf[frame].translation();
                const auto& qp=planner->getConfig().terrainQpConfig;
                const double station=(land-lift)*qp.corridorConfig.contactPhase/std::max(1,qp.subdivisionsPerSpan);
                for (double time : {lift,lift+station,land-station}) {
                    if (std::none_of(preview.timeTrajectory.begin(),preview.timeTrajectory.end(),
                            [time](double node) { return std::abs(node-time)<1e-9; }))
                        throw std::runtime_error("Contact transition lost its body workspace node.");
                    const Eigen::Vector3d foot=time==lift ? planted : planner->getPositionConstraint(0,time);
                    auto pose=preview.getDesiredState(time);
                    pose.segment<6>(6)+=(1.-time)*(stair.segment<6>(6)-preview.getDesiredState(0.).segment<6>(6));
                    pinocchio::forwardKinematics(model,data,mapping.getPinocchioJointPosition(pose));
                    const Eigen::Vector3d offset=foot-data.oMi[hip].translation();
                    const double maxZ=pose[8]+offset.z()+std::sqrt(radius*radius-offset.head<2>().squaredNorm());
                    if (!std::isfinite(maxZ) || pose[8]>maxZ+1e-8)
                        throw std::runtime_error("Contact transition body pose overextends the leg.");
                    const int firstJoint=pose.size()-info.actuatedDofNum;
                    for (int step=0;step<12;++step) {
                        pinocchio::computeJointJacobians(model,data,mapping.getPinocchioJointPosition(pose));
                        pinocchio::updateFramePlacements(model,data);
                        const Eigen::Vector3d error=foot-data.oMf[frame].translation();
                        if (error.norm()<1e-7) break;
                        ocs2::matrix_t jac=ocs2::matrix_t::Zero(6,model.nv);
                        pinocchio::getFrameJacobian(model,data,frame,pinocchio::LOCAL_WORLD_ALIGNED,jac);
                        pose.segment<3>(firstJoint)+=jac.block<3,3>(0,model.joints[hip].idx_v()).colPivHouseholderQr().solve(error);
                    }
                    const auto legal=mapping.getPinocchioJointPosition(pose);
                    pinocchio::forwardKinematics(model,data,legal);
                    pinocchio::updateFramePlacements(model,data);
                    const int firstQ=model.joints[hip].idx_q();
                    if ((data.oMf[frame].translation()-foot).norm()>1e-6 ||
                        (legal.segment<3>(firstQ).array()<model.lowerPositionLimit.segment<3>(firstQ).array()-1e-9).any() ||
                        (legal.segment<3>(firstQ).array()>model.upperPositionLimit.segment<3>(firstQ).array()+1e-9).any())
                        throw std::runtime_error("Mixed-height contact transition has no legal IK on the measured branch.");
                }
            }
            geometry->obstacle=true;
            planner->setTerrainInterface(geometry);planner->setMapTiming({0.,2.});
            ocs2::ModeSchedule trackingSchedule;
            trackingSchedule.eventTimes={.2,.6};trackingSchedule.modeSequence={15,0,15};
            manager->setModeSchedule(trackingSchedule);
            manager->setTargetTrajectories(targets);
            manager->preSolverRun(0.,1.,state);
            ocs2::legged_robot::feet_array_t<ocs2::scalar_array_t> heights;
            ocs2::legged_robot::feet_array_t<std::vector<Eigen::Vector3d>> positions;
            heights.fill(ocs2::scalar_array_t(3,0));
            positions.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d::Zero()));
            // The MPC must see the same planning reserve as the spline QP,
            // evaluated at its own optimized foot centre, not at the spline.
            geometry->obstacle=false;
            planner->setMapTiming({0.,2.});
            // This isolated constraint fixture evaluates the requested active
            // mode directly. Running admission again can legitimately retain
            // support, and setModeSchedule alone only updates its next buffer.
            manager->setModeSchedule(trackingSchedule);
            const_cast<ocs2::ModeSchedule&>(manager->getModeSchedule())=trackingSchedule;
            planner->updateTerrain(trackingSchedule,heights,heights,positions,positions,0.,1.);
            auto& pre=*problem.preComputationPtr;
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            const auto request=ocs2::Request::Constraint+ocs2::Request::Approximation;
            {
                auto numerical=interface.getPinocchioInterface();
                ocs2::CentroidalModelPinocchioMapping mapping(interface.getCentroidalModelInfo());
                auto corridorState=state;
                corridorState[8]-=planner->getConfig().terrainQpConfig.trackingMargin;
                const auto q=mapping.getPinocchioJointPosition(corridorState);
                pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q);
                pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
                const auto centre=numerical.getData().oMf[numerical.getModel().getFrameId("FL_foot")].translation().eval();
                const auto swings=planner->executionSwings();
                double expected=std::numeric_limits<double>::infinity();
                for (const auto& swing:(*swings)[0]) for (const auto& cell:swing.corridor.cells) {
                    if (.5<cell.start || .5>cell.end) continue;
                    for (const auto& plane:cell.halfSpaces)
                        if (plane.source==ocs2::legged_robot::CorridorPlaneSource::FootObstacle)
                            expected=std::min(expected,plane.planningOffset-plane.normal.dot(centre));
                }
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>("FL_foot_footCollision")
                    .get<ocs2::StateConstraint>();
                pre.request(request,.4,corridorState,input);
                const auto linear=collision.getLinearApproximation(.4,corridorState,pre);
                if (!std::isfinite(expected) || expected>=-.001 || std::abs(linear.f[0]-expected)>1e-9)
                    throw std::runtime_error("MPC foot model discarded the spline corridor's planning reserve: expected="+
                        std::to_string(expected)+", actual="+std::to_string(linear.f[0]));
                std::unique_ptr<ocs2::StateConstraint> clone(collision.clone());
                for (int axis=6;axis<state.size();++axis) {
                    auto moved=corridorState;moved[axis]+=1e-6;
                    pre.request(request,.4,moved,input);
                    const auto value=clone->getValue(.4,moved,pre);
                    if (std::abs(value[0]-linear.f[0]-1e-6*linear.dfdx(0,axis))>1e-8)
                        throw std::runtime_error("MPC corridor value/gradient or clone disagrees with state displacement.");
                }
            }
            geometry->obstacle=true;planner->setMapTiming({0.,2.});
            planner->updateTerrain(trackingSchedule,heights,heights,positions,positions,0.,1.);
            // The reference corridor handles lower-leg geometry. The MPC keeps
            // one foot collision row in swing, without a second capsule model
            // querying the map in every state-cost/line-search evaluation.
            manager->setModeSchedule(trackingSchedule);
            const_cast<ocs2::ModeSchedule&>(manager->getModeSchedule())=trackingSchedule;
            for (const auto& foot:feet) {
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>(foot+"_footCollision")
                    .get<ocs2::StateConstraint>();
                if (!collision.isActive(.4) || collision.isActive(.7) || collision.getNumConstraints(.4)!=1)
                    throw std::runtime_error("MPC foot collision must be a single swing-only row.");
                pre.request(request,.7,state,input);
                const auto stance=collision.getLinearApproximation(.7,state,pre);
                if (stance.f.size()!=1 || std::abs(stance.f[0]-1.)>1e-12 || stance.dfdx.norm()>1e-12)
                    throw std::runtime_error("Inactive foot collision changed stance dynamics.");
                std::unique_ptr<ocs2::StateConstraint> clone(collision.clone());
                if (clone->isActive(.7) || clone->getNumConstraints(.4)!=1)
                    throw std::runtime_error("Foot collision clone reintroduced stance geometry rows.");
            }
        }
        if (terrain) {
            // Use reachable, unobstructed swings to activate walking-only
            // constraints. A rejected whole-swing certificate must not be
            // bypassed merely to exercise those constraints.
            auto numerical=interface.getPinocchioInterface();
            ocs2::CentroidalModelPinocchioMapping mapping(interface.getCentroidalModelInfo());
            pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),mapping.getPinocchioJointPosition(state));
            pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
            const auto front=numerical.getData().oMf[numerical.getModel().getFrameId("FL_foot")].translation().eval();
            auto geometry=std::make_shared<ObservedCalfTerrain>();
            geometry->obstacle=false;
            geometry->obstacleMin={front.x()+.03,-.5};geometry->obstacleMax={front.x()+.06,.5};
            const auto planner=manager->getSwingTrajectoryPlanner();
            // The task's initial joint posture places the measured sole above
            // z=0. Align this independent walking fixture's map with that sole
            // instead of requesting a fictitious drop and a longer leg.
            geometry->floorHeight=front.z()-planner->getConfig().footRadius;
            for (auto& region:map->planarRegions)
                region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
            planner->setTerrainInterface(geometry);planner->setMapTiming({10.,13.});
            ocs2::ModeSchedule schedule;schedule.eventTimes={10.2,10.6};schedule.modeSequence={15,0,15};
            manager->setModeSchedule(schedule);
            const auto zeroInput=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            {
                // A new nominal guide is an optimization preference. Unlike
                // an accepted path, it must not invalidate the three planted
                // legs when its requested apex exceeds their body-height range.
                auto& config=const_cast<ocs2::legged_robot::SwingTrajectoryPlanner::Config&>(planner->getConfig());
                const double savedHeight=config.swingHeight;
                config.swingHeight=.30;
                manager->setModeSchedule(ocs2::ModeSchedule({10.2,10.6},{15,7,15}));
                planner->setActiveExecutionSwings({});
                manager->setTargetTrajectories(ocs2::TargetTrajectories({10.,13.},{state,state},{zeroInput,zeroInput}));
                settledContacts(10.);
                manager->preSolverRun(10.,11.,state);
                config.swingHeight=savedHeight;
                if (!planner->executionSwings() || planner->executionSwings()->at(0).empty())
                    throw std::runtime_error("An adjustable high guide blocked a reachable flat-ground swing.");
                planner->setActiveExecutionSwings({});
            }
            manager->setModeSchedule(schedule);
            manager->setTargetTrajectories(ocs2::TargetTrajectories({10.,13.},{state,state},{zeroInput,zeroInput}));
            settledContacts(10.);
            manager->preSolverRun(10.,11.,state);
            const auto firstTransfer=planner->executionSwings();
            if (!firstTransfer || firstTransfer->at(0).empty())
                throw std::runtime_error("No first flat-ground transfer after settled support.");
            const double flatLift=firstTransfer->at(0).front().start;
            const double flatLand=firstTransfer->at(0).front().end;
            if (std::abs(flatLift-10.-planner->getConfig().replanConfig.maxActivationDelay)>1e-10 ||
                std::abs(flatLand-flatLift-.4)>1e-10)
                throw std::runtime_error("Unaccepted transfer waited for a clock event or changed swing duration.");
            {
                // A known change of support height must enter the body preview
                // throughout the transfer, rather than at the touchdown node.
                // Compare the same immutable single-leg path with a small
                // terminal rise, below the workspace-projection threshold.
                const double now=flatLift+.01, middle=.5*(flatLift+flatLand);
                const auto previewHeight=[&](double rise) {
                    auto accepted=std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner::ExecutionSwings>(*firstTransfer);
                    for (size_t leg=1;leg<4;++leg) accepted->at(leg).clear();
                    auto& path=accepted->at(0).front().reference;
                    auto controls=path.getControlPoints();
                    controls.col(2).tail(3).array()+=rise;
                    path.setControlPoints(controls.col(0),controls.col(1),controls.col(2));
                    planner->setActiveExecutionSwings(accepted);
                    manager->recordExecutionContacts(now,7,{{0.,20.,20.,20.}},5.,
                        ocs2::legged_robot::SwingContactGroup{flatLift,flatLand,0.,8});
                    manager->setTargetTrajectories(ocs2::TargetTrajectories({now,13.},{state,state},{zeroInput,zeroInput}));
                    manager->preSolverRun(now,11.,state);
                    const auto& preview=manager->getTargetTrajectories();
                    Eigen::Matrix<double,5,1> result;
                    result<<preview.getDesiredState(middle)[8],
                        preview.getDesiredState(flatLand-.01)[8],preview.getDesiredState(flatLand)[8],
                        preview.getDesiredState(middle)[2],preview.getDesiredState(middle)[4];
                    if (rise>0.) {
                        const double heldPitch=preview.getDesiredState(middle)[10];
                        manager->recordExecutionContacts(now+.03,7,{{0.,20.,20.,20.}},5.,
                            ocs2::legged_robot::SwingContactGroup{flatLift,flatLand,0.,8});
                        manager->setTargetTrajectories(ocs2::TargetTrajectories(
                            {now+.03,13.},{state,state},{zeroInput,zeroInput}));
                        manager->preSolverRun(now+.03,11.,state);
                        if (std::abs(manager->getTargetTrajectories().getDesiredState(middle)[10]-heldPitch)>1e-6)
                            throw std::runtime_error("Accepted support pitch restarted at the next MPC observation.");
                    }
                    return result;
                };
                const auto delta=(previewHeight(.01)-previewHeight(0.)).eval();
                if (delta.x()<.0005 || std::abs(delta.z()-delta.y())>.0001) {
                    std::cerr<<"support transition rise="<<delta.transpose()<<'\n';
                    throw std::runtime_error("Known touchdown height entered the body preview only at its contact collar.");
                }
                if (delta[3]<.003)
                    throw std::runtime_error("Rising support reference retained zero vertical momentum.");
                if (delta[4]>-1e-5)
                    throw std::runtime_error("Pitching support reference retained zero angular momentum.");
                planner->setActiveExecutionSwings({});
            }
            {
                // A later body preview must protect an accepted path's apex,
                // as well as its two contact collars. Put this one apex 5 mm
                // beyond the folded-knee shell of the original body preview.
                auto physical=numerical;
                const auto& model=physical.getModel();
                auto& data=physical.getData();
                const auto hip=model.getJointId(interface.modelSettings().jointNames[0]);
                const auto knee=model.getJointId(interface.modelSettings().jointNames[2]);
                const auto frame=interface.getCentroidalModelInfo().endEffectorFrameIndices[0];
                auto folded=ocs2::vector_t::Zero(model.nq).eval();
                folded[model.joints[knee].idx_q()]=model.lowerPositionLimit[model.joints[knee].idx_q()];
                pinocchio::forwardKinematics(model,data,folded);pinocchio::updateFramePlacements(model,data);
                const double minReach=(data.oMf[frame].translation()-data.oMi[hip].translation()).norm();
                const double middle=.5*(flatLift+flatLand);
                const auto originalPose=manager->getTargetTrajectories().getDesiredState(middle);
                pinocchio::forwardKinematics(model,data,mapping.getPinocchioJointPosition(originalPose));
                pinocchio::updateFramePlacements(model,data);
                const auto hipPosition=data.oMi[hip].translation().eval();
                auto accepted=std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner::ExecutionSwings>(*firstTransfer);
                auto& path=accepted->at(0).front().reference;
                const auto centre=path.getPosition(middle);
                const double horizontal=(centre.head<2>()-hipPosition.head<2>()).squaredNorm();
                if (horizontal>=minReach*minReach)
                    throw std::runtime_error("Invalid folded-knee apex fixture.");
                const double height=hipPosition.z()-std::sqrt(minReach*minReach-horizontal)+.005-
                    planner->getConfig().footRadius;
                auto controls=path.getControlPoints();
                const double weight=path.generateSplineBasis(Eigen::VectorXd::Constant(1,middle)).row(0)
                    .segment(3,controls.rows()-6).sum();
                controls.col(2).segment(3,controls.rows()-6).array()+=(height-centre.z())/weight;
                path.setControlPoints(controls.col(0),controls.col(1),controls.col(2));
                planner->setActiveExecutionSwings(accepted);
                // Exercise body projection of an already executing immutable
                // path. Before liftoff, admission may correctly cancel this
                // artificial high-apex fixture on derivative limits instead.
                const double now=flatLift+.01;
                manager->recordExecutionContacts(now,0,{{0.,0.,0.,0.}},5.,
                    ocs2::legged_robot::SwingContactGroup{flatLift,flatLand,0.,15});
                manager->setTargetTrajectories(ocs2::TargetTrajectories({now,13.},{state,state},{zeroInput,zeroInput}));
                manager->preSolverRun(now,11.,state);
                const auto protectedPose=manager->getTargetTrajectories().getDesiredState(middle);
                pinocchio::forwardKinematics(model,data,mapping.getPinocchioJointPosition(protectedPose));
                pinocchio::updateFramePlacements(model,data);
                const Eigen::Vector3d foot=path.getPosition(middle)+planner->getConfig().footRadius*Eigen::Vector3d::UnitZ();
                if ((foot-data.oMi[hip].translation()).norm()<minReach-1e-8 ||
                    protectedPose[8]<originalPose[8]+.004)
                    throw std::runtime_error("Body preview made an accepted middle swing overfold the knee.");
                for (double time:manager->getTargetTrajectories().timeTrajectory) {
                    if (time<now || time>flatLand) continue;
                    const double phase=(time-flatLift)/(flatLand-flatLift);
                    const auto pose=manager->getTargetTrajectories().getDesiredState(time);
                    pinocchio::forwardKinematics(model,data,mapping.getPinocchioJointPosition(pose));
                    pinocchio::updateFramePlacements(model,data);
                    for (const auto& cell:accepted->at(0).front().corridor.cells)
                        if (cell.start<=phase+1e-12 && phase<=cell.end+1e-12) {
                            const ocs2::matrix_t hull=cell.hullMapping*path.getControlPoints();
                            for (int vertex=0;vertex<hull.rows();++vertex) {
                                const Eigen::Vector3d point=hull.row(vertex).transpose()+
                                    planner->getConfig().footRadius*Eigen::Vector3d::UnitZ();
                                if ((point-data.oMi[hip].translation()).norm()<minReach-1e-8)
                                    throw std::runtime_error("Body preview protected a sample but overfolded its accepted cell hull.");
                            }
                        }
                }
                planner->setActiveExecutionSwings(firstTransfer);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({10.,13.},{state,state},{zeroInput,zeroInput}));
                manager->preSolverRun(10.,11.,state);
                planner->setActiveExecutionSwings({});
            }
            if (!problem.inequalityConstraintPtr->get<ocs2::StateInputConstraint>("jointPositionViability").isActive(10.5))
                throw std::runtime_error("Joint viability was not active after committing the walking contact preview.");
            if (selector->firstUnavailableFootholdTime()<=11.)
                throw std::runtime_error("Reachable flat-ground touchdown was rejected.");
            for (size_t leg:{0,1}) {
                const auto projection=selector->getProjection(leg,10.7);
                const auto polygon=selector->getConvexPolygon(leg,10.7);
                if (polygon.size()<3) throw std::runtime_error("Screened landing lost its local MPC contact set.");
                for (const auto& vertex:polygon) {
                    auto point=convex_plane_decomposition::positionInWorldFrameFromPosition2dInPlane(
                        vertex,projection.regionPtr->transformPlaneToWorld);
                    if ((point-projection.positionInWorld).norm()>planner->getConfig().terrainQpConfig.landingPositionWindow+1e-8)
                        throw std::runtime_error("MPC contact set escaped the configured touchdown tolerance.");
                }
                auto& landing=problem.preJumpInequalityConstraintPtr->get<ocs2::legged_robot::FootPlacementConstraint>(
                    feet[leg]+"_touchdownRegion");
                if (!landing.isActive(flatLand) || landing.isActive(flatLift) ||
                    landing.isActive(.5*(flatLift+flatLand)))
                    throw std::runtime_error("Touchdown constraint changed the interior swing or lift-off.");
                auto& pre=*problem.preComputationPtr;
                pre.requestPreJump(ocs2::Request::Constraint+ocs2::Request::Approximation,flatLand,state);
                const auto value=landing.getValue(flatLand,state,pre);
                const auto linear=landing.getLinearApproximation(flatLand,state,pre);
                if ((linear.f-value).norm()>1e-10 || value.size()!=polygon.size())
                    throw std::runtime_error("Touchdown event did not refresh the selected landing geometry.");
                auto displaced=state;displaced[6]+=.1;
                pre.requestPreJump(ocs2::Request::Constraint+ocs2::Request::Approximation,flatLand,displaced);
                if (landing.getValue(flatLand,displaced,pre).minCoeff()>-.03)
                    throw std::runtime_error("Fixed touchdown still permits drift across the original broad polygon.");
            }
            {
                // The real reference manager consumes the same accepted policy
                // snapshot as MRT. A fresh command/plane fit before lift-off
                // must not move its landing region away from the frozen spline.
                const auto accepted=planner->executionSwings();
                const auto& frontSwing=accepted->at(0);
                const auto timed=std::find_if(frontSwing.begin(),frontSwing.end(),[&](const auto& swing) {
                    return std::abs(swing.start-flatLift)<1e-8 && std::abs(swing.end-flatLand)<1e-8;
                });
                if (timed==frontSwing.end() || !timed->corridor.valid)
                    throw std::runtime_error("No valid active policy fixture for the pre-lift touchdown.");
                planner->setActiveExecutionSwings(accepted);
                for (auto& region:map->planarRegions) region.transformPlaneToWorld.translation().z()+=.003;
                auto command=state;
                command[0]+=.04;
                auto commandEnd=command;
                commandEnd[6]+=.04;
                const double now=flatLift-.5*planner->getConfig().replanConfig.maxActivationDelay;
                planner->setMapTiming({now,13.});
                manager->setModeSchedule(schedule);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({now,now+1.},{command,commandEnd},
                    {zeroInput,zeroInput}));
                manager->preSolverRun(now,11.,state);
                const auto fixed=timed->reference.getPosition(timed->end);
                const auto projected=selector->getProjection(0,10.7);
                if (now>=timed->start || (manager->getModeSchedule().modeAtTime(10.4)&8)!=0 ||
                    (projected.positionInWorld-fixed).norm()>1e-8 ||
                    !selector->hasLocalFootholdRegion(0,10.7) ||
                    !convex_plane_decomposition::isInside(projected.positionInTerrainFrame,
                                                          selector->getConvexPolygon(0,10.7)))
                    throw std::runtime_error("Pre-lift command/map update changed the accepted timed touchdown.");
                planner->setActiveExecutionSwings({});
            }
            // The same direct projection beside a bar need not have a
            // certified swing. Retain the blocked front supports instead of
            // requiring a radial/setback candidate search to find another exit.
            geometry->obstacle=true;
            geometry->floorHeight=0.;
            for (auto& region:map->planarRegions) region.transformPlaneToWorld.translation().z()=0.;
            planner->setMapTiming({11.,14.});
            schedule.eventTimes={11.2,11.6};manager->setModeSchedule(schedule);
            manager->setTargetTrajectories(ocs2::TargetTrajectories({11.,14.},{state,state},{zeroInput,zeroInput}));
            settledContacts(11.);
            manager->preSolverRun(11.,12.,state);
            if ((manager->getModeSchedule().modeAtTime(11.3)&12)!=12 ||
                !manager->getTargetTrajectories().getDesiredState(11.6).allFinite())
                throw std::runtime_error("Uncertified near-bar swing released a blocked front support.");
            geometry->obstacle=false;
            // A fitted plane cannot support a foot 12 cm above observed floor.
            for (auto& region:map->planarRegions) region.transformPlaneToWorld.translation().z()=.12;
            planner->setMapTiming({20.,23.});
            schedule.eventTimes={20.2,20.6};manager->setModeSchedule(schedule);
            manager->setTargetTrajectories(ocs2::TargetTrajectories({20.,23.},{state,state},{zeroInput,zeroInput}));
            settledContacts(20.);
            manager->preSolverRun(20.,21.,state);
            // Cancelling a transfer rebuilds the selector for the retained
            // all-stance schedule, whose unavailable time is then infinity.
            // Verify the resulting execution decision instead of that cache.
            if (manager->getModeSchedule().modeAtTime(20.3)!=15)
                throw std::runtime_error("Observed floor below a fitted patch acquired a feasible raised touchdown.");
            for (auto& region:map->planarRegions) region.transformPlaneToWorld.translation().z()=0.;
            auto held=state;held.head<6>().setZero();
            {
                // Flat, reachable landings do not rescue a swing whose whole
                // trajectory violates its acceleration certificate. Such a
                // nominal fallback must not trigger an unreviewed lift.
                auto& config=const_cast<ocs2::legged_robot::SwingTrajectoryPlanner::Config&>(planner->getConfig());
                const double savedAcceleration=config.terrainQpConfig.maxAcceleration;
                config.terrainQpConfig.maxAcceleration=.1;
                geometry->obstacle=false;planner->setTerrainInterface(geometry);planner->setMapTiming({62.,65.});
                planner->setActiveExecutionSwings(nullptr);
                schedule.eventTimes={62.2,62.6};schedule.modeSequence={15,0,15};
                manager->setModeSchedule(schedule);
                manager->setTargetTrajectories(ocs2::TargetTrajectories({62.,65.},{held,held},{zeroInput,zeroInput}));
                settledContacts(62.);
                manager->preSolverRun(62.,63.,held);
                config.terrainQpConfig.maxAcceleration=savedAcceleration;
                if (manager->getModeSchedule().modeAtTime(62.3)!=15)
                    throw std::runtime_error("Unexecutable nominal swing fallback removed a supporting contact.");
            }
            {
                // Repeated rejected previews use one continuous stop. Once
                // feasible, the same intended legs may use one complete swing
                // after support readiness, without a legacy hold or opposite-leg
                // substitute. Keep one gait schedule across all solver runs so
                // setModeSchedule cannot reset the production recovery state.
                manager->setObstacleSpeedLimit(0.);
                geometry->obstacle=false;
                geometry->floorHeight=front.z()-planner->getConfig().footRadius;
                for (auto& region:map->planarRegions)
                    region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
                planner->setTerrainInterface(geometry);planner->setMapTiming({64.,68.});
                schedule.eventTimes={64.2,64.3,64.38,64.48,64.56,64.96,65.04,65.44};
                schedule.modeSequence={15,9,15,6,15,9,15,6,15};
                manager->setModeSchedule(schedule);
                auto drifting=state;drifting.head<6>().setZero();drifting[0]=.06;
                auto driftEnd=drifting;driftEnd[6]+=.18;
                const ocs2::TargetTrajectories driftTargets({64.,67.},{drifting,driftEnd},
                                                           {zeroInput,zeroInput});
                auto& config=const_cast<ocs2::legged_robot::SwingTrajectoryPlanner::Config&>(planner->getConfig());
                const double savedAcceleration=config.terrainQpConfig.maxAcceleration;
                config.terrainQpConfig.maxAcceleration=.1;
                planner->setTerrainInterface(geometry);
                manager->setTargetTrajectories(driftTargets);settledContacts(64.);
                manager->preSolverRun(64.,65.3,drifting);
                const auto firstStop=manager->getTargetTrajectories().getDesiredState(64.3);
                manager->setTargetTrajectories(driftTargets);settledContacts(64.01);
                manager->preSolverRun(64.01,65.3,drifting);
                const auto repeatedStop=manager->getTargetTrajectories().getDesiredState(64.3);
                config.terrainQpConfig.maxAcceleration=savedAcceleration;
                planner->setTerrainInterface(geometry);
                if (manager->getModeSchedule().modeAtTime(64.25)!=15 ||
                    firstStop.head<2>().norm()>1e-10 || firstStop[6]<=drifting[6] ||
                    (firstStop.head<2>()-repeatedStop.head<2>()).norm()>1e-10 ||
                    (firstStop.segment<2>(6)-repeatedStop.segment<2>(6)).norm()>1e-10)
                    throw std::runtime_error("Rejected previews restarted the cached contact stop.");
                auto resting=state;resting.head<6>().setZero();
                const ocs2::TargetTrajectories restTargets({64.,67.},{resting,resting},
                                                          {zeroInput,zeroInput});
                manager->setTargetTrajectories(restTargets);settledContacts(64.21);
                manager->preSolverRun(64.21,65.3,resting);
                const double retryLift=64.21+planner->getConfig().replanConfig.maxActivationDelay;
                if (manager->getModeSchedule().modeAtTime(retryLift-1e-4)!=15 ||
                    manager->getModeSchedule().modeAtTime(retryLift+.05)!=9)
                    throw std::runtime_error("Rejected group changed its intended legs or retained a legacy timer.");
                const auto pending=planner->executionSwings();
                if (!pending || (*pending)[1].empty() || (*pending)[2].empty())
                    throw std::runtime_error("No executable correct-leg retry after the failed transfer.");
                if (std::abs((*pending)[1].front().start-retryLift)>1e-10 ||
                    std::abs((*pending)[1].front().end-retryLift-.4)>1e-10)
                    throw std::runtime_error("Settled retry waited for the nominal gait clock or changed duration.");
                const auto flatPosture=manager->getTargetTrajectories().getDesiredState(65.1);
                auto raisedPending=std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner::ExecutionSwings>(*pending);
                auto raisedControls=(*raisedPending)[1].front().reference.getControlPoints();
                raisedControls.col(2).tail(3).array()+=.08;
                (*raisedPending)[1].front().reference.setControlPoints(raisedControls.col(0),
                    raisedControls.col(1),raisedControls.col(2));
                const auto fixedControls=(*raisedPending)[1].front().reference.getControlPoints();
                planner->setActiveExecutionSwings(raisedPending);
                geometry->floorHeight+=.2;
                for (auto& region:map->planarRegions)
                    region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
                planner->setMapTiming({64.22,68.});
                manager->setTargetTrajectories(restTargets);settledContacts(64.22);
                manager->preSolverRun(64.22,65.3,resting);
                const auto cancelled=planner->executionSwings();
                const auto heldPosture=manager->getTargetTrajectories().getDesiredState(65.1);
                if (manager->getModeSchedule().modeAtTime(64.7)!=15 || !cancelled ||
                    std::any_of(cancelled->begin(),cancelled->end(),[](const auto& swings){return !swings.empty();}) ||
                    ((*raisedPending)[1].front().reference.getControlPoints()-fixedControls).norm()>1e-12)
                    throw std::runtime_error("Invalid far-future accepted group was executed or its spline was changed.");
                if (std::abs(heldPosture[8]-flatPosture[8])>1e-10 ||
                    std::abs(heldPosture[10]-flatPosture[10])>1e-10)
                    throw std::runtime_error("Cancelled upper-step touchdown retained a fictitious body support plane.");
                planner->setActiveExecutionSwings({});
                geometry->floorHeight-=.2;
                for (auto& region:map->planarRegions)
                    region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
                planner->setMapTiming({64.23,68.});
                manager->setTargetTrajectories(restTargets);settledContacts(64.23);
                manager->preSolverRun(64.23,65.3,resting);
                const double cancelledRetryLift=64.23+planner->getConfig().replanConfig.maxActivationDelay;
                if (manager->getModeSchedule().modeAtTime(cancelledRetryLift-1e-4)!=15 ||
                    manager->getModeSchedule().modeAtTime(cancelledRetryLift+.05)!=9)
                    throw std::runtime_error("Cancelling a pending group lost its expected legs or delayed its next event.");
                const auto latePending=planner->executionSwings();
                planner->setActiveExecutionSwings(latePending);
                geometry->floorHeight+=.2;
                for (auto& region:map->planarRegions)
                    region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
                planner->setMapTiming({64.60,68.});
                manager->setTargetTrajectories(restTargets);settledContacts(64.60);
                manager->preSolverRun(64.60,65.3,resting);
                if (manager->getModeSchedule().modeAtTime(64.7)!=15)
                    throw std::runtime_error("Fresh all-stance feedback was mistaken for an already executed liftoff.");
                planner->setActiveExecutionSwings(latePending);
                const std::array<double,4> loads{{20.,20.,20.,20.}};
                const auto& actual=(*latePending)[1].front();
                manager->recordExecutionContacts(64.61,9,loads,5.,
                    ocs2::legged_robot::SwingContactGroup{actual.start,actual.end,0.,6});
                manager->setTargetTrajectories(restTargets);
                manager->preSolverRun(64.61,65.3,resting);
                if (manager->getModeSchedule().modeAtTime(64.7)!=9 ||
                    std::abs((*planner->executionSwings())[1].front().end-actual.end)>1e-12)
                    throw std::runtime_error("Recorded actual liftoff was cancelled or its touchdown time was changed.");
                planner->setActiveExecutionSwings({});
                geometry->floorHeight-=.2;
                for (auto& region:map->planarRegions)
                    region.transformPlaneToWorld.translation().z()=geometry->floorHeight;
                // The servo can execute a retimed policy between two MPC
                // observations. Its actual legs, not the older accepted
                // preview's timestamp, own the next diagonal in the gait.
                manager->recordExecutionContacts(64.745,9,loads,5.,
                    ocs2::legged_robot::SwingContactGroup{64.35,64.75,0.,6});
                for (int sample=0;sample<=30;++sample)
                    manager->recordExecutionContacts(64.755+.005*sample,15,loads,5.);
                planner->setMapTiming({64.905,68.});
                manager->setTargetTrajectories(restTargets);
                manager->preSolverRun(64.905,66.,resting);
                const double followingLift=64.905+planner->getConfig().replanConfig.maxActivationDelay;
                if (manager->getModeSchedule().modeAtTime(followingLift+.05)!=6)
                    throw std::runtime_error("Retimed actual swing repeated its diagonal after an older preview was cancelled.");
            }
            // An actual airborne commitment retains its endpoint and swing
            // contact flag across reference updates. Other rejected future
            // contacts may still require the independent support brake.
            manager->setObstacleSpeedLimit(.01);
            geometry->obstacle=true;geometry->obstacleHeight=.12;
            geometry->obstacleMin={.65,-.5};geometry->obstacleMax={.67,.5};
            auto moving=state;moving.head<6>().setZero();moving[0]=.28;
            moving.segment<6>(6)<<0.,0.,.28,0.,0.,0.;
            auto moved=moving;moved[6]+=.84;
            schedule.eventTimes={70.,70.4,70.96,71.36};schedule.modeSequence={15,0,15,0,15};
            const auto targets=ocs2::TargetTrajectories({70.1,73.1},{moving,moved},{zeroInput,zeroInput});
            planner->setActiveExecutionSwings({});
            planner->setMapTiming({70.1,74.});
            manager->setModeSchedule(schedule);manager->setTargetTrajectories(targets);
            manager->preSolverRun(70.1,71.1,moving);
            const auto capped=manager->getTargetTrajectories().getDesiredState(71.1);
            // Contact feedback from the preceding fixture is stale. The
            // resulting all-stance hold uses the bounded stop from measured
            // momentum; an instantaneous .28 -> .01 cap would violate it.
            const auto earlyStop=ocs2::legged_robot::sampleCommandRamp(.28,0.,.35,.1);
            const auto finalStop=ocs2::legged_robot::sampleCommandRamp(.28,0.,.35,1.);
            if (std::abs(manager->getTargetTrajectories().getDesiredState(70.2)[0]-earlyStop.velocity)>1e-6 ||
                std::abs(capped[0]-finalStop.velocity)>1e-10 ||
                std::abs(capped[6]-moving[6]-finalStop.displacement)>1e-10 ||
                manager->getModeSchedule().modeAtTime(70.2)!=15)
                throw std::runtime_error("All-stance tail lost its bounded stop from measured momentum.");
            auto landing=moving;landing[6]+=.084;
            const int first=landing.size()-interface.getCentroidalModelInfo().actuatedDofNum;
            landing[first+1]=-.122176860995216;landing[first+2]=-.54;
            pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),mapping.getPinocchioJointPosition(landing));
            pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
            auto endpoint=numerical.getData().oMf[numerical.getModel().getFrameId("FL_foot")].translation().eval();
            endpoint.z()-=planner->getConfig().footRadius;
            BSpline fixed(5);
            fixed.setKnots(fixed.generateKnots(6,70.,70.4));
            fixed.setControlPoints(Eigen::VectorXd::Constant(6,endpoint.x()),
                Eigen::VectorXd::Constant(6,endpoint.y()),Eigen::VectorXd::Constant(6,endpoint.z()));
            auto committed=std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner::ExecutionSwings>();
            (*committed)[0].push_back({fixed,{},70.,70.4});
            planner->setActiveExecutionSwings(committed);
            manager->setModeSchedule(schedule);manager->setTargetTrajectories(targets);
            manager->preSolverRun(70.1,71.1,moving);
            const auto protectedPreview=manager->getTargetTrajectories().getDesiredState(71.1);
            if (!protectedPreview.allFinite() || protectedPreview.head<2>().norm()>moving.head<2>().norm()+1e-8 ||
                (manager->getModeSchedule().modeAtTime(70.2)&8)!=0 ||
                (selector->getProjection(0,70.5).positionInWorld-endpoint).norm()>1e-12 ||
                ((*committed)[0].front().reference.getPosition(70.4)-endpoint).norm()>1e-12)
                throw std::runtime_error("Support braking changed an airborne contact or its immutable touchdown.");
            planner->setActiveExecutionSwings({});

        }
        std::cout << "Production control problem regression passed: terrain=" << terrain << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
