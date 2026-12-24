//
// Created by biao on 3/21/25.
//
#include "ocs2_quadruped_controller/perceptive/constraint/FootCollisionConstraint.h"
#include <algorithm>
#include <cmath>
#include <array>


/* 足端碰撞约束：保证机器人摆动腿的足端与周围障碍物之间至少保持一个安全距离*/
namespace ocs2::legged_robot
{
    namespace {
        struct LegProximity {
            double distance, alpha;
            vector3_t normal;
        };

        LegProximity corridorFootProximity(const SwingTrajectoryPlanner& planner, size_t leg,
                                           double time, const vector3_t& centre) {
            LegProximity result{std::numeric_limits<double>::infinity(), 0.0, vector3_t::Zero()};
            if (!planner.getConfig().terrainQpConfig.safetyCorridorEnabled) return result;
            const auto swings = planner.executionSwings();
            if (!swings) return result;
            for (const auto& swing : (*swings)[leg]) {
                if (time < swing.start || time >= swing.end ||
                    time > swing.corridor.mapTiming.validUntil) continue;
                const double phase = (time - swing.start) / (swing.end - swing.start);
                for (const auto& cell : swing.corridor.cells) {
                    if (phase < cell.start || phase > cell.end) continue;
                    for (const auto& plane : cell.halfSpaces) {
                        // Only physical foot planes apply to the MPC foot.
                        // Search boxes and reference-IK calf planes are not
                        // collision models of this optimized robot state.
                        if (plane.source != CorridorPlaneSource::FootObstacle) continue;
                        const double gap = plane.planningOffset - plane.normal.dot(centre);
                        if (gap < result.distance) result = {gap, 0.0, -plane.normal};
                    }
                }
                break;
            }
            // Known obstacle planes remain useful with incomplete map coverage;
            // this soft cost never promotes that corridor to a certificate.
            return result;
        }

        LegProximity signedLegProximity(const TerrainPrism& prism,const vector3_t& start,const vector3_t& end) {
            const auto closest=segmentTerrainProximity(prism,start,end);
            const auto delta=(end-start).eval();
            if (closest.distance>1e-12) {
                const double alpha=delta.squaredNorm()>1e-20 ?
                    std::clamp((closest.segment-start).dot(delta)/delta.squaredNorm(),0.0,1.0):0.0;
                return {closest.distance,alpha,(closest.segment-closest.terrain)/closest.distance};
            }
            // Inside a column the unsigned distance is constant zero. Minimize
            // its signed point distance along the segment instead: inside it is
            // the maximum of the five affine face distances. Its minimum is at
            // an endpoint or an intersection of two faces' affine functions.
            const std::array<vector3_t,5> normals{vector3_t::UnitX(),-vector3_t::UnitX(),
                vector3_t::UnitY(),-vector3_t::UnitY(),vector3_t::UnitZ()};
            Eigen::Matrix<double,5,1> origin,slope;
            origin << start.x()-prism.maxXY.x(),prism.minXY.x()-start.x(),
                start.y()-prism.maxXY.y(),prism.minXY.y()-start.y(),start.z()-prism.height;
            for (int i=0;i<5;++i) slope[i]=normals[i].dot(delta);
            double best=std::numeric_limits<double>::infinity(),alpha=0.0;
            const auto consider=[&](double t) {
                if (t<0 || t>1) return;
                const double distance=(origin+t*slope).maxCoeff();
                if (distance<best) { best=distance;alpha=t; }
            };
            consider(0.0);consider(1.0);
            for (int i=0;i<5;++i) for (int j=0;j<i;++j)
                if (std::abs(slope[i]-slope[j])>1e-14)
                    consider((origin[j]-origin[i])/(slope[i]-slope[j]));
            const auto values=(origin+alpha*slope).eval();
            Eigen::Index first;values.maxCoeff(&first);
            vector3_t normal=normals[first];
            if (alpha>1e-12 && alpha<1-1e-12 && std::abs(slope[first])>1e-12) {
                // At an interior minimum combine active face normals so the
                // derivative along the segment vanishes (envelope theorem).
                for (int i=0;i<5;++i) if (std::abs(values[i]-best)<1e-10 && slope[i]*slope[first]<=0) {
                    const double weight=-slope[i]/(slope[first]-slope[i]);
                    normal=weight*normals[first]+(1-weight)*normals[i];
                    break;
                }
            }
            return {best,alpha,normal};
        }
    }
    FootCollisionConstraint::FootCollisionConstraint(const SwitchedModelReferenceManager& referenceManager,
                                                     const EndEffectorKinematics<scalar_t>& endEffectorKinematics,
                                                     std::shared_ptr<grid_map::SignedDistanceField> sdfPtr,
                                                     size_t contactPointIndex,
                                                     scalar_t clearance,
                                                     const EndEffectorKinematics<scalar_t>* lowerLegKinematics)
        : StateConstraint(ConstraintOrder::Linear),
          referenceManagerPtr_(&referenceManager),
          endEffectorKinematicsPtr_(endEffectorKinematics.clone()),
          sdfPtr_(std::move(sdfPtr)),
          contactPointIndex_(contactPointIndex),
          clearance_(clearance),
          lowerLegKinematicsPtr_(lowerLegKinematics ? lowerLegKinematics->clone() : nullptr)
    {
    }

    FootCollisionConstraint::FootCollisionConstraint(const FootCollisionConstraint& rhs)
        : StateConstraint(ConstraintOrder::Linear),
          referenceManagerPtr_(rhs.referenceManagerPtr_),
          endEffectorKinematicsPtr_(rhs.endEffectorKinematicsPtr_->clone()),
          sdfPtr_(rhs.sdfPtr_),
          contactPointIndex_(rhs.contactPointIndex_),
          clearance_(rhs.clearance_),
          lowerLegKinematicsPtr_(rhs.lowerLegKinematicsPtr_ ? rhs.lowerLegKinematicsPtr_->clone() : nullptr)
    {
    }

    bool FootCollisionConstraint::isActive(scalar_t time) const
    {
        return lowerLegKinematicsPtr_ || footActive(time);
    }

    bool FootCollisionConstraint::footActive(scalar_t time) const
    {
        scalar_t offset = 0.05;
        auto contactFlags = referenceManagerPtr_->getContactFlags(time);
        auto contactFlagsFuture = referenceManagerPtr_->getContactFlags(time + 0.5 * offset);
        auto contactFlagsPast = referenceManagerPtr_->getContactFlags(time - offset);
        bool active = !contactFlags[contactPointIndex_] && !contactFlagsFuture[contactPointIndex_] && 
                    !contactFlagsPast[contactPointIndex_];
 
        return active;
    }

    VectorFunctionLinearApproximation FootCollisionConstraint::lowerLegApproximation(
        scalar_t time,const vector_t& state,bool derivatives) const
    {
        auto result=VectorFunctionLinearApproximation::Zero(2,state.size(),0);
        result.f.setConstant(1.0);
        const auto planner=referenceManagerPtr_->getSwingTrajectoryPlanner();
        const auto snapshot=planner->certificationTerrain();
        const auto swings=planner->executionSwings();
        if (!snapshot || !snapshot->terrain) return result;
        const auto& config=planner->getConfig().terrainQpConfig;
        double margin=config.shinClearanceMargin;
        double base=planner->getPositionConstraint(contactPointIndex_,time).z()-planner->getConfig().footRadius;
        if (swings) for (const auto& swing:(*swings)[contactPointIndex_]) {
            if (time<swing.start || time>=swing.end) continue;
            const double phase=(time-swing.start)/(swing.end-swing.start);
            const double s=std::clamp(2*std::min(phase,1-phase),0.0,1.0);
            margin*=s*s*s*(10+s*(-15+6*s));
            base=std::min(swing.reference.getPosition(swing.start).z(),
                          swing.reference.getPosition(swing.end).z());
            break;
        }
        const auto foot=endEffectorKinematicsPtr_->getPosition(state).front();
        const auto knee=lowerLegKinematicsPtr_->getPosition(state)[contactPointIndex_];
        const Eigen::Vector2d pad=Eigen::Vector2d::Constant(std::max(config.shinRadius,config.kneeRadius)+margin);
        std::vector<TerrainPrism> prisms;
        try {
            prisms=snapshot->terrain->getCollisionPrisms(
                foot.head<2>().cwiseMin(knee.head<2>())-pad,
                foot.head<2>().cwiseMax(knee.head<2>())+pad);
        } catch (const TerrainUnavailable&) { return result; }
        // Observed high obstacles in swing AND stance. Unknown coverage and whole-swing
        // certification remain the planner's responsibility. A legal floor
        // must not become an all-phase knee-envelope repulsion cost.
        prisms.erase(std::remove_if(prisms.begin(),prisms.end(),[&](const auto& p) {
            return !std::isfinite(p.height) || p.height<=base+.005;
        }),prisms.end());
        if (prisms.empty()) return result;
        const auto jf=derivatives ? endEffectorKinematicsPtr_->getPositionLinearApproximation(state).front().dfdx : matrix_t{};
        const auto jk=derivatives ? lowerLegKinematicsPtr_->getPositionLinearApproximation(state)[contactPointIndex_].dfdx : matrix_t{};
        result.f.setConstant(std::numeric_limits<double>::infinity());
        for (const auto& prism:prisms) for (int row=0;row<2;++row) {
            const auto proximity=signedLegProximity(prism,row==0 ? foot:knee,knee);
            const double gap=proximity.distance-(row==0 ? config.shinRadius:config.kneeRadius)-margin;
            if (gap>=result.f[row]) continue;
            result.f[row]=gap;
            if (!derivatives) continue;
            const double alpha=row==0 ? proximity.alpha:1.0;
            // Envelope theorem: the optimizer's closest-segment parameter
            // has zero first-order contribution to the minimum distance.
            result.dfdx.row(row)=proximity.normal.transpose()*((1-alpha)*jf+alpha*jk);
        }
        return result;
    }

    vector_t FootCollisionConstraint::getValue(scalar_t time, const vector_t& state,
                                               const PreComputation& /*preComp*/) const
    {
        vector_t value(getNumConstraints(time));
        
        
        // The MPC uses this value in its line search and the spatial gradient
        // below in its local model. Nearest-voxel values are locally constant,
        // so pairing them with a nonzero gradient gives an inconsistent model.
        value(0) = 1.0;
        if (footActive(time)) {
            const auto centre = endEffectorKinematicsPtr_->getPosition(state).front();
            value(0) = std::min(sdfPtr_->getContinuousDistanceModel(centre).distance - clearance_,
                corridorFootProximity(*referenceManagerPtr_->getSwingTrajectoryPlanner(),
                                      contactPointIndex_, time, centre).distance);
        }
        if (lowerLegKinematicsPtr_) value.tail(2)=lowerLegApproximation(time,state,false).f;
        return value;
    }

    VectorFunctionLinearApproximation FootCollisionConstraint::getLinearApproximation(
        scalar_t time, const vector_t& state,
        const PreComputation& /*preComp*/) const
    {
        
        VectorFunctionLinearApproximation approx = VectorFunctionLinearApproximation::Zero(getNumConstraints(time), state.size(), 0);
        approx.f[0]=1.0;
        if (footActive(time)) {
            const auto centre = endEffectorKinematicsPtr_->getPosition(state).front();
            const auto model=sdfPtr_->getContinuousDistanceModel(centre);
            approx.f[0]=model.distance-clearance_;
            vector3_t gradient = model.gradient;
            const auto corridor = corridorFootProximity(*referenceManagerPtr_->getSwingTrajectoryPlanner(),
                                                        contactPointIndex_, time, centre);
            if (corridor.distance < approx.f[0]) {
                approx.f[0] = corridor.distance;
                gradient = corridor.normal;
            }
            approx.dfdx.row(0)=gradient.transpose()*
                endEffectorKinematicsPtr_->getPositionLinearApproximation(state).front().dfdx;
        }
        if (lowerLegKinematicsPtr_) {
            const auto leg=lowerLegApproximation(time,state,true);
            approx.f.tail(2)=leg.f;approx.dfdx.bottomRows(2)=leg.dfdx;
        }
        
        return approx;
    }
} // namespace legged
