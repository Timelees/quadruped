//
// Created by biao on 3/21/25.
//

#include <utility>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <array>
#include <Eigen/QR>
#include <ocs2_core/misc/Lookup.h>
#include <ocs2_quadruped_controller/control/StairPhase.h>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include "ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedReferenceManager.h"

#include "ocs2_quadruped_controller/perceptive/synchronize/PlanarTerrainReceiver.h"

#include <rclcpp/rclcpp.hpp>

namespace ocs2::legged_robot
{
    namespace
    {
        scalar_t computeSwingPhaseProgressFromModeSchedule(const ModeSchedule& modeSchedule,
                                                           const feet_array_t<std::vector<bool>>& contactFlagStocks,
                                                           size_t leg, scalar_t time)
        {
            if (modeSchedule.eventTimes.empty() || modeSchedule.modeSequence.empty())
            {
                return scalar_t(-1.0);
            }

            if (leg >= contactFlagStocks.size())
            {
                return scalar_t(-1.0);
            }
            const auto& contactFlags = contactFlagStocks[leg];
            if (contactFlags.empty())
            {
                return scalar_t(-1.0);
            }

            const size_t phaseIndex = lookup::findIndexInTimeArray(modeSchedule.eventTimes, time);
            const size_t clampedIndex = std::min(phaseIndex, contactFlags.size() - 1);
            if (contactFlags[clampedIndex])
            {
                return scalar_t(-1.0);
            }

            // find swing start index (previous stance)
            int startIdx = -1;
            for (int i = static_cast<int>(clampedIndex) - 1; i >= 0; --i)
            {
                if (contactFlags[static_cast<size_t>(i)])
                {
                    startIdx = i;
                    break;
                }
            }
            // find swing final index (next stance)
            int finalIdx = static_cast<int>(contactFlags.size()) - 1;
            for (size_t i = clampedIndex + 1; i < contactFlags.size(); ++i)
            {
                if (contactFlags[i])
                {
                    finalIdx = static_cast<int>(i) - 1;
                    break;
                }
            }
            if (startIdx < 0)
            {
                return scalar_t(-1.0);
            }
            const int lastEvent = static_cast<int>(modeSchedule.eventTimes.size()) - 1;
            const int safeStart = std::min(std::max(startIdx, 0), lastEvent);
            const int safeFinal = std::min(std::max(finalIdx, 0), lastEvent);

            const scalar_t t0 = modeSchedule.eventTimes[static_cast<size_t>(safeStart)];
            const scalar_t t1_raw = modeSchedule.eventTimes[static_cast<size_t>(safeFinal)];
            const scalar_t t1 = (t1_raw > t0) ? t1_raw : (t0 + scalar_t(1e-3));

            const scalar_t alpha = (time - t0) / (t1 - t0);
            return std::min<scalar_t>(1.0, std::max<scalar_t>(0.0, alpha));
        }
    }

    
    
    
    namespace {
        constexpr double ikTolerance = 1e-3;
        // Clearance cuts use 1 mm differences and a 0.1 mm acceptance test.
        // Their geometry needs a converged pose, independently of the 1 mm
        // resolution used to search a vertical reachability section.
        constexpr double ikPositionTolerance = 1e-6;
        constexpr double ikJointStepTolerance = 1e-8;
        constexpr int maxIterations = 32;
        double trackingReserve(size_t leg, const vector_t& state, const CentroidalModelInfo& info,
                               const EndEffectorKinematics<scalar_t>& feet,
                               const EndEffectorKinematics<scalar_t>& knees, double radius) {
            const int first=state.size()-info.actuatedDofNum+3*leg;
            const auto foot=feet.getPositionLinearApproximation(state)[leg];
            const auto knee=knees.getPositionLinearApproximation(state)[leg];
            return lowerLegTrackingMargin(foot.dfdx.block<3,3>(0,first),
                                          knee.dfdx.block<3,3>(0,first),radius);
        }
        double legTerrainClearance(std::vector<TerrainPrism> prisms,const vector3_t& foot,
                                   const vector3_t& knee,double contactHeight,double ground,
                                   const SwingTrajectoryQpConfig& config, double trackingReserve) {
            // The observed-only planning query can contain no finite columns.
            // Its coverage flag is propagated separately; there is then no
            // known obstacle distance to constrain, and no geometric certificate.
            if (prisms.empty()) return std::numeric_limits<double>::infinity();
            for (auto& prism:prisms) if (std::isfinite(prism.height)) {
                // Carry the existing foot tracking tube through leg IK. A box
                // dilation encloses that local calf translation ball. Legal
                // support uses the existing contact transition, not a free-air
                // error ball centred on an intentionally touching foot.
                if (prism.height>ground+.005) {
                    prism.minXY.array()-=trackingReserve;
                    prism.maxXY.array()+=trackingReserve;
                    prism.height+=trackingReserve;
                }
                if (prism.height<=ground+.005 && std::abs(contactHeight-ground)<=.005) {
                    // Ground contact is legal. Reserve the existing 1 mm IK
                    // residual on the supporting surface only; raised obstacles
                    // keep the full calf enclosure and clearance margin. A foot
                    // below the local surface is penetration, not support.
                    prism.height=std::min(prism.height,foot.z()-config.shinRadius-ikTolerance);
                    continue;
                }
                // Release only the local support surface at contact. A taller
                // obstacle beside a grounded foot retains the calf margin.
                prism.height+=config.shinClearanceMargin*
                    std::clamp((std::max(contactHeight,prism.height)-ground)/0.04,0.0,1.0);
            }
            return std::min(capsuleTerrainClearance(prisms,foot,knee,config.shinRadius),
                            capsuleTerrainClearance(prisms,knee,knee,config.kneeRadius));
        }
    }
    PerceptiveLeggedReferenceManager::PerceptiveLeggedReferenceManager(CentroidalModelInfo info,
                                                                       std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                                       std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                                       std::shared_ptr<ConvexRegionSelector> convexRegionSelectorPtr,
                                                                       const EndEffectorKinematics<scalar_t>&
                                                                       endEffectorKinematics,
                                                                       scalar_t comHeight,
                                                                       FootPlacementRelaxationConfig footPlacementRelaxationConfig)
        : info_(std::move(info)),
          SwitchedModelReferenceManager(std::move(gaitSchedulePtr), std::move(swingTrajectoryPtr)),
          convexRegionSelectorPtr_(std::move(convexRegionSelectorPtr)),
          endEffectorKinematicsPtr_(endEffectorKinematics.clone()),
          comHeight_(comHeight),
          footPlacementRelaxationConfig_(std::move(footPlacementRelaxationConfig))
    {
    }

    void PerceptiveLeggedReferenceManager::preSolverRun(scalar_t initTime, scalar_t finalTime,
                                                       const vector_t& initState)
    {
        // ReferenceManager runs before solver synchronized modules. Commit terrain
        // here so footholds, swing references and collision costs use one snapshot.
        if (terrainReceiver_) {
            terrainReceiver_->preSolverRun(initTime, finalTime, initState, *this);
            swingTrajectoryPtr_->setMapTiming(terrainReceiver_->mapTiming(initTime));
            // Test-only map marker, committed with the revealed terrain. Maps
            // without this layer keep the configured production behavior.
            const auto& map=convexRegionSelectorPtr_->getPlanarTerrainPtr()->gridMap;
            if (map.exists("swing_update_release_test_only")) {
                const auto& release=map.get("swing_update_release_test_only");
                const bool released=release.allFinite() && release.minCoeff()>.5;
                if(released && !swingTrajectoryPtr_->isOnlineReplanningEnabled())
                    std::cerr<<"Swing reveal map committed controller_time="<<initTime
                             <<" map_stamp_ns="<<map.getTimestamp()<<'\n';
                swingTrajectoryPtr_->setOnlineReplanningReleased(released);
            }
        }
        SwitchedModelReferenceManager::preSolverRun(initTime, finalTime, initState);
    }

    void PerceptiveLeggedReferenceManager::modifyReferences(scalar_t initTime, scalar_t finalTime,
                                                            const vector_t& initState,
                                                            TargetTrajectories& targetTrajectories,
                                                            ModeSchedule& modeSchedule)
    {
        // 更新模式调度
        const auto timeHorizon = finalTime - initTime;
        modeSchedule = getGaitSchedule()->getModeSchedule(initTime - timeHorizon, finalTime + timeHorizon);



        if (terrainReceiver_ && terrainReceiver_->uphillActive() && handoff.extendNext(initTime, modeSchedule)) {
            getGaitSchedule()->setModeSchedule(modeSchedule);
            std::clog << "Stair handoff extended by 40 ms at " << initTime << '\n';
        }

        // The accepted swing owns its touchdown. Move only the next pair,
        // with enough lead for the asynchronous solve before its lift-off.
        auto& step = convexRegionSelectorPtr_->capture;
        const bool uphill = captureCom && terrainReceiver_ && terrainReceiver_->uphillActive();
        if (!uphill || initTime >= step.lift) step.lift = -1.;
        auto& times = modeSchedule.eventTimes;
        const auto& modes = modeSchedule.modeSequence;
        const size_t k = std::upper_bound(times.begin(), times.end(), initTime) - times.begin();
        const auto snapshot=swingTrajectoryPtr_->certificationTerrain();
        const auto collision=swingTrajectoryPtr_->getConfig().terrainQpConfig;
        const auto risk = balance ? balance->read() : StairBalance::Risk{};
        // Reserve one observed policy age plus 30 ms for jitter and admission.
        // A stale event must never modify another swing or a committed landing.
        const bool actionable = balance && collision.enableShinSweepConstraint && kneeKinematicsPtr_ &&
            snapshot && snapshot->terrain && k+1 < times.size() && risk.mode == modes[k] &&
            std::abs(risk.touchdown-times[k]) < 1e-6 && std::abs(initTime-risk.time) <= .05 &&
            times[k+1]-std::max(initTime,risk.time) > risk.age+.03;
        if (uphill && (!balance || actionable) && step.lift < 0. && k+3 < times.size() &&
            (modes[k] == LF_RH || modes[k] == RF_LH) && modes[k+1] == STANCE &&
            modes[k]+modes[k+2] == STANCE && modes[k+3] == STANCE && modes[k+4] == modes[k] &&
            std::abs(times[k+3]-times[k+2]-.12) < 1e-6 &&
            times[k+1]-initTime >= .18 && times[k+1]-initTime <= .30 &&
            !convexRegionSelectorPtr_->getMiddleTimes(0).empty()) {
            const size_t front = modes[k] == LF_RH ? 0 : 1;
            const size_t hind = 3-front;
            // Evaluate the pair we can still move, at its future load transfer.
            const double touchdown = times[k+2];
            const auto a = convexRegionSelectorPtr_->getProjection(front,touchdown+.01);
            const auto b = convexRegionSelectorPtr_->getProjection(hind,touchdown+.01);
            Eigen::Vector2d line = Eigen::Vector2d::Zero();
            if (a.regionPtr && b.regionPtr) line = (a.positionInWorld-b.positionInWorld).head<2>();
            const double yaw = centroidal_model::getBasePose(initState,info_)(3);
            const Eigen::Vector2d forward(std::cos(yaw),std::sin(yaw));
            const Eigen::Vector2d lateral(-forward.y(),forward.x());
            if (forward.dot(line) > .1) {
                const double tau = std::sqrt((actionable ? risk.height : comHeight_)/9.81);
                const bool extend = actionable && captureTiming && std::abs(times[k+1]-times[k]-.12)<1e-6;
                const double transferTime = times[k+3] + (extend ? .04 : 0.);
                const auto target = targetTrajectories.getDesiredState(transferTime);
                const Eigen::Vector2d vRef = centroidal_model::getNormalizedMomentum(target,info_).head<2>();
                const Eigen::Vector2d v = centroidal_model::getNormalizedMomentum(initState,info_).head<2>();
                // Predict commanded travel plus the measured divergent component.
                const Eigen::Vector2d cp = captureCom(initState).head<2>() +
                    (transferTime-initTime)*vRef + tau*v;
                const Eigen::Vector2d delta = cp-b.positionInWorld.head<2>();
                const double u = std::clamp(forward.dot(delta)/forward.dot(line),0.,1.);
                const double error = lateral.dot(delta-u*line);
                // Use the ramped command, not instantaneous body speed: slowing
                // on impact must not suppress a recovery already in progress.
                const double speed = forward.dot(vRef);
                const double gain = std::clamp((speed-.105)/.030,0.,1.);
                const double threshold = .045 + .035*(1.-gain);
                if (speed > .02 && (actionable || std::abs(error) > threshold)) {
                    step.lift = times[k+1];
                    step.touchdown = touchdown;
                    const double limit = .012*(1.+gain);
                    step.shift = lateral*std::clamp(.5*error,-limit,limit);
                    step.adjustmentBudget = 0.;
                    if (actionable) {
                        // Preserve a rear margin on the next diagonal. Use the
                        // new pair's line for lateral error (its slope changes sign).
                        const double available = times[k+1]-std::max(initTime,risk.time)-risk.age-.03;
                        const double budget = std::min(limit,.15*available);
                        step.predictedCapture = cp;
                        step.adjustmentBudget = budget;
                        const double retreat = std::clamp(.09-std::min(risk.rear,forward.dot(delta)),0.,budget);
                        step.shift = lateral*std::clamp(.5*error,-budget,budget) - forward*retreat;
                        if (step.shift.norm() > budget) step.shift *= budget/step.shift.norm();
                        // Extend the upcoming overlap once. The current touchdown
                        // stays fixed and all later phases move together.
                        if (extend) {
                            for (size_t j=k+1; j<times.size(); ++j) times[j]+=.04;
                            getGaitSchedule()->setModeSchedule(modeSchedule);
                            step.lift = times[k+1];
                            step.touchdown = times[k+2];
                        }
                        std::clog << "Dynamic support now=" << initTime << " rear=" << risk.rear
                                  << " lateral=" << risk.lateral << " pitch=" << risk.pitch
                                  << " roll=" << risk.roll << " share=" << risk.frontShare
                                  << " age=" << risk.age << " budget=" << budget
                                  << " shift=" << step.shift.transpose() << " lift=" << step.lift << '\n';
                    }
                    step.anchored.fill(false);
                    for (const size_t leg : {front,hind}) {
                        step.targets[leg] = leg==front ? a.positionInWorld : b.positionInWorld;
                        step.targets[leg].head<2>() += step.shift;
                        step.anchored[leg] = true;
                    }
                    // Give the incoming pair additional overlap only when the
                    // remaining error exceeds the speed-dependent margin.
                    const double delay = !actionable && captureTiming && std::abs(error)-step.shift.norm() > threshold-.010 ? .04 : 0.;
                    if (delay > 0.) {
                        for (size_t j=k+3; j<times.size(); ++j) times[j]+=delay;
                        getGaitSchedule()->setModeSchedule(modeSchedule);
                    }
                    std::ostringstream record;
                    record << "Capture plan now=" << initTime << " error=" << error
                              << " delay=" << (extend ? .04 : delay) << " lift=" << step.lift
                              << " transfer=" << times[k+3] << " speed=" << speed << " limit=" << limit << '\n';
                    std::clog << record.str();
                }
            }
        }

        // 生成新目标轨迹
        TargetTrajectories newTargetTrajectories;
        int nodeNum = 11;
        // TargetManager blends measured pitch toward the operator command. Testing
        // each intermediate pitch against zero disabled terrain alignment whenever
        // the measured body had any tilt. Use the terminal operator target instead.
        const bool followTerrainPitch = std::abs(
            centroidal_model::getBasePose(targetTrajectories.stateTrajectory.back(), info_)(4)) < 1e-6;
        const scalar_t initialPitch = centroidal_model::getBasePose(initState, info_)(4);
        // At a crest or toe, a fixed 60 cm gradient can straddle a
        // riser even after all feet have advanced onto the same level.
        // Only relax pitch when all four mapped foot patches agree.
        scalar_t levelSupport = 0.;
        if (followTerrainPitch && terrainReceiver_ && terrainReceiver_->stairTrackingEnabled()) {
            const auto& terrain = convexRegionSelectorPtr_->getPlanarTerrainPtr()->gridMap;
            if (terrain.exists("elevation")) {
                const auto feet = endEffectorKinematicsPtr_->getPosition(initState);
                scalar_t low = std::numeric_limits<scalar_t>::infinity(), high = -low;
                size_t valid = 0;
                for (const auto& foot : feet) {
                    const grid_map::Position p = foot.head<2>();
                    if (!terrain.isInside(p)) continue;
                    const scalar_t h = terrain.atPosition("elevation", p);
                    if (!std::isfinite(h)) continue;
                    low = std::min(low,h);
                    high = std::max(high,h);
                    ++valid;
                }
                if (valid == 4) levelSupport = std::clamp((.06-(high-low))/.04, 0., 1.);
            }
        }
        for (size_t i = 0; i < nodeNum; ++i)
        {
            scalar_t time = initTime + static_cast<double>(i) * timeHorizon / (nodeNum - 1);
            vector_t state = targetTrajectories.getDesiredState(time);
            vector_t input = targetTrajectories.getDesiredInput(time);

            const auto& map = convexRegionSelectorPtr_->getPlanarTerrainPtr()->gridMap;
            vector_t pos = centroidal_model::getBasePose(state, info_).head(3); // (x,y,z)

            // grid_map 的 atPosition() 越界会 throw std::out_of_range。
            const grid_map::Position pos2d(pos.x(), pos.y());
            if (!map.isInside(pos2d))
            {

                newTargetTrajectories.timeTrajectory.push_back(time);
                newTargetTrajectories.stateTrajectory.push_back(state);
                newTargetTrajectories.inputTrajectory.push_back(input);
                continue;
            }

            // Base Orientation 根据地形调整基座姿态和高度
            scalar_t step = 0.3;
            grid_map::Vector3 normalVector;
            auto safeAtPosition = [&](const grid_map::Position& p) -> scalar_t {
                if (!map.isInside(p)) return map.atPosition("smooth_planar", pos2d);
                return map.atPosition("smooth_planar", p);
            };
            normalVector(0) = (safeAtPosition(pos2d + grid_map::Position(-step, 0)) -
                               safeAtPosition(pos2d + grid_map::Position(step, 0))) / (2 * step);
            normalVector(1) = (safeAtPosition(pos2d + grid_map::Position(0, -step)) -
                               safeAtPosition(pos2d + grid_map::Position(0, step))) / (2 * step);
            normalVector(2) = 1;
            normalVector.normalize();
            matrix3_t R;
            scalar_t yaw = centroidal_model::getBasePose(state, info_)(3);
            R << cos(yaw), -sin(yaw), 0, // clang-format off
             sin(yaw), cos(yaw), 0,
             0, 0, 1;  // clang-format on
            vector_t v = R.transpose() * normalVector;
            auto basePose = centroidal_model::getBasePose(state, info_);
            // Stair gradients can request >0.3 rad while the two support
            // feet lie on different treads. Cap tilt to retain leg workspace.
            const scalar_t terrainPitch = std::clamp(std::atan2(v.x(), v.z()), scalar_t(-0.20), scalar_t(0.20));
            if (followTerrainPitch)
            {
                const scalar_t blend = std::min(scalar_t(1.0), (time - initTime) / scalar_t(0.3));
                // Fade toward the preview gradient farther into the horizon.
                const scalar_t near = std::max(0., 1. - (time-initTime)/timeHorizon);
                const scalar_t pitch = terrainPitch * (1. - .8*levelSupport*near);
                basePose(4) = initialPitch + blend * (pitch - initialPitch);
            }

            // Base Z Position
            basePose(2) = map.atPosition("smooth_planar", pos2d) + comHeight_ / cos(basePose(4));

            newTargetTrajectories.timeTrajectory.push_back(time);
            newTargetTrajectories.stateTrajectory.push_back(state);
            newTargetTrajectories.inputTrajectory.push_back(input);
        }
        targetTrajectories = newTargetTrajectories;

        // Footstep — 使用 ConvexRegionSelector（凸多边形生长）
        feet_array_t<vector3_t> acceptedTouchdowns;
        acceptedTouchdowns.fill(vector3_t::Constant(std::numeric_limits<scalar_t>::quiet_NaN()));
        const auto activeSwings = swingTrajectoryPtr_->activeExecutionSwings();
        if (activeSwings) {
            for (size_t leg = 0; leg < info_.numThreeDofContacts; ++leg)
                for (const auto& swing : (*activeSwings)[leg])
                    if (initTime >= swing.start && initTime < swing.end)
                        acceptedTouchdowns[leg] = swing.reference.getPosition(swing.end);
        }
        ConvexRegionSelector::FootholdFilter footholdFilter;
        if (collision.enableShinSweepConstraint && kneeKinematicsPtr_ && snapshot && snapshot->terrain) {
            footholdFilter=[this,initTime,initState,targetTrajectories,snapshot,collision,
                            captureTime=step.lift>initTime ? step.touchdown : -1.,
                            centers=feet_array_t<vector3_t>{},
                            cached=feet_array_t<std::vector<TerrainPrism>>{}]
                (size_t leg,double start,double end,const vector3_t& position) mutable {
                const auto middleState=swingNominalState(.5*(start+end),initTime,initState,targetTrajectories);
                const auto nominalFoot=endEffectorKinematicsPtr_->getPosition(middleState)[leg];
                // Check reach before the obstacle-free fast path. Otherwise a
                // distant polygon vertex escapes collision screening by being
                // far from every obstacle and becomes an unreachable touchdown.
                if ((position-nominalFoot).head<2>().norm()>.30) return false;
                const auto& terrain=*snapshot->terrain;
                if (cached[leg].empty() || (position-centers[leg]).head<2>().cwiseAbs().maxCoeff()>.10) {
                    centers[leg]=position;
                    const Eigen::Vector2d reach=Eigen::Vector2d::Constant(.34);
                    try { cached[leg]=terrain.getCollisionPrisms(position.head<2>()-reach,position.head<2>()+reach); }
                    catch (const TerrainUnavailable&) {
                        cached[leg].clear();
                        return !balance || std::abs(start-captureTime)>1e-6;
                    }
                    // This is an observed-obstacle foothold screen. Unknown
                    // regions still fail the independent swing certificate.
                    auto& prisms=cached[leg];
                    prisms.erase(std::remove_if(prisms.begin(),prisms.end(),
                        [](const auto& p){return !std::isfinite(p.height);}),prisms.end());
                }
                const auto& prisms=cached[leg];
                if (std::abs(start-captureTime)>1e-6 && std::none_of(prisms.begin(),prisms.end(),[&](const auto& p) {
                    return p.height>position.z()+collision.groundClearance;
                })) return true;
                for (double phase:{0.0,.5,1.0}) {
                    auto state=swingNominalState(start+phase*(end-start),initTime,initState,targetTrajectories);
                    auto desired=position;
                    desired.z()+=swingTrajectoryPtr_->getConfig().footRadius;
                    if (!solveSwingIk(leg,desired,state)) return false;
                    const double reserve=trackingReserve(leg,state,info_,*endEffectorKinematicsPtr_,
                        *kneeKinematicsPtr_,collision.trackingMargin);
                    if (!std::isfinite(reserve)) return false;
                    const double clearance=legTerrainClearance(prisms,endEffectorKinematicsPtr_->getPosition(state)[leg],
                        kneeKinematicsPtr_->getPosition(state)[leg],position.z(),position.z(),collision,reserve);
                    if (clearance<-1e-4) {
                        return false;
                    }
                }
                return true;
            };
        }
        convexRegionSelectorPtr_->update(modeSchedule, initTime, initState, targetTrajectories,
                                        &acceptedTouchdowns,footholdFilter);

        // Swing trajectory
        updateSwingTrajectoryPlanner(initTime, initState, modeSchedule, targetTrajectories);

        // Bias the body reference only. Moving the projected footholds with
        // the same offset would perpetuate the original phase error.
        if (!followTerrainPitch || !terrainReceiver_ || !terrainReceiver_->uphillActive() ||
            k >= modes.size()) return;
        const size_t next = k + (modes[k] == STANCE ? 0 : 1);
        if (next + 2 >= times.size() || next + 3 >= modes.size() || modes[next] != STANCE ||
            (modes[next+1] != LF_RH && modes[next+1] != RF_LH) || modes[next+2] != STANCE ||
            modes[next+1] + modes[next+3] != STANCE) return;

        const auto& map = convexRegionSelectorPtr_->getPlanarTerrainPtr()->gridMap;
        if (!map.exists("elevation")) return;
        const auto& target = targetTrajectories.stateTrajectory.back();
        const Eigen::Vector2d forward(std::cos(target(9)), std::sin(target(9)));
        const Eigen::Vector2d left(-forward.y(), forward.x());
        if (std::abs(left.dot(target.head<2>())) > .02 ||
            std::abs(std::remainder(target(9)-initState(9), 2.*M_PI)) > .15) return;
        const double speed = forward.dot(target.head<2>());
        const double lead = stairPhaseLead(times[next]-initTime, times[next+2]-times[next],
            speed, [&](double x, double y) -> double {
                const grid_map::Position p = initState.segment<2>(6) + x*forward + y*left;
                return map.isInside(p) ? map.atPosition("elevation", p) :
                    std::numeric_limits<double>::quiet_NaN();
            }, initialPitch);
        for (auto& state : targetTrajectories.stateTrajectory)
            state.segment<2>(6) += lead * forward;
    }

    void PerceptiveLeggedReferenceManager::updateSwingTrajectoryPlanner(scalar_t initTime, const vector_t& initState,
                                                                        ModeSchedule& modeSchedule,
                                                                        const TargetTrajectories& targets)
    {
        const auto contactFlagStocks = convexRegionSelectorPtr_->extractContactFlags(modeSchedule.modeSequence);
        feet_array_t<scalar_array_t> liftOffHeightSequence, touchDownHeightSequence;
        feet_array_t<std::vector<convex_plane_decomposition::PlanarTerrainProjection>> allProjections;

        for (size_t leg = 0; leg < info_.numThreeDofContacts; leg++)
        {
            size_t initIndex = lookup::findIndexInTimeArray(modeSchedule.eventTimes, initTime);

            auto projections = convexRegionSelectorPtr_->getProjections(leg);
            modifyProjections(initTime, initState, leg, initIndex, contactFlagStocks[leg], projections);

            scalar_array_t liftOffHeights, touchDownHeights;
            std::tie(liftOffHeights, touchDownHeights) = getHeights(contactFlagStocks[leg], projections);
            liftOffHeightSequence[leg] = liftOffHeights;
            touchDownHeightSequence[leg] = touchDownHeights;
            allProjections[leg] = projections;
            // std::cout << "\033[34m[ReferenceManager] Leg " << leg << " liftOffHeightSequence: ";
            // for (const auto& height : liftOffHeightSequence[leg]) {
            //     std::cout << height << " ";
            // }
            // std::cout << " touchDownHeightSequence: ";
            // for (const auto& height : touchDownHeightSequence[leg]) {
            //     std::cout << height << " ";
            // }
            // std::cout << " updated based on projections\033[0m\n";
        }

        if (swingTrajectoryPtr_->isTerrainPlanningEnabled())
        {
            const auto snapshot=swingTrajectoryPtr_->certificationTerrain();
            const auto collision=swingTrajectoryPtr_->getConfig().terrainQpConfig;
            if (collision.enableShinSweepConstraint && kneeKinematicsPtr_ && snapshot && snapshot->terrain) {
                swingTrajectoryPtr_->setLegClearance(
                    [this, targets, initState, initTime, snapshot, collision,
                     seeds=feet_array_t<vector_t>{}]
                    (size_t leg, double time, const Eigen::Vector3d& position) mutable -> LegClearanceResult {
                        auto state=swingNominalState(time,initTime,initState,targets);
                        const int first=state.size()-info_.actuatedDofNum+3*leg;
                        if (seeds[leg].size()==state.size())
                            state.segment<3>(first)=seeds[leg].segment<3>(first);
                        Eigen::Vector3d desired=position;
                        desired.z()+=swingTrajectoryPtr_->getConfig().footRadius;
                        if (!solveSwingIk(leg,desired,state)) return -std::numeric_limits<double>::infinity();
                        seeds[leg]=state;
                        const double reserve=trackingReserve(leg,state,info_,*endEffectorKinematicsPtr_,
                            *kneeKinematicsPtr_,collision.trackingMargin);
                        if (!std::isfinite(reserve)) return -std::numeric_limits<double>::infinity();
                        const auto knee=kneeKinematicsPtr_->getPosition(state)[leg];
                        const auto foot=endEffectorKinematicsPtr_->getPosition(state)[leg];
                        const Eigen::Vector2d pad=Eigen::Vector2d::Constant(
                            std::max(collision.shinRadius,collision.kneeRadius)+reserve);
                        const auto terrain=snapshot->terrain;
                        auto prisms=terrain->getCollisionPrisms(foot.head<2>().cwiseMin(knee.head<2>())-pad,
                                                            foot.head<2>().cwiseMax(knee.head<2>())+pad);
                        bool observed=true;
                        prisms.erase(std::remove_if(prisms.begin(),prisms.end(),[&](const auto& prism) {
                            if (std::isfinite(prism.height)) return false;
                            if (segmentTerrainProximity(prism,foot,knee).distance<=collision.shinRadius+reserve ||
                                segmentTerrainProximity(prism,knee,knee).distance<=collision.kneeRadius+reserve)
                                observed=false;
                            return true;
                        }),prisms.end());
                        double ground=-std::numeric_limits<double>::infinity();
                        try { ground=terrain->getHeight(position.x(),position.y()); }
                        catch (const TerrainUnavailable&) { observed=false; }
                        return {legTerrainClearance(std::move(prisms),foot,knee,position.z(),ground,collision,reserve),observed};
                    });
            }
            // Workspace logging for diagnostics
            static int workspaceLogCounter = 0;
            const bool shouldLog = (workspaceLogCounter++ % 10 == 0);  // Log every 10th call

            swingTrajectoryPtr_->setWorkspace([this, targets, initState, initTime, shouldLog](size_t leg, double time, const Eigen::Vector3d& position) {
                try {
                    auto bounds = swingHeightBounds(leg, swingNominalState(time, initTime, initState, targets), position);
                    if (shouldLog && leg == 0) {
                        std::cerr << "[Workspace] leg=" << leg << " t=" << time
                                  << " pos=(" << position.x() << "," << position.y() << "," << position.z() << ")"
                                  << " bounds=[" << bounds[0] << "," << bounds[1] << "]"
                                  << " range=" << (bounds[1] - bounds[0]) << '\n';
                    }
                    return bounds;
                } catch (const std::runtime_error& e) {
                    if (shouldLog && leg == 0) {
                        std::cerr << "[Workspace] IK failed: " << e.what() << '\n';
                    }
                    // Fail closed. Sampled IK is a heuristic screen, never a reachability certificate.
                    return Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
                }
            });
            const auto [liftOff3d, touchDown3d] = getSwingPositions3d(contactFlagStocks, allProjections);
            SwingTrajectoryPlanner::SwingFootState footPosition, footVelocity, footAcceleration;
            const auto measuredPositions = endEffectorKinematicsPtr_->getPosition(initState);
            const auto feedback = swingTrajectoryPtr_->footFeedback();
            const SwingTrajectoryPlanner::FootSample* sample=feedback.get();
            if (sample && sample->time>initTime) {
                sample=nullptr;
                for(auto it=feedback->history.rbegin();it!=feedback->history.rend();++it)
                    if(it->time<=initTime){sample=&*it;break;}
            }
            for (size_t leg = 0; leg < info_.numThreeDofContacts; ++leg) {
                footPosition[leg] = measuredPositions[leg];
                footPosition[leg].z() -= swingTrajectoryPtr_->getConfig().footRadius;
                footVelocity[leg] = Eigen::Vector3d::Constant(std::numeric_limits<scalar_t>::quiet_NaN());
                footAcceleration[leg] = footVelocity[leg];
                if (sample && initTime >= sample->time && initTime - sample->time <= 0.03) {
                    footVelocity[leg] = sample->velocity[leg] + (initTime-sample->time)*sample->acceleration[leg];
                    footAcceleration[leg] = sample->acceleration[leg];
                }
            }
            swingTrajectoryPtr_->updateTerrain(modeSchedule, liftOffHeightSequence, touchDownHeightSequence,
                                           liftOff3d, touchDown3d, initTime, targets.timeTrajectory.back(),
                                           footPosition, footVelocity, footAcceleration);
            swingTrajectoryPtr_->setWorkspace({});
            swingTrajectoryPtr_->setLegClearance({});
        }
        else
        {
            swingTrajectoryPtr_->update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, initTime);
        }
    }
    
    vector_t PerceptiveLeggedReferenceManager::swingNominalState(
        scalar_t time, scalar_t initTime, const vector_t& initState, const TargetTrajectories& targets) const
    {
        vector_t state = targets.getDesiredState(time);
        // Swing segments can end beyond the target horizon. getDesiredState()
        // clamps there; continue the commanded translation instead of checking
        // the landing foot against a body frozen before touchdown.
        state.segment<3>(6) += std::max(0.0, time - targets.timeTrajectory.back()) * state.head<3>();
        // Start the workspace at the measured body pose and approach the target
        // over the prediction horizon instead of jumping to its commanded height.
        const double progress = std::clamp((time - initTime) / (targets.timeTrajectory.back() - initTime), 0.0, 1.0);
        const vector_t initialTarget=targets.getDesiredState(initTime);
        Eigen::Matrix<scalar_t,6,1> poseError=initState.segment<6>(6)-initialTarget.segment<6>(6);
        for (int axis=3;axis<6;++axis)
            poseError[axis]=std::remainder(poseError[axis],2.0*M_PI);
        state.segment<6>(6)+=(1.0-progress)*poseError;
        return state;
    }

    bool PerceptiveLeggedReferenceManager::solveSwingIk(size_t leg, const vector3_t& desired, vector_t& state) const
    {
        const int firstJoint = state.size() - info_.actuatedDofNum + 3 * leg;
        const vector3_t lower = jointLower_.segment<3>(3 * leg);
        const vector3_t upper = jointUpper_.segment<3>(3 * leg);
        for (int iteration = 0; iteration < maxIterations; ++iteration) {
            const auto approximation = endEffectorKinematicsPtr_->getPositionLinearApproximation(state)[leg];
            const vector3_t error = desired - approximation.f;
            if (error.norm() < ikPositionTolerance) { return true; }
            const matrix3_t jacobian = approximation.dfdx.block<3, 3>(0, firstJoint);
            const vector3_t delta = jacobian.colPivHouseholderQr().solve(error);
            const vector3_t joints = state.segment<3>(firstJoint);
            double step = 1.0;
            while (step * delta.norm() > ikJointStepTolerance) {
                state.segment<3>(firstJoint) = (joints + step * delta).cwiseMax(lower).cwiseMin(upper);
                if ((desired - endEffectorKinematicsPtr_->getPosition(state)[leg]).squaredNorm() < error.squaredNorm()) { break; }
                step *= 0.5;
            }
            if (step * delta.norm() <= ikJointStepTolerance) {
                state.segment<3>(firstJoint) = joints;
                break;
            }
        }
        return (desired - endEffectorKinematicsPtr_->getPosition(state)[leg]).norm() < ikPositionTolerance;
    }

    // Vertical section of the IK branch reached from the nominal leg posture.
    // Bounds are in contact-surface coordinates, matching the height QP (foot center minus radius).
    Eigen::Vector2d PerceptiveLeggedReferenceManager::swingHeightBounds(
        size_t leg, const vector_t& nominalState, const Eigen::Vector3d& position) const
    {
        const Eigen::Vector2d xy = position.head<2>();
        const int firstJoint = nominalState.size() - info_.actuatedDofNum + 3 * leg;
        const vector3_t lower = jointLower_.segment<3>(3 * leg);
        const vector3_t upper = jointUpper_.segment<3>(3 * leg);
        const double radius = swingTrajectoryPtr_->getConfig().footRadius;
        const auto nominalPosition = endEffectorKinematicsPtr_->getPosition(nominalState)[leg];
        // Anchor the section to a reachable reference height before searching its
        // boundaries. If that height is unreachable, solve XY with height free.
        vector_t seedState = nominalState;
        seedState.segment<3>(firstJoint) = seedState.segment<3>(firstJoint).cwiseMax(lower).cwiseMin(upper);
        vector3_t desired = position;
        desired.z() += radius;
        const bool referenceReachable = solveSwingIk(leg, desired, seedState);
        if (!referenceReachable) { seedState = nominalState; }
        for (int iteration = 0; !referenceReachable && iteration < maxIterations; ++iteration) {
            const auto approximation = endEffectorKinematicsPtr_->getPositionLinearApproximation(seedState)[leg];
            const Eigen::Vector2d error = xy - approximation.f.head<2>();
            if (error.norm() < ikTolerance) { break; }
            const Eigen::Matrix<double, 2, 3> jacobian = approximation.dfdx.block<2, 3>(0, firstJoint);
            const vector3_t delta = jacobian.completeOrthogonalDecomposition().solve(error);
            seedState.segment<3>(firstJoint) = (seedState.segment<3>(firstJoint) + delta).cwiseMax(lower).cwiseMin(upper);
        }
        const vector3_t seedPosition = endEffectorKinematicsPtr_->getPosition(seedState)[leg];
        if ((seedPosition.head<2>() - xy).norm() >= ikTolerance) {
            throw std::runtime_error("Swing horizontal path IK failed: leg=" + std::to_string(leg) +
                                     " xy=" + std::to_string(xy.x()) + "," + std::to_string(xy.y()) +
                                     " residual=" + std::to_string((seedPosition.head<2>() - xy).norm()));
        }
        // This section represents joint reach only. Collision-free heights
        // need not be one connected interval; folding them into bisection can
        // select a high branch and force an unnecessary lift even on flat
        // terrain. The trajectory QP now adds capsule-clearance cuts directly.
        auto reachable = [&](double height, vector_t& state) {
            return solveSwingIk(leg,vector3_t(xy.x(),xy.y(),height+radius),state);
        };
        const double seed = seedPosition.z() - radius;
        const double span = 2.0 * (nominalPosition -
            centroidal_model::getBasePose(nominalState, info_).head<3>()).norm();
        Eigen::Vector2d bounds;
        for (int side = 0; side < 2; ++side) {
            double inside = seed;
            double outside = seed + (side == 0 ? -span : span);
            vector_t insideState = seedState;
            // guardrail: branch-local IK/collision section, not a continuous
            // body certificate. Independently recheck the solved trajectory.
            while (std::abs(outside - inside) > ikTolerance) {
                const double midpoint = 0.5 * (inside + outside);
                vector_t candidate = insideState;
                if (reachable(midpoint,candidate)) { inside=midpoint; insideState=std::move(candidate); }
                else { outside=midpoint; }
            }
            bounds[side] = inside;
        }
        return bounds;
    }

    // 根据当前状态和接触标志修正投影的高度
    void PerceptiveLeggedReferenceManager::modifyProjections(scalar_t initTime, const vector_t& initState, size_t leg,
                                                             size_t initIndex,
                                                             const std::vector<bool>& contactFlagStocks,
                                                             std::vector< convex_plane_decomposition::PlanarTerrainProjection>& projections)
    {
        if (contactFlagStocks[initIndex])
        {
            lastLiftoffPos_[leg] = endEffectorKinematicsPtr_->getPosition(initState)[leg];
            lastLiftoffPos_[leg].z() -= swingTrajectoryPtr_->getConfig().footRadius;
            for (int i = initIndex; i < projections.size(); ++i)
            {
                if (!contactFlagStocks[i])
                {
                    break;
                }
                projections[i].positionInWorld = lastLiftoffPos_[leg];
            }
            for (int i = initIndex; i >= 0; --i)
            {
                if (!contactFlagStocks[i])
                {
                    break;
                }
                projections[i].positionInWorld = lastLiftoffPos_[leg];
            }
        }
        if (initTime > convexRegionSelectorPtr_->getInitStandFinalTimes()[leg])
        {
            for (int i = initIndex; i >= 0; --i)
            {
                if (contactFlagStocks[i])
                {
                    projections[i].positionInWorld = lastLiftoffPos_[leg];
                }
                if (!contactFlagStocks[i] && !contactFlagStocks[i + 1])
                {
                    break;
                }
            }
        }
        //    for (int i = 0; i < numPhases; ++i) {
        //      if (leg == 1) std::cerr << std::setprecision(3) << projections[i].positionInWorld.z() << "\t";
        //    }
        //    std::cerr << std::endl;
    }

    std::pair<scalar_array_t, scalar_array_t> PerceptiveLeggedReferenceManager::getHeights(
        const std::vector<bool>& contactFlagStocks,
        const std::vector<convex_plane_decomposition::PlanarTerrainProjection>& projections)
    {
        scalar_array_t liftOffHeights, touchDownHeights;
        const size_t numPhases = projections.size();

        liftOffHeights.clear();
        liftOffHeights.resize(numPhases);
        touchDownHeights.clear();
        touchDownHeights.resize(numPhases);

        for (size_t i = 1; i < numPhases; ++i)
        {
            if (!contactFlagStocks[i])
            {
                liftOffHeights[i] = contactFlagStocks[i - 1]
                                        ? projections[i - 1].positionInWorld.z()
                                        : liftOffHeights[i - 1];
            }
        }
        for (int i = numPhases - 2; i >= 0; --i)
        {
            if (!contactFlagStocks[i])
            {
                touchDownHeights[i] = contactFlagStocks[i + 1]
                                          ? projections[i + 1].positionInWorld.z()
                                          : touchDownHeights[i + 1];
            }
        }

        return {liftOffHeights, touchDownHeights};
    }

    contact_flag_t PerceptiveLeggedReferenceManager::getFootPlacementFlags(scalar_t time) const
    {
        contact_flag_t flag;
        const auto contactFlagStocks = convexRegionSelectorPtr_->extractContactFlags(getModeSchedule().modeSequence);
        const auto finalTime = convexRegionSelectorPtr_->getInitStandFinalTimes();
        for (int i = 0; i < flag.size(); ++i)
        {
            const bool hasPolygon = convexRegionSelectorPtr_->getConvexPolygon(i, time).size() >= 3;    // 是否有有效的支撑多边形
            const bool isContact = getContactFlags(time)[i];                                            // 当前是否在接触相
            const scalar_t swingProgress = computeSwingPhaseProgressFromModeSchedule(
                getModeSchedule(), contactFlagStocks, static_cast<size_t>(i), time);
            const bool isLateSwing = swingProgress >= footPlacementRelaxationConfig_.swingActivationProgress;
            flag[i] = hasPolygon && time >= finalTime[i] && (isContact || isLateSwing);
        }
        return flag;
    }

    // 根据摆动相进度计算足端位置约束的松弛量，摆动初期松弛较大以增加可行域，接近着陆时逐渐收紧约束
    // hiw​(x,t)=Ai​⋅pWi​​(x)+bi​+s(t)⋅1≥0中的s()
    scalar_t PerceptiveLeggedReferenceManager::getFootPlacementRelaxation(size_t leg, scalar_t time) const
    {
        const auto contactFlagStocks = convexRegionSelectorPtr_->extractContactFlags(getModeSchedule().modeSequence);
        const scalar_t swingProgress = computeSwingPhaseProgressFromModeSchedule(
            getModeSchedule(), contactFlagStocks, leg, time);
        if (swingProgress < 0.0)
        {
            return 0.0;
        }

        const scalar_t remaining = std::max<scalar_t>(0.0, 1.0 - swingProgress);
         return footPlacementRelaxationConfig_.maxRelaxation *
             std::pow(remaining, footPlacementRelaxationConfig_.relaxationPower);
    }

    
    
    
    std::pair<feet_array_t<std::vector<Eigen::Vector3d>>, feet_array_t<std::vector<Eigen::Vector3d>>>
        PerceptiveLeggedReferenceManager::getSwingPositions3d(
            const feet_array_t<std::vector<bool>>& contactFlagStocks,
            const feet_array_t<std::vector<convex_plane_decomposition::PlanarTerrainProjection>>& allProjections) const
    {
        feet_array_t<std::vector<Eigen::Vector3d>> liftOff3d, touchDown3d;
        for (size_t leg = 0; leg < info_.numThreeDofContacts; leg++) {
            const auto& contacts = contactFlagStocks[leg];
            const auto& proj = allProjections[leg];
            const size_t numPhases = contacts.size();
            liftOff3d[leg].resize(numPhases, Eigen::Vector3d::Zero());
            touchDown3d[leg].resize(numPhases, Eigen::Vector3d::Zero());

            for (size_t i = 0; i < numPhases; ++i) {
                if (contacts[i]) continue;  // 仅处理摆动相

                bool foundLift = false, foundTouch = false;

                // 抬脚位置：向前搜索最近的接触相投影
                for (int k = static_cast<int>(i) - 1; k >= 0; --k) {
                    if (contacts[k]) {
                        liftOff3d[leg][i] = proj[k].positionInWorld;
                        foundLift = true;
                        break;
                    }
                }
                // 落脚位置：向后搜索最近的接触相投影
                for (size_t k = i + 1; k < numPhases; ++k) {
                    if (contacts[k]) {
                        touchDown3d[leg][i] = proj[k].positionInWorld;
                        foundTouch = true;
                        break;
                    }
                }

                // 边界情况：找不到抬脚/落脚位置时使用对端位置或上次已知位置
                if (!foundLift && foundTouch) {
                    // 没有之前的接触相：用上次已知的抬脚位置
                    liftOff3d[leg][i] = lastLiftoffPos_[leg];
                }
                if (!foundTouch && foundLift) {
                    // 没有之后的接触相：使用抬脚位置（原地踏步退化）
                    touchDown3d[leg][i] = liftOff3d[leg][i];
                }
                if (!foundLift && !foundTouch) {
                    // 两端均无接触相：使用上次已知位置
                    liftOff3d[leg][i] = lastLiftoffPos_[leg];
                    touchDown3d[leg][i] = lastLiftoffPos_[leg];
                }
            }
        }
        return {liftOff3d, touchDown3d};
    }

} // namespace legged
