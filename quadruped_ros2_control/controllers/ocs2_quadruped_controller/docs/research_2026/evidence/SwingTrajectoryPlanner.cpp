/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <iostream>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/Lookup.h>

#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

namespace ocs2::legged_robot {
    namespace {
        constexpr int kHeightSplineDegree = 5;
        constexpr int kSwingHeightControlPoints = 7;
        constexpr int kStanceHeightControlPoints = 6;

        BSpline createHeightBSpline(const Eigen::VectorXd& zControlPoints, scalar_t startTime, scalar_t finalTime) {
            BSpline spline(kHeightSplineDegree);
            const Eigen::VectorXd zero = Eigen::VectorXd::Zero(zControlPoints.size());
            spline.setControlPoints(zero, zero, zControlPoints);
            spline.setKnots(spline.generateKnots(static_cast<int>(zControlPoints.size()), startTime, finalTime, 0));
            return spline;
        }

    } // namespace

    BSpline createSwingHeightBSpline(scalar_t swingStartTime, scalar_t swingFinalTime,
                                         scalar_t liftOffHeight, scalar_t liftOffVelocity,
                                         scalar_t midHeight,
                                         scalar_t touchDownHeight, scalar_t touchDownVelocity) {
            const scalar_t midTime = 0.5 * (swingStartTime + swingFinalTime);
            const scalar_t degree = static_cast<scalar_t>(kHeightSplineDegree);
            const scalar_t halfDuration = midTime - swingStartTime;
            const scalar_t fullDuration = swingFinalTime - swingStartTime;
            const scalar_t liftOffAcceleration = 0.0;
            const scalar_t touchDownAcceleration = 0.0;

            Eigen::VectorXd zControlPoints(kSwingHeightControlPoints);
            zControlPoints[0] = liftOffHeight;
            zControlPoints[1] = zControlPoints[0] + liftOffVelocity * halfDuration / degree;
            zControlPoints[2] = zControlPoints[1] +
                                fullDuration * (liftOffVelocity + liftOffAcceleration * halfDuration / 4.0) / degree;
            zControlPoints[3] = midHeight;
            zControlPoints[6] = touchDownHeight;
            zControlPoints[5] = zControlPoints[6] - touchDownVelocity * halfDuration / degree;
            zControlPoints[4] = zControlPoints[5] -
                                fullDuration * (touchDownVelocity - touchDownAcceleration * halfDuration / 4.0) / degree;

            BSpline spline = createHeightBSpline(zControlPoints, swingStartTime, swingFinalTime);

            Eigen::VectorXd midTimeVector(1);
            midTimeVector[0] = midTime;
            const Eigen::MatrixXd midBasis = spline.generateSplineBasis(midTimeVector);
            const int midControlPointIndex = kSwingHeightControlPoints / 2;
            const scalar_t middleBasisWeight = midBasis(0, midControlPointIndex);
            if (std::abs(middleBasisWeight) > 1e-12) {
                scalar_t constrainedMidHeight = midHeight;
                for (Eigen::Index i = 0; i < zControlPoints.size(); ++i) {
                    if (i != midControlPointIndex) {
                        constrainedMidHeight -= midBasis(0, i) * zControlPoints[i];
                    }
                }
                zControlPoints[midControlPointIndex] = constrainedMidHeight / middleBasisWeight;
                spline = createHeightBSpline(zControlPoints, swingStartTime, swingFinalTime);
            }

            return spline;
        }

    namespace {
        // Reuse the last policy's complete swing once lift-off has occurred. The
        // per-phase stock covers every swing in the horizon, so a later swing
        // cannot overwrite the executing swing's cache.
        const BSpline* executingSwing(const std::vector<BSpline>& previous,
                                     scalar_t start, scalar_t end, scalar_t initTime) {
            if (initTime < start || initTime >= end) { return nullptr; }
            for (const auto& spline : previous) {
                const auto& knots = spline.getKnots();
                if (knots.size() && knots[0] <= initTime &&
                    std::abs(knots[knots.size() - 1] - end) < 1e-9) {
                    return &spline;
                }
            }
            return nullptr;
        }

        BSpline createStanceHeightBSpline(scalar_t height) {
            return createHeightBSpline(Eigen::VectorXd::Constant(kStanceHeightControlPoints, height), 0.0, 1.0);
        }

        bool clearLegReference(const SwingTrajectoryPlanner::LegClearance& clearance,size_t leg,
                               const BSpline& curve,double start,double end,int intervals) {
            if (!clearance) return true;
            try {
                for (int i=0;i<=intervals;++i) {
                    const double time=start+(end-start)*i/intervals;
                    const auto sample=clearance(leg,time,curve.getPosition(time));
                    if (!sample.observed || !std::isfinite(sample.distance) || sample.distance < -1e-4) return false;
                }
            } catch (const std::runtime_error&) { return false; }
            return true;
        }

    } // namespace

    SwingTrajectoryPlanner::SwingTrajectoryPlanner(Config config, size_t numFeet) : config_(config),
        numFeet_(numFeet), replanner_(config_.replanConfig) {
    }

    void SwingTrajectoryPlanner::setTerrainInterface(std::shared_ptr<TerrainInterface> terrainInterface) {
        terrainInterface_ = terrainInterface;  // Store for adaptive swing height
        auto qpConfig = config_.terrainQpConfig;
        qpConfig.footRadius = config_.footRadius;
        swingTrajectoryQpOptimizer_ = std::make_shared<SwingTrajectoryQpOptimizer>(
            std::move(qpConfig), std::move(terrainInterface));
    }

    void SwingTrajectoryPlanner::setMapTiming(TerrainMapTiming timing) {
        mapTiming_ = timing;
        if (terrainInterface_) {
            auto terrain = terrainInterface_->snapshot();
            if (terrain) {
                std::atomic_store(&certificationTerrain_, std::make_shared<const TerrainSnapshot>(
                    TerrainSnapshot{std::move(terrain), timing}));
            }
        }
    }

    TerrainSafetyCorridor SwingTrajectoryPlanner::certifyReference(const BSpline& reference,
            double start, double end, double after, const TerrainSnapshot& map) const {
        TerrainSafetyCorridor invalid;
        if (!map.terrain || !std::isfinite(map.timing.stamp) || end <= start || after >= end || end > map.timing.validUntil) {
            invalid.failureReason = "Missing or expired terrain snapshot";
            return invalid;
        }
        const auto derivative = swingDerivativeBounds(reference);
        const auto& bounds = config_.terrainQpConfig;
        if (!derivative.allFinite() || derivative.row(0).maxCoeff() > bounds.maxVelocity+1e-7 ||
            derivative.row(1).maxCoeff() > bounds.maxAcceleration+1e-7 ||
            derivative.row(2).maxCoeff() > bounds.maxJerk+1e-7) {
            invalid.failureReason = "Total trajectory derivative bound";
            return invalid;
        }
        const double origin = reference.getKnots()[0];
        if (origin >= end) return invalid;
        auto normalized = reference;
        normalized.setKnots(((reference.getKnots().array()-origin)/(end-origin)).matrix());
        auto config = bounds.corridorConfig;
        config.contactPhase = 0.0;
        const double upper = 1.0-bounds.corridorConfig.contactPhase;
        const double lower = std::max(bounds.corridorConfig.contactPhase,
            std::min((after-start)/(end-start), upper-1e-9));
        const double localLower = std::max(0.0, (start+lower*(end-start)-origin)/(end-origin));
        const double localUpper = (start+upper*(end-start)-origin)/(end-origin);
        if (localUpper <= localLower) return invalid;
        auto corridor = buildTerrainSafetyCorridor(*map.terrain, normalized, config,
            bounds.subdivisionsPerSpan, HullBasis::Minvo, map.timing, end, localLower, localUpper);
        if (!corridor.valid) return corridor;
        std::vector<CorridorPolytope> remaining;
        for (auto cell : corridor.cells) {
            cell.start = std::max(lower, (origin-start+cell.start*(end-origin))/(end-start));
            cell.end = std::min(upper, (origin-start+cell.end*(end-origin))/(end-start));
            if (cell.end > cell.start+1e-12) remaining.push_back(std::move(cell));
        }
        corridor.cells = std::move(remaining);
        corridor.start = lower;
        corridor.end = upper;
        corridor = SwingOnlineReplanner::remapCorridor(reference, corridor, start, end);
        if (corridor.valid) {
            const auto rows = corridorControlPointConstraints(corridor);
            const auto controls = reference.getControlPoints();
            vector_t q(controls.size()); q << controls.col(0),controls.col(1),controls.col(2);
            corridor.valid = (rows.A*q-rows.b).maxCoeff() <= 1e-9;
            if (!corridor.valid) corridor.failureReason = "Final reference leaves planning corridor";
        }
        if (corridor.valid && config_.safetyFilterConfig.enabled) {
            buildLandingCorridor(corridor, *map.terrain, reference, bounds.corridorConfig,
                start, end, config_.safetyFilterConfig.landingPositionWindow);
        }
        return corridor;
    }

    SwingTrajectoryPlanner::ActivationCheck SwingTrajectoryPlanner::checkActivation(
            const ExecutionSwing& swing, const ExecutionSwing* previous, double now, double period,
            const Eigen::Vector3d& position, const Eigen::Vector3d& velocity, const TerrainSnapshot& map) const {
        ActivationCheck result;
        const auto reject = [&](const char* reason) { result.reason=reason; return result; };
        const double activation = swing.reference.getKnots()[0];
        result.delay = now-activation;
        if (!std::isfinite(now) || !position.allFinite() || !velocity.allFinite() ||
            now < activation || now >= swing.end || result.delay > config_.replanConfig.maxActivationDelay)
            return reject("activation_age");
        if (!previous || std::abs(previous->start-swing.start)>1e-8 || std::abs(previous->end-swing.end)>1e-8 ||
            (previous->reference.getPosition(swing.end)-swing.reference.getPosition(swing.end)).norm()>1e-8 ||
            (previous->reference.getVelocity(swing.end)-swing.reference.getVelocity(swing.end)).norm()>1e-7 ||
            (previous->reference.getAcceleration(swing.end)-swing.reference.getAcceleration(swing.end)).norm()>1e-6)
            return reject("terminal_changed");
        const Eigen::Vector3d desired = swing.reference.getPosition(now) +
            config_.footRadius*Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d dp = position-desired, dv = velocity-swing.reference.getVelocity(now);
        result.positionError = dp.norm(); result.velocityError = dv.norm();
        if (result.positionError > config_.replanConfig.maxPositionDeviation ||
            result.velocityError > config_.replanConfig.maxVelocityDeviation)
            return reject("activation_state");
        result.corridor = certifyReference(swing.reference, swing.start, swing.end, now, map);
        if (!result.corridor.valid) return reject("activation_geometry");
        // The tracking corridor covers only the noncontact interval. A changed
        // descent must also clear every obstacle all the way to fixed touchdown.
        if (SwingCollisionCertifier(map.terrain, config_.terrainQpConfig.collisionCheck)
                .check(swing.reference, config_.footRadius).status != CollisionStatus::ProvenSafe)
            return reject("activation_full_geometry");
        try {
            const auto target = swing.reference.getPosition(swing.end);
            if (std::abs(map.terrain->getHeight(target.x(),target.y())-target.z()) >
                config_.terrainQpConfig.landingPositionWindow) return reject("activation_target");
        } catch (const TerrainUnavailable&) { return reject("activation_target"); }
        if (config_.safetyFilterConfig.enabled &&
            (now-swing.start)/(swing.end-swing.start)>=result.corridor.start) {
            SwingSafetyFilter::FootState state;
            state.position=position; state.velocity=velocity;
            state.positionError=dp; state.velocityError=dv;
            state.referenceAcceleration=swing.reference.getAcceleration(now);
            state.reference=&swing.reference; state.referenceTime=now;
            const auto control = SwingSafetyFilter(config_.safetyFilterConfig).filter(result.corridor,
                state, state.referenceAcceleration, (now-swing.start)/(swing.end-swing.start),period,swing.end-now);
            if (!control.active()) return reject(("activation_control_"+std::to_string(static_cast<int>(control.status))).c_str());
        }
        result.accepted=true; result.reason="accepted";
        return result;
    }

    bool hasRetimedSwingProgress(const BSpline& reference) {
        const auto& knots=reference.getKnots();
        if (!knots.size()) return false;
        const double start=knots[0],end=knots[knots.size()-1];
        const auto first=reference.getPosition(start),last=reference.getPosition(end);
        if (std::abs(first.z()-last.z())>.02) return false;
        for (double phase:{.25,.5,.75}) {
            const double s=phase*phase*phase*(10.+phase*(-15.+6.*phase));
            if ((reference.getPosition(start+phase*(end-start))-first-s*(last-first)).head<2>().norm()>.001)
                return true;
        }
        return false;
    }

    bool SwingTrajectoryPlanner::tracksSwingProgress(size_t leg, scalar_t time) const {
        if (!config_.useTerrainPlanning || feetHeightTrajectories_[leg].empty()) return false;
        const auto index=lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg],time);
        return hasRetimedSwingProgress(feetHeightTrajectories_[leg][index]);
    }

    vector3_t SwingTrajectoryPlanner::getVelocityConstraint(size_t leg, scalar_t time) const {
        const auto index = lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg], time);
        return feetHeightTrajectories_[leg][index].getVelocity(time);
    }

    vector3_t SwingTrajectoryPlanner::getPositionConstraint(size_t leg, scalar_t time) const {
        const auto index = lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg], time);
        vector3_t position = feetHeightTrajectories_[leg][index].getPosition(time);
        position.z() += config_.footRadius;
        return position;
    }

    scalar_t SwingTrajectoryPlanner::getZvelocityConstraint(size_t leg, scalar_t time) const {
        return getVelocityConstraint(leg, time).z();
    }

    scalar_t SwingTrajectoryPlanner::getZpositionConstraint(size_t leg, scalar_t time) const {
        const auto index = lookup::findIndexInTimeArray(feetHeightTrajectoriesEvents_[leg], time);
        return feetHeightTrajectories_[leg][index].getPosition(time).z();
    }

    void SwingTrajectoryPlanner::update(const ModeSchedule &modeSchedule, scalar_t terrainHeight) {
        const scalar_array_t terrainHeightSequence(modeSchedule.modeSequence.size(), terrainHeight);
        feet_array_t<scalar_array_t> liftOffHeightSequence;
        liftOffHeightSequence.fill(terrainHeightSequence);
        feet_array_t<scalar_array_t> touchDownHeightSequence;
        touchDownHeightSequence.fill(terrainHeightSequence);
        update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence);
    }


    void SwingTrajectoryPlanner::update(const ModeSchedule &modeSchedule,
                                        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
                                        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
                                        scalar_t initTime) {
        scalar_array_t heightSequence(modeSchedule.modeSequence.size());
        feet_array_t<scalar_array_t> maxHeightSequence;
        for (size_t j = 0; j < numFeet_; j++) {
            for (int p = 0; p < modeSchedule.modeSequence.size(); ++p) {
                heightSequence[p] = std::max(liftOffHeightSequence[j][p], touchDownHeightSequence[j][p]);
            }
            maxHeightSequence[j] = heightSequence;
        }
        update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence, initTime);
    }


    void SwingTrajectoryPlanner::update(const ModeSchedule &modeSchedule,
                                        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
                                        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
                                        const feet_array_t<scalar_array_t> &maxHeightSequence,
                                        scalar_t initTime) {
        const auto &modeSequence = modeSchedule.modeSequence;
        const auto &eventTimes = modeSchedule.eventTimes;

        const auto eesContactFlagStocks = extractContactFlags(modeSequence);

        feet_array_t<std::vector<int> > startTimesIndices;
        feet_array_t<std::vector<int> > finalTimesIndices;
        for (size_t leg = 0; leg < numFeet_; leg++) {
            std::tie(startTimesIndices[leg], finalTimesIndices[leg]) =
                    updateFootSchedule(eesContactFlagStocks[leg]);
        }

        const auto activeSwings = std::atomic_load(&activeExecutionSwings_);
        for (size_t j = 0; j < numFeet_; j++) {
            const auto previous = std::move(feetHeightTrajectories_[j]);
            feetHeightTrajectories_[j].clear();
            feetHeightTrajectories_[j].reserve(modeSequence.size());
            for (int p = 0; p < modeSequence.size(); ++p) {
                if (!eesContactFlagStocks[j][p]) {
                    // for a swing leg
                    const int swingStartIndex = startTimesIndices[j][p];
                    const int swingFinalIndex = finalTimesIndices[j][p];
                    checkThatIndicesAreValid(j, p, swingStartIndex, swingFinalIndex, modeSequence);

                    const scalar_t swingStartTime = eventTimes[swingStartIndex];
                    const scalar_t swingFinalTime = eventTimes[swingFinalIndex];
                    const BSpline* frozen = nullptr;
                    // A policy solved just before lift-off may arrive after it.
                    // Commit imminent swings over the existing delivery budget
                    // so that delivery cannot replace their terminal state.
                    if (activeSwings && initTime + config_.replanConfig.maxActivationDelay >= swingStartTime &&
                        initTime < swingFinalTime) {
                        for (const auto& swing : (*activeSwings)[j]) {
                            if (std::abs(swing.start-swingStartTime)<1e-8 && std::abs(swing.end-swingFinalTime)<1e-8) {
                                frozen = &swing.reference;
                                break;
                            }
                        }
                    }
                    if (!frozen) frozen = executingSwing(previous, swingStartTime, swingFinalTime, initTime);
                    if (frozen) {
                        feetHeightTrajectories_[j].push_back(*frozen);
                        continue;
                    }

                    const scalar_t scaling = swingTrajectoryScaling(swingStartTime, swingFinalTime,
                                                                    config_.swingTimeScale);

                    const scalar_t midHeight = maxHeightSequence[j][p] + scaling * config_.swingHeight;
                    feetHeightTrajectories_[j].push_back(createSwingHeightBSpline(
                        swingStartTime, swingFinalTime,
                        liftOffHeightSequence[j][p], scaling * config_.liftOffVelocity,
                        midHeight,
                        touchDownHeightSequence[j][p], scaling * config_.touchDownVelocity));
                } else {
                    // for a stance leg
                    feetHeightTrajectories_[j].push_back(createStanceHeightBSpline(liftOffHeightSequence[j][p]));
                }
            }
            feetHeightTrajectoriesEvents_[j] = eventTimes;
        }
    }

    void SwingTrajectoryPlanner::updateTerrain(
        const ModeSchedule &modeSchedule,
        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &liftOffPositionSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &touchDownPositionSequence,
        scalar_t initTime, scalar_t finalTime) {
        SwingFootState empty;
        empty.fill(Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
        updateTerrain(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, liftOffPositionSequence,
                      touchDownPositionSequence, initTime, finalTime, empty, empty, empty);
    }

    void SwingTrajectoryPlanner::updateTerrain(
        const ModeSchedule &modeSchedule,
        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &liftOffPositionSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &touchDownPositionSequence,
        scalar_t initTime, scalar_t finalTime,
        const SwingFootState &footPosition, const SwingFootState &footVelocity,
        const SwingFootState &footAcceleration) {
        scalar_array_t heightSequence(modeSchedule.modeSequence.size());
        feet_array_t<scalar_array_t> maxHeightSequence;
        for (size_t j = 0; j < numFeet_; j++) {
            for (int p = 0; p < modeSchedule.modeSequence.size(); ++p) {
                heightSequence[p] = std::max(liftOffHeightSequence[j][p], touchDownHeightSequence[j][p]);
            }
            maxHeightSequence[j] = heightSequence;
        }
        updateTerrain(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence,
                      liftOffPositionSequence, touchDownPositionSequence, initTime, finalTime, footPosition,
                      footVelocity, footAcceleration);
    }

    void SwingTrajectoryPlanner::updateTerrain(
        const ModeSchedule &modeSchedule,
        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
        const feet_array_t<scalar_array_t> &maxHeightSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &liftOffPositionSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &touchDownPositionSequence,
        scalar_t initTime, scalar_t finalTime) {
        SwingFootState empty;
        empty.fill(Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
        updateTerrain(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence,
                      liftOffPositionSequence, touchDownPositionSequence, initTime, finalTime, empty, empty,
                      empty);
    }

    void SwingTrajectoryPlanner::updateTerrain(
        const ModeSchedule &modeSchedule,
        const feet_array_t<scalar_array_t> &liftOffHeightSequence,
        const feet_array_t<scalar_array_t> &touchDownHeightSequence,
        const feet_array_t<scalar_array_t> &maxHeightSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &liftOffPositionSequence,
        const feet_array_t<std::vector<Eigen::Vector3d>> &touchDownPositionSequence,
        scalar_t initTime, scalar_t finalTime,
        const SwingFootState &footPosition, const SwingFootState &footVelocity,
        const SwingFootState &footAcceleration) {
        if (!config_.useTerrainPlanning) {
            update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence, maxHeightSequence, initTime);
            return;
        }
        if (!swingTrajectoryQpOptimizer_) {
            throw std::logic_error("Swing terrain-QP is enabled without a terrain interface.");
        }

        const auto &modeSequence = modeSchedule.modeSequence;
        const auto &eventTimes = modeSchedule.eventTimes;
        const auto eesContactFlagStocks = extractContactFlags(modeSequence);

        feet_array_t<std::vector<int> > startTimesIndices;
        feet_array_t<std::vector<int> > finalTimesIndices;
        for (size_t leg = 0; leg < numFeet_; leg++) {
            std::tie(startTimesIndices[leg], finalTimesIndices[leg]) =
                    updateFootSchedule(eesContactFlagStocks[leg]);
        }

        const auto activeSwings = std::atomic_load(&activeExecutionSwings_);
        for (size_t j = 0; j < numFeet_; j++) {
            const auto previous = std::move(feetHeightTrajectories_[j]);
            feetHeightTrajectories_[j].clear();
            feetHeightTrajectories_[j].reserve(modeSequence.size());
            const auto previousCorridors = std::move(terrainCorridors_[j]);
            const auto previousStarts = std::move(terrainCorridorStarts_[j]);
            const auto previousEnds = std::move(terrainCorridorEnds_[j]);
            terrainCorridors_[j].clear();
            terrainCorridorStarts_[j].clear();
            terrainCorridorEnds_[j].clear();
            for (int p = 0; p < modeSequence.size(); ++p) {
                // 同一次更新中，连续非接触模式属于同一完整摆动段，只求解一次。
                if (p > 0 && !eesContactFlagStocks[j][p] && !eesContactFlagStocks[j][p - 1]) {
                    feetHeightTrajectories_[j].push_back(feetHeightTrajectories_[j].back());
                    continue;
                }
                if (!eesContactFlagStocks[j][p]) {
                    const int swingStartIndex = startTimesIndices[j][p];
                    const int swingFinalIndex = finalTimesIndices[j][p];
                    checkThatIndicesAreValid(j, p, swingStartIndex, swingFinalIndex, modeSequence);

                    const scalar_t swingStartTime = eventTimes[swingStartIndex];
                    const scalar_t swingFinalTime = eventTimes[swingFinalIndex];
                    const BSpline* frozen = nullptr;
                    if (activeSwings && initTime + config_.replanConfig.maxActivationDelay >= swingStartTime &&
                        initTime < swingFinalTime) {
                        for (const auto& swing : (*activeSwings)[j]) {
                            // An uncertified future continuation is still a
                            // planning failure, not a touchdown commitment.
                            // Once airborne the ordinary admission gate owns
                            // every replacement, including terminal equality.
                            if (initTime<swingStartTime && !swing.corridor.valid) continue;
                            if (std::abs(swing.start-swingStartTime)<1e-8 && std::abs(swing.end-swingFinalTime)<1e-8) {
                                frozen = &swing.reference;
                                break;
                            }
                        }
                    }
                    if (!frozen) frozen = executingSwing(previous, swingStartTime, swingFinalTime, initTime);
                    if (frozen) {
                        for (size_t i = 0; i < previousCorridors.size(); ++i) {
                            if (std::abs(previousStarts[i] - swingStartTime) < 1e-8 &&
                                std::abs(previousEnds[i] - swingFinalTime) < 1e-8) {
                                terrainCorridors_[j].push_back(previousCorridors[i]);
                                terrainCorridorStarts_[j].push_back(swingStartTime);
                                terrainCorridorEnds_[j].push_back(swingFinalTime);
                                break;
                            }
                        }
                        if (!terrainCorridorEnds_[j].empty() && terrainCorridorEnds_[j].back()==swingFinalTime) {
                            terrainCorridors_[j].back() = certifyReference(*frozen, swingStartTime, swingFinalTime,
                                initTime, TerrainSnapshot{terrainInterface_, mapTiming_});
                            auto& corridor=terrainCorridors_[j].back();
                            // A new foot-only certificate must not bypass calf
                            // screening when the body prediction or map changes.
                            // guardrail: bounded sampled check on the remaining
                            // motion; admitted replacements still use 41 points.
                            if (corridor.valid && !clearLegReference(legClearance_,j,*frozen,
                                std::max(initTime,swingStartTime),swingFinalTime,8)) {
                                corridor.valid=false;
                                corridor.failureReason="Executing calf collision or unavailable IK/terrain.";
                            }
                        }
                        // Section 4.4: the executing swing may be replaced by a
                        // state-corrected candidate when the admission check passes.
                        feetHeightTrajectories_[j].push_back(
                            replanExecutingSwing(j, *frozen, swingStartTime, swingFinalTime, initTime,
                                                 footPosition, footVelocity, footAcceleration));
                        continue;
                    }
                    const scalar_t scaling = swingTrajectoryScaling(swingStartTime, swingFinalTime,
                                                                    config_.swingTimeScale);
                    // Adaptive swing height. The reference must already clear the
                    // obstacle by more than the executor can lose: the QP's terrain
                    // row over a bar asks for crest + (groundClearance +
                    // trackingMargin) at the foot centre, and measured tracking
                    // error eats into whatever is left. On an 8 cm bar the old
                    // crest + 3 cm rule left ~1 mm of true margin (crest reads
                    // 0.0986 on the smoothed map, so 0.1286 was required against a
                    // 0.130 reference peak), which any WBC lag turns into a
                    // collision. Target the same bound the QP uses, plus an
                    // execution allowance, so the profile the QP is asked to
                    // certify is not already on the constraint surface.
                    scalar_t adaptiveSwingHeight = config_.swingHeight;
                    bool raisedObstacle=false;
                    if (terrainInterface_ && swingFinalTime >= initTime && swingStartTime <= finalTime) {
                        const Eigen::Vector3d& liftOffPos = liftOffPositionSequence[j].at(p);
                        const Eigen::Vector3d& touchDownPos = touchDownPositionSequence[j].at(p);
                        double maxTerrainHeight = -std::numeric_limits<double>::infinity();
                        if (std::abs(liftOffPos.z()-touchDownPos.z())<=.02) {
                            // Use the same observed columns as the crossing QP.
                            // An unavailable interpolated height must not turn a
                            // known thin bar into a low nominal/fallback arc.
                            try {
                                maxTerrainHeight=highestObservedTerrainAlongSegment(
                                    *terrainInterface_,liftOffPos,touchDownPos).z();
                            } catch (const TerrainUnavailable&) {}
                        } else {
                            // Preserve the established riser height guide.
                            for (int sample=0;sample<=10;++sample) {
                                const double s=.1+.08*sample;
                                const auto point=((1.-s)*liftOffPos+s*touchDownPos).eval();
                                try {
                                    maxTerrainHeight=std::max(maxTerrainHeight,
                                        terrainInterface_->getHeight(point.x(),point.y()));
                                } catch (const TerrainUnavailable&) {}
                            }
                        }
                        const double baseHeight = maxHeightSequence[j][p];
                        raisedObstacle=maxTerrainHeight>
                            std::min(liftOffHeightSequence[j][p],touchDownHeightSequence[j][p])+0.045;
                        // Foot-centre height that clears the obstacle's crest:
                        // crest + foot sphere radius is the geometric contact
                        // point, then the QP corridor (clearance + tracking
                        // margin) and an execution allowance the WBC needs to
                        // absorb its own tracking lag.
                        const double executionAllowance = 0.02;
                        // Match the raised-obstacle corridor: physical sphere,
                        // tracking ball and geometric gap. Ground arc clearance
                        // is already supplied by the nominal swing height; it is
                        // not an additional layer of thickness on top of a bar.
                        const bool crossing=std::abs(liftOffPos.z()-touchDownPos.z())<=.02;
                        const double clearance=crossing ? config_.terrainQpConfig.corridorConfig.geometricClearance :
                            config_.terrainQpConfig.groundClearance;
                        const double targetPeak = maxTerrainHeight +
                            clearance + config_.terrainQpConfig.trackingMargin + executionAllowance;
                        if (targetPeak > baseHeight + adaptiveSwingHeight) {
                            adaptiveSwingHeight = targetPeak - baseHeight;
                            // Cap the lift so a corrupted map cell cannot ask for a
                            // stride the leg cannot track. Increased from 0.16m to
                            // 0.22m to allow crossing 12-14cm obstacles.
                            adaptiveSwingHeight = std::min(adaptiveSwingHeight, 0.22);
                        }
                    }
                    scalar_t midHeight = maxHeightSequence[j][p] + scaling * adaptiveSwingHeight;
                    double referenceCeiling=std::numeric_limits<double>::infinity();
                    if (workspace_ && (raisedObstacle ||
                        std::abs(liftOffHeightSequence[j][p]-touchDownHeightSequence[j][p])>.02)) {
                        Eigen::Vector3d midpoint=.5*(liftOffPositionSequence[j].at(p)+touchDownPositionSequence[j].at(p));
                        midpoint.z()=midHeight;
                        const auto bounds=workspace_(j,.5*(swingStartTime+swingFinalTime),midpoint);
                        if (bounds.allFinite() && bounds[0]<=bounds[1]) {
                            referenceCeiling=bounds[1];
                            midHeight=std::clamp(midHeight,bounds[0],bounds[1]);
                        }
                    }
                    BSpline referenceSpline = createSwingHeightBSpline(
                        swingStartTime, swingFinalTime,
                        liftOffHeightSequence[j][p], 0.0,
                        midHeight,
                        touchDownHeightSequence[j][p], 0.0);

                    // Terrain mode tracks XYZ, including when the QP is unavailable.
                    // Insert the midpoint knot into the quintic smoothstep's Bezier
                    // controls [0,0,0,1,1,1]: [0,0,0,1/2,1,1,1]. Preserve the
                    // nominal Z controls and its endpoint derivatives exactly.
                    const Eigen::Vector3d& liftOffPosition = liftOffPositionSequence[j].at(p);
                    const Eigen::Vector3d& touchDownPosition = touchDownPositionSequence[j].at(p);
                    const Eigen::VectorXd progress =
                        (Eigen::VectorXd(kSwingHeightControlPoints) << 0, 0, 0, 0.5, 1, 1, 1).finished();
                    Eigen::MatrixXd referenceControls = referenceSpline.getControlPoints();
                    // Unequal contact heights move the apex away from mid-swing.
                    // Bound the curve's Bernstein envelope, not its free B-spline
                    // control (whose height is greater than the actual apex).
                    if (std::isfinite(referenceCeiling)) {
                        double upper=referenceControls(3,2);
                        for (const auto& span:extractPolynomialSegments(referenceSpline)) {
                            std::vector<PolynomialSegment> pieces{span};
                            for (int split=0;split<3;++split) {
                                std::vector<PolynomialSegment> halves;
                                for (const auto& piece:pieces) {
                                    auto pair=piece.bisect();
                                    halves.push_back(std::move(pair.first));
                                    halves.push_back(std::move(pair.second));
                                }
                                pieces=std::move(halves);
                            }
                            for (const auto& piece:pieces) for (int row=0;row<piece.bezierMap.rows();++row) {
                                const double weight=piece.bezierMap(row,3);
                                if (weight<=1e-12) continue;
                                const double other=piece.bezierMap.row(row).dot(referenceControls.col(2))-
                                    weight*referenceControls(3,2);
                                upper=std::min(upper,(referenceCeiling-other)/weight);
                            }
                        }
                        referenceControls(3,2)=upper;
                    }
                    referenceSpline.setControlPoints(
                        Eigen::VectorXd::Constant(kSwingHeightControlPoints, liftOffPosition.x()) +
                            progress * (touchDownPosition.x() - liftOffPosition.x()),
                        Eigen::VectorXd::Constant(kSwingHeightControlPoints, liftOffPosition.y()) +
                            progress * (touchDownPosition.y() - liftOffPosition.y()),
                        referenceControls.col(2));

                    if (swingFinalTime < initTime || swingStartTime > finalTime) {
                        // OCS2 keeps padding modes outside the policy horizon. They need no QP.
                        feetHeightTrajectories_[j].push_back(referenceSpline);
                        continue;
                    }
                    Eigen::Vector3d liftOff = liftOffPositionSequence[j].at(static_cast<size_t>(p));
                    Eigen::Vector3d touchDown = touchDownPositionSequence[j].at(static_cast<size_t>(p));
                    liftOff.z() = liftOffHeightSequence[j][p];
                    touchDown.z() = touchDownHeightSequence[j][p];
                    BSpline seed = referenceSpline;
                    if (raisedObstacle && initTime < swingStartTime && std::abs(liftOff.z()-touchDown.z())<=.02) {
                        for (const auto& old : previous) {
                            const auto& knots=old.getKnots();
                            if (!knots.size() || std::abs(knots[0]-swingStartTime)>1e-8 ||
                                std::abs(knots[knots.size()-1]-swingFinalTime)>1e-8 ||
                                old.getControlPoints().rows()<=kSwingHeightControlPoints) continue;
                            const Eigen::Vector3d first=liftOff-old.getPosition(swingStartTime);
                            const Eigen::Vector3d last=touchDown-old.getPosition(swingFinalTime);
                            if (std::max(first.norm(),last.norm())>config_.terrainQpConfig.maxCorrection) continue;
                            const Eigen::Vector2d oldStep=(old.getPosition(swingFinalTime)-
                                old.getPosition(swingStartTime)).head<2>();
                            const Eigen::Vector2d newStep=(touchDown-liftOff).head<2>();
                            // A crossing changed into a short approach step is
                            // a different motion. Its old peak/timing is not a
                            // suitable reference, even within the QP correction
                            // budget. Also respect the current IK apex ceiling.
                            if (oldStep.dot(newStep)<=0. ||
                                std::max(first.head<2>().norm(),last.head<2>().norm())>
                                    std::min(oldStep.norm(),newStep.norm()) ||
                                old.getPosition(.5*(swingStartTime+swingFinalTime)).z()+
                                    .5*(first.z()+last.z())>referenceCeiling+1e-7) continue;
                            // Preserve the discovered internal timing between MPC
                            // updates. Future contacts remain free: deform the
                            // endpoint controls, then revalidate on the current
                            // map/body preview with the ordinary QP below.
                            auto controls=old.getControlPoints();
                            const int degree=old.getDegree();
                            for (int i=0;i<controls.rows();++i) {
                                double phase=(knots.segment(i+1,degree).mean()-swingStartTime)/
                                    (swingFinalTime-swingStartTime);
                                phase=std::clamp(phase,0.,1.);
                                const double blend=i<3 ? 0. : (i>=controls.rows()-3 ? 1. :
                                    phase*phase*phase*(10.+phase*(-15.+6.*phase)));
                                controls.row(i)+=((1.-blend)*first+blend*last).transpose();
                            }
                            seed=old;
                            seed.setControlPoints(controls.col(0),controls.col(1),controls.col(2));
                            break;
                        }
                    }
                    const auto optimizationStart = std::chrono::steady_clock::now();
                    const auto optimize=[&](const BSpline& seed) {
                        return swingTrajectoryQpOptimizer_->optimizeSwingTrajectory(
                        seed, swingStartTime, swingFinalTime, liftOff, touchDown,
                        workspace_ ? SwingTrajectoryQpOptimizer::HeightBounds([&, j](double t, const Eigen::Vector3d& position) {
                            return workspace_(j, t, position);
                        }) : SwingTrajectoryQpOptimizer::HeightBounds{}, mapTiming_,
                        legClearance_ ? SwingTrajectoryQpOptimizer::CollisionClearance(
                            [&, j](double t, const Eigen::Vector3d& p) { return legClearance_(j,t,p); }) :
                            SwingTrajectoryQpOptimizer::CollisionClearance{});
                    };
                    auto optimized=optimize(seed);
                    auto footFeasibleFallback=optimized.footFeasibleFallback;
                    // Joint progress already searches lift/transfer timing.
                    // A second fixed-XY template repeats that nonlinear solve
                    // and can exhaust the MPC horizon before policy delivery.

                    if (config_.terrainQpConfig.verbose) {
                        std::cerr << "Swing planning ms=" << std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - optimizationStart).count()
                                  << " corridor_cells=" << optimized.corridor.cells.size()
                                  << " corridor_certified=" << optimized.corridorCertified
                                  << " corridor_max_violation=" << optimized.corridorMaxViolation
                                  << " map_to_touchdown=" << optimized.corridor.mapToTouchdown
                                  << " map_height_margin=" << optimized.corridor.mapHeightMargin << '\n';
                    }
                    // Keep the corridor with the swing window it was built for. The QP may run
                    // for several future swings in one call; the execution-layer
                    // filter needs the one the foot is actually inside.
                    terrainCorridors_[j].push_back(optimized.corridor);
                    if (config_.safetyFilterConfig.enabled && optimized.valid() && optimized.corridorCertified) {
                        buildLandingCorridor(terrainCorridors_[j].back(), *terrainInterface_, *optimized.bspline,
                            config_.terrainQpConfig.corridorConfig, swingStartTime, swingFinalTime,
                            config_.safetyFilterConfig.landingPositionWindow);
                    }
                    if (!optimized.corridorCertified || !std::isfinite(mapTiming_.stamp))
                        terrainCorridors_[j].back().valid = false;
                    terrainCorridorStarts_[j].push_back(swingStartTime);
                    terrainCorridorEnds_[j].push_back(swingFinalTime);
                    if (!optimized.valid()) {
                        // guardrail: QP infeasible or output certification failed.
                        // Retain a foot-feasible QP curve when whole-leg checks
                        // fail; only use the original seed when that QP failed.
                        // This continuation has no whole-leg safety certificate.
                        if (config_.terrainQpConfig.verbose) {
                            std::cerr << "Swing terrain-QP fallback for leg " << j
                                      << " at " << std::to_string(initTime) << " in ["
                                      << std::to_string(swingStartTime) << ", "
                                      << std::to_string(swingFinalTime) << "].\n";
                        }
                        // On a genuine crossing, keep the hard foot-QP result
                        // even if partial map coverage cannot supply a second
                        // nominal collision witness. Adjacent terrain retains
                        // the ordinary arc when that arc is physically clear.
                        const BSpline* continuation=footFeasibleFallback && raisedObstacle ?
                            footFeasibleFallback.get():&referenceSpline;
                        if (footFeasibleFallback) for (int sample=1;sample<40;++sample) {
                            const double phase=sample/40.;
                            const double t=swingStartTime+(swingFinalTime-swingStartTime)*phase;
                            const double s=2*std::min(phase,1-phase);
                            const double envelope=s*s*s*(10+s*(-15+6*s));
                            const double radius=config_.footRadius+config_.terrainQpConfig.trackingMargin*envelope;
                            Eigen::Vector3d centre=referenceSpline.getPosition(t);
                            centre.z()+=config_.footRadius;
                            const auto pad=Eigen::Vector2d::Constant(radius).eval();
                            try {
                                auto prisms=terrainInterface_->getCollisionPrisms(centre.head<2>()-pad,centre.head<2>()+pad);
                                prisms.erase(std::remove_if(prisms.begin(),prisms.end(),
                                    [](const auto& prism) { return !std::isfinite(prism.height); }),prisms.end());
                                // Match the foot QP's C2 treatment of a measured
                                // support/map residual; it is not a raised bar.
                                const auto& support=phase<=.5 ? liftOffPosition:touchDownPosition;
                                for (auto& prism:prisms) {
                                    const double distance=(prism.minXY-support.head<2>())
                                        .cwiseMax(support.head<2>()-prism.maxXY).cwiseMax(0.0).norm();
                                    if (distance<=config_.footRadius && std::abs(prism.height-support.z())<=.005)
                                        prism.height-=std::max(0.0,prism.height-support.z())*(1-envelope);
                                }
                                // All queried columns can be unobserved. Then
                                // there is no known collision witness to test;
                                // the separate certificate still rejects unknown.
                                if (!prisms.empty() &&
                                    capsuleTerrainClearance(prisms,centre,centre,radius)<-1e-4) {
                                    continuation=footFeasibleFallback.get();
                                    break;
                                }
                            } catch (const TerrainUnavailable&) {
                                // Unknown is never certified. This check only
                                // replaces a seed with a known collision witness.
                            }
                        }
                        const BSpline& fallback=*continuation;
                        feetHeightTrajectories_[j].push_back(fallback);
                        terrainCorridors_[j].back() = certifyReference(fallback,
                            swingStartTime, swingFinalTime, swingStartTime,
                            TerrainSnapshot{terrainInterface_, mapTiming_});
                        if (terrainCorridors_[j].back().valid) {
                            // A foot-only hull certificate must not promote a
                            // fallback whose calf geometry was rejected.
                            if (!clearLegReference(legClearance_,j,fallback,swingStartTime,swingFinalTime,40)) {
                                terrainCorridors_[j].back().valid=false;
                                terrainCorridors_[j].back().failureReason="Fallback calf collision or unavailable IK/terrain.";
                            }
                        }
                        if (config_.terrainQpConfig.verbose) {
                            std::cerr << "Swing fallback certified=" << terrainCorridors_[j].back().valid
                                      << " reason=" << terrainCorridors_[j].back().failureReason << '\n';
                        }
                    } else {
                        feetHeightTrajectories_[j].push_back(*optimized.bspline);

                    }
                } else {
                    feetHeightTrajectories_[j].push_back(createStanceHeightBSpline(liftOffHeightSequence[j][p]));
                }
            }
            feetHeightTrajectoriesEvents_[j] = eventTimes;
        }
        auto snapshot = std::make_shared<ExecutionSwings>();
        for (size_t leg = 0; leg < numFeet_; ++leg) {
            for (size_t i = 0; i < terrainCorridors_[leg].size(); ++i) {
                const double end = terrainCorridorEnds_[leg][i];
                for (const auto& spline : feetHeightTrajectories_[leg]) {
                    const auto& knots = spline.getKnots();
                    if (knots.size() && std::abs(knots[knots.size()-1] - end) < 1e-8) {
                        (*snapshot)[leg].push_back({spline, terrainCorridors_[leg][i],
                            terrainCorridorStarts_[leg][i], end});
                        break;
                    }
                }
            }
        }
        std::atomic_store(&executionSwings_, std::shared_ptr<const ExecutionSwings>(std::move(snapshot)));
    }


    // Section 4.4 / Algorithm 1 steps 2-4 for one executing swing. Returns the
    // reference to execute: the state-corrected candidate when every admission
    // condition holds, otherwise the unchanged previous reference.
    BSpline SwingTrajectoryPlanner::replanExecutingSwing(
        size_t leg, const BSpline &executing, scalar_t swingStartTime, scalar_t swingFinalTime,
        scalar_t initTime, const SwingFootState &footPosition, const SwingFootState &footVelocity,
        const SwingFootState &footAcceleration) {
        const auto& cfg = replanner_.config();
        const auto replanStart = std::chrono::steady_clock::now();
        if (!cfg.enabled || !config_.terrainQpConfig.safetyCorridorEnabled ||
            swingFinalTime - initTime < cfg.minRemainingTime || initTime < executing.getKnots()[0]) return executing;
        double rejectedEnd = rejectedSwingEnd_[leg].load(std::memory_order_relaxed);
        if (std::abs(rejectedEnd-swingFinalTime)<1e-8) {
            // Recover one MPC solution on the actually accepted reference, then
            // permit bounded retries. Freezing until touchdown suppresses new
            // terrain evidence arriving after an unrelated activation veto.
            rejectedSwingEnd_[leg].compare_exchange_strong(rejectedEnd,
                -std::numeric_limits<double>::infinity(), std::memory_order_relaxed);
            pendingActivation_[leg] = INFINITY;
            return executing;
        }
        const double phase = (initTime - swingStartTime) / (swingFinalTime - swingStartTime);
        const double contactPhase = config_.terrainQpConfig.corridorConfig.contactPhase;
        // Planning can start after lift-off. The certificate below still covers
        // only the configured noncontact interval; waiting for that interval to
        // begin needlessly consumes the time available to clear a new obstacle.
        if (phase >= 1.0 - contactPhase) return executing;
        if (std::abs(pendingEnd_[leg] - swingFinalTime) > 1e-8) pendingActivation_[leg] = INFINITY;
        // WBC handles tracking. Replan when the executing reference loses its
        // certificate on the synchronized map, rather than for tracking noise.
        // A pending activation must still be checked against the fresh state.
        if (!std::isfinite(pendingActivation_[leg])) {
            for (size_t i=0;i<terrainCorridors_[leg].size();++i)
                if (std::abs(terrainCorridorStarts_[leg][i]-swingStartTime)<1e-8 &&
                    std::abs(terrainCorridorEnds_[leg][i]-swingFinalTime)<1e-8 && terrainCorridors_[leg][i].valid)
                    return executing;
        }
        const bool activating = std::isfinite(pendingActivation_[leg]) && initTime >= pendingActivation_[leg];
        if (!activating && (std::isfinite(pendingActivation_[leg]) ||
                           initTime - lastReplanTime_[leg] < cfg.updateInterval)) return executing;
        lastReplanTime_[leg] = initTime;
        if (config_.directReplacementTestOnly) {
            // Deliberately solve from the original lift-off boundaries. This
            // comparison changes an executing reference without state splicing.
            // It is opt-in test code and never claims activation safety.
            if (std::abs(executing.getKnots()[0]-swingStartTime)>1e-8) return executing;
            auto result = swingTrajectoryQpOptimizer_->optimizeSwingTrajectory(executing, swingStartTime, swingFinalTime,
                executing.getPosition(swingStartTime), executing.getPosition(swingFinalTime));
            if (!result.valid()) return executing;
            std::cerr << "Swing direct candidate leg=" << leg << " now=" << initTime
                      << " reference_jump=" << (result.bspline->getPosition(initTime)-executing.getPosition(initTime)).norm() << '\n';
            return *result.bspline;
        }
        if (!footPosition[leg].allFinite() || !footVelocity[leg].allFinite() || !footAcceleration[leg].allFinite()) {
            if (activating) {
                replanner_.recordRejection(SwingReplanOutcome::RejectedActivation);
                pendingActivation_[leg] = INFINITY;
            }
            return executing;
        }
        // Timestamp-gated, allocated WBC acceleration; missing feedback rejects the update.
        const Eigen::Vector3d acceleration = footAcceleration[leg];
        // Always re-read the synchronized terrain snapshot. An executing swing's
        // previous map certificate must not silently become a new-map certificate.
        const double delay = activating ? 0.0 : cfg.activationDelay;
        const double activation = initTime + delay;
        auto corridor = replanner_.buildStateMatchedCorridor(*terrainInterface_, executing,
            config_.terrainQpConfig.corridorConfig, config_.terrainQpConfig.subdivisionsPerSpan,
            mapTiming_, swingStartTime, activation, swingFinalTime,
            footPosition[leg] + delay*footVelocity[leg] + 0.5*delay*delay*acceleration,
            footVelocity[leg] + delay*acceleration, acceleration);
        // Current map must still support the ORIGINAL touchdown target. Do not
        // silently redirect it to the latest foothold selector's target.
        if (corridor.valid) {
            try {
                const auto terminal = executing.getPosition(swingFinalTime);
                if (std::abs(terrainInterface_->getHeight(terminal.x(), terminal.y())-terminal.z()) > 0.025) {
                    replanner_.recordRejection(SwingReplanOutcome::RejectedTerminal);
                    pendingActivation_[leg] = INFINITY;
                    return executing;
                }
            } catch (const TerrainUnavailable&) {
                replanner_.recordRejection(SwingReplanOutcome::RejectedTerminal);
                pendingActivation_[leg] = INFINITY;
                return executing;
            }
        }
        auto predictionConfig = cfg;
        // Eq. (34), including input/model mismatch in disturbanceBound.
        predictionConfig.positionUncertainty += delay * cfg.velocityUncertainty +
                                                0.5 * cfg.disturbanceBound * delay * delay;
        predictionConfig.velocityUncertainty += cfg.disturbanceBound * delay;
        SwingReplanDecision decision;
        const SwingTrajectoryQpOptimizer::HeightBounds heightBounds=workspace_ ?
            SwingTrajectoryQpOptimizer::HeightBounds([&,leg](double t,const Eigen::Vector3d& point) {
                return workspace_(leg,t,point);
            }) : SwingTrajectoryQpOptimizer::HeightBounds{};
        if (delay > 0.0) {
            SwingOnlineReplanner prediction(predictionConfig);
            decision = prediction.admit(executing, corridor, swingStartTime, activation, swingFinalTime,
                footPosition[leg] + delay * footVelocity[leg] + 0.5 * delay * delay * acceleration,
                footVelocity[leg] + delay * acceleration, acceleration, heightBounds);
            if (decision.admitted()) {
                pendingActivation_[leg] = activation;
                pendingEnd_[leg] = swingFinalTime;
                return executing;
            }
            pendingActivation_[leg] = INFINITY;
            replanner_.recordRejection(decision.outcome);
        } else {
            pendingActivation_[leg] = INFINITY;
            decision = replanner_.admit(executing, corridor, swingStartTime, initTime, swingFinalTime,
                                       footPosition[leg], footVelocity[leg], acceleration, heightBounds);
        }
        if (decision.admitted() && config_.safetyFilterConfig.enabled && phase>=contactPhase) {
            const auto& filterConfig = config_.safetyFilterConfig;
            SwingSafetyFilter::FootState state;
            state.position = footPosition[leg] + config_.footRadius * Eigen::Vector3d::UnitZ();
            state.velocity = footVelocity[leg];
            state.referenceAcceleration = decision.candidate.getAcceleration(initTime);
            // x_d matches the measured activation state by construction. Check
            // initial HOCBF and combined rows using the configured input box.
            const auto control = SwingSafetyFilter(filterConfig).filter(corridor, state,
                state.referenceAcceleration, phase, filterConfig.maxPeriod);
            if (!control.active() || (filterConfig.tubeEnabled && control.tubeStatus != SafetyFilterStatus::Solved)) {
                decision.outcome = SwingReplanOutcome::RejectedControl;
                decision.reason = control.status == SafetyFilterStatus::InvalidState ?
                    "HOCBF or tube initial state invalid" : "initial joint filter rows infeasible";
                replanner_.revokeAdmission(decision.outcome);
            }
        }
        if (decision.admitted() && !clearLegReference(legClearance_,leg,decision.candidate,
                                                     activation,swingFinalTime,40)) {
            decision.outcome=SwingReplanOutcome::RejectedCandidate;
            decision.reason="candidate calf collision or unavailable IK/terrain";
            replanner_.revokeAdmission(decision.outcome);
        }
        if (decision.admitted() && workspace_) {
            // The existing workspace API is sampled IK; do not label it a hull certificate.
            for (int i = 0; i <= 20; ++i) {
                const double t = initTime + (swingFinalTime - initTime) * i / 20.0;
                const auto point = decision.candidate.getPosition(t);
                const auto bounds = workspace_(leg, t, point);
                if (!bounds.allFinite() || point.z() < bounds[0] - 1e-8 || point.z() > bounds[1] + 1e-8) {
                    decision.outcome = SwingReplanOutcome::RejectedCandidate;
                    decision.reason = "candidate outside IK workspace";
                    replanner_.revokeAdmission(decision.outcome);
                    break;
                }
            }
        }
        if (decision.admitted() &&
            SwingCollisionCertifier(terrainInterface_, config_.terrainQpConfig.collisionCheck)
                .check(decision.candidate, config_.footRadius).status != CollisionStatus::ProvenSafe) {
            decision.outcome = SwingReplanOutcome::RejectedCandidate;
            decision.reason = "complete remaining curve not collision-certified";
            replanner_.revokeAdmission(decision.outcome);
        }
        if (config_.terrainQpConfig.verbose) {
            std::cerr << "Swing replan leg=" << leg << " activation=" << initTime
                      << " remaining=" << swingFinalTime - initTime
                      << " position_delta=" << (footPosition[leg] - executing.getPosition(initTime)).norm()
                      << " outcome=" << static_cast<int>(decision.outcome) << " reason=" << decision.reason
                      << " replan_ms=" << std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - replanStart).count()
                      << " stats=" << replanner_.stats().json() << '\n';
        }
        if (!decision.admitted()) return executing;
        // Store only a certificate whose maps belong to the accepted knot space.
        if (!terrainCorridorEnds_[leg].empty() && terrainCorridorEnds_[leg].back() == swingFinalTime) {
            auto& committed = terrainCorridors_[leg].back();
            committed = SwingOnlineReplanner::remapCorridor(
                decision.candidate, corridor, swingStartTime, swingFinalTime);
            if (config_.safetyFilterConfig.enabled) {
                buildLandingCorridor(committed, *terrainInterface_, decision.candidate,
                    config_.terrainQpConfig.corridorConfig, swingStartTime, swingFinalTime,
                    config_.safetyFilterConfig.landingPositionWindow);
            }
        }
        return decision.candidate;
    }

    feet_array_t<TerrainSafetyCorridor> SwingTrajectoryPlanner::getTerrainCorridors() const {
        feet_array_t<TerrainSafetyCorridor> result;
        for (size_t leg = 0; leg < numFeet_; ++leg) {
            // The last swing of the horizon is the freshest plan; publish that one.
            if (!terrainCorridors_[leg].empty()) {
                result[leg] = terrainCorridors_[leg].back();
            }
        }
        return result;
    }

    const TerrainSafetyCorridor& SwingTrajectoryPlanner::getTerrainCorridor(size_t leg, scalar_t time) const {
        static const TerrainSafetyCorridor none;
        const auto& corridors = terrainCorridors_[leg];
        for (size_t i = 0; i < corridors.size(); ++i) {
            if (time >= terrainCorridorStarts_[leg][i] && time < terrainCorridorEnds_[leg][i] &&
                corridors[i].valid) {
                return corridors[i];
            }
        }
        return none;
    }

    std::pair<std::vector<int>, std::vector<int> > SwingTrajectoryPlanner::updateFootSchedule(
        const std::vector<bool> &contactFlagStock) {
        const size_t numPhases = contactFlagStock.size();

        std::vector<int> startTimeIndexStock(numPhases, 0);
        std::vector<int> finalTimeIndexStock(numPhases, 0);

        // find the startTime and finalTime indices for swing feet
        for (size_t i = 0; i < numPhases; i++) {
            if (!contactFlagStock[i]) {
                std::tie(startTimeIndexStock[i], finalTimeIndexStock[i]) = findIndex(i, contactFlagStock);
            }
        }
        return {startTimeIndexStock, finalTimeIndexStock};
    }


    feet_array_t<std::vector<bool> > SwingTrajectoryPlanner::extractContactFlags(
        const std::vector<size_t> &phaseIDsStock) const {
        const size_t numPhases = phaseIDsStock.size();

        feet_array_t<std::vector<bool> > contactFlagStock;
        std::fill(contactFlagStock.begin(), contactFlagStock.end(), std::vector<bool>(numPhases));

        for (size_t i = 0; i < numPhases; i++) {
            const auto contactFlag = modeNumber2StanceLeg(phaseIDsStock[i]);
            for (size_t j = 0; j < numFeet_; j++) {
                contactFlagStock[j][i] = contactFlag[j];
            }
        }
        return contactFlagStock;
    }


    std::pair<int, int> SwingTrajectoryPlanner::findIndex(size_t index, const std::vector<bool> &contactFlagStock) {
        const size_t numPhases = contactFlagStock.size();

        // skip if it is a stance leg
        if (contactFlagStock[index]) {
            return {0, 0};
        }

        // find the starting time
        int startTimesIndex = -1;
        for (int ip = index - 1; ip >= 0; ip--) {
            if (contactFlagStock[ip]) {
                startTimesIndex = ip;
                break;
            }
        }

        // find the final time
        int finalTimesIndex = numPhases - 1;
        for (size_t ip = index + 1; ip < numPhases; ip++) {
            if (contactFlagStock[ip]) {
                finalTimesIndex = ip - 1;
                break;
            }
        }

        return {startTimesIndex, finalTimesIndex};
    }


    void SwingTrajectoryPlanner::checkThatIndicesAreValid(int leg, int index, int startIndex, int finalIndex,
                                                          const std::vector<size_t> &phaseIDsStock) {
        const size_t numSubsystems = phaseIDsStock.size();
        if (startIndex < 0) {
            std::cerr << "Subsystem: " << index << " out of " << numSubsystems - 1 << std::endl;
            for (size_t i = 0; i < numSubsystems; i++) {
                std::cerr << "[" << i << "]: " << phaseIDsStock[i] << ",  ";
            }
            std::cerr << std::endl;

            throw std::runtime_error(
                "The time of take-off for the first swing of the EE with ID " + std::to_string(leg) +
                " is not defined.");
        }
        if (finalIndex >= numSubsystems - 1) {
            std::cerr << "Subsystem: " << index << " out of " << numSubsystems - 1 << std::endl;
            for (size_t i = 0; i < numSubsystems; i++) {
                std::cerr << "[" << i << "]: " << phaseIDsStock[i] << ",  ";
            }
            std::cerr << std::endl;

            throw std::runtime_error(
                "The time of touch-down for the last swing of the EE with ID " + std::to_string(leg) +
                " is not defined.");
        }
    }


    scalar_t SwingTrajectoryPlanner::swingTrajectoryScaling(scalar_t startTime, scalar_t finalTime,
                                                            scalar_t swingTimeScale) {
        return std::min(1.0, (finalTime - startTime) / swingTimeScale);
    }

    SwingTrajectoryPlanner::Config loadSwingTrajectorySettings(const std::string &fileName,
                                                               const std::string &fieldName, bool verbose) {
        boost::property_tree::ptree pt;
        read_info(fileName, pt);

        if (verbose) {
            std::cerr << "\n #### Swing Trajectory Config:";
            std::cerr << "\n #### =============================================================================\n";
        }

        SwingTrajectoryPlanner::Config config;
        const std::string prefix = fieldName + ".";

        loadData::loadPtreeValue(pt, config.liftOffVelocity, prefix + "liftOffVelocity", verbose);
        loadData::loadPtreeValue(pt, config.touchDownVelocity, prefix + "touchDownVelocity", verbose);
        loadData::loadPtreeValue(pt, config.swingHeight, prefix + "swingHeight", verbose);
        loadData::loadPtreeValue(pt, config.swingTimeScale, prefix + "swingTimeScale", verbose);

        auto loadOptional = [&](auto& value, const std::string& key) {
            using ValueType = std::decay_t<decltype(value)>;
            if (const auto loaded = pt.get_optional<ValueType>(prefix + key)) {
                value = *loaded;
                if (verbose) {
                    std::cerr << prefix + key << ": " << value << std::endl;
                }
            }
        };

        loadOptional(config.useTerrainPlanning, "useTerrainPlanning");
        loadOptional(config.footRadius, "footRadius");
        loadOptional(config.trackingPositionErrorGain, "trackingPositionErrorGain");
        loadOptional(config.trackingVerticalErrorGain, "trackingVerticalErrorGain");
        loadOptional(config.trackingVerticalHardConstraint, "trackingVerticalHardConstraint");
        loadOptional(config.terrainQpConfig.numControlPoints, "terrainNumControlPoints");
        loadOptional(config.terrainQpConfig.numCurveSamples, "terrainNumCurveSamples");
        loadOptional(config.terrainQpConfig.controlPointTrackingWeight, "terrainControlPointTrackingWeight");
        loadOptional(config.terrainQpConfig.positionTrackingWeight, "terrainPositionTrackingWeight");
        loadOptional(config.terrainQpConfig.velocityTrackingWeight, "terrainVelocityTrackingWeight");
        loadOptional(config.terrainQpConfig.accelerationTrackingWeight, "terrainAccelerationTrackingWeight");
        loadOptional(config.terrainQpConfig.jerkSmoothnessWeight, "terrainJerkSmoothnessWeight");
        loadOptional(config.terrainQpConfig.groundClearance, "terrainGroundClearance");
        loadOptional(config.terrainQpConfig.trackingMargin, "terrainTrackingMargin");
        loadOptional(config.terrainQpConfig.calfLength, "terrainCalfLength");
        loadOptional(config.terrainQpConfig.calfSlope, "terrainCalfSlope");
        loadOptional(config.terrainQpConfig.calfSamples, "terrainCalfSamples");
        loadOptional(config.terrainQpConfig.enableShinSweepConstraint, "terrainShinCollisionEnabled");
        loadOptional(config.terrainQpConfig.shinRadius, "terrainShinRadius");
        loadOptional(config.terrainQpConfig.kneeRadius, "terrainKneeRadius");
        loadOptional(config.terrainQpConfig.shinClearanceMargin, "terrainShinClearance");
        loadOptional(config.terrainQpConfig.maxCorrection, "terrainMaxCorrection");
        loadOptional(config.terrainQpConfig.maxVelocity, "terrainMaxVelocity");
        loadOptional(config.terrainQpConfig.maxAcceleration, "terrainMaxAcceleration");
        loadOptional(config.terrainQpConfig.maxJerk, "terrainMaxJerk");
        loadOptional(config.terrainQpConfig.qpMaxWorkingSetRecalculations, "terrainQpMaxWorkingSetRecalculations");
        loadOptional(config.terrainQpConfig.hessianRegularization, "terrainHessianRegularization");
        loadOptional(config.terrainQpConfig.elevationLayer, "terrainElevationLayer");
        loadOptional(config.terrainQpConfig.verbose, "terrainVerbose");
        int geometryMode=static_cast<int>(config.terrainQpConfig.geometryMode);
        int hullBasis=static_cast<int>(config.terrainQpConfig.collisionCheck.basis);
        loadOptional(geometryMode, "terrainGeometryMode");
        loadOptional(hullBasis, "collisionHullBasis");
        if(geometryMode<0 || geometryMode>2 || hullBasis<0 || hullBasis>1) {
            throw std::invalid_argument("Invalid terrain geometry/hull mode.");
        }
        config.terrainQpConfig.geometryMode=static_cast<SwingGeometryMode>(geometryMode);
        config.terrainQpConfig.collisionCheck.basis=static_cast<HullBasis>(hullBasis);
        loadOptional(config.terrainQpConfig.subdivisionsPerSpan, "terrainSubdivisionsPerSpan");
        loadOptional(config.terrainQpConfig.checkReference, "checkSwingReference");
        loadOptional(config.terrainQpConfig.verifyOutput, "verifySwingOutput");
        loadOptional(config.terrainQpConfig.collisionCheck.maxDepth, "collisionMaxDepth");
        loadOptional(config.terrainQpConfig.collisionCheck.maxSegments, "collisionMaxSegments");

        // Section 4.4 online replanning: off by default, it changes the executing
        // reference mid-swing rather than only future swings.
        config.replanConfig.maxTrajectoryCorrection = config.terrainQpConfig.maxCorrection;
        loadOptional(config.replanConfig.enabled, "swingOnlineReplanEnabled");
        loadOptional(config.directReplacementTestOnly, "swingReplanDirectTestOnly");
        loadOptional(config.replanConfig.correctionDuration, "swingReplanCorrectionDuration");
        loadOptional(config.replanConfig.activationDelay, "swingReplanActivationDelay");
        loadOptional(config.replanConfig.maxActivationDelay, "swingReplanMaxActivationDelay");
        loadOptional(config.replanConfig.maxPositionDeviation, "swingReplanMaxPositionDeviation");
        loadOptional(config.replanConfig.maxVelocityDeviation, "swingReplanMaxVelocityDeviation");
        loadOptional(config.replanConfig.maxMarginFraction, "swingReplanMaxMarginFraction");
        loadOptional(config.replanConfig.minRemainingTime, "swingReplanMinRemainingTime");
        loadOptional(config.replanConfig.updateInterval, "swingReplanUpdateInterval");
        loadOptional(config.replanConfig.maxVelocity, "swingReplanMaxVelocity");
        loadOptional(config.replanConfig.maxAcceleration, "swingReplanMaxAcceleration");
        loadOptional(config.replanConfig.maxJerk, "swingReplanMaxJerk");
        loadOptional(config.replanConfig.positionUncertainty, "swingReplanPositionUncertainty");
        loadOptional(config.replanConfig.velocityUncertainty, "swingReplanVelocityUncertainty");
        loadOptional(config.replanConfig.disturbanceBound, "swingReplanDisturbanceBound");
        loadOptional(config.replanConfig.nominalTrackingWeight, "swingReplanNominalTrackingWeight");
        loadOptional(config.replanConfig.previousTrackingWeight, "swingReplanPreviousTrackingWeight");
        auto& filter = config.safetyFilterConfig;
        loadOptional(filter.enabled, "safetyFilterEnabled");
        loadOptional(filter.tubeEnabled, "safetyFilterTubeEnabled");
        loadOptional(filter.hocbfGain1, "safetyFilterHocbfGain1");
        loadOptional(filter.hocbfGain2, "safetyFilterHocbfGain2");
        loadOptional(filter.disturbanceBound, "safetyFilterDisturbanceBound");
        loadOptional(filter.positionBound, "safetyFilterPositionBound");
        loadOptional(filter.velocityBound, "safetyFilterVelocityBound");
        loadOptional(filter.couplingGain, "safetyFilterCouplingGain");
        loadOptional(filter.couplingBound, "safetyFilterCouplingBound");
        loadOptional(filter.tubeRate, "safetyFilterTubeRate");
        loadOptional(filter.maxCorrection, "safetyFilterMaxCorrection");
        loadOptional(filter.maxAcceleration, "safetyFilterMaxAcceleration");
        loadOptional(filter.hocbfSampleRate, "safetyFilterHocbfSampleRate");
        loadOptional(filter.tubeSampleRate, "safetyFilterTubeSampleRate");
        loadOptional(filter.maxPeriod, "safetyFilterMaxPeriod");
        loadOptional(filter.positionMeasurementError, "safetyFilterPositionMeasurementError");
        loadOptional(filter.velocityMeasurementError, "safetyFilterVelocityMeasurementError");
        loadOptional(filter.landingPositionWindow, "safetyFilterLandingPositionWindow");
        loadOptional(filter.landingMaxDownSpeed, "safetyFilterLandingMaxDownSpeed");
        loadOptional(filter.landingMaxUpSpeed, "safetyFilterLandingMaxUpSpeed");
        config.replanConfig.landingPositionWindow = config.terrainQpConfig.landingPositionWindow =
            filter.landingPositionWindow;
        config.replanConfig.landingMaxDownSpeed = config.terrainQpConfig.landingMaxDownSpeed =
            filter.landingMaxDownSpeed;
        config.replanConfig.landingMaxUpSpeed = config.terrainQpConfig.landingMaxUpSpeed =
            filter.landingMaxUpSpeed;

        // Section 3.1 terrain safety corridor: optional, off by default so the
        // existing height-based planning path is untouched unless switched on.
        loadOptional(config.terrainQpConfig.safetyCorridorEnabled, "terrainSafetyCorridorEnabled");
        auto& corridor = config.terrainQpConfig.corridorConfig;
        loadOptional(corridor.lateralExtent, "corridorLateralExtent");
        loadOptional(corridor.longitudinalExtent, "corridorLongitudinalExtent");
        loadOptional(corridor.verticalExtent, "corridorVerticalExtent");
        loadOptional(corridor.maxHeight, "corridorMaxHeight");
        loadOptional(corridor.mapMargin, "corridorMapMargin");
        loadOptional(corridor.heightError, "corridorHeightError");
        loadOptional(corridor.terrainRiseRate, "corridorTerrainRiseRate");
        loadOptional(corridor.geometricClearance, "corridorGeometricClearance");
        loadOptional(corridor.numericalMargin, "corridorNumericalMargin");
        loadOptional(corridor.contactPhase, "corridorContactPhase");
        loadOptional(corridor.footRadius, "corridorFootRadius");
        loadOptional(corridor.trackingMargin, "corridorTrackingMargin");
        // Default the corridor's geometry to the values the QP already uses, so
        // enabling it does not silently change the safety margins.
        if (config.terrainQpConfig.safetyCorridorEnabled) {
            if (!pt.get_optional<scalar_t>(prefix + "corridorFootRadius")) {
                corridor.footRadius = config.footRadius;
            }
            if (!pt.get_optional<scalar_t>(prefix + "corridorTrackingMargin")) {
                corridor.trackingMargin = config.terrainQpConfig.trackingMargin;
            }
        }

        if (verbose) {
            std::cerr << " #### =============================================================================" <<
                    std::endl;
        }

        return config;
    }
} // namespace ocs2::legged_robot
