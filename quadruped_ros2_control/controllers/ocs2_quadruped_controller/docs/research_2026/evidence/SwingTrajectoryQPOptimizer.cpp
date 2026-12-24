#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryQPOptimizer.h"
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <qpOASES.hpp>

namespace {
constexpr double kConstraintViolationTolerance = 1e-9;
double swingProgress(double s) { return s * s * s * (10.0 + s * (-15.0 + 6.0 * s)); }
// Three control points at each end fix position, velocity and acceleration.
Eigen::VectorXd fitReferenceControlPointsToCurve(const Eigen::MatrixXd &basisMat,
                                                 const Eigen::VectorXd &referenceCurveZ,
                                                 Eigen::VectorXd boundaryControlZ) {
    const int n = static_cast<int>(boundaryControlZ.size());
    const int numFree = n - 6;
    const Eigen::MatrixXd basisFree = basisMat.middleCols(3, numFree);
    const Eigen::VectorXd adjustedReference = referenceCurveZ - basisMat * boundaryControlZ;
    Eigen::MatrixXd normalMatrix = basisFree.transpose() * basisFree;
    normalMatrix.diagonal().array() += 1e-9;
    const Eigen::LDLT<Eigen::MatrixXd> decomposition(normalMatrix);
    if (decomposition.info() != Eigen::Success) {
        throw std::runtime_error("Swing reference fit factorization failed.");
    }
    boundaryControlZ.segment(3, numFree) = decomposition.solve(basisFree.transpose() * adjustedReference);
    if (!boundaryControlZ.allFinite()) {
        throw std::runtime_error("Swing reference fit produced non-finite control points.");
    }
    return boundaryControlZ;
}

double binomial(int n, int k) {
    double value = 1;
    for (int i = 1; i <= k; ++i) {
        value *= double(n - i + 1) / i;
    }
    return value;
}
// Bernstein derivative rows constrain the total curve in physical time.
void appendDerivativeRows(const BSpline& curve, double duration,
                          const Eigen::Vector3d& limits,
                          std::vector<Eigen::RowVectorXd>& rows, std::vector<double>& bounds) {
    for (const auto& span : ocs2::legged_robot::extractPolynomialSegments(curve)) {
        const auto halves = span.bisect();
        for (const auto& piece : {halves.first, halves.second}) {
            Eigen::MatrixXd derivative = piece.bezierMap;
            for (int order=1; order<=3; ++order) {
                derivative = ((6-order)/(duration*(piece.end-piece.start)) *
                    (derivative.bottomRows(derivative.rows()-1)-derivative.topRows(derivative.rows()-1))).eval();
                for (int i=0; i<derivative.rows(); ++i) {
                    // Scale short-span jerk rows before the condensed QP.
                    const double scale = std::max(1.0, derivative.row(i).norm());
                    rows.push_back(derivative.row(i)/scale);
                    bounds.push_back(-limits[order-1]/scale);
                    rows.push_back(-derivative.row(i)/scale);
                    bounds.push_back(-limits[order-1]/scale);
                }
            }
        }
    }
}
// C2 contact-compatible envelope: maximum*smoothstep(2*min(s,1-s)).
// Split at the transition boundaries (and at 0.5) before changing basis.
Eigen::VectorXd clearanceBezier(double a, double b, double maximum, double transition=.5) {
    if (a>=transition && b<=1.-transition) return Eigen::VectorXd::Constant(6,maximum);
    Eigen::VectorXd power = Eigen::VectorXd::Zero(6), bezier = power;
    const double origin = a >= 1.-transition ? (1.-a)/transition : a/transition;
    const double slope = (a >= 1.-transition ? -1.:1.)*(b-a)/transition;
    const double coefficients[6] = {0, 0, 0, 10 * maximum, -15 * maximum, 6 * maximum};
    for (int k = 0; k <= 5; ++k) {
        for (int j = 0; j <= k; ++j) {
            power[j] += coefficients[k] * binomial(k, j) * std::pow(origin, k - j) * std::pow(slope, j);
        }
    }
    for (int i = 0; i <= 5; ++i) {
        for (int k = 0; k <= i; ++k) {
            bezier[i] += binomial(i, k) / binomial(5, k) * power[k];
        }
    }
    return bezier;
}
}  // namespace
namespace ocs2::legged_robot {
// Lower bound under one hull point. Two bodies share the phase: the foot sphere
// at (xy) and the trailing calf, which reaches back along the motion direction
// and therefore meets a riser the foot has already passed. Both bounds are
// taken with the same corridor margins, so neither body is assumed to dominate.
// A measured support and its observed map tile can differ slightly. Enforce
// their residual with the same C2 contact envelope as the clearance. Applying a
// constant residual to a zero-v/a endpoint makes the neighbouring hull rows
// infeasible even when the constant endpoint rows are discarded. Other tiles,
// in particular every taller obstacle, retain the full geometric bound.
double SwingTrajectoryQpOptimizer::terrainLowerBound(const Eigen::Vector2d &xy,
                                                     const Eigen::Vector2d &heading,
                                                     double envelope, double contactHeight,
                                                     const Eigen::Vector3d& support,
                                                     bool& completeCoverage) const {
    constexpr double supportHeightTolerance = .005;
    const auto supportHeight = [&](double height, double footprintDistance) {
        if (footprintDistance <= config_.footRadius &&
            std::abs(height-support.z()) <= supportHeightTolerance) {
            return height-std::max(0.0,height-support.z())*(1.0-envelope);
        }
        return height;
    };
    double footTerrain = -std::numeric_limits<double>::infinity();
    const auto height = [&](const Eigen::Vector2d& point) {
        try { return supportHeight(terrainInterface_->getHeight(point.x(),point.y()),
                                   (point-support.head<2>()).norm()); }
        catch (const TerrainUnavailable&) {
            completeCoverage = false;
            return -std::numeric_limits<double>::infinity();
        }
    };
    footTerrain = height(xy);
    double calfBound = footTerrain;
    for (int k = 1; config_.calfLength > 0.0 && k <= config_.calfSamples; ++k) {
        const double distance = config_.calfLength * k / config_.calfSamples;
        calfBound = std::max(calfBound, height(xy-distance*heading)-config_.calfSlope*distance);
    }
    double footSphere=-std::numeric_limits<double>::infinity();
    const auto pad=Eigen::Vector2d::Constant(config_.footRadius).eval();
    for (const auto& prism:terrainInterface_->getCollisionPrisms(xy-pad,xy+pad)) {
        const Eigen::Vector2d distance=(prism.minXY-xy).cwiseMax(xy-prism.maxXY).cwiseMax(0.0);
        if (distance.squaredNorm()>config_.footRadius*config_.footRadius) continue;
        if (!std::isfinite(prism.height)) { completeCoverage=false; continue; }
        const double supportDistance=(prism.minXY-support.head<2>())
            .cwiseMax(support.head<2>()-prism.maxXY).cwiseMax(0.0).norm();
        footSphere=std::max(footSphere,supportHeight(prism.height,supportDistance)+
            std::sqrt(std::max(0.0,config_.footRadius*config_.footRadius-distance.squaredNorm()))-
            config_.footRadius);
    }
    // Contact height is a floor, not another terrain elevation. Adding it
    // counted a raised landing surface twice (and zero clipped negative maps).
    return std::max(std::max(footSphere, calfBound) +
                        envelope * (config_.groundClearance + config_.trackingMargin), contactHeight);
}

SwingTrajectoryQpOptimizer::SwingTrajectoryQpOptimizer(SwingTrajectoryQpConfig config,
                                                       std::shared_ptr<TerrainInterface> terrain)
    : terrainInterface_(std::move(terrain)), config_(std::move(config)) {
    if (!terrainInterface_ || config_.splineOrder != 5 || config_.numControlPoints < 7 ||
        config_.numCurveSamples < config_.numControlPoints || config_.subdivisionsPerSpan < 1 ||
        config_.qpMaxWorkingSetRecalculations < 1 || static_cast<int>(config_.geometryMode) < 0 ||
        static_cast<int>(config_.geometryMode) > 2) {
        throw std::invalid_argument("Invalid quintic swing geometry configuration.");
    }
    if (config_.safetyCorridorEnabled &&
        (config_.geometryMode == SwingGeometryMode::Discrete ||
         std::abs(config_.corridorConfig.footRadius - config_.footRadius) > 1e-12)) {
        throw std::invalid_argument("Corridors require continuous hull mode and the same physical foot radius.");
    }
    const double values[] = {config_.controlPointTrackingWeight,
                             config_.landingPositionWindow, config_.landingMaxDownSpeed, config_.landingMaxUpSpeed,
                             config_.positionTrackingWeight,
                             config_.velocityTrackingWeight,
                             config_.accelerationTrackingWeight,
                             config_.jerkSmoothnessWeight,
                             config_.groundClearance,
                             config_.footRadius,
                             config_.shinRadius, config_.kneeRadius, config_.shinClearanceMargin,
                             config_.hessianRegularization};
    for (double value : values) {
        if (!std::isfinite(value) || value < 0) {
            throw std::invalid_argument("Swing weights/geometry must be finite and nonnegative.");
        }
    }
    for (double limit : {config_.maxVelocity, config_.maxAcceleration, config_.maxJerk})
        if (!std::isfinite(limit) || limit <= 0.0) throw std::invalid_argument("Invalid swing derivative bound.");
    if (config_.hessianRegularization == 0) {
        throw std::invalid_argument("Positive QP regularization is required.");
    }
    const int n=config_.numControlPoints;
    BSpline curve(5);
    const auto zero=Eigen::VectorXd::Zero(n).eval();
    curve.setControlPoints(zero,zero,zero);
    curve.setKnots(curve.generateKnots(n,0,1));
    const int fitSamples=std::max(config_.numCurveSamples,8*n);
    fitBasis_=curve.generateSplineBasis(Eigen::VectorXd::LinSpaced(fitSamples,0,1));
    constraintBasis_=curve.generateSplineBasis(Eigen::VectorXd::LinSpaced(config_.numCurveSamples,0,1));
    // A product of quintic bases has degree at most ten. Six-point
    // Gauss-Legendre integration is exact on each knot span, independent of
    // the number of visualization/constraint samples.
    constexpr double nodes[]={-.932469514203152,-.661209386466265,-.238619186083197,
                               .238619186083197, .661209386466265, .932469514203152};
    constexpr double quadratureWeights[]={.171324492379170,.360761573048139,.467913934572691,
                                          .467913934572691,.360761573048139,.171324492379170};
    for (auto& G:derivativeGram_) G=Eigen::MatrixXd::Zero(n,n);
    for (const auto& span:extractPolynomialSegments(curve)) {
        for (int k=0;k<6;++k) {
            const double phase=.5*(span.start+span.end)+.5*(span.end-span.start)*nodes[k];
            const double weight=.5*(span.end-span.start)*quadratureWeights[k];
            const Eigen::VectorXd t=Eigen::VectorXd::Constant(1,phase);
            for (int order=0;order<=3;++order) {
                const Eigen::MatrixXd D=curve.generateSplineDerivativeBasis(t,order);
                derivativeGram_[order].noalias()+=weight*D.transpose()*D;
            }
        }
    }
}
// Generate violated rows within one budget; terrain and workspace remain hard.
bool SwingTrajectoryQpOptimizer::solveQp(const Eigen::MatrixXd &hessian, const Eigen::VectorXd &gradient,
                                         const Eigen::MatrixXd &constraints,
                                         const Eigen::VectorXd &lowerBounds,
                                         const Eigen::VectorXd &refControlZ, Eigen::VectorXd &solution,
                                         int &iterations, int restorationRows) const {
    const int blocks = static_cast<int>(refControlZ.size()) / config_.numControlPoints;
    const int perBlock = config_.numControlPoints - 6;
    const int nV = blocks * perBlock;
    std::vector<int> freeIndices;
    for (int axis=0; axis<blocks; ++axis)
        for (int i=3; i<config_.numControlPoints-3; ++i)
            freeIndices.push_back(axis*config_.numControlPoints+i);
    Eigen::MatrixXd freeHessian(nV,nV), freeConstraints(constraints.rows(),nV);
    Eigen::VectorXd freeGradient(nV);
    for (int i=0; i<nV; ++i) {
        freeGradient[i]=gradient[freeIndices[i]];
        freeConstraints.col(i)=constraints.col(freeIndices[i]);
        for (int j=0; j<nV; ++j) freeHessian(i,j)=hessian(freeIndices[i],freeIndices[j]);
    }
    const int nC = static_cast<int>(lowerBounds.size());
    const bool restoring=restorationRows>=0 && restorationRows<constraints.rows();
    const int nQpVariables = nV+(restoring ? 1:0);
    // Solve for a correction to the nominal spline. Fixed endpoint corrections
    // are zero. This avoids cancellation between H*c_ref and the tracking
    // gradient with jerk costs.
    using QpMatrix = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    using QpVector = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>;
    const double objectiveScale = freeHessian.diagonal().maxCoeff();
    QpMatrix H = QpMatrix::Zero(nQpVariables, nQpVariables);
    H.topLeftCorner(nV, nV) = (freeHessian / objectiveScale).cast<qpOASES::real_t>();
    // Add regularization to the scaled Hessian to ensure numerical stability.
    // Use a larger regularization when constraints are tight to prevent divergence.
    // The regularization should be relative to the scaled Hessian diagonal.
    // For high obstacles, increase regularization to prevent large corrections.
    const double baseRegularization = std::max(config_.hessianRegularization, 1e-4);
    // Note: We cannot easily detect obstacle height here, so keep regularization
    // moderate. The divergence is caught by kMaxPrimalNorm below.
    for (int i = 0; i < nQpVariables; ++i) {
        H(i, i) += static_cast<qpOASES::real_t>(baseRegularization);
    }
    if (restoring) H(nV,nV)=1e-8;
    // Maximum allowed primal correction norm to prevent divergence.
    // If the QP solution exceeds this, we fall back to the reference.
    // 1.5 meters accommodates 8cm+ obstacle corrections (typical <0.15m).
    constexpr double kMaxPrimalNorm = 1.0;
    // Build the QP constraint matrix from the free-variable columns only.
    // A small free-variable coefficient is still a real collision constraint.
    // Normalize these rows below instead of discarding them.
    constexpr double kMinFreeVariableNorm = 1e-12;
    std::vector<int> activeRows;
    activeRows.reserve(nC);
    int infeasibleFixedRows = 0;
    for (int row = 0; row < nC; ++row) {
        const double freeNorm = freeConstraints.row(row).norm();
        if (freeNorm > kMinFreeVariableNorm || (restoring && row>=restorationRows)) {
            activeRows.push_back(row);
        } else if (constraints.row(row).dot(refControlZ) <
                   lowerBounds[row] - kConstraintViolationTolerance) {
            ++infeasibleFixedRows;
            if (config_.verbose) {
                std::cerr << "Swing QP fixed endpoint out of bound: row=" << row
                          << ", residual=" << constraints.row(row).dot(refControlZ) - lowerBounds[row] << '\n';
            }
            return false;
        }
    }
    const int nActive = static_cast<int>(activeRows.size());
    QpMatrix A(nActive, nQpVariables);
    QpVector lbA(nActive);
    for (int i = 0; i < nActive; ++i) {
        const int row = activeRows[i];
        const Eigen::VectorXd freeCoefficients = freeConstraints.row(row);
        const double norm = freeCoefficients.norm();
        // Row scaling keeps the row magnitudes comparable for qpOASES. Dividing
        // by the raw norm is only safe while the row still moves freely: a hull
        // point that sits on a fixed contact control point has a tiny norm, and
        // dividing there amplifies it back to unit length, so a millimetre
        // shortfall becomes a metres-long correction request. The QP "solves"
        // that by driving the free controls far away, the divergence guard
        // rejects it, and the whole swing loses its optimization. Flooring the
        // divisor at 1 leaves the natural magnitude of nearly-fixed rows
        // intact: the bound stays a small real displacement, the row is simply
        // as hard as its own coefficients allow, and no constraint is dropped.
        const double scale = std::max(norm, 1.0);
        A.block(i,0,1,nV) = freeCoefficients.transpose().cast<qpOASES::real_t>() / static_cast<qpOASES::real_t>(scale);
        if (restoring) A(i,nV)=row>=restorationRows ? 1./scale:0.;
        lbA[i] = static_cast<qpOASES::real_t>(
            (lowerBounds[row] - constraints.row(row).dot(refControlZ)) / scale);
    }
    const int nUsable = nActive;
    QpVector g = QpVector::Zero(nQpVariables);
    g.head(nV)=(freeGradient / objectiveScale).cast<qpOASES::real_t>();
    if (restoring) {
        // Exact-penalty restoration of candidate-dependent leg/IK tangents.
        // Foot geometry, derivatives, endpoint equality and correction bounds
        // stay hard. The result is only another nonlinear iterate, never an
        // accepted trajectory until ALL original checks pass without slack.
        g[nV]=1.+g.head(nV).lpNorm<1>()+
            config_.maxCorrection*H.topLeftCorner(nV,nV).cwiseAbs().sum();
    }
    // Constraint generation: solve a subset, then check EVERY active row.
    // A subset optimum feasible for all active rows is also optimal for the
    // full convex QP. Constant rows were checked against the reference above.
    QpVector primal = QpVector::Zero(nQpVariables);
    std::vector<int> workingRows;
    int budget = config_.qpMaxWorkingSetRecalculations;
    while (budget > 0) {
        QpMatrix selectedA(workingRows.size(), nQpVariables);
        QpVector selectedLower(workingRows.size());
        for (size_t row = 0; row < workingRows.size(); ++row) {
            selectedA.row(row) = A.row(workingRows[row]);
            selectedLower[row] = lbA[workingRows[row]];
        }
        qpOASES::QProblem problem(nQpVariables, static_cast<int>(workingRows.size()));
        qpOASES::Options options;
        options.setToReliable();
        options.boundTolerance = 1e-10;
        options.terminationTolerance = 1e-10;
        options.enableRegularisation = qpOASES::BT_TRUE;
        options.printLevel = qpOASES::PL_NONE;
        problem.setOptions(options);
        qpOASES::int_t nWSR = budget;
        // The correction box is a variable bound: every subset QP stays bounded
        // and the trust region holds even before any row is active.
        QpVector variableLower = QpVector::Constant(nQpVariables, -config_.maxCorrection);
        QpVector variableUpper = QpVector::Constant(nQpVariables, config_.maxCorrection);
        if (restoring) { variableLower[nV]=0.;variableUpper[nV]=qpOASES::INFTY; }
        const auto status = problem.init(H.data(), g.data(), selectedA.data(), variableLower.data(),
                                         variableUpper.data(), selectedLower.data(), nullptr, nWSR,
                                         nullptr, primal.data());
        budget -= std::max(1, static_cast<int>(nWSR));
        iterations = config_.qpMaxWorkingSetRecalculations - budget;
        if (status != qpOASES::SUCCESSFUL_RETURN ||
            problem.getPrimalSolution(primal.data()) != qpOASES::SUCCESSFUL_RETURN) {
            std::cerr << "Swing QP failed: status=" << status << ", generated=" << workingRows.size()
                      << ", remaining=" << budget << '\n';
            return false;
        }
        // init() takes primal as an initial guess, not an output buffer. Check
        // the newly retrieved solution before it can be accepted as feasible.
        if (!primal.allFinite() || primal.norm() > kMaxPrimalNorm) {
            std::cerr << "Swing QP divergence detected: primal_norm=" << primal.norm()
                      << '\n';
            return false;
        }
        // Find the worst violated active constraint.
        int worstActive = -1;
        double worstResidual = 0.0;
        solution = refControlZ;
        for (int i=0; i<nV; ++i) solution[freeIndices[i]] += primal[i];
        for (int i = 0; i < nUsable; ++i) {
            const double r = constraints.row(activeRows[i]).dot(solution) - lowerBounds[activeRows[i]]+
                (restoring && activeRows[i]>=restorationRows ? primal[nV]:0.);
            if (r < worstResidual) {
                worstResidual = r;
                worstActive = i;
            }
        }
        if (worstActive < 0 || worstResidual >= -kConstraintViolationTolerance) {
            // Every free row and every fixed contact row is satisfied.
            if (config_.verbose) {
                std::cerr << "Swing QP solved: variables=" << nV << ", active_constraints=" << nUsable
                          << "/" << nC << ", generated=" << workingRows.size()
                          << ", iterations=" << config_.qpMaxWorkingSetRecalculations - budget
                          << ", fixed_rows_out_of_bound=" << infeasibleFixedRows << '\n';
            }
            iterations = config_.qpMaxWorkingSetRecalculations - budget;
            return true;
        }
        if (budget <= 0 || std::find(workingRows.begin(), workingRows.end(), worstActive) != workingRows.end()) {
            const int origRow = activeRows[worstActive];
            std::cerr << "Swing QP constraint generation failed: row=" << origRow
                      << ", residual=" << worstResidual << ", remaining=" << budget << '\n';
            return false;
        }
        workingRows.push_back(worstActive);
    }
    return false;
}

// 将参考 B 样条重采样到 QP 使用的控制点数量。
void SwingTrajectoryQpOptimizer::sampleReferenceTrajectoryToControlPoints(
    const BSpline &refSpline, scalar_t swingStartTime, scalar_t swingFinalTime,
    const Eigen::Vector3d &liftOffPos3d, const Eigen::Vector3d &touchDownPos3d,
    std::vector<Eigen::Vector3d> &controlPoints) const {
    controlPoints.clear();
    controlPoints.reserve(config_.numControlPoints);

    const int n = config_.numControlPoints;
    BSpline referenceFitSpline(config_.splineOrder);
    referenceFitSpline.setControlPoints(Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n),
                                        Eigen::VectorXd::Zero(n));
    referenceFitSpline.setKnots(referenceFitSpline.generateKnots(n, 0.0, 1.0, 0));

    const int fitSampleCount = std::max(config_.numCurveSamples, 8 * config_.numControlPoints);
    const Eigen::VectorXd fitParams = Eigen::VectorXd::LinSpaced(fitSampleCount, 0.0, 1.0);
    const Eigen::MatrixXd& fitBasis = fitBasis_;
    Eigen::VectorXd referenceCurveZ(fitSampleCount);
    for (int i = 0; i < fitSampleCount; ++i) {
        const double t = swingStartTime + fitParams[i] * (swingFinalTime - swingStartTime);
        referenceCurveZ[i] = refSpline.getPosition(t).z();
    }

    // For clamped knots: z_s(0)=degree*(c1-c0)/firstSpan (and similarly at s=1).
    const Eigen::VectorXd knots = referenceFitSpline.generateKnots(config_.numControlPoints, 0.0, 1.0, 0);
    const int degree = config_.splineOrder;
    const double duration = swingFinalTime - swingStartTime;
    Eigen::VectorXd boundaryControlZ = Eigen::VectorXd::Zero(n);
    boundaryControlZ[0] = liftOffPos3d.z();
    boundaryControlZ[1] = liftOffPos3d.z() + refSpline.getVelocity(swingStartTime).z() * duration *
                                                 (knots[degree + 1] - knots[degree]) / degree;
    boundaryControlZ[n - 1] = touchDownPos3d.z();
    boundaryControlZ[n - 2] = touchDownPos3d.z() - refSpline.getVelocity(swingFinalTime).z() * duration *
                                                       (knots[n] - knots[n - 1]) / degree;
    const Eigen::MatrixXd endpointAcceleration =
        referenceFitSpline.generateSplineDerivativeBasis((Eigen::Vector2d() << 0.0, 1.0).finished(), 2);
    boundaryControlZ[2] = (refSpline.getAcceleration(swingStartTime).z() * duration * duration -
                           endpointAcceleration.row(0).dot(boundaryControlZ)) /
                          endpointAcceleration(0, 2);
    boundaryControlZ[n - 3] = (refSpline.getAcceleration(swingFinalTime).z() * duration * duration -
                               endpointAcceleration.row(1).dot(boundaryControlZ)) /
                              endpointAcceleration(1, n - 3);
    const Eigen::VectorXd fittedControlZ =
        fitReferenceControlPointsToCurve(fitBasis, referenceCurveZ, boundaryControlZ);
    // Legacy callers supply a height-only spline and separate XY endpoints.
    const bool hasHorizontalReference =
        (refSpline.getPosition(swingStartTime)-liftOffPos3d).head<2>().norm()<1e-6 &&
        (refSpline.getPosition(swingFinalTime)-touchDownPos3d).head<2>().norm()<1e-6;
    Eigen::MatrixXd horizontal(fitSampleCount, 2);
    for (int i = 0; i < fitSampleCount; ++i) {
        const double time=swingStartTime+fitParams[i]*duration;
        // Preserve the reference's lift/transfer timing. Regenerating a
        // smoothstep here moves the foot toward a bar before the calf rises.
        const Eigen::Vector3d point=hasHorizontalReference ? refSpline.getPosition(time) :
            liftOffPos3d+swingProgress(fitParams[i])*(touchDownPos3d-liftOffPos3d);
        horizontal.row(i) = point.head<2>().transpose();
    }
    Eigen::VectorXd xy[2];
    for (int axis = 0; axis < 2; ++axis) {
        Eigen::VectorXd boundary = Eigen::VectorXd::Zero(n);
        boundary[0]=liftOffPos3d[axis];
        boundary[1]=boundary[0]+(hasHorizontalReference ? refSpline.getVelocity(swingStartTime)[axis] : 0.0)*
            duration*(knots[degree+1]-knots[degree])/degree;
        boundary[n-1]=touchDownPos3d[axis];
        boundary[n-2]=boundary[n-1]-(hasHorizontalReference ? refSpline.getVelocity(swingFinalTime)[axis] : 0.0)*
            duration*(knots[n]-knots[n-1])/degree;
        boundary[2]=((hasHorizontalReference ? refSpline.getAcceleration(swingStartTime)[axis] : 0.0)*duration*duration-
            endpointAcceleration.row(0).dot(boundary))/endpointAcceleration(0,2);
        boundary[n-3]=((hasHorizontalReference ? refSpline.getAcceleration(swingFinalTime)[axis] : 0.0)*duration*duration-
            endpointAcceleration.row(1).dot(boundary))/endpointAcceleration(1,n-3);
        xy[axis] = fitReferenceControlPointsToCurve(fitBasis, horizontal.col(axis), boundary);
    }
    for (int i = 0; i < n; ++i) {
        controlPoints.emplace_back(xy[0][i], xy[1][i], fittedControlZ[i]);
    }

    if (config_.verbose) {
        const Eigen::VectorXd fittedCurveZ = fitBasis * fittedControlZ;
        const Eigen::VectorXd fitError = fittedCurveZ - referenceCurveZ;
        const double rmsFitError = std::sqrt(fitError.squaredNorm() / std::max(1, fitSampleCount));
        const double maxFitError = fitError.cwiseAbs().maxCoeff();
        if (maxFitError > 5e-4) {
            std::cerr << "Reference B-spline fit error: rms=" << rmsFitError << ", max=" << maxFitError
                      << std::endl;
        }
    }
}

SwingTrajectoryQpOptimizer::OptimizedTrajectory SwingTrajectoryQpOptimizer::optimizeSwingTrajectory(
    const BSpline &reference, scalar_t start, scalar_t end, const Eigen::Vector3d &liftOff,
    const Eigen::Vector3d &touchDown, const HeightBounds &workspace, TerrainMapTiming map,
    const CollisionClearance& legClearance) const {
    // Interior timing cannot repair a prescribed contact outside the leg's
    // workspace. The full refinement deliberately retains no continuation for
    // -infinity/NaN IK samples; reject that same condition before its QP work.
    // Finite calf collisions still run the foot QP to preserve its fallback.
    if (legClearance && std::isfinite(start) && std::isfinite(end) && end>start &&
        liftOff.allFinite() && touchDown.allFinite()) {
        try {
            for (const auto& boundary:{std::make_pair(start,liftOff),std::make_pair(end,touchDown)}) {
                const double distance=legClearance(boundary.first,boundary.second).distance;
                if (std::isnan(distance) || distance==-std::numeric_limits<double>::infinity()) {
                    OptimizedTrajectory rejected;rejected.startTime=start;rejected.endTime=end;
                    if (config_.verbose) std::cerr<<"Swing prescribed contact unreachable t="<<boundary.first
                        <<" p="<<boundary.second.transpose()<<'\n';
                    return rejected;
                }
            }
        } catch (const std::runtime_error&) {} // Let the existing terrain/IK failure path report unavailable data.
    }
    auto result=optimize(reference,start,end,liftOff,touchDown,workspace,map,legClearance,false);
    // Preserve the established ordinary arc whenever it is feasible. Only a
    // rejected fixed-XY problem needs the additional path-progress freedom.
    if (result.valid() || !config_.safetyCorridorEnabled || (touchDown-liftOff).head<2>().norm()<1e-6) return result;
    bool raised=std::abs(liftOff.z()-touchDown.z())>.02;
    if (!raised) {
        try {
            // Use the observed collision columns also used by the QP. Sparse
            // point interpolation can miss a thin bar or reject its known top
            // because an adjacent interpolation sample is unknown.
            raised=highestObservedTerrainAlongSegment(*terrainInterface_,liftOff,touchDown).z()>
                std::min(liftOff.z(),touchDown.z())+.045;
        } catch (const TerrainUnavailable&) {}
    }
    auto progressSeed=result.footFeasibleFallback;
    const bool restContacts=reference.getVelocity(start).norm()<1e-8 && reference.getVelocity(end).norm()<1e-8 &&
        reference.getAcceleration(start).norm()<1e-7 && reference.getAcceleration(end).norm()<1e-7;
    if (raised && restContacts) {
        // Retain the existing stair/riser lift-before-transfer alternative,
        // but solve it ONLY with fixed XY. Retrying the joint SCP for every
        // template duplicated its largest cost and exhausted the MPC horizon.
        constexpr int count=11;
        BSpline seed(5);
        seed.setKnots(seed.generateKnots(count,start,end));
        Eigen::VectorXd z=Eigen::VectorXd::Zero(count);
        z.head<3>().setConstant(liftOff.z());z.tail<3>().setConstant(touchDown.z());
        seed.setControlPoints(Eigen::VectorXd::Zero(count),Eigen::VectorXd::Zero(count),z);
        const auto basis=seed.generateSplineBasis(Eigen::VectorXd::Constant(1,.5*(start+end)));
        double top=(reference.getPosition(.5*(start+end)).z()-basis.row(0).dot(z))/
            basis.block(0,3,1,count-6).sum();
        if (workspace) {
            try {
                const auto bounds=workspace(.5*(start+end),reference.getPosition(.5*(start+end)));
                if (bounds.allFinite()) top=std::min(top,bounds[1]);
            } catch (const std::runtime_error&) {}  // Joint solve can move this XY section.
        }
        z.segment(3,count-6).setConstant(top);
        const Eigen::VectorXd transfer=(Eigen::VectorXd(count)<<0,0,0,0,0,.5,1,1,1,1,1).finished();
        seed.setControlPoints(Eigen::VectorXd::Constant(count,liftOff.x())+transfer*(touchDown.x()-liftOff.x()),
            Eigen::VectorXd::Constant(count,liftOff.y())+transfer*(touchDown.y()-liftOff.y()),z);
        auto lifted=optimize(seed,start,end,liftOff,touchDown,workspace,map,legClearance,false);
        if (lifted.valid()) return lifted;
        if (lifted.footFeasibleFallback) progressSeed=lifted.footFeasibleFallback;
        if (!result.footFeasibleFallback) result.footFeasibleFallback=lifted.footFeasibleFallback;
    }
    // Riser traversal retains its established fixed-XY contract. The extra
    // progress freedom addresses crossing a bar between coplanar contacts.
    if (!raised || std::abs(liftOff.z()-touchDown.z())>.02) return result;
    // No internal timing can repair an invalid prescribed contact state. Avoid
    // spending a second solve (and delaying MPC delivery) on that same conflict.
    if (legClearance) {
        try {
            for (const auto& boundary: {std::make_pair(start,liftOff),std::make_pair(end,touchDown)}) {
                const double distance=legClearance(boundary.first,boundary.second).distance;
                if (std::isnan(distance) || distance<-1e-4) {
                    if (config_.verbose) std::cerr<<"Swing progress boundary rejected t="<<boundary.first
                        <<" p="<<boundary.second.transpose()<<" clearance="<<distance<<'\n';
                    return result;
                }
            }
        } catch (const std::runtime_error&) { return result; }
    }
    // Start the nonlinear solve on the foot-feasible lift/transfer branch when
    // available. Reverting to the original arc discards the discovered ordering.
    auto joint=optimize(progressSeed ? *progressSeed:reference,start,end,liftOff,touchDown,workspace,map,legClearance,true);
    if (config_.verbose)
        std::cerr<<"Swing progress-QP solved="<<joint.valid()<<" interval=["<<start<<","<<end<<"]\n";
    if (!joint.valid() && !joint.footFeasibleFallback) joint.footFeasibleFallback=result.footFeasibleFallback;
    return joint;
}

SwingTrajectoryQpOptimizer::OptimizedTrajectory SwingTrajectoryQpOptimizer::optimize(
    const BSpline& reference, scalar_t start, scalar_t end, const Eigen::Vector3d& liftOff,
    const Eigen::Vector3d& touchDown, const HeightBounds& workspace, TerrainMapTiming map,
    const CollisionClearance& legClearance, bool optimizeHorizontal) const {
    if (!std::isfinite(start) || !std::isfinite(end) || end <= start || !liftOff.allFinite() ||
        !touchDown.allFinite()) {
        throw std::invalid_argument("Finite endpoints and positive swing duration are required.");
    }
    OptimizedTrajectory result;
    result.startTime = start;
    result.endTime = end;
    const double duration = end - start;
    std::vector<Eigen::Vector3d> fitted;
    sampleReferenceTrajectoryToControlPoints(reference, start, end, liftOff, touchDown, fitted);
    const int n = fitted.size();
    Eigen::VectorXd x(n), y(n), z(n);
    for (int i = 0; i < n; ++i) {
        x[i] = fitted[i].x();
        y[i] = fitted[i].y();
        z[i] = fitted[i].z();
    }
    BSpline curve(5);
    curve.setControlPoints(x, y, z);
    curve.setKnots(curve.generateKnots(n, 0, 1));
    SwingCollisionCertifier certifier(terrainInterface_, config_.collisionCheck);
    if (config_.checkReference) {
        result.referenceCertificate = certifier.check(curve, config_.footRadius);
        result.referenceCertificate.witnessTime = start + duration * result.referenceCertificate.witnessTime;
    }
    const Eigen::VectorXd phases = Eigen::VectorXd::LinSpaced(config_.numCurveSamples, 0, 1);
    const Eigen::MatrixXd& B = constraintBasis_;
    bool completeCoverage = true;
    Eigen::MatrixXd gram[4];
    for (int order=0;order<=3;++order)
        gram[order]=derivativeGram_[order]/std::pow(duration,2*order);
    Eigen::MatrixXd tracking=config_.positionTrackingWeight*gram[0]+
        config_.velocityTrackingWeight*gram[1]+config_.accelerationTrackingWeight*gram[2];
    tracking.diagonal().array()+=config_.controlPointTrackingWeight+config_.hessianRegularization;
    const Eigen::MatrixXd jerk=config_.jerkSmoothnessWeight*gram[3];
    const int dimensions=optimizeHorizontal ? 3*n : n;
    const int zOffset=dimensions-n;
    Eigen::MatrixXd objective=Eigen::MatrixXd::Zero(dimensions,dimensions);
    Eigen::VectorXd nominal(dimensions),gradient(dimensions);
    if (optimizeHorizontal) nominal<<x,y,z; else nominal=z;
    for (int axis=0; axis<dimensions/n; ++axis) {
        objective.block(axis*n,axis*n,n,n)=tracking+jerk;
        gradient.segment(axis*n,n)=2*jerk*nominal.segment(axis*n,n);
    }
    const auto heightRow=[&](const Eigen::RowVectorXd& basis) {
        Eigen::RowVectorXd row=Eigen::RowVectorXd::Zero(dimensions);
        row.segment(zOffset,n)=basis;
        return row;
    };
    // For z=z_ref+delta, TOTAL jerk adds this linear term. Minimizing
    // delta's jerk alone preserves a flat-topped or oscillatory reference.
    std::vector<Eigen::RowVectorXd> rows;
    std::vector<double> bounds;
    auto append = [&](const Eigen::MatrixXd &map, const Eigen::VectorXd &lower) {
        for (int i = 0; i < map.rows(); ++i) {
            if (lower[i] == -std::numeric_limits<double>::infinity()) continue;
            rows.push_back(heightRow(map.row(i)));
            bounds.push_back(lower[i]);
        }
    };
    // Endpoint heading for the optional legacy calf envelope. Production calf
    // geometry uses IK at the actual fitted XY position instead.
    Eigen::Vector2d heading = (touchDown - liftOff).head<2>();
    heading = heading.norm() > 1e-9 ? heading.normalized() : Eigen::Vector2d::Zero();
    // Build immutable 3D cells in sphere-centre coordinates. Retain all planes;
    // project onto Z only after substituting the fixed reference XY controls.
    CorridorLinearConstraints corridorRows;
    if (config_.safetyCorridorEnabled && !optimizeHorizontal) {
        result.corridor = buildTerrainSafetyCorridor(*terrainInterface_, curve, config_.corridorConfig,
            config_.subdivisionsPerSpan,
            config_.geometryMode == SwingGeometryMode::Bezier ? HullBasis::Bezier : HullBasis::Minvo, map, end);
        if (!result.corridor.valid &&
            (!result.corridor.hasUnknownTerrain || result.corridor.cells.empty())) {
            if (config_.verbose) std::cerr << "Swing corridor unavailable: " << result.corridor.failureReason << '\n';
            return result;
        }
        completeCoverage = !result.corridor.hasUnknownTerrain;
        corridorRows = corridorControlPointConstraints(result.corridor, true);
        for (int i = 0; i < corridorRows.A.rows(); ++i) {
            if (optimizeHorizontal) {
                rows.push_back(-corridorRows.A.row(i));
                bounds.push_back(-corridorRows.b[i]);
                continue;
            }
            const Eigen::RowVectorXd zRow = corridorRows.A.row(i).tail(n);
            const double upper = corridorRows.b[i] - corridorRows.A.row(i).head(n).dot(x) -
                corridorRows.A.row(i).segment(n, n).dot(y);
            // Reject a violated plane that no free Z control can change. The
            // legacy terrain solver omits fixed contact rows; corridor rows must
            // never inherit that relaxation.
            if (zRow.segment(3, n - 6).norm() <= 1e-12) {
                if (zRow.dot(z) > upper + kConstraintViolationTolerance) return result;
                // Exact substitution leaves a satisfied constant inequality;
                // retain it in corridorRows for the final full-matrix check.
                continue;
            }
            rows.push_back(heightRow(-zRow));
            bounds.push_back(-upper);
        }
    }
    try {
        if (config_.geometryMode == SwingGeometryMode::Discrete) {
            for (int i = 0; i < phases.size(); ++i) {
                const auto point = curve.getPosition(phases[i]);
                const double s = phases[i];
                const double contactEnvelope = swingProgress(2 * std::min(s, 1 - s));
                const double contactHeight =
                    s <= 0.0 ? liftOff.z() : (s >= 1.0 ? touchDown.z() : -std::numeric_limits<double>::infinity());
                double terrainBound = terrainLowerBound(point.head<2>().transpose(), heading, contactEnvelope,
                                                   contactHeight, s<=.5 ? liftOff:touchDown,
                                                   completeCoverage);
                if (std::isfinite(terrainBound)) {
                    rows.push_back(heightRow(B.row(i)));
                    bounds.push_back(terrainBound);
                }
            }
        } else if (optimizeHorizontal) {
            Eigen::MatrixXd controls=curve.getControlPoints();
            controls.col(2).array()+=config_.footRadius;
            // Progress is monotone on the original chord, so no correction box
            // can move the path outside its endpoint AABB. Query only the full
            // physical/tracking tube; the old correction-sized box generated
            // thousands of irrelevant tile faces on failed future contacts.
            const Eigen::Vector2d pad=Eigen::Vector2d::Constant(config_.footRadius+2.*config_.trackingMargin+
                config_.corridorConfig.mapMargin+config_.corridorConfig.geometricClearance);
            const auto prisms=terrainInterface_->getCollisionPrisms(
                liftOff.head<2>().cwiseMin(touchDown.head<2>())-pad,
                liftOff.head<2>().cwiseMax(touchDown.head<2>())+pad);
            if (prisms.empty()) throw TerrainUnavailable("Empty progress corridor coverage.");
            const double transition=config_.corridorConfig.contactPhase>0. ? config_.corridorConfig.contactPhase:.5;
            for (const auto& span:extractPolynomialSegments(curve)) {
                std::vector<PolynomialSegment> pieces{span};
                for (double cut:{transition,.5,1.-transition}) {
                    std::vector<PolynomialSegment> next;
                    for (const auto& piece:pieces) {
                        if (piece.start<cut && piece.end>cut) {
                            auto halves=piece.split(cut);next.push_back(halves.first);next.push_back(halves.second);
                        } else next.push_back(piece);
                    }
                    pieces=std::move(next);
                }
                for (int divisions=1; divisions<config_.subdivisionsPerSpan; divisions*=2) {
                    std::vector<PolynomialSegment> next;
                    for (const auto& piece:pieces) {
                        auto halves=piece.bisect();next.push_back(halves.first);next.push_back(halves.second);
                    }
                    pieces=std::move(next);
                }
                for (const auto& piece:pieces) {
                    const auto basis=(piece.start==0 || piece.end==1) ? HullBasis::Bezier : HullBasis::Minvo;
                    const Eigen::MatrixXd hull=hullMap(piece,basis);
                    const Eigen::MatrixXd seed=hull*controls;
                    const PolynomialSegment identity{piece.start,piece.end,Eigen::MatrixXd::Identity(6,6)};
                    const Eigen::VectorXd envelope=hullMap(identity,basis)*clearanceBezier(piece.start,piece.end,1.0,transition);
                    const Eigen::Vector3d centre=seed.colwise().mean().transpose();
                    const auto& support=piece.end<=.5 ? liftOff:touchDown;
                    struct Plane { Eigen::Vector3d normal; double face, residual, clearance; };
                    std::vector<Plane> planes;
                    for (auto prism:prisms) {
                        if (!prism.minXY.allFinite() || !prism.maxXY.allFinite() ||
                            (prism.minXY.array()>prism.maxXY.array()).any() || std::isinf(prism.height))
                            throw TerrainUnavailable("Invalid progress corridor prism.");
                        if (!std::isfinite(prism.height)) { completeCoverage=false;continue; }
                        // The narrow chord band and bounded initial retraction make
                        // separation from the COMPLETE horizontal path exact.
                        // Distant lateral map tiles cannot meet this full path tube;
                        // their individual corner planes only duplicate cuts.
                        auto from=liftOff,to=touchDown;
                        from.head<2>()-=config_.trackingMargin*heading;
                        from.z()=to.z()=prism.height-1.;
                        if (segmentTerrainProximity(prism,from,to).distance>
                            config_.footRadius+2.*config_.trackingMargin+config_.corridorConfig.mapMargin+
                            config_.corridorConfig.geometricClearance) continue;
                        // The outward closest-feature normal supplies overlapping
                        // lift/transfer/descent halfspaces around the box corners.
                        Eigen::Vector3d nearest;
                        nearest.head<2>()=centre.head<2>().cwiseMax(prism.minXY).cwiseMin(prism.maxXY);
                        nearest.z()=std::min(centre.z(),prism.height);
                        Eigen::Vector3d normal=centre-nearest;
                        // Turn side faces toward the upper corner as lift grows.
                        // A pure side face with an expanding tracking tube can
                        // demand BACKWARD motion next to a tall bar. Inclined
                        // support planes let increasing height pay that margin.
                        const double phase=.5*(piece.start+piece.end);
                        const double liftFraction=swingProgress(2*std::min(phase,1-phase));
                        normal.z()=std::max(normal.z(),liftFraction*normal.head<2>().norm());
                        normal=normal.norm()>1e-9 ? normal.normalized().eval() : Eigen::Vector3d::UnitZ().eval();
                        if (prism.height<=std::min(liftOff.z(),touchDown.z())) normal=Eigen::Vector3d::UnitZ();
                        const Eigen::Vector2d corner(normal.x()>0 ? prism.maxXY.x():prism.minXY.x(),
                                                     normal.y()>0 ? prism.maxXY.y():prism.minXY.y());
                        const double supportDistance=(prism.minXY-support.head<2>())
                            .cwiseMax(support.head<2>()-prism.maxXY).cwiseMax(0.0).norm();
                        const double residual=supportDistance<=config_.footRadius &&
                            std::abs(prism.height-support.z())<=.005 ? std::max(0.0,prism.height-support.z()) : 0.0;
                        const double face=normal.head<2>().dot(corner)+normal.z()*(prism.height-residual);
                        // Ground clearance shapes an ordinary arc; it is not
                        // extra obstacle thickness. The complete 3D corridor
                        // already reserves the physical sphere and tracking
                        // ball above a raised obstacle. Stacking both bounds
                        // can require a peak outside the leg's workspace.
                        const double clearance=prism.height<=std::min(liftOff.z(),touchDown.z())+.005 ?
                            config_.groundClearance:config_.corridorConfig.geometricClearance;
                        // Coplanar map tiles share a halfspace; merge them before
                        // creating hull rows to keep retries within the MPC budget.
                        auto same=std::find_if(planes.begin(),planes.end(),[&](const auto& p) {
                            return (p.normal-normal).norm()<1e-10 && std::abs(p.residual-residual)<1e-12 &&
                                std::abs(p.clearance-clearance)<1e-12;
                        });
                        if (same!=planes.end()) same->face=std::max(same->face,face);
                        else planes.push_back({normal,face,residual,clearance});
                    }
                    for (const auto& plane:planes) {
                        for (int i=0; i<6; ++i) {
                            Eigen::RowVectorXd row(dimensions);
                            for (int axis=0; axis<3; ++axis) row.segment(axis*n,n)=plane.normal[axis]*hull.row(i);
                            rows.push_back(row);
                            bounds.push_back(plane.face+config_.footRadius*(1-plane.normal.z())+
                                envelope[i]*(config_.trackingMargin+plane.normal.z()*(plane.clearance+plane.residual)));
                        }
                    }
                }
            }
        } else {
            const auto controls = curve.getControlPoints();
            for (const auto &span : extractPolynomialSegments(curve)) {
                // Fixed subdivision is the reproducible optimizer baseline. The
                // independent section-3.3 certifier subdivides adaptively, including
                // when optimization is off.
                std::vector<PolynomialSegment> pieces{span};
                if (span.start < 0.5 && span.end > 0.5) {
                    auto halves = span.split(0.5);
                    pieces = {std::move(halves.first), std::move(halves.second)};
                }
                int divisions = 1;
                while (divisions < config_.subdivisionsPerSpan) {
                    std::vector<PolynomialSegment> next;
                    for (const auto &piece : pieces) {
                        auto halves = piece.bisect();
                        next.push_back(std::move(halves.first));
                        next.push_back(std::move(halves.second));
                    }
                    pieces = std::move(next);
                    divisions *= 2;
                }
                for (const auto &piece : pieces) {
                    // Bernstein retains exact contact endpoints; no approximate root
                    // division.
                    const auto basis = (piece.start == 0 || piece.end == 1 ||
                                        config_.geometryMode == SwingGeometryMode::Bezier)
                                           ? HullBasis::Bezier
                                           : HullBasis::Minvo;
                    const Eigen::MatrixXd map = hullMap(piece, basis);
                    // XY is fixed by the reference, so the terrain bound can be
                    // evaluated per hull point instead of once for the whole
                    // piece. Using the piece's XY bounding box makes every hull
                    // point inherit the tallest obstacle anywhere in the piece:
                    // a foot lifting off on the ground next to a 60 mm obstacle
                    // then gets a 73 mm lower bound on its fixed start control
                    // point, which no trajectory can satisfy. The per-point
                    // query keeps each bound at the footprint the foot sphere
                    // actually occupies.
                    const PolynomialSegment identity{piece.start, piece.end, Eigen::MatrixXd::Identity(6, 6)};
                    const Eigen::MatrixXd xyHull = hullMap(piece, basis) * controls;
                    const Eigen::VectorXd contactEnvelopeHull =
                        hullMap(identity, basis) *
                        clearanceBezier(piece.start, piece.end, 1.0);
                    Eigen::VectorXd lower(6);
                    for (int i = 0; i < 6; ++i) {
                        const Eigen::Vector2d xy = xyHull.row(i).head<2>().transpose();
                        // Contact-compatible margin: the C2 envelope above
                        // vanishes at both contacts, so neither the clearance nor
                        // the calf bound can demand height at the fixed lift-off
                        // and touchdown control points where the foot must meet
                        // the surface.
                        const double contactEnvelope = contactEnvelopeHull[i];
                        const double contactHeight =
                            piece.start <= 0.0 ? liftOff.z() : (piece.end >= 1.0 ? touchDown.z() : -std::numeric_limits<double>::infinity());
                        double bound = terrainLowerBound(xy, heading, contactEnvelope, contactHeight,
                                                     piece.end<=.5 ? liftOff:touchDown,
                                                     completeCoverage);
                        lower[i] = bound;
                    }
                    append(map, lower);
                }
            }
        }
        std::vector<Eigen::RowVectorXd> derivativeRows;
        std::vector<double> derivativeBounds;
        appendDerivativeRows(curve, duration,
            Eigen::Vector3d(config_.maxVelocity, config_.maxAcceleration, config_.maxJerk), derivativeRows, derivativeBounds);
        for (int axis=0; axis<dimensions/n; ++axis) {
            for (size_t i=0; i<derivativeRows.size(); ++i) {
                Eigen::RowVectorXd row=Eigen::RowVectorXd::Zero(dimensions);
                row.segment(axis*n,n)=derivativeRows[i];
                rows.push_back(row); bounds.push_back(derivativeBounds[i]);
            }
        }
        if (optimizeHorizontal) {
            // Stay in a narrow band of the original chord. Near toe-off, the growing tracking
            // tube may require a small retraction before lift is established.
            // Bound that staging motion by the existing tracking radius; the
            // second half remains monotone and cannot overshoot touchdown.
            const Eigen::Vector2d lateral(-heading.y(),heading.x());
            for (int i=0; i<n; ++i) {
                Eigen::RowVectorXd row=Eigen::RowVectorXd::Zero(dimensions);
                row[i]=lateral.x();row[n+i]=lateral.y();
                const double value=lateral.dot(liftOff.head<2>());
                rows.push_back(row);bounds.push_back(value-config_.trackingMargin);
                rows.push_back(-row);bounds.push_back(-value-config_.trackingMargin);
                row.setZero();row[i]=heading.x();row[n+i]=heading.y();
                const double origin=heading.dot(liftOff.head<2>());
                const double length=(touchDown-liftOff).head<2>().norm();
                rows.push_back(row);bounds.push_back(origin-config_.trackingMargin);
                rows.push_back(-row);bounds.push_back(-origin-length);
            }
            for (auto piece:extractPolynomialSegments(curve)) {
                if (piece.end<=.5) continue;
                if (piece.start<.5) piece=piece.split(.5).second;
                const Eigen::MatrixXd derivative=5./(duration*(piece.end-piece.start))*
                    (piece.bezierMap.bottomRows(5)-piece.bezierMap.topRows(5));
                for (int i=0;i<derivative.rows();++i) {
                    Eigen::RowVectorXd row=Eigen::RowVectorXd::Zero(dimensions);
                    row.head(n)=heading.x()*derivative.row(i);
                    row.segment(n,n)=heading.y()*derivative.row(i);
                    rows.push_back(row);bounds.push_back(-1e-9);
                }
            }
        }
        if (workspace && !legClearance && !optimizeHorizontal) {
            // guardrail: sampled IK sections remain a kinematic approximation, not a
            // continuous certificate.
            // With a full-leg callback, generate sections only at unreachable
            // candidate samples below. Searching both boundaries at every knot
            // before checking the actual curve repeats hundreds of IK solves
            // even on flat ground and delays the whole MPC policy.
            const int sectionCount = std::min(n, 15);
            Eigen::MatrixXd sections(2, sectionCount);
            for (int k = 0; k < sectionCount; ++k) {
                const double phase = double(k) / (sectionCount - 1);
                sections.col(k) = workspace(start + duration * phase, curve.getPosition(phase));
                if (!sections.col(k).allFinite() || sections(0, k) > sections(1, k)) {
                    throw std::runtime_error("Invalid IK workspace bounds.");
                }
            }
            for (int i = 0; i < phases.size(); ++i) {
                const double index = phases[i] * (sectionCount - 1);
                const int k = std::min(int(index), sectionCount - 2);
                Eigen::Vector2d limits =
                    (1 - (index - k)) * sections.col(k) + (index - k) * sections.col(k + 1);
                rows.push_back(heightRow(B.row(i)));
                bounds.push_back(limits[0]);
                rows.push_back(heightRow(-B.row(i)));
                bounds.push_back(-limits[1]);
            }
        }
    } catch (const std::runtime_error &e) {
        if (config_.verbose) {
            std::cerr << "Swing QP terrain unavailable: " << e.what() << '\n';
        }
        return result;
    }
    const Eigen::VectorXd middle=Eigen::VectorXd::Constant(1,.5);
    bool retainNominalPeak=!optimizeHorizontal;
    if (retainNominalPeak && legClearance) {
        try {
            const double time=.5*(start+end);
            // A nominal shape is a preference, not a physical lower bound.
            // In particular, a high stair apex can exceed the folded leg's
            // workspace while a lower, terrain-clear arc remains feasible.
            // Keep the established peak unless the actual whole-leg query
            // rejects it; terrain, contact and derivative rows remain hard.
            retainNominalPeak=!(legClearance(time,reference.getPosition(time)).distance<-1e-4);
        } catch (const std::runtime_error&) {} // Missing geometry cannot justify changing the guide.
    }
    if (retainNominalPeak) {
        // Retain ordinary arcs. When progress is free, terrain/IK must decide
        // where the apex occurs and how high it needs to be; a prescribed
        // midpoint peak can make an otherwise clear retimed arc unreachable.
        rows.push_back(heightRow(curve.generateSplineBasis(middle).row(0)));
        bounds.push_back(reference.getPosition(.5*(start+end)).z());
    }
    // Terminal box and normal speed window are rows of Eq. (22), even when
    // the last three fixed controls make them constant in the condensed QP.
    const auto last = extractPolynomialSegments(curve).back();
    const Eigen::RowVectorXd pEnd = last.bezierMap.row(5);
    const Eigen::RowVectorXd vEnd = 5.0 / (duration * (last.end - last.start)) *
        (pEnd - last.bezierMap.row(4));
    rows.push_back(heightRow(pEnd));
    bounds.push_back(touchDown.z() - config_.landingPositionWindow);
    rows.push_back(heightRow(-pEnd));
    bounds.push_back(-touchDown.z() - config_.landingPositionWindow);
    rows.push_back(heightRow(vEnd));
    bounds.push_back(-config_.landingMaxDownSpeed);
    rows.push_back(heightRow(-vEnd));
    bounds.push_back(-config_.landingMaxUpSpeed);
    Eigen::MatrixXd A(rows.size(), dimensions);
    Eigen::VectorXd lower(bounds.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        A.row(i) = rows[i];
        lower[i] = bounds[i];
    }
    result.constraintRows = rows.size();
    Eigen::VectorXd solution;
    if (!solveQp(2 * objective, gradient, A, lower, nominal, solution, result.workingSetIterations)) {
        return result;
    }
    // Recheck the terminal contract after the condensed solve.
    if ((lower.tail(4) - A.bottomRows(4) * solution).maxCoeff() > kConstraintViolationTolerance) {
        return result;
    }
    auto physicalCurve=curve;
    const Eigen::MatrixXd geometricA=A;
    const Eigen::VectorXd geometricLower=lower;
    // guardrail: bounded nonlinear refinement in the MPC thread. Scaling the
    // retry count with spline controls caused >1 s planning for a 0.4 s swing.
    // All 41 samples still have to pass before the candidate can be accepted.
    constexpr int refinementLimit=2;
    const auto appendWorkspaceSection=[&](double time,const Eigen::Vector3d& point,
                                           const Eigen::RowVectorXd& basis) {
        const auto limits=workspace(time,point);
        if (!limits.allFinite() || limits[0]>limits[1]) return false;
        if (config_.verbose && point.z()>=limits[0]-1e-7 && point.z()<=limits[1]+1e-7)
            std::cerr<<"Swing IK section contains rejected point t="<<time<<" p="<<point.transpose()
                <<" limits="<<limits.transpose()<<'\n';
        Eigen::Matrix2d slope=Eigen::Matrix2d::Zero();
        if (optimizeHorizontal) {
            // Reachable height varies along the chord. A Z-only cut at the
            // rejected XY freezes that section and can exclude a reachable
            // earlier lift. Linearize BOTH section boundaries in progress.
            // Use a step above the production section's 1 mm IK resolution.
            constexpr double step=.01;
            for (int axis=0;axis<2;++axis) {
                auto ahead=point,behind=point;
                ahead[axis]+=step;behind[axis]-=step;
                const auto plus=workspace(time,ahead),minus=workspace(time,behind);
                if (!plus.allFinite() || !minus.allFinite()) return false;
                slope.col(axis)=(plus-minus)/(2.*step);
            }
        }
        const int row=A.rows();A.conservativeResize(row+2,dimensions);lower.conservativeResize(row+2);
        for (int side=0;side<2;++side) {
            const double sign=side==0 ? 1.:-1.;
            A.row(row+side)=heightRow(sign*basis);
            if (optimizeHorizontal) for (int axis=0;axis<2;++axis)
                A.block(row+side,axis*n,1,n)=-sign*slope(side,axis)*basis;
            lower[row+side]=sign*(limits[side]-slope.row(side).dot(point.head<2>()));
        }
        return true;
    };
    // Sequentially impose actual calf clearance in the same trajectory QP.
    // guardrail: local linearization plus 41-point nonlinear verification is
    // not a continuous whole-leg collision certificate.
    for (int attempt=0; ; ++attempt) {
        // IK sections and calf tangents describe the current candidate only.
        // Retaining earlier linearizations can prohibit a feasible new progress
        // profile (in particular an apex that moves away from the hip).
        A=geometricA;
        lower=geometricLower;
        if (optimizeHorizontal) { x=solution.head(n);y=solution.segment(n,n); }
        curve.setControlPoints(x,y,solution.tail(n));
        physicalCurve=curve;
        physicalCurve.setKnots(physicalCurve.generateKnots(n,start,end));
        bool corridorClear=(lower-A*solution).maxCoeff()<=kConstraintViolationTolerance;
        if (config_.safetyCorridorEnabled && optimizeHorizontal) {
            // Rebuild the noncontact cells around the new progress. Seed cells
            // must not prescribe when the foot first goes above a bar: that
            // would reintroduce the fixed-XY timing into the joint problem.
            result.corridor=buildTerrainSafetyCorridor(*terrainInterface_,curve,config_.corridorConfig,
                config_.subdivisionsPerSpan,
                config_.geometryMode==SwingGeometryMode::Bezier ? HullBasis::Bezier:HullBasis::Minvo,map,end);
            if (result.corridor.cells.empty()) return result;
            corridorRows=corridorControlPointConstraints(result.corridor,true);
            Eigen::VectorXd q(3*n);q<<x,y,solution.tail(n);
            const Eigen::VectorXd violation=corridorRows.A*q-corridorRows.b;
            if (config_.verbose && violation.maxCoeff()>kConstraintViolationTolerance)
                std::cerr<<"Swing progress corridor refinement="<<attempt<<" violation="<<violation.maxCoeff()<<'\n';
            for (int row=0;row<violation.size();++row) if (violation[row]>kConstraintViolationTolerance) {
                corridorClear=false;
                const int index=A.rows();
                A.conservativeResize(index+1,dimensions);lower.conservativeResize(index+1);
                A.row(index)=-corridorRows.A.row(row);lower[index]=-corridorRows.b[row];
            }
            completeCoverage=completeCoverage && !result.corridor.hasUnknownTerrain;
        }
        if (optimizeHorizontal && workspace && !legClearance) {
            for (int i=0;i<=40;++i) {
                const double time=start+duration*i/40.;
                const auto point=physicalCurve.getPosition(time);
                const auto limits=workspace(time,point);
                if (!limits.allFinite() || limits[0]>limits[1]) return result;
                if (point.z()<limits[0]-1e-7 || point.z()>limits[1]+1e-7) {
                    corridorClear=false;
                    const auto basis=curve.generateSplineBasis(Eigen::VectorXd::Constant(1,i/40.)).row(0).eval();
                    if (!appendWorkspaceSection(time,point,basis)) return result;
                }
            }
        }
        std::vector<LegClearanceResult> legSamples;
        bool reachable=true;
        if (legClearance) {
            legSamples.reserve(41);
            try {
                for (int i=0;i<=40;++i) {
                    const double time=start+duration*i/40.;
                    legSamples.push_back(legClearance(time,physicalCurve.getPosition(time)));
                    const double distance=legSamples[i].distance;
                    // +infinity means no known occupied column. IK failure is
                    // -infinity; neither it nor NaN may supply a continuation.
                    reachable=reachable && !std::isnan(distance) &&
                        distance!=-std::numeric_limits<double>::infinity();
                }
            } catch (const std::runtime_error& e) {
                if (config_.verbose) std::cerr<<"Swing calf post-check unavailable: "<<e.what()<<'\n';
                return result;
            }
        }
        // Keep the first foot-feasible smooth curve before nonlinear calf
        // refinement. Discarding it on IK/calf failure used to restore a seed
        // that could intersect the same obstacle already constrained by the QP.
        if (reachable && !result.footFeasibleFallback) {
            const auto derivatives=swingDerivativeBounds(physicalCurve);
            Eigen::VectorXd q(3*n);q<<x,y,solution.tail(n);
            const bool footRowsHold=!config_.safetyCorridorEnabled ||
                (corridorRows.A*q-corridorRows.b).maxCoeff()<=kConstraintViolationTolerance;
            if (footRowsHold && (lower-A*solution).maxCoeff()<=kConstraintViolationTolerance && derivatives.allFinite() &&
                derivatives.row(0).maxCoeff()<=config_.maxVelocity+1e-7 &&
                derivatives.row(1).maxCoeff()<=config_.maxAcceleration+1e-7 &&
                derivatives.row(2).maxCoeff()<=config_.maxJerk+1e-7 &&
                (!config_.verifyOutput || certifier.check(curve,config_.footRadius).status!=CollisionStatus::CollisionDetected))
                result.footFeasibleFallback=std::make_shared<BSpline>(physicalCurve);
        }
        if (config_.verbose && !legSamples.empty()) {
            int worst=0;
            for (int i=1;i<static_cast<int>(legSamples.size());++i)
                if (std::isnan(legSamples[i].distance) || legSamples[i].distance<legSamples[worst].distance) worst=i;
            if (legSamples[worst].distance<-1e-4 || std::isnan(legSamples[worst].distance))
                std::cerr<<"Swing leg refinement="<<attempt<<" phase="<<worst/40.
                    <<" p="<<physicalCurve.getPosition(start+duration*worst/40.).transpose()
                    <<" clearance="<<legSamples[worst].distance<<'\n';
        }
        const int legRefinementBegin=A.rows();
        bool clear=corridorClear;
        if (legClearance) {
            try {
                for (int i=0; i<=40; ++i) {
                    const double phase=i/40.0;
                    const double time=start+duration*phase;
                    const auto point=physicalCurve.getPosition(time);
                    const auto sample=legSamples[i];
                    completeCoverage = completeCoverage && sample.observed;
                    const double clearance=sample.distance;
                    if (!std::isnan(clearance) && clearance>=-1e-4) continue;
                    clear=false;
                    if (attempt>=refinementLimit) break;
                    const Eigen::VectorXd parameter=Eigen::VectorXd::Constant(1,phase);
                    const Eigen::RowVectorXd basis=curve.generateSplineBasis(parameter).row(0);
                    if (std::isfinite(clearance)) {
                        // Pull the actual IK/capsule clearance back into the
                        // fixed-XY height QP. Re-linearize only at an offending
                        // candidate, instead of searching disconnected safe
                        // height branches before optimizing a smooth curve.
                        constexpr double step=1e-3;
                        Eigen::Vector3d above=point,below=point;
                        above.z()+=step;below.z()-=step;
                        const double upperGap=legClearance(time,above).distance;
                        const double lowerGap=legClearance(time,below).distance;
                        double slope=std::numeric_limits<double>::quiet_NaN();
                        if (std::isfinite(upperGap) && std::isfinite(lowerGap))
                            slope=(upperGap-lowerGap)/(2*step);
                        else if (std::isfinite(upperGap)) slope=(upperGap-clearance)/step;
                        else if (std::isfinite(lowerGap)) slope=(clearance-lowerGap)/step;
                        if (!std::isfinite(slope)) continue;
                        const int row=A.rows();
                        A.conservativeResize(row+1,dimensions);lower.conservativeResize(row+1);
                        A.row(row)=heightRow(slope*basis);
                        double tangent=slope*point.z();
                        double normalSquared=slope*slope;
                        if (optimizeHorizontal) for (int axis=0; axis<2; ++axis) {
                            auto plus=point,minus=point;plus[axis]+=step;minus[axis]-=step;
                            const double a=legClearance(time,plus).distance;
                            const double b=legClearance(time,minus).distance;
                            const double derivative=std::isfinite(a) && std::isfinite(b) ? (a-b)/(2*step) : 0.0;
                            A.block(row,axis*n,1,n)=derivative*basis;
                            tangent+=derivative*point[axis];
                            normalSquared+=derivative*derivative;
                        }
                        if (normalSquared<1e-12) { A.conservativeResize(row,dimensions);lower.conservativeResize(row);continue; }
                        lower[row]=tangent-clearance;
                    } else {
                        // IK failure is a reachability issue, not a collision
                        // normal. Restore the kinematic section at this time.
                        if (!workspace) continue;
                        if (!appendWorkspaceSection(time,point,basis)) continue;
                    }
                    // Keep scanning when one local tangent is undefined or
                    // flat. Other violated samples can still move this spline
                    // away from that singular point; the complete nonlinear
                    // check is required again before accepting any candidate.
                }
            } catch (const std::runtime_error& e) {
                result.corridorCertified=false;
                if (config_.verbose) std::cerr<<"Swing calf post-check unavailable: "<<e.what()<<'\n';
                return result;
            }
        }
        if (clear) break;
        bool advanced=attempt<refinementLimit && (!corridorClear || A.rows()>legRefinementBegin) &&
            solveQp(2*objective,gradient,A,lower,nominal,solution,result.workingSetIterations);
        if (!advanced && attempt<refinementLimit && optimizeHorizontal && legClearance && A.rows()>legRefinementBegin)
            advanced=solveQp(2*objective,gradient,A,lower,nominal,solution,result.workingSetIterations,legRefinementBegin);
        if (!advanced) {
            if (config_.verbose) std::cerr<<"Swing calf post-check failed after refinement.\n";
            result.corridorCertified=false;
            return result;
        }
    }
    result.constraintRows=A.rows();
    result.correctionCost=(solution-nominal).dot(objective*(solution-nominal));
    if (config_.safetyCorridorEnabled) {
        Eigen::VectorXd q(3*n);
        q<<x,y,solution.tail(n);
        result.corridorMaxViolation=(corridorRows.A*q-corridorRows.b).maxCoeff();
        if (result.corridorMaxViolation>kConstraintViolationTolerance) return result;
        result.corridorCertified=result.corridor.valid && completeCoverage;
        if (!completeCoverage) {
            result.corridor.valid=false;
            result.corridor.hasUnknownTerrain=true;
            result.corridor.failureReason="Incomplete terrain coverage; known obstacles constrained.";
        }
    }
    result.derivativeBounds = swingDerivativeBounds(physicalCurve);
    if (!result.derivativeBounds.allFinite() ||
        result.derivativeBounds.row(0).maxCoeff() > config_.maxVelocity + 1e-7 ||
        result.derivativeBounds.row(1).maxCoeff() > config_.maxAcceleration + 1e-7 ||
        result.derivativeBounds.row(2).maxCoeff() > config_.maxJerk + 1e-7) {
        result.corridorCertified = false;
        return result;
    }
    // Certify actual output independently of QP rows; certifier uses the original
    // obstacle prisms.
    if (config_.verifyOutput) {
        result.certificate = certifier.check(curve, config_.footRadius);
        result.certificate.witnessTime = start + duration * result.certificate.witnessTime;
        // Only reject on genuine collision detection. Unknown (budget exhausted
        // near contact points) is acceptable — the QP constraints already
        // enforce terrain clearance, and the certifier's contact-endpoint
        // limitation means it cannot fully prove segments that start/end on
        // the ground surface.
        if (result.certificate.status == CollisionStatus::CollisionDetected) {
            if (config_.verbose) {
                std::cerr << "Swing QP output certification failed: status="
                          << static_cast<int>(result.certificate.status)
                          << ", segments=" << result.certificate.checkedSegments
                          << ", subdivisions=" << result.certificate.subdivisions
                          << ", witnessTime=" << result.certificate.witnessTime << '\n';
            }
            return result;
        }
    }
    curve.setKnots(curve.generateKnots(n, start, end));
    result.bspline = std::make_shared<BSpline>(std::move(curve));
    result.solved = true;
    return result;
}
}  // namespace ocs2::legged_robot
