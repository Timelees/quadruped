#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryQPOptimizer.h"
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <qpOASES.hpp>

// 阅读主线：参考曲线拟合 → 目标函数 → 地形/走廊/导数约束 → Z 控制点 QP → 整腿检查 → 输出复核。
// 当前优化器固定参考轨迹的 X/Y，仅优化中间 Z 控制点；不会搜索新的横向绕障路线。
// 内部曲线参数为 s∈[0,1]，对外输出节点恢复为物理时间 t∈[start,end]。
namespace {
constexpr double kConstraintViolationTolerance = 1e-9;
// 五次平滑阶跃：两端的一、二阶导数均为零，用于接触附近平滑释放净空裕量。
double swingProgress(double s) { return s * s * s * (10.0 + s * (-15.0 + 6.0 * s)); }
// Three control points at each end fix position, velocity and acceleration.
// 拟合只调整第 3 到 n-4 个控制点；两端各三个控制点已给定，用于保持位置/速度/加速度边界。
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
// 对每段 Bernstein 控制点逐阶差分，并除以物理段时长，得到速度、加速度、jerk 的充分上界。
// 每个上界拆成正负两行，统一写成 A*z >= lower；约束的是完整轨迹，不只是修正量。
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
// Each half is quintic; split at 0.5 before changing basis.
// 将接触净空包络转换为分段五次 Bezier 控制点，供连续凸包约束使用，避免仅采样检查净空。
Eigen::VectorXd clearanceBezier(double a, double b, double maximum) {
    Eigen::VectorXd power = Eigen::VectorXd::Zero(6), bezier = power;
    const double origin = a >= 0.5 ? 2 * (1 - a) : 2 * a;
    const double slope = a >= 0.5 ? -2 * (b - a) : 2 * (b - a);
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
// 计算给定 XY 凸包顶点的参考 Z 下界：同时考虑足球半径、地形、可选小腿包络及跟踪裕量。
// 注意样条 Z 表示“球心高度减足球半径”；支撑面小残差按接触包络衰减，真正凸起障碍仍是硬约束。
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
    // 基矩阵在归一化时间上预计算并复用；每次摆动只根据持续时间换算物理导数。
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
                                         int &iterations) const {
    // 决策变量为 delta_z[3:n-3]，最终 z=z_ref+delta_z；端点六个修正量固定为零。
    // 因而固定边界上的违约无法靠中间控制点修复，必须直接判失败。
    const int nV = static_cast<int>(refControlZ.size()) - 6;
    const int nC = static_cast<int>(lowerBounds.size());
    const int nQpVariables = nV;
    // Solve for a correction to the nominal spline. Fixed endpoint corrections
    // are zero. This avoids cancellation between H*c_ref and the tracking
    // gradient with jerk costs.
    using QpMatrix = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    using QpVector = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>;
    // 统一缩放目标函数改善条件数，不改变各代价项的相对权重。
    const double objectiveScale = hessian.block(3, 3, nV, nV).diagonal().maxCoeff();
    QpMatrix H = QpMatrix::Zero(nQpVariables, nQpVariables);
    H.topLeftCorner(nV, nV) = (hessian.block(3, 3, nV, nV) / objectiveScale).cast<qpOASES::real_t>();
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
    // Maximum allowed primal correction norm to prevent divergence.
    // If the QP solution exceeds this, we fall back to the reference.
    // 下方实际阈值为 1.0 m 的修正向量二范数；它是数值发散保护，不是允许脚部移动 1 m。
    constexpr double kMaxPrimalNorm = 1.0;
    // Build the QP constraint matrix from the free-variable columns only.
    // A small free-variable coefficient is still a real collision constraint.
    // Normalize these rows below instead of discarding them.
    constexpr double kMinFreeVariableNorm = 1e-12;
    // 先筛出能被自由变量改变的约束行；其余常量行也逐行检查，不能通过删除它们掩盖不可行。
    std::vector<int> activeRows;
    activeRows.reserve(nC);
    int infeasibleFixedRows = 0;
    for (int row = 0; row < nC; ++row) {
        const double freeNorm = constraints.row(row).segment(3, nV).norm();
        if (freeNorm > kMinFreeVariableNorm) {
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
        const Eigen::VectorXd freeCoefficients = constraints.row(row).segment(3, nV);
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
        A.row(i) = freeCoefficients.cast<qpOASES::real_t>() / static_cast<qpOASES::real_t>(scale);
        lbA[i] = static_cast<qpOASES::real_t>(
            (lowerBounds[row] - constraints.row(row).dot(refControlZ)) / scale);
    }
    const int nUsable = nActive;
    QpVector g = (gradient.segment(3, nV) / objectiveScale).cast<qpOASES::real_t>();
    // Constraint generation: solve a subset, then check EVERY active row.
    // A subset optimum feasible for all active rows is also optimal for the
    // full convex QP. Constant rows were checked against the reference above.
    // 约束生成法：先解小规模子问题，再查全部硬约束，将最严重的违约行加入下一轮。
    // 只有完整约束集均满足，才接受解；工作集预算耗尽或反复违约均返回失败。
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
        const auto status = problem.init(H.data(), g.data(), selectedA.data(), variableLower.data(),
                                         variableUpper.data(), selectedLower.data(), nullptr, nWSR,
                                         nullptr, primal.data());
        budget -= std::max(1, static_cast<int>(nWSR));
        iterations = config_.qpMaxWorkingSetRecalculations - budget;
        if (status != qpOASES::SUCCESSFUL_RETURN ||
            problem.getPrimalSolution(primal.data()) != qpOASES::SUCCESSFUL_RETURN) {
            // std::cerr << "Swing QP failed: status=" << status << ", generated=" << workingRows.size()
            //           << ", remaining=" << budget << '\n';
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
        solution.segment(3, nV) += primal.head(nV).cast<double>();
        for (int i = 0; i < nUsable; ++i) {
            const double r = constraints.row(activeRows[i]).dot(solution) - lowerBounds[activeRows[i]];
            if (r < worstResidual) {
                worstResidual = r;
                worstActive = i;
            }
        }
        if (worstActive < 0 || worstResidual >= -kConstraintViolationTolerance) {
            // Every free row and every fixed contact row is satisfied.
            // if (config_.verbose) {
            //     std::cerr << "Swing QP solved: variables=" << nV << ", active_constraints=" << nUsable
            //               << "/" << nC << ", generated=" << workingRows.size()
            //               << ", iterations=" << config_.qpMaxWorkingSetRecalculations - budget
            //               << ", fixed_rows_out_of_bound=" << infeasibleFixedRows << '\n';
            // }
            iterations = config_.qpMaxWorkingSetRecalculations - budget;
            return true;
        }
        if (budget <= 0 || std::find(workingRows.begin(), workingRows.end(), worstActive) != workingRows.end()) {
            const int origRow = activeRows[worstActive];
            // std::cerr << "Swing QP constraint generation failed: row=" << origRow
            //           << ", residual=" << worstResidual << ", remaining=" << budget << '\n';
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

    // 先把不同控制点数的输入样条拟合到固定 QP 样条空间，Z 两端继承原参考的物理导数。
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
    // 若调用方已有完整 XYZ 参考，保留其抬升/前移时序；仅高度样条的旧入口才补 smoothstep XY。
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
        boundary.head<3>().setConstant(liftOffPos3d[axis]);
        boundary.tail<3>().setConstant(touchDownPos3d[axis]);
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
    if (!std::isfinite(start) || !std::isfinite(end) || end <= start || !liftOff.allFinite() ||
        !touchDown.allFinite()) {
        throw std::invalid_argument("Finite endpoints and positive swing duration are required.");
    }
    // 阶段 1：拟合参考并生成归一化样条。失败分支返回默认 solved=false，调用方负责选择延续轨迹。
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
    // 阶段 2：构造二次代价。第 k 阶物理导数为归一化导数 / duration^k，平方代价缩放 duration^(2k)。
    // tracking 惩罚对参考的修正，jerk 惩罚修正后的总轨迹；后者会产生非零线性项。
    Eigen::MatrixXd gram[4];
    for (int order=0;order<=3;++order)
        gram[order]=derivativeGram_[order]/std::pow(duration,2*order);
    Eigen::MatrixXd tracking=config_.positionTrackingWeight*gram[0]+
        config_.velocityTrackingWeight*gram[1]+config_.accelerationTrackingWeight*gram[2];
    tracking.diagonal().array()+=config_.controlPointTrackingWeight+config_.hessianRegularization;
    const Eigen::MatrixXd jerk=config_.jerkSmoothnessWeight*gram[3];
    const Eigen::MatrixXd objective=tracking+jerk;
    // For z=z_ref+delta, TOTAL jerk adds this linear term. Minimizing
    // delta's jerk alone preserves a flat-topped or oscillatory reference.
    const Eigen::VectorXd gradient=2*jerk*z;
    std::vector<Eigen::RowVectorXd> rows;
    std::vector<double> bounds;
    auto append = [&](const Eigen::MatrixXd &map, const Eigen::VectorXd &lower) {
        for (int i = 0; i < map.rows(); ++i) {
            if (lower[i] == -std::numeric_limits<double>::infinity()) continue;
            rows.push_back(map.row(i));
            bounds.push_back(lower[i]);
        }
    };
    // Endpoint heading for the optional legacy calf envelope. Production calf
    // geometry uses IK at the actual fitted XY position instead.
    Eigen::Vector2d heading = (touchDown - liftOff).head<2>();
    heading = heading.norm() > 1e-9 ? heading.normalized() : Eigen::Vector2d::Zero();
    // Build immutable 3D cells in sphere-centre coordinates. Retain all planes;
    // project onto Z only after substituting the fixed reference XY controls.
    // 阶段 3：三维走廊为 A*[x;y;z]<=b；代入固定 x/y 后得到仅含 z 的线性行。
    // 原始三维矩阵保留到末尾复核，防止消元时遗漏固定端点的平面约束。
    CorridorLinearConstraints corridorRows;
    if (config_.safetyCorridorEnabled) {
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
            rows.push_back(-zRow);
            bounds.push_back(-upper);
        }
    }
    try {
        // 离散模式仅约束采样点；Bezier/MINVO 模式约束细分段的六个凸包顶点，覆盖连续区间。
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
                    rows.push_back(B.row(i));
                    bounds.push_back(terrainBound);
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
        // 地形几何行之后，追加完整曲线的速度/加速度/jerk 硬边界。
        appendDerivativeRows(curve, duration,
            Eigen::Vector3d(config_.maxVelocity, config_.maxAcceleration, config_.maxJerk), rows, bounds);
        if (workspace && !legClearance) {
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
                rows.push_back(B.row(i));
                bounds.push_back(limits[0]);
                rows.push_back(-B.row(i));
                bounds.push_back(-limits[1]);
            }
        }
    } catch (const std::runtime_error &e) {
        if (config_.verbose) {
            std::cerr << "Swing QP terrain unavailable: " << e.what() << '\n';
        }
        return result;
    }
    // 保留参考中点高度下界，防止只追求平滑而把摆动高度压低。随后追加落足位置和垂直速度窗口。
    const Eigen::VectorXd middle=Eigen::VectorXd::Constant(1,.5);
    rows.push_back(curve.generateSplineBasis(middle).row(0));
    bounds.push_back(reference.getPosition(.5*(start+end)).z());
    // Terminal box and normal speed window are rows of Eq. (22), even when
    // the last three fixed controls make them constant in the condensed QP.
    const auto last = extractPolynomialSegments(curve).back();
    const Eigen::RowVectorXd pEnd = last.bezierMap.row(5);
    const Eigen::RowVectorXd vEnd = 5.0 / (duration * (last.end - last.start)) *
        (pEnd - last.bezierMap.row(4));
    rows.push_back(pEnd);
    bounds.push_back(touchDown.z() - config_.landingPositionWindow);
    rows.push_back(-pEnd);
    bounds.push_back(-touchDown.z() - config_.landingPositionWindow);
    rows.push_back(vEnd);
    bounds.push_back(-config_.landingMaxDownSpeed);
    rows.push_back(-vEnd);
    bounds.push_back(-config_.landingMaxUpSpeed);
    Eigen::MatrixXd A(rows.size(), n);
    Eigen::VectorXd lower(bounds.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        A.row(i) = rows[i];
        lower[i] = bounds[i];
    }
    result.constraintRows = rows.size();
    Eigen::VectorXd solution;
    // 阶段 4：以 delta_z 为变量求解；2*objective 对应 qpOASES 的 1/2*x^T*H*x 约定。
    if (!solveQp(2 * objective, gradient, A, lower, z, solution, result.workingSetIterations)) {
        return result;
    }
    // Recheck the terminal contract after the condensed solve.
    if ((lower.tail(4) - A.bottomRows(4) * solution).maxCoeff() > kConstraintViolationTolerance) {
        return result;
    }
    auto physicalCurve=curve;
    // Sequentially impose actual calf clearance in the same trajectory QP.
    // guardrail: local linearization plus 41-point nonlinear verification is
    // not a continuous whole-leg collision certificate.
    // 阶段 5：检查真实 IK/小腿胶囊净空，发现违规样本后加局部线性切平面，最多再修正两轮。
    // 这是有界次数的采样非线性检查，不等价于整条小腿的连续碰撞证明。
    for (int attempt=0; ; ++attempt) {
        curve.setControlPoints(x,y,solution);
        physicalCurve=curve;
        physicalCurve.setKnots(physicalCurve.generateKnots(n,start,end));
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
        // 保存满足足端约束的候选，供整腿检查失败时降级延续；它本身不带小腿安全证书。
        if (reachable && !result.footFeasibleFallback) {
            const auto derivatives=swingDerivativeBounds(physicalCurve);
            Eigen::VectorXd q(3*n);q<<x,y,solution;
            const bool footRowsHold=!config_.safetyCorridorEnabled ||
                (corridorRows.A*q-corridorRows.b).maxCoeff()<=kConstraintViolationTolerance;
            if (footRowsHold && derivatives.allFinite() &&
                derivatives.row(0).maxCoeff()<=config_.maxVelocity+1e-7 &&
                derivatives.row(1).maxCoeff()<=config_.maxAcceleration+1e-7 &&
                derivatives.row(2).maxCoeff()<=config_.maxJerk+1e-7 &&
                (!config_.verifyOutput || certifier.check(curve,config_.footRadius).status!=CollisionStatus::CollisionDetected))
                result.footFeasibleFallback=std::make_shared<BSpline>(physicalCurve);
        }
        bool clear=true;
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
                    if (attempt>=2) break;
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
                        if (!std::isfinite(slope) || std::abs(slope)<1e-6) break;
                        const int row=A.rows();
                        A.conservativeResize(row+1,n);lower.conservativeResize(row+1);
                        A.row(row)=slope*basis;
                        lower[row]=slope*point.z()-clearance;
                    } else {
                        // IK failure is a reachability issue, not a collision
                        // normal. Restore the kinematic section at this time.
                        if (!workspace) break;
                        const auto limits=workspace(time,point);
                        if (!limits.allFinite() || limits[0]>limits[1]) break;
                        const int row=A.rows();
                        A.conservativeResize(row+2,n);lower.conservativeResize(row+2);
                        A.row(row)=basis;lower[row]=limits[0];
                        A.row(row+1)=-basis;lower[row+1]=-limits[1];
                    }
                    // Add every violated sample from this candidate in one
                    // convex subproblem; a single first-hit cut can leave the
                    // rest of a thin bar outside the bounded retry budget.
                }
            } catch (const std::runtime_error& e) {
                result.corridorCertified=false;
                if (config_.verbose) std::cerr<<"Swing calf post-check unavailable: "<<e.what()<<'\n';
                return result;
            }
        }
        if (clear) break;
        if (attempt>=2 || !solveQp(2*objective,gradient,A,lower,z,solution,result.workingSetIterations)) {
            if (config_.verbose) std::cerr<<"Swing calf post-check failed after refinement.\n";
            result.corridorCertified=false;
            return result;
        }
    }
    // 阶段 6：在原三维走廊、物理导数和独立碰撞检测器上复核最终输出。
    // solved、corridorCertified、certificate.status 是不同含义，不能只看 QP 返回码判断全部安全。
    result.constraintRows=A.rows();
    result.correctionCost=(solution-z).dot(objective*(solution-z));
    if (config_.safetyCorridorEnabled) {
        Eigen::VectorXd q(3*n);
        q<<x,y,solution;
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
        // 此完整摆动优化入口仅在明确发现碰撞时拒绝；Unknown 不会在此单独否决。
        // 在线重规划的调用方更严格：完整剩余曲线必须得到 ProvenSafe 才能替换。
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
    // 输出前将 [0,1] 节点映射回真实摆动时间，调用方随后可直接按控制器时钟查询 p/v/a。
    curve.setKnots(curve.generateKnots(n, start, end));
    result.bspline = std::make_shared<BSpline>(std::move(curve));
    result.solved = true;
    return result;
}
}  // namespace ocs2::legged_robot
