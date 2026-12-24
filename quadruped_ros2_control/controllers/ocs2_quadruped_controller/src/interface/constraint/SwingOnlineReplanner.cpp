#include "ocs2_quadruped_controller/interface/constraint/SwingOnlineReplanner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <fstream>
#include <cstdlib>
#include <stdexcept>
#include <qpOASES.hpp>

namespace ocs2::legged_robot {
// 阅读主线：实测边界差 → 五次 Hermite 拼接 → 剩余 Z-QP → 走廊/导数/终端复核。
// admit 在规划侧允许求 QP；instantiate 在实际激活侧只做边界重拼接与认证，不再求轨迹 QP。
// 此文件节点使用物理时间；走廊 cell 的 start/end 仍按原完整摆动区间归一化。
namespace {
PolynomialSegment restrictSegment(PolynomialSegment segment, double lo, double hi) {
    if (lo > segment.start) segment = segment.split(lo).second;
    if (hi < segment.end) segment = segment.split(hi).first;
    return segment;
}

// Eq. (37) exactly, in the union of old knots, activation, and correction end.
// Independent Bezier pieces retain the original physical domain. Their shared
// endpoint value/velocity/acceleration agree by construction (C2 after activation).
// 根据原样条的节点、激活点和重接点精确切分，再叠加短时 Hermite 修正。
// 修正在 activation+delta 时 p/v/a 全部归零，因此可 C2 接回原参考；后续 Z-QP 仍可调整剩余段形状。
BSpline correctedReference(const BSpline& old, double activation, double end,
                           const Eigen::Matrix<double, 6, 3>& correction, double delta,
                           const TerrainSafetyCorridor& corridor, double swingStart) {
    const auto oldControls = old.getControlPoints();
    const double rejoin = activation + delta;
    const auto& oldKnots = old.getKnots();
    bool alreadyPiecewise=false;
    for (int i=6;i<oldControls.rows();++i)
        alreadyPiecewise=alreadyPiecewise || std::abs(oldKnots[i]-oldKnots[i-1])<1e-10;
    std::vector<PolynomialSegment> pieces;
    for (auto segment : extractPolynomialSegments(old)) {
        if (segment.end <= activation) continue;
        segment = restrictSegment(segment, std::max(activation, segment.start), std::min(end, segment.end));
        std::vector<double> breaks{segment.start,segment.end};
        if (rejoin>segment.start && rejoin<segment.end) breaks.push_back(rejoin);
        // Exact subdivision adds local adjustment freedom at terrain events.
        // It does not alter the executing reference or relax any certificate.
        // guardrail: enrich once; repeated online updates retain this knot
        // space rather than multiplying the decision size at every map update.
        if (!alreadyPiecewise) {
            for (const auto& cell:corridor.cells) {
                for (double phase:{cell.start,cell.end}) {
                    const double time=swingStart+(end-swingStart)*phase;
                    if (time>segment.start && time<segment.end) breaks.push_back(time);
                }
            }
        }
        std::sort(breaks.begin(),breaks.end());
        breaks.erase(std::unique(breaks.begin(),breaks.end(),[](double a,double b) {return std::abs(a-b)<1e-10;}),breaks.end());
        for (size_t i=1;i<breaks.size();++i)
            pieces.push_back(restrictSegment(segment,breaks[i-1],breaks[i]));
    }
    // 五次 Bezier 每段六个点，相邻段共用一个端点；内部节点重数为五。
    // 初始拼接的 C2 来自修正构造，后续优化必须显式维持跨段速度/加速度连续。
    const int n = 5 * pieces.size() + 1;
    Eigen::MatrixXd controls(n, 3);
    Eigen::VectorXd knots(n + 6);
    knots.head<6>().setConstant(activation);
    for (size_t i = 0; i < pieces.size(); ++i) {
        const auto& piece = pieces[i];
        Eigen::Matrix<double, 6, 3> points = piece.bezierMap * oldControls;
        if (piece.start < rejoin) {
            PolynomialSegment d{activation, rejoin, Eigen::Matrix<double, 6, 6>::Identity()};
            d = restrictSegment(d, piece.start, piece.end);
            points += d.bezierMap * correction;
        }
        controls.middleRows(5 * i, 6) = points;
        if (i + 1 < pieces.size()) knots.segment(6 + 5 * i, 5).setConstant(piece.end);
    }
    knots.tail<6>().setConstant(end);
    BSpline result(5);
    result.setControlPoints(controls.col(0), controls.col(1), controls.col(2));
    result.setKnots(knots);
    return result;
}
// Z-only refinement in the EXACT candidate knot space. Fixed XYZ continuity
// and touchdown are preserved; every position/derivative row is checked again.
// The objective pulls the free controls toward the old reference, rather than
// resampling the candidate into a different spline space.
// 在候选自己的精确分段空间内优化中间 Z 修正，固定激活端和落足端各三个控制点。
// XY、两端 p/v/a 不变；几何走廊、导数、不确定性预留和可选 IK 区间共同构成硬约束。
bool refineCandidate(BSpline& candidate, const BSpline& old, const TerrainSafetyCorridor& corridor,
                     const SwingReplanConfig& config, std::string& failure,
                     const std::function<Eigen::Vector2d(double,const Eigen::Vector3d&)>& workspace) {
    failure = "candidate QP construction failed";
    const auto controls = candidate.getControlPoints();
    const int n = controls.rows();
    const int freeVariables = n-6;
    const auto segments = extractPolynomialSegments(candidate);
    // Express the old reference in exactly the candidate's piecewise knot space.
    const auto oldSegments = extractPolynomialSegments(old);
    Eigen::MatrixXd oldPoints=Eigen::MatrixXd::Constant(n,3,std::numeric_limits<double>::quiet_NaN());
    int index=0;
    for (const auto& segment:segments) {
        for (const auto& oldSegment:oldSegments) {
            if (oldSegment.start<=segment.start+1e-10 && oldSegment.end>=segment.end-1e-10) {
                oldPoints.middleRows(index,6)=restrictSegment(oldSegment,segment.start,segment.end).bezierMap*
                    old.getControlPoints();
                break;
            }
        }
        index+=5;
    }
    if (!oldPoints.allFinite()) return false;
    constexpr double solverTolerance=1e-9;
    std::vector<Eigen::RowVectorXd> rows;
    std::vector<double> lower, upper;
    std::vector<std::string> rowKinds;
    std::string rowKind="corridor";
    std::string rowContext;
    bool fixedRowsFeasible = true;
    std::string fixedRowFailure;
    auto add = [&](Eigen::RowVectorXd row, double lo, double hi) {
        // Endpoint corrections are exactly zero. As in the terrain QP, solve
        // only for free controls and check every constant row before omitting it.
        Eigen::RowVectorXd freeRow = row.segment(3,freeVariables);
        if (freeRow.isZero(0.0)) {
            if ((lo > 1e-6 || hi < -1e-6) && fixedRowFailure.empty()) {
                std::ostringstream detail;
                detail << "candidate fixed-state constraint violated: " << rowKind
                       << rowContext
                       << " correction_interval=[" << lo << ',' << hi << ']';
                fixedRowFailure = detail.str();
            }
            fixedRowsFeasible = fixedRowsFeasible && lo<=1e-6 && hi>=-1e-6;
            return;
        }
        rows.push_back(std::move(freeRow)); lower.push_back(lo); upper.push_back(hi);rowKinds.push_back(rowKind);
    };
    // 三维走廊先算当前候选的剩余裕量 slack，再提取 Z 列约束修正量，不能把 slack 当绝对高度。
    const auto constraints = corridorControlPointConstraints(corridor);
    Eigen::VectorXd q(3*n); q << controls.col(0), controls.col(1), controls.col(2);
    const Eigen::VectorXd slack = constraints.b - constraints.A * q;
    int corridorRow = 0;
    for (const auto& cell : corridor.cells) for (const auto& plane : cell.halfSpaces) {
        std::ostringstream detail;
        detail << " phase=[" << cell.start << ',' << cell.end << "] normal=["
               << plane.normal.transpose() << ']';
        rowContext = detail.str();
        for (int vertex = 0; vertex < 6; ++vertex, ++corridorRow)
            add(constraints.A.row(corridorRow).tail(n), -qpOASES::INFTY, slack[corridorRow]);
    }
    rowContext.clear();
    if (workspace) {
        rowKind="workspace";
        // Use the same sampled IK sections as the planner's post-solve check.
        // XY is fixed, so each section is a linear bound on the Z correction.
        const Eigen::VectorXd times=Eigen::VectorXd::LinSpaced(21,segments.front().start,segments.back().end);
        const Eigen::MatrixXd basis=candidate.generateSplineBasis(times);
        for (int i=0;i<times.size();++i) {
            const auto point=candidate.getPosition(times[i]);
            const auto bounds=workspace(times[i],point);
            if (!bounds.allFinite() || bounds[0]>bounds[1]) {
                failure="candidate IK workspace bounds invalid";
                return false;
            }
            add(basis.row(i),bounds[0]-point.z(),bounds[1]-point.z());
        }
    }
    // 将激活状态的不确定性映射为 Hermite 控制点族；QP 的导数边界先扣除族半径，给实际激活留余量。
    const double activation=segments.front().start;
    const double delta=std::min(config.correctionDuration,segments.back().end-activation);
    Eigen::Matrix<double,6,3> hermite=Eigen::Matrix<double,6,3>::Zero();
    hermite(0,0)=hermite(1,0)=hermite(2,0)=config.positionUncertainty;
    hermite(1,1)=delta/5*config.velocityUncertainty;
    hermite(2,1)=2*delta/5*config.velocityUncertainty;
    hermite(2,2)=delta*delta/20*config.disturbanceBound;
    Eigen::MatrixXd previousVelocity, previousAcceleration;
    for (const auto& whole : segments) {
      const auto halves=whole.bisect();
      for (const auto& segment : {halves.first,halves.second}) {
        Eigen::MatrixXd derivative = segment.bezierMap;
        Eigen::MatrixXd family=Eigen::MatrixXd::Zero(6,3);
        if (segment.start<activation+delta-1e-12) {
            PolynomialSegment local{activation,activation+delta,Eigen::Matrix<double,6,6>::Identity()};
            family=restrictSegment(local,segment.start,segment.end).bezierMap*hermite;
        }
        Eigen::MatrixXd velocity, acceleration;
        for (int order = 1; order <= 3; ++order) {
            derivative = ((6-order) / (segment.end-segment.start) *
                (derivative.bottomRows(derivative.rows()-1)-derivative.topRows(derivative.rows()-1))).eval();
            const double limit = order == 1 ? config.maxVelocity : order == 2 ? config.maxAcceleration : config.maxJerk;
            rowKind="derivative"+std::to_string(order);
            family=((6-order)/(segment.end-segment.start)*
                (family.bottomRows(family.rows()-1)-family.topRows(family.rows()-1))).eval();
            for (int i = 0; i < derivative.rows(); ++i) {
                const double value = derivative.row(i).dot(controls.col(2));
                // Scale rows before qpOASES: short spans make jerk coefficients large.
                const double scale = std::max(1.0, derivative.row(i).norm());
                // Keep solver feasibility tolerance inside the physical bound.
                // Validation below still checks the original derivative limit.
                // Same affine uncertainty support as instantiate(). An optimum
                // on a derivative limit otherwise always fails activation.
                const double usable=limit-family.row(i).cwiseAbs().sum();
                add(derivative.row(i)/scale, (-usable-value)/scale+solverTolerance,
                    (usable-value)/scale-solverTolerance);
            }
            if (order == 1) velocity = derivative;
            if (order == 2) acceleration = derivative;
        }
        // 分段位置由共用端点保持；另外令两侧一阶、二阶导数相等，确保优化后仍为 C2。
        if (previousVelocity.size() && segment.start==whole.start) {
            rowKind="continuity";
            Eigen::RowVectorXd row = previousVelocity.bottomRows(1)-velocity.topRows(1);
            add(row / std::max(1.0, row.norm()), 0.0, 0.0);
            row = previousAcceleration.bottomRows(1)-acceleration.topRows(1);
            add(row / std::max(1.0, row.norm()), 0.0, 0.0);
        }
        previousVelocity = velocity; previousAcceleration = acceleration;
      }
    }
    // Terminal inequalities in physical time. X/Y are fixed in this QP and
    // checked with the other endpoint invariants after solution.
    const double end = segments.back().end;
    const Eigen::RowVectorXd pEnd = segments.back().bezierMap.bottomRows(1);
    const Eigen::RowVectorXd vEnd = 5.0 / (end - segments.back().start) *
        (pEnd - segments.back().bezierMap.row(4));
    const double targetZ = old.getPosition(end).z();
    rowKind="terminal";
    add(pEnd, targetZ - config.landingPositionWindow - pEnd.dot(controls.col(2)),
              targetZ + config.landingPositionWindow - pEnd.dot(controls.col(2)));
    add(vEnd, -config.landingMaxDownSpeed - vEnd.dot(controls.col(2)),
               config.landingMaxUpSpeed - vEnd.dot(controls.col(2)));
    using Matrix = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    using Vector = Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>;
    if (!fixedRowsFeasible) { failure=fixedRowFailure; return false; }
    if (freeVariables==0) return true;
    // 目标同时跟踪状态匹配后的候选和旧执行参考；再加入按物理导数上限归一化的运动差代价。
    Matrix H = (config.nominalTrackingWeight + config.previousTrackingWeight) *
        Matrix::Identity(freeVariables,freeVariables);
    Matrix A(rows.size(),freeVariables);
    Vector g = Vector::Zero(freeVariables), lb(rows.size()), ub(rows.size());
    const Eigen::VectorXd oldZ=oldPoints.col(2);
    // In correction coordinates the nominal target is zero. The previous
    // target uses the same knot space, so each term has a distinct gradient.
    g = config.previousTrackingWeight * (controls.col(2)-oldZ).segment(3,freeVariables).cast<qpOASES::real_t>();
    // Track the previous motion as well as its control points. Independent
    // point costs alone allow short-span derivative spikes at the hard bounds,
    // so a geometrically valid candidate can diverge during policy transport.
    // Normalize by the existing physical limits and average over physical time
    // to keep this cost independent of corridor subdivision density.
    for (const auto& segment : segments) {
        Eigen::MatrixXd derivative=segment.bezierMap;
        for (int order=1;order<=3;++order) {
            derivative=((6-order)/(segment.end-segment.start)*
                (derivative.bottomRows(derivative.rows()-1)-derivative.topRows(derivative.rows()-1))).eval();
            const double limit=order==1 ? config.maxVelocity : order==2 ? config.maxAcceleration : config.maxJerk;
            const Matrix freeDerivative=(derivative.middleCols(3,freeVariables)/limit).cast<qpOASES::real_t>();
            const Vector residual=(derivative*(controls.col(2)-oldZ)/limit).cast<qpOASES::real_t>();
            const double weight=config.previousTrackingWeight*(segment.end-segment.start)/
                ((segments.back().end-segments.front().start)*derivative.rows());
            H.noalias()+=weight*freeDerivative.transpose()*freeDerivative;
            g.noalias()+=weight*freeDerivative.transpose()*residual;
        }
    }
    for (size_t i=0; i<rows.size(); ++i) { A.row(i)=rows[i].cast<qpOASES::real_t>(); lb[i]=lower[i]; ub[i]=upper[i]; }
    Vector variableLower = Vector::Constant(freeVariables,-config.maxTrajectoryCorrection);
    Vector variableUpper = Vector::Constant(freeVariables,config.maxTrajectoryCorrection);
    qpOASES::QProblem problem(freeVariables,rows.size());
    qpOASES::Options options; options.setToReliable(); options.printLevel=qpOASES::PL_NONE;
    // Corrections are centered at zero. Starting every variable at its lower
    // bound wastes the working-set budget releasing irrelevant -12 cm bounds.
    options.initialStatusBounds=qpOASES::ST_INACTIVE;
    options.boundTolerance=solverTolerance;
    options.terminationTolerance=solverTolerance;
    options.enableEqualities=qpOASES::BT_TRUE; problem.setOptions(options);
    qpOASES::int_t budget=200;
    // 一次 QP 求解只修改自由 Z 控制点；失败原因向上传递，调用方保留原执行参考。
    const auto status=problem.init(H.data(),g.data(),A.data(),variableLower.data(),variableUpper.data(),lb.data(),ub.data(),budget);
    if (const char* directory=std::getenv("SWING_REPLAN_QP_DIAGNOSTICS")) {
        static size_t diagnostic=0;
        std::ofstream f(std::string(directory)+"/qp_"+std::to_string(diagnostic++)+".csv");
        f.precision(17);
        f<<freeVariables<<','<<activation<<','<<segments.back().end<<','<<status<<'\n';
        for (int i=0;i<freeVariables;++i) f<<variableLower[i]<<','<<variableUpper[i]<<'\n';
        for (int i=0;i<A.rows();++i) {
            f<<rowKinds[i]<<','<<lb[i]<<','<<ub[i];
            for(int j=0;j<A.cols();++j) f<<','<<A(i,j);
            f<<'\n';
        }
    }
    Vector solution=Vector::Zero(freeVariables);
    if (status!=qpOASES::SUCCESSFUL_RETURN) {
        failure = std::string("candidate QP failed: ") + qpOASES::MessageHandling::getErrorCodeMessage(status) +
            " (variables=" + std::to_string(freeVariables) + ", rows=" + std::to_string(rows.size()) +
            ", iterations=" + std::to_string(budget) + ")";
        return false;
    }
    failure = "candidate QP solution or constraint residual invalid";
    if (problem.getPrimalSolution(solution.data())!=qpOASES::SUCCESSFUL_RETURN ||
        !solution.allFinite() || (A*solution-ub).maxCoeff()>1e-6 || (lb-A*solution).maxCoeff()>1e-6) return false;
    Eigen::VectorXd correction=Eigen::VectorXd::Zero(n);
    correction.segment(3,freeVariables)=solution.cast<double>();
    candidate.setControlPoints(controls.col(0),controls.col(1),controls.col(2)+correction);
    return true;
}
}  // namespace

std::string SwingReplanStats::json() const {
    std::ostringstream out;
    out << "{\"nAttempt\":" << attempts << ",\"nAdmit\":" << admitted
        << ",\"nReject\":" << attempts - admitted
        << ",\"noReference\":" << noReference
        << ",\"deviation\":" << rejectedDeviation << ",\"margin\":" << rejectedMargin
        << ",\"candidate\":" << rejectedCandidate << ",\"corridor\":" << rejectedCorridor
        << ",\"terminal\":" << rejectedTerminal << ",\"activation\":" << rejectedActivation
        << ",\"control\":" << rejectedControl << '}';
    return out.str();
}

SwingOnlineReplanner::SwingOnlineReplanner(SwingReplanConfig config) : config_(std::move(config)) {
    const double positive[] = {config_.correctionDuration, config_.minRemainingTime, config_.updateInterval,
                              config_.maxVelocity, config_.maxAcceleration, config_.maxJerk, config_.maxMarginFraction,
                              config_.landingPositionWindow, config_.landingMaxDownSpeed, config_.landingMaxUpSpeed};
    for (double value : positive) {
        if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument("Invalid swing replan bound.");
    }
    const double nonnegative[] = {config_.activationDelay, config_.maxActivationDelay, config_.maxPositionDeviation,
        config_.maxVelocityDeviation, config_.maxTrajectoryCorrection, config_.positionUncertainty, config_.velocityUncertainty, config_.disturbanceBound,
        config_.nominalTrackingWeight, config_.previousTrackingWeight};
    for (double value : nonnegative) {
        if (!std::isfinite(value) || value < 0.0) throw std::invalid_argument("Invalid swing prediction budget.");
    }
    if (config_.maxMarginFraction > 1.0 || config_.nominalTrackingWeight + config_.previousTrackingWeight <= 0.0)
        throw std::invalid_argument("Invalid replan margin or objective.");
}

void SwingOnlineReplanner::reject(SwingReplanOutcome outcome) {
    switch (outcome) {
        case SwingReplanOutcome::NoExecutingReference: ++stats_.noReference; break;
        case SwingReplanOutcome::RejectedDeviation: ++stats_.rejectedDeviation; break;
        case SwingReplanOutcome::RejectedMargin: ++stats_.rejectedMargin; break;
        case SwingReplanOutcome::RejectedCorridor: ++stats_.rejectedCorridor; break;
        case SwingReplanOutcome::RejectedTerminal: ++stats_.rejectedTerminal; break;
        case SwingReplanOutcome::RejectedActivation: ++stats_.rejectedActivation; break;
        case SwingReplanOutcome::RejectedControl: ++stats_.rejectedControl; break;
        default: ++stats_.rejectedCandidate; break;
    }
}

// 五次 Hermite 修正的六个 Bernstein 控制点：起端匹配 dp/dv/da，末端三个零点确保修正 p/v/a 归零。
// delta 越短，同样状态差所需的速度/加速度/jerk 越大，可能因此触碰导数上限。
void SwingOnlineReplanner::correctionControlPoints(double delta, const Eigen::Vector3d& dp,
        const Eigen::Vector3d& dv, const Eigen::Vector3d& da, std::vector<Eigen::Vector3d>& controls) {
    controls = {dp, dp + delta / 5.0 * dv, dp + 2.0 * delta / 5.0 * dv + delta * delta / 20.0 * da,
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
}

// 先考虑激活状态引起的 XY 偏移再选择障碍分离面，避免先按旧 XY 选面后只能改 Z 而无解。
// 几何构建临时归一化到剩余段，返回前换回原摆动相位并重建对原控制点的映射。
TerrainSafetyCorridor SwingOnlineReplanner::buildStateMatchedCorridor(const TerrainInterface& terrain,
        const BSpline& old, const CorridorConfig& geometry, int subdivisions, TerrainMapTiming map,
        double swingStart, double activation, double end, const Eigen::Vector3d& position,
        const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration) const {
    TerrainSafetyCorridor invalid;
    invalid.failureReason = "invalid state-matched corridor interval";
    const double duration = end - swingStart;
    if (!(duration > 0.0) || !std::isfinite(activation) || activation < old.getKnots()[0] ||
        end-activation < config_.minRemainingTime || !position.allFinite() ||
        !velocity.allFinite() || !acceleration.allFinite()) return invalid;
    const double lower = std::max((activation-swingStart)/duration, geometry.contactPhase);
    const double upper = 1.0-geometry.contactPhase;
    if (lower >= upper) return invalid;
    const double delta = std::min(config_.correctionDuration, end-activation);
    std::vector<Eigen::Vector3d> points;
    correctionControlPoints(delta, position-old.getPosition(activation), velocity-old.getVelocity(activation),
                            acceleration-old.getAcceleration(activation), points);
    Eigen::Matrix<double,6,3> correction;
    for (int i=0; i<6; ++i) correction.row(i)=points[i].transpose();
    // Face selection must also respect the margin fraction retained by admit().
    // Inflate only the XY displacement used to choose faces; the actual
    // candidate still matches the unscaled measured state exactly.
    correction.leftCols<2>() /= config_.maxMarginFraction;
    auto seed = correctedReference(old, activation, end, correction, delta, {}, swingStart);
    seed.setKnots(((seed.getKnots().array()-activation)/(end-activation)).matrix());
    auto localGeometry = geometry;
    localGeometry.contactPhase = 0.0;
    const double familyReserve = config_.positionUncertainty + 0.4*delta*config_.velocityUncertainty +
                                0.05*delta*delta*config_.disturbanceBound;
    localGeometry.horizontalSeparationReserve += familyReserve/config_.maxMarginFraction;
    auto corridor = buildTerrainSafetyCorridor(terrain, seed, localGeometry, subdivisions, HullBasis::Minvo,
        map, end, std::max(0.0, (swingStart+lower*duration-activation)/(end-activation)),
        (swingStart+upper*duration-activation)/(end-activation));
    for (auto& cell : corridor.cells) {
        cell.start = (activation-swingStart+cell.start*(end-activation))/duration;
        cell.end = (activation-swingStart+cell.end*(end-activation))/duration;
    }
    corridor.start=lower; corridor.end=upper;
    return remapCorridor(old, corridor, swingStart, end);
}

// 保持已有半空间不变，仅把每个 cell 按候选节点精确切分，更新“候选控制点→凸包顶点”的线性映射。
TerrainSafetyCorridor SwingOnlineReplanner::remapCorridor(const BSpline& reference,
        const TerrainSafetyCorridor& corridor, double swingStart, double swingEnd) {
    TerrainSafetyCorridor result = corridor;
    result.cells.clear();
    if (!corridor.valid || !(swingEnd > swingStart)) { result.valid = false; return result; }
    const auto segments = extractPolynomialSegments(reference);
    for (const auto& cell : corridor.cells) {
        const double start = swingStart + (swingEnd - swingStart) * cell.start;
        const double end = swingStart + (swingEnd - swingStart) * cell.end;
        for (const auto& segment : segments) {
            const double lo = std::max(start, segment.start), hi = std::min(end, segment.end);
            if (hi <= lo) continue;
            auto mapped = cell;
            mapped.start = (lo - swingStart) / (swingEnd - swingStart);
            mapped.end = (hi - swingStart) / (swingEnd - swingStart);
            mapped.hullMapping = hullMap(restrictSegment(segment, lo, hi), HullBasis::Minvo);
            result.cells.push_back(std::move(mapped));
        }
    }
    result.valid = !result.cells.empty();
    return result;
}

bool SwingOnlineReplanner::validate(const BSpline& candidate, const TerrainSafetyCorridor& corridor,
                                   double swingStart, double swingEnd) const {
    return validate(candidate,corridor,swingStart,swingEnd,nullptr);
}

bool SwingOnlineReplanner::validate(const BSpline& candidate, const TerrainSafetyCorridor& corridor,
                                   double swingStart, double swingEnd, std::string* failure) const {
    const auto reject = [&](std::string reason) {
        if (failure) *failure=std::move(reason);
        return false;
    };
    const auto mapped = remapCorridor(candidate, corridor, swingStart, swingEnd);
    if (!mapped.valid) return reject("candidate has no mapped corridor");
    const auto controls = candidate.getControlPoints();
    const auto constraints = corridorControlPointConstraints(mapped);
    Eigen::VectorXd q(controls.size());
    q << controls.col(0), controls.col(1), controls.col(2);
    if (!q.allFinite()) return reject("candidate controls are not finite");
    // 连续几何检查用全部凸包顶点的最大平面违约；随后用 Bernstein 导数凸包检查总轨迹导数。
    const double violation=(constraints.A*q-constraints.b).maxCoeff();
    if (violation>1e-8) return reject("candidate hull residual="+std::to_string(violation));
    for (const auto& whole : extractPolynomialSegments(candidate)) {
      const auto halves=whole.bisect();
      for (const auto& segment : {halves.first,halves.second}) {
        Eigen::MatrixXd derivative = segment.bezierMap * controls;
        for (int order = 1; order <= 3; ++order) {
            derivative = ((6 - order) / (segment.end - segment.start) *
                (derivative.bottomRows(derivative.rows() - 1) - derivative.topRows(derivative.rows() - 1))).eval();
            const double limit = order == 1 ? config_.maxVelocity :
                                 order == 2 ? config_.maxAcceleration : config_.maxJerk;
            if (!derivative.allFinite()) return reject("candidate derivative is not finite");
            const double peak=derivative.cwiseAbs().maxCoeff();
            if (peak>limit+1e-7)
                return reject("candidate derivative order="+std::to_string(order)+" peak="+
                              std::to_string(peak)+" limit="+std::to_string(limit));
        }
      }
    }
    return true;
}

// 实际激活检查：按当前测量 p/v/a 重拼接规划候选，检查中心曲线及整个误差盒映射出的曲线族。
// 即使规划时 admit 成功，运输期间状态改变也可能使此处拒绝。
SwingReplanDecision SwingOnlineReplanner::instantiate(const BSpline& planned,
        const TerrainSafetyCorridor& corridor, double start, double activation, double end,
        const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
        const Eigen::Vector3d& acceleration) const {
    SwingReplanDecision result;
    result.activation=activation; result.end=end;
    result.outcome=SwingReplanOutcome::RejectedActivation;
    result.reason="actual activation boundary unavailable";
    if (!position.allFinite() || !velocity.allFinite() || !acceleration.allFinite() ||
        !std::isfinite(activation) || end-activation<config_.minRemainingTime ||
        activation<planned.getKnots()[0] || !corridor.valid) return result;
    const auto dp=(position-planned.getPosition(activation)).eval();
    const auto dv=(velocity-planned.getVelocity(activation)).eval();
    const auto da=(acceleration-planned.getAcceleration(activation)).eval();
    if (dp.norm()>config_.maxPositionDeviation || dv.norm()>config_.maxVelocityDeviation) return result;
    const double delta=std::min(config_.correctionDuration,end-activation);
    std::vector<Eigen::Vector3d> d;
    correctionControlPoints(delta,dp,dv,da,d);
    Eigen::Matrix<double,6,3> correction;
    for (int i=0;i<6;++i) correction.row(i)=d[i].transpose();
    result.candidate=correctedReference(planned,activation,end,correction,delta,corridor,start);
    if (!validate(result.candidate,corridor,start,end,&result.reason)) return result;
    const auto controls=result.candidate.getControlPoints();
    // All members have this exact knot vector. Nine independent box directions
    // suffice: support of a linear row is sum_j |row * direction_j|.
    // p/v/a 各三个轴共九个独立误差方向。线性约束的最坏增量为各方向投影绝对值之和，
    // 无需枚举误差盒的全部角点，也不是只验证一次无误差轨迹。
    std::vector<Eigen::MatrixXd> directions;
    const double radii[]={config_.positionUncertainty,config_.velocityUncertainty,config_.disturbanceBound};
    Eigen::MatrixXd effects=Eigen::MatrixXd::Zero(controls.rows(),3);
    Eigen::Matrix<double,6,3> hermite=Eigen::Matrix<double,6,3>::Zero();
    hermite(0,0)=hermite(1,0)=hermite(2,0)=radii[0];
    hermite(1,1)=delta/5*radii[1];hermite(2,1)=2*delta/5*radii[1];
    hermite(2,2)=delta*delta/20*radii[2];
    int offset=0;
    for (const auto& piece:extractPolynomialSegments(result.candidate)) {
        if (piece.start<activation+delta-1e-12) {
            PolynomialSegment d{activation,activation+delta,Eigen::Matrix<double,6,6>::Identity()};
            effects.middleRows(offset,6)=restrictSegment(d,piece.start,piece.end).bezierMap*hermite;
        }
        offset+=5;
    }
    for (int order=0;order<3;++order) for (int axis=0;axis<3;++axis) {
        Eigen::MatrixXd direction=Eigen::MatrixXd::Zero(controls.rows(),3);
        direction.col(axis)=effects.col(order);directions.push_back(std::move(direction));
    }
    const auto mapped=remapCorridor(result.candidate,corridor,start,end);
    const auto rows=corridorControlPointConstraints(mapped);
    Eigen::VectorXd q(controls.size()); q<<controls.col(0),controls.col(1),controls.col(2);
    Eigen::VectorXd support=Eigen::VectorXd::Zero(rows.b.size());
    for (const auto& direction:directions) {
        Eigen::VectorXd dq(direction.size());dq<<direction.col(0),direction.col(1),direction.col(2);
        support+=(rows.A*dq).cwiseAbs();
    }
    // 几何族准入：中心轨迹的平面占用 + 最坏误差支持量 <= 规划边界。
    if ((rows.A*q+support-rows.b).maxCoeff()>1e-8) {
        result.reason="activation family geometry"; return result;
    }
    for (const auto& whole:extractPolynomialSegments(result.candidate)) {
      const auto halves=whole.bisect();
      for (const auto& segment:{halves.first,halves.second}) {
        Eigen::MatrixXd derivative=segment.bezierMap;
        for (int order=1;order<=3;++order) {
            derivative=((6-order)/(segment.end-segment.start)*
                (derivative.bottomRows(derivative.rows()-1)-derivative.topRows(derivative.rows()-1))).eval();
            Eigen::MatrixXd radius=Eigen::MatrixXd::Zero(derivative.rows(),3);
            for (const auto& direction:directions) radius+=(derivative*direction).cwiseAbs();
            const double limit=order==1?config_.maxVelocity:order==2?config_.maxAcceleration:config_.maxJerk;
            if (((derivative*controls).cwiseAbs()+radius).maxCoeff()>limit+1e-7) {
                result.reason="activation family derivative";return result;
            }
        }
      }
    }
    result.outcome=SwingReplanOutcome::Admitted;result.reason="actual boundary family certified";
    return result;
}

SwingReplanDecision SwingOnlineReplanner::admit(const BSpline& old, const TerrainSafetyCorridor& corridor,
        double swingStart, double activation, double end, const Eigen::Vector3d& position,
        const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration) {
    return admit(old,corridor,swingStart,activation,end,position,velocity,acceleration,{});
}

SwingReplanDecision SwingOnlineReplanner::admit(const BSpline& old, const TerrainSafetyCorridor& corridor,
        double swingStart, double activation, double end, const Eigen::Vector3d& position,
        const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration,
        const std::function<Eigen::Vector2d(double,const Eigen::Vector3d&)>& workspace) {
    SwingReplanDecision result;
    result.activation = activation;
    result.end = end;
    // 准入入口先做廉价门槛：开关、剩余时间、参考覆盖、走廊、落足速度和测量偏差。
    // attempts 是执行中摆动的更新尝试次数，不是整机试验轮数或所有 MPC 周期数。
    if (!config_.enabled) return result;
    ++stats_.attempts;
    auto rejected = [&](SwingReplanOutcome outcome, const char* reason) {
        result.outcome = outcome; result.reason = reason; reject(outcome); return result;
    };
    if (!std::isfinite(activation) || !std::isfinite(end) || end - activation < config_.minRemainingTime ||
        !position.allFinite() || !velocity.allFinite() || !acceleration.allFinite())
        return rejected(SwingReplanOutcome::RejectedActivation, "invalid activation state or insufficient time");
    const auto& knots = old.getKnots();
    if (knots.size() == 0 || activation < knots[0] || std::abs(knots[knots.size()-1] - end) > 1e-8)
        return rejected(SwingReplanOutcome::NoExecutingReference, "reference does not cover activation and touchdown");
    if (!corridor.valid || corridor.cells.empty())
        return rejected(SwingReplanOutcome::RejectedCorridor,
            corridor.failureReason.empty() ? "no current terrain corridor certificate" : corridor.failureReason.c_str());
    const double terminalSpeed = old.getVelocity(end).z();
    if (terminalSpeed < -config_.landingMaxDownSpeed || terminalSpeed > config_.landingMaxUpSpeed)
        return rejected(SwingReplanOutcome::RejectedTerminal, "fixed touchdown velocity outside terminal window");
    const Eigen::Vector3d dp = position - old.getPosition(activation);
    const Eigen::Vector3d dv = velocity - old.getVelocity(activation);
    const Eigen::Vector3d da = acceleration - old.getAcceleration(activation);
    if (dp.norm() > config_.maxPositionDeviation || dv.norm() > config_.maxVelocityDeviation) {
        const std::string detail = "state outside correction gate: dp=" + std::to_string(dp.norm()) +
            " dv=" + std::to_string(dv.norm());
        return rejected(SwingReplanOutcome::RejectedDeviation, detail.c_str());
    }
    const double delta = std::min(config_.correctionDuration, end - activation);
    std::vector<Eigen::Vector3d> d;
    correctionControlPoints(delta, dp, dv, da, d);
    Eigen::Matrix<double, 6, 3> correction;
    for (int i = 0; i < 6; ++i) correction.row(i) = d[i].transpose();
    // Eq. (39): exact old hull bound, including the propagated uncertainty
    // support. This is a sufficient quick gate, followed by the full candidate check.
    const auto oldControls = old.getControlPoints();
    const auto oldSegments = extractPolynomialSegments(old);
    const double rejoin = activation + delta;
    result.availableMargin = std::numeric_limits<double>::infinity();
    // 在 Hermite 修正窗与走廊的交集上预留未消耗几何裕量及传播误差；其他剩余区间也保留原约束。
    // 这些预留最终作为更紧的平面行进入 refineCandidate，而非只靠一个标量裕量判断。
    auto admissionCorridor = corridor;
    admissionCorridor.cells.clear();
    for (const auto& cell : corridor.cells) {
        const double cellStart = swingStart + (end - swingStart) * cell.start;
        const double cellEnd = swingStart + (end - swingStart) * cell.end;
        for (const auto& segment : oldSegments) {
            const double lo = std::max({cellStart, segment.start, activation});
            const double hi = std::min({cellEnd, segment.end, rejoin});
            if (hi <= lo) continue;
            const auto oldPiece = restrictSegment(segment, lo, hi);
            const Eigen::MatrixXd hull = hullMap(oldPiece, HullBasis::Minvo) * oldControls;
            const PolynomialSegment correctionSegment{activation, rejoin, Eigen::Matrix<double,6,6>::Identity()};
            const Eigen::Matrix<double,6,3> localCorrection =
                restrictSegment(correctionSegment, lo, hi).bezierMap * correction;
            // Reserve the propagated uncertainty on the exact overlap, rather
            // than comparing separate maxima attained at different times.
            auto overlap = cell;
            overlap.start = (lo - swingStart) / (end - swingStart);
            overlap.end = (hi - swingStart) / (end - swingStart);
            const double elapsed = hi - activation;
            const double uncertainty = config_.positionUncertainty + elapsed * config_.velocityUncertainty +
                0.5 * config_.disturbanceBound * elapsed * elapsed;
            for (auto& plane : overlap.halfSpaces) {
                const double margin = plane.planningOffset - plane.basisMargin - corridor.numericalMargin -
                    plane.normal.z() * corridor.footRadius - (hull * plane.normal).maxCoeff();
                const double correctionSupport = (localCorrection * plane.normal).maxCoeff();
                result.correctionBound = std::max(result.correctionBound, correctionSupport);
                result.availableMargin = std::min(result.availableMargin, margin);
                // Tracking shrink already reserves space for execution error.
                // Reserve whichever support is larger, avoiding double counting
                // uncertainty already inside the geometry/plan offset gap.
                const double extra = std::max(0.0, plane.normal.norm()*uncertainty -
                                               (plane.geometricOffset - plane.planningOffset));
                // Reserve the affine activation family in the QP itself. Without
                // this reserve an optimum on a planning face has zero room for
                // any nonzero activation uncertainty, even when its centre fits.
                const double familyReserve=plane.normal.lpNorm<1>() *
                    (config_.positionUncertainty + 0.4*delta*config_.velocityUncertainty +
                     0.05*delta*delta*config_.disturbanceBound);
                plane.planningOffset -= std::max(0.0, margin) * (1.0 - config_.maxMarginFraction) +
                                        extra + familyReserve;
            }
            admissionCorridor.cells.push_back(std::move(overlap));
        }
    }
    result.candidate = correctedReference(old, activation, end, correction, delta, corridor, swingStart);
    if (admissionCorridor.cells.empty())
        return rejected(SwingReplanOutcome::RejectedCorridor, "correction has no certified interval");
    admissionCorridor.cells.insert(admissionCorridor.cells.end(), corridor.cells.begin(), corridor.cells.end());
    // 候选构造后：重映射走廊 → 约束 QP 修正 → 全行与导数复核 → 固定落足 p/v/a 复核。
    const auto candidateCorridor = remapCorridor(result.candidate, admissionCorridor, swingStart, end);
    std::string refinementFailure;
    if (!refineCandidate(result.candidate, old, candidateCorridor, config_, refinementFailure, workspace))
        return rejected(SwingReplanOutcome::RejectedMargin, refinementFailure.c_str());
    std::string validationFailure;
    if (!validate(result.candidate, admissionCorridor, swingStart, end, &validationFailure))
        return rejected(SwingReplanOutcome::RejectedCandidate, validationFailure.c_str());
    if ((result.candidate.getPosition(end) - old.getPosition(end)).norm() > 1e-8 ||
        (result.candidate.getVelocity(end) - old.getVelocity(end)).norm() > 1e-7 ||
        (result.candidate.getAcceleration(end) - old.getAcceleration(end)).norm() > 1e-6)
        return rejected(SwingReplanOutcome::RejectedTerminal, "touchdown state changed");
    // 此处仅表示规划侧准入；执行层仍会检查实际激活状态、当前地图以及 WBC 联合可行性。
    result.outcome = SwingReplanOutcome::Admitted;
    ++stats_.admitted;
    return result;
}
}  // namespace ocs2::legged_robot
