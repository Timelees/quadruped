// 文件功能：运行论文剩余时间、规划延迟和 Hermite 修正时长三组配对离线机制实验。
// 输入输出：参数 TASK_INFO OUTPUT REPLICATES all|heatmap|delay|hermite；输出 trials.csv、curves.jsonl、task.info 与 manifest.json。
// Paired, offline experiments for paper section 4.5. No robot execution is inferred.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"

using namespace ocs2::legged_robot;
using Clock = std::chrono::steady_clock;
namespace
{
  constexpr double endTime = .4;
  constexpr double missingValue = std::numeric_limits<double>::quiet_NaN();
  // 类型职责：提供固定 X=0.15 m、宽 3 cm 的高度可调障碍地形。
  class Bar final : public TerrainInterface
  {
  public:
    double height = .04;
    // 函数功能：返回障碍足印内的顶面高度，其他位置为零。
    double getHeight(double x, double y) const override
    {
      return std::abs(x - .15) <= .015 && std::abs(y) <= .5 ? height : 0.;
    }
    // 函数功能：返回地面与障碍棱柱，供生产规划器构建走廊并认证完整曲线。
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d &, const Eigen::Vector2d &) const override
    {
      return {{{-10, -10}, {10, 10}, 0}, {{.135, -.5}, {.165, .5}, height}};
    }
  };
  // 类型职责：保存同一物理时刻的位置、速度和加速度三维边界。
  struct State
  {
    Eigen::Vector3d p, v, a;
  };
  // 函数功能：查询样条在指定物理时刻的位置、速度与加速度，组成状态边界。
  State state(const BSpline &s, double t) { return {s.getPosition(t), s.getVelocity(t), s.getAcceleration(t)}; }
  // 函数功能：判断候选是否包含节点，区分未构造曲线与已构造但被拒绝的曲线。
  bool defined(const BSpline &s) { return s.getKnots().size() > 0; }
  // 函数功能：按 CSV 规则将文本中的双引号加倍并包裹，保证拒绝原因可正确读回。
  std::string quote(std::string s)
  {
    size_t i = 0;
    while ((i = s.find('"', i)) != std::string::npos)
    {
      s.insert(i, "\"");
      i += 2;
    }
    return "\"" + s + "\"";
  }
  // Exact restriction only; the control algorithm remains in the production library.
  // 函数功能：精确截取样条到指定时间段并重组 Bernstein 分段，不改变原有曲线几何。
  BSpline restrictCurve(const BSpline &source, double lo, double hi)
  {
    std::vector<PolynomialSegment> pieces;
    for (auto seg : extractPolynomialSegments(source))
    {
      if (seg.end <= lo || seg.start >= hi)
        continue;
      if (lo > seg.start)
        seg = seg.split(lo).second;
      if (hi < seg.end)
        seg = seg.split(hi).first;
      pieces.push_back(seg);
    }
    if (pieces.empty())
      throw std::runtime_error("empty restriction");
    const int n = 5 * pieces.size() + 1;
    Eigen::VectorXd knots(n + 6);
    Eigen::MatrixXd p(n, 3);
    knots.head(6).setConstant(lo);
    knots.tail(6).setConstant(hi);
    for (size_t i = 0; i < pieces.size(); ++i)
    {
      p.middleRows(5 * i, 6) = pieces[i].bezierMap * source.getControlPoints();
      if (i)
        knots.segment(5 * i + 1, 5).setConstant(pieces[i].start);
    }
    BSpline result(5);
    result.setKnots(knots);
    result.setControlPoints(p.col(0), p.col(1), p.col(2));
    return result;
  }
  // 函数功能：检查候选存在，且固定 0.4 s 终端的位置、速度、加速度保持在各自容差内。
  bool terminal(const BSpline &s, const BSpline &old)
  {
    return defined(s) && (s.getPosition(endTime) - old.getPosition(endTime)).norm() < 1e-7 &&
           (s.getVelocity(endTime) - old.getVelocity(endTime)).norm() < 1e-6 &&
           (s.getAcceleration(endTime) - old.getAcceleration(endTime)).norm() < 1e-4;
  }
  // 类型职责：保存几何裕量、规划平面裕量、导数上界及独立比较代价；缺测以 NaN 表示。
  struct Metrics
  {
    double margin = missingValue, geometric = missingValue, v = missingValue, a = missingValue, j = missingValue, cost = missingValue;
  };
  // 函数功能：以 Bernstein 控制点差分计算分段物理时间导数，避免重复节点导致除零。
  Eigen::Vector3d segmentDerivative(const BSpline &curve, double time, int order)
  {
    // Exact physical-time Bernstein differences avoid 0/0 basis mappings at
    // repeated internal knots in the piecewise C2 candidate representation.
    for (const auto &segment : extractPolynomialSegments(curve))
    {
      if (time < segment.start || time > segment.end)
        continue;
      Eigen::MatrixXd controls = segment.bezierMap * curve.getControlPoints();
      for (int r = 1; r <= order; ++r)
        controls = ((6 - r) / (segment.end - segment.start) *
                    (controls.bottomRows(controls.rows() - 1) - controls.topRows(controls.rows() - 1)))
                       .eval();
      const double u = (time - segment.start) / (segment.end - segment.start);
      for (int n = controls.rows() - 1; n > 0; --n)
        controls.topRows(n) = ((1 - u) * controls.topRows(n) + u * controls.middleRows(1, n)).eval();
      return controls.row(0).transpose();
    }
    throw std::runtime_error("derivative query outside curve");
  }
  // 函数功能：复算候选走廊裕量、各轴导数上界及归一化积分比较代价；该代价不是 QP 求解目标。
  Metrics metrics(const BSpline &s, const BSpline &old, const TerrainSafetyCorridor &corridor,
                  const SwingReplanConfig &cfg)
  {
    Metrics m;
    if (!defined(s))
      return m;
    const auto points = s.getControlPoints();
    if (corridor.valid)
    {
      const auto mapped = SwingOnlineReplanner::remapCorridor(s, corridor, 0, endTime);
      const auto rows = corridorControlPointConstraints(mapped);
      m.geometric = std::numeric_limits<double>::infinity();
      for (const auto &cell : mapped.cells)
        for (const auto &plane : cell.halfSpaces)
        {
          const Eigen::MatrixXd hull = cell.hullMapping * points;
          m.geometric = std::min(m.geometric, plane.geometricOffset - plane.normal.z() * mapped.footRadius -
                                                  (hull * plane.normal).maxCoeff());
        }
      if (mapped.cells.empty())
        m.geometric = missingValue;
      if (rows.b.size())
      {
        Eigen::VectorXd q(points.size());
        q << points.col(0), points.col(1), points.col(2);
        m.margin = (rows.b - rows.A * q).minCoeff(); // certified planning-plane slack, metres
      }
    }
    // Per-axis Bernstein upper bounds, matching the controller's derivative convention.
    const auto bounds = swingDerivativeBounds(s);
    m.v = bounds.row(0).maxCoeff();
    m.a = bounds.row(1).maxCoeff();
    m.j = bounds.row(2).maxCoeff();
    // Evaluation cost: exact integral of squared position and derivative differences.
    // Six Gauss points exactly integrate squared quintics on each union knot span.
    // This positive, dimensionless functional is NOT the qpOASES reduced objective.
    constexpr double nodes[] = {-.932469514203152, -.661209386466265, -.238619186083197,
                                .238619186083197, .661209386466265, .932469514203152};
    constexpr double weights[] = {.171324492379170, .360761573048139, .467913934572691,
                                  .467913934572691, .360761573048139, .171324492379170};
    const double lo = s.getKnots()[0];
    std::vector<double> cuts{lo, endTime};
    for (const auto *curve : {&s, &old})
      for (const auto &seg : extractPolynomialSegments(*curve))
        if (seg.start > lo && seg.start < endTime)
          cuts.push_back(seg.start);
    std::sort(cuts.begin(), cuts.end());
    cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());
    m.cost = 0;
    constexpr double positionScale = .06; // Retain the original comparison scale in metres.
    for (size_t k = 1; k < cuts.size(); ++k)
      for (int q = 0; q < 6; ++q)
      {
        double t = .5 * (cuts[k] + cuts[k - 1]) + .5 * (cuts[k] - cuts[k - 1]) * nodes[q];
        double value = (s.getPosition(t) - old.getPosition(t)).squaredNorm() / (positionScale * positionScale);
        for (int r = 1; r <= 3; ++r)
        {
          const Eigen::Vector3d ds = segmentDerivative(s, t, r), dOld = segmentDerivative(old, t, r);
          const double limit = r == 1 ? cfg.maxVelocity : r == 2 ? cfg.maxAcceleration
                                                                 : cfg.maxJerk;
          value += (ds - dOld).squaredNorm() / (limit * limit);
        }
        m.cost += .5 * (cuts[k] - cuts[k - 1]) * weights[q] * value / (endTime - lo);
      }
    if (!std::isfinite(m.cost))
      throw std::runtime_error("nonfinite evaluation cost");
    return m;
  }
  // 函数功能：将完整样条节点与控制点写为 JSON 对象，用于独立公式与终端复核。
  void spline(std::ostream &f, const BSpline &s)
  {
    f << "{\"knots\":[";
    const auto &knots = s.getKnots();
    const auto p = s.getControlPoints();
    for (int i = 0; i < knots.size(); ++i)
      f << (i ? "," : "") << knots[i];
    f << "],\"controls\":[";
    for (int i = 0; i < p.rows(); ++i)
      f << (i ? "," : "") << '[' << p(i, 0) << ',' << p(i, 1) << ',' << p(i, 2) << ']';
    f << "]}";
  }
}
// 函数功能：建立每种子共享的参考与受控误差，按指定实验族扫描全部条件并保留每次尝试及候选曲线。
int main(int argc, char **argv)
try
{
  if (argc != 5)
  {
    std::cerr << "usage: paper_mechanism_sweep TASK_INFO OUTPUT REPLICATES all|heatmap|delay|hermite\n";
    return 2;
  }
  const auto cfg = loadSwingTrajectorySettings(argv[1], "swing_trajectory_config", false);
  if (!cfg.replanConfig.enabled || !cfg.terrainQpConfig.safetyCorridorEnabled)
    throw std::runtime_error("controller replan/corridor must be enabled in TASK_INFO");
  const int repeats = std::stoi(argv[3]);
  const std::string mode = argv[4];
  if (repeats < 1 || repeats > 10000 || (mode != "all" && mode != "heatmap" && mode != "delay" && mode != "hermite"))
    throw std::runtime_error("invalid replicates or mode");
  const std::filesystem::path out(argv[2]);
  if (!std::filesystem::create_directory(out))
    throw std::runtime_error("output must be a new directory with an existing parent");
  std::filesystem::copy_file(argv[1], out / "task.info");
  std::ofstream csv(out / "trials.csv"), curves(out / "curves.jsonl");
  csv << std::setprecision(17);
  curves << std::setprecision(17);
  csv << "id,experiment,trial,height_m,remaining_s,request_s,activation_s,delay_s,method,eta,delta_s,plan_pass,activation_pass,curve_safe,algorithm_accept,terminal_preserved,planned_terminal_preserved,waiting_safe,delay_allowed,baseline_curve_status,initial_compatible,terminal_compatible,prediction_p_error,prediction_v_error,reference_p_error,reference_v_error,ep_bound,ev_bound,set_violation,correct_rejection,margin_m,geometric_margin_m,velocity_bound,acceleration_bound,jerk_bound,evaluation_cost,raw_margin_m,raw_geometric_margin_m,raw_velocity_bound,raw_acceleration_bound,raw_jerk_bound,raw_evaluation_cost,solve_ms,total_ms,plan_reason,activation_reason\n";
  auto terrain = std::make_shared<Bar>();
  int id = 0;
  for (int trial = 0; trial < repeats; ++trial)
  {
    std::mt19937 gen(20261124u + trial);
    std::uniform_real_distribution<double> uniform(-1, 1);
    auto old = createSwingHeightBSpline(0, endTime, 0, .10, .085, 0, -.03);
    const auto z = old.getControlPoints().col(2).eval();
    Eigen::VectorXd x(7);
    x << 0, 0, 0, .1, .2, .2, .2;
    x.array() += .01 * uniform(gen);
    old.setControlPoints(x, Eigen::VectorXd::Zero(7), z);
    // Held fixed across cells, delays, methods and durations for this seed.
    const double direction = uniform(gen) >= 0 ? 1 : -1;
    const Eigen::Vector3d ep(0, 0, direction * cfg.replanConfig.positionUncertainty);
    const Eigen::Vector3d ev(0, 0, direction * cfg.replanConfig.velocityUncertainty);
    const Eigen::Vector3d w(0, 0, direction * cfg.replanConfig.disturbanceBound);
    const Eigen::Vector3d hp(0, 0, .002 + .004 * std::abs(uniform(gen)));
    const Eigen::Vector3d hv(0, 0, .01 + .04 * std::abs(uniform(gen)));
    const Eigen::Vector3d ha(0, 0, .05 + .15 * std::abs(uniform(gen)));
    curves << "{\"source\":" << trial << ",\"baseline\":";
    spline(curves, old);
    curves << "}\n";
    // 函数功能：执行一个配对条件的规划、激活和几何门槛，记录等待段、延迟、边界误差、代价与拒绝原因。
    auto run = [&](std::string experiment, double height, double remaining, double request, double delay,
                   std::string method, double eta)
    {
      const auto begin = Clock::now();
      terrain->height = height;
      const double actual = experiment == "delay" ? request + delay : endTime - remaining;
      const double plannedAt = method == "request_clock" ? request : actual;
      auto config = cfg.replanConfig;
      const double epBound = config.positionUncertainty + delay * config.velocityUncertainty + .5 * config.disturbanceBound * delay * delay;
      const double evBound = config.velocityUncertainty + delay * config.disturbanceBound;
      State predicted = state(old, plannedAt), measured = state(old, actual);
      if (experiment == "delay")
      {
        // Known nominal acceleration follows the old spline. B propagates its
        // nominal state exactly; bounded residual acceleration is injected separately.
        measured.p += ep + delay * ev + .5 * delay * delay * w;
        measured.v += ev + delay * w;
        measured.a += w;
        if (method == "activation_clock")
        {
          config.positionUncertainty = epBound;
          config.velocityUncertainty = evBound;
        }
      }
      else if (experiment == "hermite")
      {
        predicted.p += hp;
        predicted.v += hv;
        predicted.a += ha;
        measured = predicted;
        config.correctionDuration = eta * (endTime - actual);
      }
      SwingOnlineReplanner planner(config);
      const auto corridor = planner.buildStateMatchedCorridor(*terrain, old, cfg.terrainQpConfig.corridorConfig,
                                                              cfg.terrainQpConfig.subdivisionsPerSpan, {0, 1}, 0, plannedAt, endTime, predicted.p, predicted.v, predicted.a);
      // Raw Hermite is obtained from production instantiate(), not reimplemented.
      // It may be present even when certification rejects; never count presence as feasibility.
      SwingReplanDecision raw;
      if (experiment == "hermite")
        raw = planner.instantiate(old, corridor, 0, actual, endTime, measured.p, measured.v, measured.a);
      const auto start = Clock::now();
      const auto planned = planner.admit(old, corridor, 0, plannedAt, endTime, predicted.p, predicted.v, predicted.a);
      const double solveMs = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
      // Re-read actual boundary with the controller's unpropagated measurement budgets.
      auto finalConfig = cfg.replanConfig;
      finalConfig.correctionDuration = config.correctionDuration;
      SwingReplanDecision final;
      if (planned.admitted())
        final = SwingOnlineReplanner(finalConfig).instantiate(planned.candidate, corridor, 0, actual, endTime, measured.p, measured.v, measured.a);
      SwingCollisionCertifier certifier(terrain, cfg.terrainQpConfig.collisionCheck);
      const auto baselineStatus = certifier.check(restrictCurve(old, actual, endTime), cfg.footRadius).status;
      // 函数功能：计算当前条件中足球对地面及单个障碍盒的净空，检查激活和终端几何兼容性。
      auto clearance = [&](const Eigen::Vector3d &tip)
      {
        const Eigen::Vector3d q = (tip + cfg.footRadius * Eigen::Vector3d::UnitZ() - Eigen::Vector3d(.15, 0, height / 2)).cwiseAbs() - Eigen::Vector3d(.015, .5, height / 2);
        return std::min(tip.z(), q.cwiseMax(0.).norm() + std::min(0., q.maxCoeff()) - cfg.footRadius);
      };
      const bool initialCompatible = clearance(measured.p) >= -1e-9;
      const bool terminalCompatible = clearance(old.getPosition(endTime)) >= -1e-9;
      const bool safe = final.admitted() && certifier.check(final.candidate, cfg.footRadius).status == CollisionStatus::ProvenSafe;
      const bool term = terminal(final.candidate, old);
      const bool waiting = delay == 0 || certifier.check(restrictCurve(old, request, actual), cfg.footRadius).status == CollisionStatus::ProvenSafe;
      const bool delayAllowed = delay <= cfg.replanConfig.maxActivationDelay;
      const bool accept = planned.admitted() && final.admitted() && safe && term && waiting && delayAllowed && initialCompatible && terminalCompatible;
      const double pe = (measured.p - predicted.p).norm(), ve = (measured.v - predicted.v).norm();
      // Sets are componentwise in production; this controlled residual is Z-only,
      // so its norm and maximum component agree. A deliberately uses stale budgets.
      const double usedEp = method == "request_clock" ? cfg.replanConfig.positionUncertainty : epBound;
      const double usedEv = method == "request_clock" ? cfg.replanConfig.velocityUncertainty : evBound;
      const bool violation = pe > usedEp + 1e-10 || ve > usedEv + 1e-10;
      const double refP = planned.admitted() ? (planned.candidate.getPosition(actual) - measured.p).norm() : missingValue;
      const double refV = planned.admitted() ? (planned.candidate.getVelocity(actual) - measured.v).norm() : missingValue;
      const Metrics m = metrics(planned.candidate, old, corridor, config), r = metrics(raw.candidate, old, corridor, config);
      const double totalMs = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
      csv << id << ',' << experiment << ',' << trial << ',' << height << ',' << (endTime - actual) << ',' << request << ',' << actual << ',' << delay << ',' << method << ',' << eta << ',' << std::min(config.correctionDuration, endTime - plannedAt) << ','
          << planned.admitted() << ',' << final.admitted() << ',' << safe << ',' << accept << ',' << term << ',' << terminal(planned.candidate, old) << ',' << waiting << ',' << delayAllowed << ',' << static_cast<int>(baselineStatus) << ',' << initialCompatible << ',' << terminalCompatible << ',' << pe << ',' << ve << ',' << refP << ',' << refV << ',' << epBound << ',' << evBound << ',' << violation << ','
          << ((violation || !delayAllowed) && !accept) << ',' << m.margin << ',' << m.geometric << ',' << m.v << ',' << m.a << ',' << m.j << ',' << m.cost << ',' << r.margin << ',' << r.geometric << ',' << r.v << ',' << r.a << ',' << r.j << ',' << r.cost << ',' << solveMs << ',' << totalMs << ','
          << quote(planned.reason) << ',' << quote(final.reason) << '\n';
      if (accept && !term)
        throw std::runtime_error("accepted trajectory changed terminal state");
      curves << "{\"id\":" << id << ",\"source\":" << trial;
      // 函数功能：把预测或实际激活边界的 p/v/a 三组向量写入当前曲线事件。
      auto emitState = [&](const char *name, const State &value)
      {
        curves << ",\"" << name << "\":[";
        for (const auto *v : {&value.p, &value.v, &value.a})
        {
          if (v != &value.p)
            curves << ',';
          curves << '[' << (*v)[0] << ',' << (*v)[1] << ',' << (*v)[2] << ']';
        }
        curves << ']';
      };
      emitState("predicted", predicted);
      emitState("measured", measured);
      if (defined(raw.candidate))
      {
        curves << ",\"raw\":";
        spline(curves, raw.candidate);
      }
      if (defined(planned.candidate))
      {
        curves << ",\"planned\":";
        spline(curves, planned.candidate);
      }
      if (defined(final.candidate))
      {
        curves << ",\"activated\":";
        spline(curves, final.candidate);
      }
      curves << "}\n";
      ++id;
    };
    if (mode == "all" || mode == "heatmap")
      for (double h : {.02, .04, .06, .08, .10, .12})
        for (int b = 1; b <= 7; ++b)
          run("heatmap", h, .05 * b, endTime - .05 * b, 0, "activation_clock", 0);
    if (mode == "all" || mode == "delay")
      for (double h : {.04, .08, .12})
        for (double request : {.08, .16, .24})
          for (double delay : {0., .02, .04, .06, .08, .10, .14})
            for (const auto &method : {"request_clock", "activation_clock"})
              run("delay", h, endTime - request - delay, request, delay, method, 0);
    if (mode == "all" || mode == "hermite")
      for (double h : {.04, .08, .12})
        for (double remaining : {.16, .24, .32})
          for (double eta : {.05, .10, .20, .35, .50, .75, 1.})
            run("hermite", h, remaining, endTime - remaining, 0, "activation_clock", eta);
  }
  const auto &c = cfg.replanConfig;
  std::ofstream manifest(out / "manifest.json");
  manifest << std::setprecision(17)
           << "{\"schema\":1,\"mode\":" << quote(mode) << ",\"rows\":" << id << ",\"replicates\":" << repeats
           << ",\"seed\":20261124,\"swing_s\":0.4,\"physical_trials\":0,\"ik_workspace_gate\":false,\"wbc_gate\":false,\"delay_model\":\"known nominal spline plus constant bounded Z acceleration residual\""
           << ",\"min_remaining_s\":" << c.minRemainingTime << ",\"max_delay_s\":" << c.maxActivationDelay << ",\"correction_duration_s\":" << c.correctionDuration
           << ",\"position_uncertainty_m\":" << c.positionUncertainty << ",\"velocity_uncertainty_m_s\":" << c.velocityUncertainty << ",\"disturbance_m_s2\":" << c.disturbanceBound
           << ",\"velocity_limit\":" << c.maxVelocity << ",\"acceleration_limit\":" << c.maxAcceleration << ",\"jerk_limit\":" << c.maxJerk << "}\n";
  if (!csv || !curves || !manifest)
    throw std::runtime_error("output write failed");
  std::cout << "Recorded " << id << " offline paired trials; no physical execution measured.\n";
  return 0;
}
catch (const std::exception &e)
{
  std::cerr << e.what() << '\n';
  return 1;
}
