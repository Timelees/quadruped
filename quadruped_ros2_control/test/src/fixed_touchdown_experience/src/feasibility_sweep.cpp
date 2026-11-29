// 文件功能：按控制器配置扫描 2—16 cm 障碍与 50—350 ms 剩余时间的离线重规划可行性。
// 输入输出：参数 TASK_INFO OUTPUT SWING_SECONDS；输出 trials.csv、accepted.jsonl、hulls.jsonl 和 summary.json；不启动整机仿真。
// Controller-configured corridor and MINVO replay.
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"
using namespace ocs2::legged_robot;
using Clock = std::chrono::steady_clock;
namespace
{
  // 类型职责：提供单条矩形障碍及地面的测试地形实现。
  class Bar final : public TerrainInterface
  {
  public:
    double height = .02, x = 0, y = 0;
    // 函数功能：返回指定 XY 位于障碍足印内时的顶面高度，否则返回地面零高度。
    double getHeight(double px, double py) const override
    {
      return std::abs(px - x) <= .015 && std::abs(py - y) <= .5 ? height : 0.;
    }
    // 函数功能：返回地面和完整障碍棱柱，供走廊与碰撞认证查询。
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d &, const Eigen::Vector2d &) const override
    {
      return {{{-10, -10}, {10, 10}, 0}, {{x - .015, y - .5}, {x + .015, y + .5}, height}};
    }
  };
  // 函数功能：返回给定起始时刻至当前的墙钟耗时，单位毫秒。
  double ms(Clock::time_point a) { return std::chrono::duration<double, std::milli>(Clock::now() - a).count(); }
  // 函数功能：将矩阵按行序列化为指定名称的 JSON 数组字段。
  void matrix(std::ostream &f, const char *name, const Eigen::MatrixXd &m)
  {
    f << ",\"" << name << "\":[";
    for (int i = 0; i < m.rows(); ++i)
    {
      f << (i ? "," : "") << '[';
      for (int j = 0; j < m.cols(); ++j)
        f << (j ? "," : "") << m(i, j);
      f << ']';
    }
    f << ']';
  }
  // 函数功能：输出样条节点与控制点字段，供独立重放和碰撞复核。
  void spline(std::ostream &f, const BSpline &s)
  {
    f << "\"knots\":[";
    for (int i = 0; i < s.getKnots().size(); ++i)
      f << (i ? "," : "") << s.getKnots()[i];
    f << "]";
    matrix(f, "controls", s.getControlPoints());
  }
}
// 函数功能：读取配置并按配对种子遍历高度和剩余时间；记录全部拒绝项、阶段耗时及接受轨迹。
int main(int argc, char **argv)
{
  if (argc != 4)
  {
    std::cerr << "usage: feasibility_sweep TASK_INFO OUTPUT SWING_SECONDS\n";
    return 2;
  }
  const auto cfg = loadSwingTrajectorySettings(argv[1], "swing_trajectory_config", false);
  const double duration = std::stod(argv[3]);
  if (std::abs(duration - .4) > 1e-9)
    throw std::runtime_error("protocol requires a 0.4 s swing");
  if (!cfg.terrainQpConfig.safetyCorridorEnabled || !cfg.replanConfig.enabled)
    throw std::runtime_error("controller corridor/replan disabled");
  std::vector<BSpline> sources;
  for (int trial = 0; trial < 100; ++trial)
  {
    auto s = createSwingHeightBSpline(0, duration, 0, .10, .085, 0, -.03);
    const auto controls = s.getControlPoints();
    std::mt19937 gen(20261121u + trial);
    std::uniform_real_distribution<double> offset(-.01, .01);
    const double shift = offset(gen);
    Eigen::VectorXd x(7);
    x << 0, 0, 0, .1, .2, .2, .2;
    x.array() += shift;
    s.setControlPoints(x, Eigen::VectorXd::Zero(7), controls.col(2));
    sources.push_back(s);
  }
  const std::filesystem::path out(argv[2]);
  std::filesystem::create_directories(out);
  if (std::filesystem::exists(out / "trials.csv"))
    throw std::runtime_error("outputs already exist");
  std::ofstream scan(out / "trials.csv"), hulls(out / "hulls.jsonl"), accepted(out / "accepted.jsonl");
  if (!scan || !hulls || !accepted)
    throw std::runtime_error("cannot open sweep outputs");
  scan << std::setprecision(17) << "height_m,remaining_s,trial,source,obstacle_dx,dp_norm,dv_norm,da_norm,candidate_certified,instantiated,terminal_preserved,corridor_ms,admission_ms,instantiate_ms,total_ms,reason\n";
  hulls << std::setprecision(17);
  accepted << std::setprecision(17);
  // Retain the full polynomial spans of every seed for independent verification.
  for (size_t i = 0; i < sources.size(); ++i)
    for (const auto &seg : extractPolynomialSegments(sources[i]))
    {
      hulls << "{\"source\":" << i << ",\"start\":" << seg.start << ",\"end\":" << seg.end;
      matrix(hulls, "bernstein", hullMap(seg, HullBasis::Bezier) * sources[i].getControlPoints());
      matrix(hulls, "minvo", hullMap(seg, HullBasis::Minvo) * sources[i].getControlPoints());
      hulls << ",\"spline\":{";
      spline(hulls, sources[i]);
      hulls << "}}\n";
    }
  int n = 0, pass = 0;
  auto terrain = std::make_shared<Bar>();
  for (int h = 1; h <= 8; ++h)
    for (int bin = 1; bin <= 7; ++bin)
      for (int trial = 0; trial < 100; ++trial)
      {
        // Same seeded endpoint translations in every cell, preserving step length,
        // height and all p/v/a boundaries. No sampled state or WBC disturbances.
        const size_t index = trial;
        const auto &old = sources[index];
        const Eigen::Vector3d dp = Eigen::Vector3d::Zero(), dv = dp, da = dp;
        terrain->x = .15;
        terrain->height = .02 * h;
        const double remaining = .05 * bin, now = duration - remaining;
        const auto begin = Clock::now();
        SwingOnlineReplanner planner(cfg.replanConfig);
        const auto t0 = Clock::now();
        const auto corridor = planner.buildStateMatchedCorridor(*terrain, old, cfg.terrainQpConfig.corridorConfig,
                                                                cfg.terrainQpConfig.subdivisionsPerSpan, {0, 1}, 0, now, duration,
                                                                old.getPosition(now) + dp, old.getVelocity(now) + dv, old.getAcceleration(now) + da);
        const double corridorMs = ms(t0);
        const auto t1 = Clock::now();
        const auto planned = planner.admit(old, corridor, 0, now, duration, old.getPosition(now) + dp, old.getVelocity(now) + dv, old.getAcceleration(now) + da);
        const double admissionMs = ms(t1);
        SwingReplanDecision final;
        const auto t2 = Clock::now();
        if (planned.admitted())
          final = planner.instantiate(planned.candidate, corridor, 0, now, duration,
                                      old.getPosition(now) + dp, old.getVelocity(now) + dv, old.getAcceleration(now) + da);
        // Same complete-curve commit gate as SwingTrajectoryPlanner. The middle
        // tracking corridor alone does not certify the changed terminal descent.
        if (final.admitted() && SwingCollisionCertifier(terrain, cfg.terrainQpConfig.collisionCheck)
                                        .check(final.candidate, cfg.footRadius)
                                        .status != CollisionStatus::ProvenSafe)
        {
          final.outcome = SwingReplanOutcome::RejectedCandidate;
          final.reason = "complete remaining curve not collision-certified";
        }
        const double instMs = ms(t2), totalMs = ms(begin);
        bool terminal = false;
        if (final.admitted())
        {
          terminal = (final.candidate.getPosition(duration) - old.getPosition(duration)).norm() < 1e-7 &&
                     (final.candidate.getVelocity(duration) - old.getVelocity(duration)).norm() < 1e-6 &&
                     (final.candidate.getAcceleration(duration) - old.getAcceleration(duration)).norm() < 1e-4;
          if (!terminal)
            throw std::runtime_error("changed fixed terminal boundary");
          ++pass;
          accepted << "{\"height\":" << terrain->height << ",\"remaining\":" << remaining << ",\"trial\":" << trial << ",\"source\":" << index << ",\"new\":{";
          spline(accepted, final.candidate);
          accepted << "}}\n";
        }
        scan << terrain->height << ',' << remaining << ',' << trial << ',' << index << ',' << terrain->x << ',' << dp.norm() << ',' << dv.norm() << ',' << da.norm() << ','
             << planned.admitted() << ',' << final.admitted() << ',' << terminal << ',' << corridorMs << ',' << admissionMs << ',' << instMs << ',' << totalMs << ",\""
             << (planned.admitted() ? final.reason : planned.reason) << "\"\n";
        ++n;
      }
  std::ofstream summary(out / "summary.json");
  summary << "{\"n\":" << n << ",\"instantiated\":" << pass << ",\"sources\":" << sources.size()
          << ",\"swing_s\":" << duration << ",\"seed\":20261121,\"physical_trials\":0,\"endpoint_translation_m\":0.01,\"workspace_gate\":false,\"wbc_gate\":false}\n";
  std::cout << "n=" << n << " instantiated=" << pass << " sources=" << sources.size() << '\n';
}
