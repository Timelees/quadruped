// 文件功能：运行固定触地在线重规划器的离线机制扫描，并执行工作空间、非接触走廊和落地约束回归检查。
// 输入输出：参数 OUTPUT_DIRECTORY TASK_INFO [OBSTACLE_CENTRE]；输出 mechanism_scan.csv、mechanism_events.jsonl、trace 与汇总；不是整机执行。
// Production algorithm experiment. This is NOT robot execution or a success-rate trial.
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"
using namespace ocs2::legged_robot;
namespace
{
    // 类型职责：提供高度和中心可调的单条障碍地形。
    class Bar final : public TerrainInterface
    {
    public:
        double height = .10, centre = .15;
        // 函数功能：返回障碍足印内的顶面高度，外部为地面。
        double getHeight(double x, double y) const override
        {
            return std::abs(x - centre) <= .015 && std::abs(y) <= .5 ? height : 0.;
        }
        // 函数功能：返回该测试地形的支撑面和障碍棱柱；具体几何由所在测试类定义。
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d &, const Eigen::Vector2d &) const override
        {
            return {{{-3, -2}, {3, 2}, 0}, {{centre - .015, -.5}, {centre + .015, .5}, height}};
        }
    };
    // 函数功能：检查实验不变量，失败时抛出带诊断信息的异常。
    void require(bool b, const std::string &message)
    {
        if (!b)
            throw std::runtime_error(message);
    }
    // 函数功能：构造固定 0.4 s 触地、0.2 m 步长的七控制点旧参考，作为扫描共同起点。
    BSpline reference()
    {
        auto s = createSwingHeightBSpline(0, .4, 0, .10, .085, 0, -.03);
        const auto c = s.getControlPoints();
        Eigen::VectorXd x(7);
        x << 0., 0., 0., .10, .20, .20, .20;
        s.setControlPoints(x, Eigen::VectorXd::Zero(7), c.col(2));
        return s;
    }
    // Sphere versus ground and axis-aligned solid box: independent signed-distance oracle.
    // 函数功能：计算接触点加足半径后的球体与障碍盒、地面的最小有符号净空，独立于走廊约束。
    double distance(const Eigen::Vector3d &tip, const Bar &bar)
    {
        const Eigen::Vector3d p = tip + .019 * Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d centre(bar.centre, 0, bar.height / 2);
        const Eigen::Vector3d q = (p - centre).cwiseAbs() - Eigen::Vector3d(.015, .5, bar.height / 2);
        return std::min(tip.z(), q.cwiseMax(0.).norm() + std::min(q.maxCoeff(), 0.) - .019);
    }
    // 函数功能：在 after 至 0.30 s 中段密集采样最小净空，仅用于诊断，不作为连续安全证明。
    double minimum(const BSpline &s, double after, const Bar &b)
    {
        double m = 1.;
        for (int i = 0; i <= 3000; ++i)
        {
            double t = after + (.30 - after) * i / 3000.;
            m = std::min(m, distance(s.getPosition(t), b));
        }
        return m;
    }
    // 函数功能：将指定名称的样条节点与 XYZ 控制点写入事件 JSON。
    void emit(std::ostream &f, const char *key, const BSpline &s)
    {
        f << ",\"" << key << "\":{\"knots\":[";
        for (int i = 0; i < s.getKnots().size(); ++i)
            f << (i ? "," : "") << s.getKnots()[i];
        f << "],\"controls\":[";
        const auto c = s.getControlPoints();
        for (int i = 0; i < c.rows(); ++i)
            f << (i ? "," : "") << "[" << c(i, 0) << "," << c(i, 1) << "," << c(i, 2) << "]";
        f << "]}";
    }
    // 函数功能：将走廊重映射到新样条，导出 MINVO 单元映射、平面和数值裕量，供 Python 独立复核。
    void emitCertificate(std::ostream &f, const BSpline &s, const TerrainSafetyCorridor &corridor)
    {
        const auto mapped = SwingOnlineReplanner::remapCorridor(s, corridor, 0, .4);
        f << ",\"certificate\":{\"numerical_margin\":" << mapped.numericalMargin
          << ",\"foot_radius\":" << mapped.footRadius << ",\"cells\":[";
        for (size_t i = 0; i < mapped.cells.size(); ++i)
        {
            const auto &c = mapped.cells[i];
            f << (i ? "," : "") << "{\"mapping\":[";
            for (int row = 0; row < c.hullMapping.rows(); ++row)
            {
                f << (row ? "," : "") << "[";
                for (int col = 0; col < c.hullMapping.cols(); ++col)
                    f << (col ? "," : "") << c.hullMapping(row, col);
                f << "]";
            }
            f << "],\"planes\":[";
            for (size_t j = 0; j < c.halfSpaces.size(); ++j)
            {
                const auto &p = c.halfSpaces[j];
                f << (j ? "," : "") << "[" << p.normal.x() << "," << p.normal.y() << "," << p.normal.z() << ","
                  << p.planningOffset << "," << p.basisMargin << "]";
            }
            f << "]}";
        }
        f << "]}";
    }
}
// 函数功能：扫描高度、发现时刻及传输延迟，记录准入和修复事件，并检查无效状态、工作空间及落地障碍约束。
int main(int argc, char **argv)
{
    if (argc != 3 && argc != 4)
    {
        std::cerr << "usage: mechanism_experiment OUTPUT_DIRECTORY TASK_INFO [OBSTACLE_CENTRE]\n";
        return 2;
    }
    const std::filesystem::path out(argv[1]);
    require(!std::filesystem::exists(out / "mechanism_scan.csv"), "output already exists; use a new directory");
    std::filesystem::create_directories(out);
    std::ofstream scan(out / "mechanism_scan.csv"), events(out / "mechanism_events.jsonl");
    require(bool(scan) && bool(events), "cannot open outputs");
    scan << std::setprecision(17) << "height_m,reveal_s,transport_s,planned,instantiated,old_clearance_m,new_clearance_m,solve_ms,activation_ms,reason\n";
    events << std::setprecision(17);
    auto terrain = std::make_shared<Bar>();
    if (argc == 4) terrain->centre = std::stod(argv[3]);
    require(terrain->centre >= .08 && terrain->centre <= .16, "obstacle centre outside declared study range");
    const auto old = reference();
    const auto settings = loadSwingTrajectorySettings(argv[2], "swing_trajectory_config", false);
    const auto qp = settings.terrainQpConfig;
    const auto cfg = settings.replanConfig;
    require(qp.safetyCorridorEnabled && cfg.enabled, "controller corridor/replan must be enabled");
    SwingOnlineReplanner replanner(cfg);
    SwingTrajectoryQpOptimizer optimizer(qp, terrain);
    int admitted = 0, repairs = 0, total = 0;
    bool saved = false;
    const double studyCentre = terrain->centre;
    for (double height : {.10, .12, .14, .065})
        for (double reveal : {.02, .04, .06, .08, .10, .12, .14})
        {
            // Include one earlier, lower obstacle as a functional check while retaining the original sweep.
            if (height == .065 && reveal != .02) continue;
            terrain->height = height;
            terrain->centre = height == .065 ? .138 : studyCentre;
            const auto p = old.getPosition(reveal), v = old.getVelocity(reveal), a = old.getAcceleration(reveal);
            const SwingTrajectoryQpOptimizer::RemainingSwing remaining{0.,old.getPosition(0.),
                Eigen::Vector3d(cfg.maxVelocity,cfg.maxAcceleration,cfg.maxJerk)};
            const auto begin = std::chrono::steady_clock::now();
            const auto seed = replanner.stateMatchedSeed(old,reveal,.4,p,v,a);
            const auto planned = optimizer.optimizeSwingTrajectory(seed,reveal,.4,p,old.getPosition(.4),
                {}, {reveal,1.}, {}, {}, &remaining);
            const bool planAdmitted = planned.valid() && planned.corridorCertified &&
                planned.certificate.status == CollisionStatus::ProvenSafe;
            const double solveMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
            const auto& corridor = planned.corridor;
            const std::string planReason = corridor.failureReason.empty() ?
                "remaining QP or its full collision certificate unavailable" : corridor.failureReason;
            for (double delay : {0., .005, .015, .03})
            {
                ++total;
                const double now = reveal + delay;
                SwingReplanDecision instance;
                const auto gate = std::chrono::steady_clock::now();
                if (planAdmitted)
                    instance = replanner.instantiate(*planned.bspline, corridor, 0, now, .4,
                                                     old.getPosition(now), old.getVelocity(now), old.getAcceleration(now));
                if (instance.admitted() && SwingCollisionCertifier(terrain, qp.collisionCheck)
                        .check(instance.candidate, settings.footRadius).status != CollisionStatus::ProvenSafe) {
                    instance.outcome = SwingReplanOutcome::RejectedCandidate;
                    instance.reason = "complete remaining curve not collision-certified";
                }
                const double gateMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - gate).count();
                const double oldMin = minimum(old, std::max(.1, now), *terrain);
                const double newMin = instance.admitted() ? minimum(instance.candidate, std::max(.1, now), *terrain) : oldMin;
                scan << height << ',' << reveal << ',' << delay << ',' << planAdmitted << ',' << instance.admitted() << ',' << oldMin << ',' << newMin << ',' << solveMs << ',' << gateMs << ','
                     << '"' << (planAdmitted ? instance.reason : planReason) << '"' << '\n';
                if (!instance.admitted())
                    continue;
                ++admitted;
                const auto &ref = instance.candidate;
                require((ref.getPosition(now) - old.getPosition(now)).norm() < 1e-8, "actual position boundary");
                require((ref.getVelocity(now) - old.getVelocity(now)).norm() < 1e-6, "actual velocity boundary");
                require((ref.getAcceleration(now) - old.getAcceleration(now)).norm() < 1e-4, "actual allocated acceleration boundary");
                for (int order = 0; order < 3; ++order)
                {
                    const auto end = order == 0 ? ref.getPosition(.4) : order == 1 ? ref.getVelocity(.4)
                                                                                   : ref.getAcceleration(.4);
                    const auto target = order == 0 ? old.getPosition(.4) : order == 1 ? old.getVelocity(.4)
                                                                                      : old.getAcceleration(.4);
                    require((end - target).norm() < 1e-5, "terminal changed");
                }
                if (oldMin < 0 && newMin > 0)
                    ++repairs;
                events << "{\"evidence\":\"production_algorithm_offline\",\"physical_commit\":false,\"height\":" << height << ",\"reveal\":" << reveal
                       << ",\"centre\":" << terrain->centre << ",\"now\":" << now << ",\"start\":0,\"end\":0.4,\"old_clearance\":" << oldMin << ",\"new_clearance\":" << newMin;
                emit(events, "old", old);
                emit(events, "planned", *planned.bspline);
                emit(events, "new", ref);
                emitCertificate(events, ref, corridor);
                events << "}\n";
                if (!saved && oldMin < 0 && newMin > 0)
                {
                    saved = true;
                    std::ofstream trace(out / "mechanism_trace.csv");
                    trace << std::setprecision(17);
                    trace << "time_s,old_x,old_z,old_vz,old_az,planned_z,planned_vz,planned_az,new_x,new_z,new_vz,new_az,old_clearance,new_clearance\n";
                    for (int i = 0; i <= 4000; ++i)
                    {
                        const double t = .4 * i / 4000.;
                        const bool active = t >= now;
                        const auto p = old.getPosition(t);
                        const auto &s = active ? ref : old;
                        const auto pn = s.getPosition(t);
                        const auto &direct = t >= reveal ? *planned.bspline : old;
                        trace << t << ',' << p.x() << ',' << p.z() << ',' << old.getVelocity(t).z() << ',' << old.getAcceleration(t).z() << ','
                              << direct.getPosition(t).z() << ',' << direct.getVelocity(t).z() << ',' << direct.getAcceleration(t).z() << ','
                              << pn.x() << ',' << pn.z() << ',' << s.getVelocity(t).z() << ',' << s.getAcceleration(t).z() << ','
                              << distance(p, *terrain) << ',' << distance(pn, *terrain) << '\n';
                    }
                }
            }
        }
    // Wide corridor to isolate activation and terminal boundary checks.
    const auto box = []()
    {TerrainSafetyCorridor c;c.valid=true;c.start=0;c.end=1;CorridorPolytope cell;cell.start=0;cell.end=1;
        for(int k=0;k<3;++k)for(double sign:{-1.,1.})cell.halfSpaces.push_back({sign*Eigen::Vector3d::Unit(k),3,2.9});c.cells.push_back(cell);return c; }();
    const double t = .1;
    require(!replanner.instantiate(old, box, 0, t, .4, old.getPosition(t), old.getVelocity(t), Eigen::Vector3d::Constant(NAN)).admitted(), "missing allocated acceleration admitted");
    auto blockedTerminal = box;
    blockedTerminal.cells.push_back(box.cells.front());
    blockedTerminal.cells.back().start = .95;
    auto& terminalPlane = blockedTerminal.cells.back().halfSpaces[4];
    terminalPlane.geometricOffset = terminalPlane.planningOffset = old.getPosition(.4).z() - .02;
    require(!replanner.admit(old, blockedTerminal, 0, t, .4,
                             old.getPosition(t), old.getVelocity(t), old.getAcceleration(t)).admitted(),
            "fixed terminal outside its corridor admitted");
    BSpline constant(5);
    Eigen::VectorXd zeros = Eigen::VectorXd::Zero(6), height = Eigen::VectorXd::Constant(6, .0495);
    constant.setControlPoints(zeros, zeros, height);
    constant.setKnots(constant.generateKnots(6, 0, .4));
    auto tight = box;
    for (auto &plane : tight.cells[0].halfSpaces)
        if (plane.normal.z() > .5)
            plane.geometricOffset = plane.planningOffset = .05;
    require(replanner.validate(constant, tight, 0, .4), "family fixture nominal must fit");
    require(!replanner.instantiate(constant, tight, 0, .1, .4, constant.getPosition(.1),
                                   constant.getVelocity(.1), constant.getAcceleration(.1))
                 .admitted(),
            "nonzero activation family escaped its planning face");
    // Both noncontact entry points must retain the target-top obstacle row.
    // 类型职责：构造抬高地面和目标顶面，比较完整区间与剩余区间的非接触约束。
    class Raised final : public TerrainInterface
    {
    public:
        // 函数功能：返回 Raised 测试中的固定 10 cm 支撑面高度。
        double getHeight(double, double) const override { return .10; }
        // 函数功能：返回该测试地形的支撑面和障碍棱柱；具体几何由所在测试类定义。
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d &, const Eigen::Vector2d &) const override
        {
            return {{{-2, -2}, {2, 2}, .10}, {{.4, -.1}, {.5, .1}, .10}};
        }
    } raised;
    BSpline flat(5);
    height.setConstant(.20);
    flat.setControlPoints(zeros, zeros, height);
    flat.setKnots(flat.generateKnots(6, 0, 1));
    CorridorConfig geometry;
    geometry.contactPhase = .25;
    const auto full = buildTerrainSafetyCorridor(raised, flat, geometry);
    const auto remaining = buildTerrainSafetyCorridor(raised, flat, geometry, 4, HullBasis::Minvo, {}, 0, .25, .75);
    require(full.valid && remaining.valid && full.cells.size() == remaining.cells.size(), "corridor interval fixture");
    for (size_t i = 0; i < full.cells.size(); ++i)
    {
        require(full.cells[i].halfSpaces.size() == remaining.cells[i].halfSpaces.size(), "mode-dependent target exclusion");
        for (size_t j = 0; j < full.cells[i].halfSpaces.size(); ++j)
            require(std::abs(full.cells[i].halfSpaces[j].planningOffset - remaining.cells[i].halfSpaces[j].planningOffset) < 1e-10,
                    "full and remaining noncontact target constraints differ");
    }
    // Approach may touch its support, but a neighboring same-height prism
    // still consumes full clearance and tracking margin, in either row order.
    // 类型职责：构造落地支撑及可选同高度相邻障碍，并可反转棱柱顺序以检查约束合并不依赖行序。
    class Landing final : public TerrainInterface
    {
    public:
        bool neighbor = false, reverse = false;
        // 函数功能：返回 Landing 测试中的固定 10 cm 支撑面高度。
        double getHeight(double, double) const override { return .1; }
        // 函数功能：返回该测试地形的支撑面和障碍棱柱；具体几何由所在测试类定义。
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d &, const Eigen::Vector2d &) const override
        {
            std::vector<TerrainPrism> p{{{-.01, -.1}, {.01, .1}, .1}};
            if (neighbor)
                p.push_back({{.021, -.1}, {.03, .1}, .1});
            if (reverse)
                std::reverse(p.begin(), p.end());
            return p;
        }
    } landing;
    auto descent = createSwingHeightBSpline(0, 1, .1, 0, .2, .1, 0);
    auto support = buildTerrainSafetyCorridor(landing, descent, geometry);
    require(support.valid, "raised target noncontact corridor");
    buildLandingCorridor(support, landing, descent, geometry, 0, 1, .001);
    require(!support.approachCells.empty(), "raised target approach unavailable");
    // 函数功能：提取接近落地区间中向下法向平面对应的最大 Z 下界，核对支撑防穿透与邻障裕量。
    const auto lower = [](const TerrainSafetyCorridor &c)
    {
        double value = -1e9;
        for (const auto &cell : c.approachCells)
            for (const auto &p : cell.halfSpaces)
                if (p.normal.z() < -.5)
                    value = std::max(value, -p.planningOffset);
        return value;
    };
    require(lower(support) >= .119 - 1e-10, "target nonpenetration row removed");
    landing.neighbor = true;
    for (bool reverse : {false, true})
    {
        landing.reverse = reverse;
        auto c = buildTerrainSafetyCorridor(landing, descent, geometry);
        buildLandingCorridor(c, landing, descent, geometry, 0, 1, .001);
        require(!c.approachCells.empty() && lower(c) > .139,
                "neighbor obstacle lost tracking shrink when merging target row");
    }
    std::ofstream summary(out / "mechanism_summary.json");
    summary << "{\"cases\":" << total << ",\"instantiated\":" << admitted << ",\"collision_repairs\":" << repairs << ",\"robot_execution\":false}\n";
    std::cout << "cases=" << total << " instantiated=" << admitted << " collision_repairs=" << repairs << '\n';
    if (repairs == 0) {
        std::cerr << "No initially colliding swing reached certified activation\n";
        return 1;
    }
    return 0;
}
