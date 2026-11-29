// 文件功能：导出同一物理样条分段的 Bernstein 与 MINVO 控制点，供公平凸包比较和独立复核。
// 输入输出：参数 ACCEPTED_JSONL OUTPUT_JSONL 或 --reference OUTPUT_JSONL；逐段输出节点区间、两种控制点及原曲线。
// Export exact production hulls of every admitted replay candidate, without
// changing its curve or choosing a shape to obtain an attractive comparison.
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "ocs2_quadruped_controller/interface/constraint/PolynomialHull.h"
using namespace ocs2::legged_robot;
#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
// 函数功能：按行输出命名的 JSON 矩阵字段，保持控制点坐标与精度。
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
// 函数功能：按参数生成固定参考或读取接受轨迹，逐物理分段映射两种凸包并写出 JSONL；已有输出时拒绝覆盖。
int main(int argc, char **argv)
{
    if (argc == 3 && std::string(argv[1]) == "--reference")
    {
        if (std::ifstream(argv[2]).good())
            throw std::runtime_error("output exists");
        std::ofstream out(argv[2]);
        if (!out)
            throw std::runtime_error("cannot open output");
        auto spline = createSwingHeightBSpline(0, .4, 0, .10, .085, 0, -.03);
        const Eigen::VectorXd z = spline.getControlPoints().col(2);
        spline.setControlPoints(Eigen::VectorXd::LinSpaced(z.size(), 0., .2), Eigen::VectorXd::Zero(z.size()), z);
        const auto controls = spline.getControlPoints();
        out << std::setprecision(17);
        for (const auto &seg : extractPolynomialSegments(spline))
        {
            out << "{\"source\":0,\"start\":" << seg.start << ",\"end\":" << seg.end;
            matrix(out, "bernstein", hullMap(seg, HullBasis::Bezier) * controls);
            matrix(out, "minvo", hullMap(seg, HullBasis::Minvo) * controls);
            out << ",\"spline\":{\"knots\":[";
            for (int k = 0; k < spline.getKnots().size(); ++k)
                out << (k ? "," : "") << spline.getKnots()[k];
            out << ']';
            matrix(out, "controls", controls);
            out << "}}\n";
        }
        return 0;
    }
    if (argc != 3)
    {
        std::cerr << "usage: hull_export {ACCEPTED_JSONL|--reference} OUTPUT_JSONL\n";
        return 2;
    }
    if (std::ifstream(argv[2]).good())
        throw std::runtime_error("output exists");
    std::ifstream input(argv[1]);
    std::ofstream out(argv[2]);
    if (!input || !out)
        throw std::runtime_error("cannot open input/output");
    out << std::setprecision(17);
    std::string line;
    int parent = 0;
    while (std::getline(input, line))
    {
        boost::property_tree::ptree pt;
        std::istringstream buf(line);
        boost::property_tree::read_json(buf, pt);
        auto &ref = pt.get_child("new");
        std::vector<double> kv;
        std::vector<Eigen::Vector3d> cv;
        for (const auto &v : ref.get_child("knots"))
            kv.push_back(v.second.get_value<double>());
        for (const auto &r : ref.get_child("controls"))
        {
            Eigen::Vector3d c;
            int k = 0;
            for (const auto &v : r.second)
                c[k++] = v.second.get_value<double>();
            cv.push_back(c);
        }
        BSpline s(5);
        Eigen::VectorXd x(cv.size()), y(cv.size()), z(cv.size());
        for (size_t i = 0; i < cv.size(); ++i)
        {
            x[i] = cv[i].x();
            y[i] = cv[i].y();
            z[i] = cv[i].z();
        }
        s.setKnots(Eigen::Map<Eigen::VectorXd>(kv.data(), kv.size()));
        s.setControlPoints(x, y, z);
        for (const auto &seg : extractPolynomialSegments(s))
        {
            const Eigen::MatrixXd b = hullMap(seg, HullBasis::Bezier) * s.getControlPoints();
            out << "{\"source\":" << 10000 + parent << ",\"parent_index\":" << parent << ",\"start\":" << seg.start << ",\"end\":" << seg.end;
            matrix(out, "bernstein", b);
            matrix(out, "minvo", hullMap(seg, HullBasis::Minvo) * s.getControlPoints());
            out << ",\"spline\":{\"knots\":[";
            for (int k = 0; k < 12; ++k)
                out << (k ? "," : "") << (k < 6 ? seg.start : seg.end);
            out << ']';
            matrix(out, "controls", b);
            out << "}}\n";
        }
        ++parent;
    }
    std::cout << "curves=" << parent << '\n';
}
