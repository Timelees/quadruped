#include <iostream>
#include <random>
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"
using namespace ocs2::legged_robot;
namespace {
class Terrain final : public TerrainInterface {
 public:
    double getHeight(double, double) const override { return 0.0; }
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&, const Eigen::Vector2d&) const override {
        return {{{-2, -2}, {2, 2}, 0.0}, {{0.24, -0.1}, {0.26, 0.1}, 0.08}};
    }
};
class OccludedTerrain final : public TerrainInterface {
 public:
    bool onPath=false;
    double getHeight(double,double) const override { return 0.0; }
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        return {{{-2,-2},{2,2},0.0}};
    }
    std::vector<TerrainPrism> getCollisionPrisms(const Eigen::Vector2d& lo,const Eigen::Vector2d& hi) const override {
        auto result=getPrisms(lo,hi);
        result.push_back({{.24,onPath ? -.01 : .10},{.26,onPath ? .01 : .12},
                          std::numeric_limits<double>::quiet_NaN()});
        return result;
    }
};
}
int main() {
    // Broad-phase pruning must preserve the exact nearest distance, regardless
    // of map order, point capsules or whether the lower endpoint is over a tile.
    std::mt19937 random(191);
    std::uniform_real_distribution<double> value(-.3,.3);
    for (int trial=0;trial<300;++trial) {
        const Eigen::Vector3d start(value(random),value(random),value(random));
        const Eigen::Vector3d end=trial%3 ? Eigen::Vector3d(value(random),value(random),value(random)):start;
        std::vector<TerrainPrism> tiles;
        double exact=std::numeric_limits<double>::infinity();
        for (int k=0;k<12;++k) {
            const Eigen::Vector2d lo(value(random),value(random));
            tiles.push_back({lo,lo+Eigen::Vector2d(.04,.08),value(random)});
            exact=std::min(exact,segmentTerrainProximity(tiles.back(),start,end).distance-.0185);
        }
        if (std::abs(capsuleTerrainClearance(tiles,start,end,.0185)-exact)>1e-12)
            throw std::runtime_error("capsule broad phase changed exact nearest distance");
    }
    // A point in the old radius-expanded BOX can still clear the rounded
    // capsule envelope. Reproduce the first pre-fall 2 cm bar witness.
    const TerrainPrism bar{{-1.16,.03},{-1.14,.09},.0201759};
    const Eigen::Vector3d foot(-1.12167,.0675789,.0378637),knee(-1.07584,.0903615,.204162);
    if (capsuleTerrainClearance({bar},foot,knee,.0185)<.006)
        throw std::runtime_error("bar upper edge produced a false capsule collision");
    const TerrainPrism corner{{-1,-1},{0,1},0};
    const Eigen::Vector3d point(.017,0,.017);
    const double exact=std::hypot(.017,.017)-.02;
    if (std::abs(capsuleTerrainClearance({corner},point,point,.02)-exact)>1e-12 ||
        capsuleTerrainClearance({corner},{.01,0,.01},{.01,0,.2},.02)>=0)
        throw std::runtime_error("Euclidean capsule edge distance mismatch");

    // Full-segment clipping must detect a thin obstacle between capsule sample
    // points, for either travel direction and for a stationary knee sphere.
    const std::vector<TerrainPrism> thin{{{.046,-.01},{.049,.01},.12}};
    if (capsuleTerrainClearance(thin,{0,0,.04},{.18,0,.16},.012)>=0 ||
        capsuleTerrainClearance(thin,{.18,0,.16},{0,0,.04},.012)>=0 ||
        capsuleTerrainClearance(thin,{0,0,.20},{.18,0,.28},.012)<=0 ||
        capsuleTerrainClearance(thin,{.047,0,.13},{.047,0,.13},.029)>=0) return 1;
    const std::vector<TerrainPrism> unknown{{{.046,-.01},{.049,.01},
        std::numeric_limits<double>::quiet_NaN()}};
    if (std::isnan(capsuleTerrainClearance(unknown,{0,.1,.04},{.18,.1,.16},.012))) return 1;
    bool unknownRejected=false;
    try { capsuleTerrainClearance(unknown,{0,0,.2},{.18,0,.3},.012); }
    catch (const TerrainUnavailable&) { unknownRejected=true; }
    if (!unknownRejected) return 1;
    BSpline spline(5);
    Eigen::VectorXd x(6);
    x << 0, 0.1, 0.2, 0.3, 0.4, 0.5;
    spline.setControlPoints(x, Eigen::VectorXd::Zero(6), Eigen::VectorXd::Constant(6, 0.2));
    spline.setKnots(spline.generateKnots(6, 0, 1));
    OccludedTerrain occluded;
    if (!buildTerrainSafetyCorridor(occluded,spline,CorridorConfig{}).valid) return 1;
    occluded.onPath=true;
    if (buildTerrainSafetyCorridor(occluded,spline,CorridorConfig{}).valid) return 1;
    const auto corridor = buildTerrainSafetyCorridor(Terrain{}, spline, CorridorConfig{});
    if (!corridor.valid || corridor.cells.size() < 2) return 1;
    const auto rows = corridorControlPointConstraints(corridor);
    Eigen::VectorXd q(18);
    q << x, Eigen::VectorXd::Zero(6), Eigen::VectorXd::Constant(6, 0.2);
    if ((rows.A * q - rows.b).maxCoeff() > 1e-9) return 1;
    CorridorConfig moving;
    moving.terrainRiseRate = 0.02;
    const auto updated = buildTerrainSafetyCorridor(Terrain{}, spline, moving, 4, HullBasis::Minvo, {3.0, 4.2}, 4.0);
    if (!updated.valid || std::abs(updated.mapHeightMargin - 0.02) > 1e-10 ||
        updated.cells.front().halfSpaces.front().basisMargin <= 0.0) return 1;
    if (buildTerrainSafetyCorridor(Terrain{}, spline, moving, 4, HullBasis::Minvo, {3.0, 3.9}, 4.0).valid) return 1;
    // An early peak must leave room over a later obstacle without allowing
    // successive replans to lift the ceiling relative to the fixed touchdown.
    Eigen::VectorXd z(6);z<<.2,.3,.34,.27,.21,.2;
    spline.setControlPoints(x,Eigen::VectorXd::Zero(6),z);
    CorridorConfig capped;
    capped.verticalExtent=.12;capped.maxHeight=.16;
    const auto bounded=buildTerrainSafetyCorridor(Terrain{},spline,capped);
    if (!bounded.valid) return 1;
    double top=-1;
    for (const auto& cell:bounded.cells) for (const auto& plane:cell.halfSpaces) {
        if (plane.normal.z()>.5) {
            if (top<0) top=plane.geometricOffset;
            if (std::abs(top-plane.geometricOffset)>1e-12 ||
                top>spline.getPosition(1).z()+capped.footRadius+capped.maxHeight+1e-12) return 1;
        }
    }
    if (top<0) return 1;
    // Clear middle interval does not imply a clear terminal approach.
    x=Eigen::VectorXd::LinSpaced(6,0,.28);
    spline.setControlPoints(x,Eigen::VectorXd::Zero(6),Eigen::VectorXd::Constant(6,.04));
    const auto terrain=std::make_shared<Terrain>();
    if (SwingCollisionCertifier(terrain).check(spline,.019).status==CollisionStatus::ProvenSafe) return 1;
    spline.setControlPoints(x,Eigen::VectorXd::Zero(6),Eigen::VectorXd::Constant(6,.2));
    if (SwingCollisionCertifier(terrain).check(spline,.019).status!=CollisionStatus::ProvenSafe) return 1;
    std::cout << "3D corridor / MINVO conversion self-check passed\n";
}
