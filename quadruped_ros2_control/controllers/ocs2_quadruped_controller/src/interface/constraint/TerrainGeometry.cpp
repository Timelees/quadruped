#include "ocs2_quadruped_controller/interface/constraint/TerrainGeometry.h"
#include <Eigen/QR>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ocs2::legged_robot {
double lowerLegTrackingMargin(const Eigen::Matrix3d& footJacobian,
                              const Eigen::Matrix3d& kneeJacobian, double footErrorRadius) {
    if (!footJacobian.allFinite() || !kneeJacobian.allFinite() ||
        !std::isfinite(footErrorRadius) || footErrorRadius<0)
        throw std::invalid_argument("Finite leg Jacobians and nonnegative tracking radius are required.");
    const Eigen::ColPivHouseholderQR<Eigen::Matrix3d> solve(footJacobian);
    if (solve.rank()<3) return std::numeric_limits<double>::infinity();
    const Eigen::Matrix3d kneeFromFoot=kneeJacobian*solve.solve(Eigen::Matrix3d::Identity());
    return footErrorRadius*std::max(1.0,kneeFromFoot.jacobiSvd().singularValues().maxCoeff());
}

TerrainSegmentProximity segmentTerrainProximity(const TerrainPrism& prism,
                                               const Eigen::Vector3d& start, const Eigen::Vector3d& end) {
    if (!start.allFinite() || !end.allFinite() || !prism.minXY.allFinite() || !prism.maxXY.allFinite() ||
        std::isinf(prism.height) || (prism.minXY.array()>prism.maxXY.array()).any())
        throw TerrainUnavailable("Invalid segment/terrain proximity geometry.");
    const Eigen::Vector3d delta=end-start;
    // Projection onto an axis-aligned prism is affine between crossings of
    // its faces. Minimize each resulting squared-distance quadratic exactly.
    std::array<double,7> breaks{0.,1.};
    size_t count=2;
    const auto crossing=[&](int axis,double face) {
        if (std::abs(delta[axis])<1e-14) return;
        const double t=(face-start[axis])/delta[axis];
        if (t>0 && t<1) breaks[count++]=t;
    };
    for (int axis=0;axis<2;++axis) {
        crossing(axis,prism.minXY[axis]);crossing(axis,prism.maxXY[axis]);
    }
    if (std::isfinite(prism.height)) crossing(2,prism.height);
    std::sort(breaks.begin(),breaks.begin()+count);
    TerrainSegmentProximity result;
    result.distance=std::numeric_limits<double>::infinity();
    const auto project=[&](Eigen::Vector3d p) {
        p.head<2>()=p.head<2>().cwiseMax(prism.minXY).cwiseMin(prism.maxXY);
        if (std::isfinite(prism.height)) p.z()=std::min(p.z(),prism.height);
        return p;
    };
    for (size_t i=1;i<count;++i) {
        const double lo=breaks[i-1],hi=breaks[i],mid=.5*(lo+hi);
        const Eigen::Vector3d p=start+mid*delta;
        const Eigen::Vector3d residual=p-project(p);
        double linear=0,quadratic=0;
        for (int axis=0;axis<3;++axis) if (residual[axis]!=0) {
            linear+=delta[axis]*residual[axis];quadratic+=delta[axis]*delta[axis];
        }
        const double t=quadratic>0 ? std::clamp(mid-linear/quadratic,lo,hi):mid;
        const Eigen::Vector3d segment=start+t*delta;
        const Eigen::Vector3d terrain=project(segment);
        const double distance=(segment-terrain).norm();
        if (distance<result.distance) result={segment,terrain,distance};
    }
    return result;
}

double capsuleTerrainClearance(const std::vector<TerrainPrism>& prisms,
                              const Eigen::Vector3d& start, const Eigen::Vector3d& end,
                              double radius) {
    if (!start.allFinite() || !end.allFinite() || !std::isfinite(radius) || radius < 0.0 || prisms.empty())
        throw std::invalid_argument("Finite capsule geometry and occupied terrain are required.");
    double clearance = std::numeric_limits<double>::infinity();
    const Eigen::Vector3d low = start.z()<=end.z() ? start:end;
    // Establish an attained upper bound before visiting distant grid tiles.
    // Otherwise row-major map order performs exact projections on many tiles
    // before reaching the support tile below the segment's lowest endpoint.
    for (const auto& prism:prisms) {
        if (std::isfinite(prism.height) &&
            (low.head<2>().array()>=prism.minXY.array()).all() &&
            (low.head<2>().array()<=prism.maxXY.array()).all())
            clearance=std::min(clearance,std::max(0.0,low.z()-prism.height)-radius);
    }
    const bool point=(start-end).squaredNorm()<1e-28;
    for (const auto& prism : prisms) {
        if (!prism.minXY.allFinite() || !prism.maxXY.allFinite() || std::isinf(prism.height) ||
            (prism.minXY.array()>prism.maxXY.array()).any())
            throw TerrainUnavailable("Invalid terrain prism in capsule query.");
        // AABB distance is a lower bound for segment/prism distance. Compare
        // squared distances before the exact piecewise projection; most map
        // tiles cannot improve the current nearest obstacle.
        const Eigen::Vector2d separation =
            (prism.minXY-start.head<2>().cwiseMax(end.head<2>()))
                .cwiseMax(start.head<2>().cwiseMin(end.head<2>())-prism.maxXY).cwiseMax(0.0);
        const double vertical = std::isfinite(prism.height) ?
            std::max(0.0,std::min(start.z(),end.z())-prism.height) : 0.0;
        const double bestDistance=clearance+radius;
        if (separation.squaredNorm()+vertical*vertical>=bestDistance*bestDistance) continue;
        // If the lowest endpoint projects inside a known tile, vertical
        // separation attains the lower bound exactly. No face partition needed.
        const bool inside=(low.head<2>().array()>=prism.minXY.array()).all() &&
                          (low.head<2>().array()<=prism.maxXY.array()).all();
        const double gap=(point ? std::sqrt(separation.squaredNorm()+vertical*vertical) :
            (std::isfinite(prism.height) && inside ? vertical :
             segmentTerrainProximity(prism,start,end).distance))-radius;
        if (gap<=0 && std::isnan(prism.height))
            throw TerrainUnavailable("Capsule intersects unobserved terrain column at "+
                                     std::to_string(prism.minXY.x())+","+std::to_string(prism.minXY.y()));
        clearance=std::min(clearance,gap);
    }
    return clearance;
}

GridMapTerrainInterface::GridMapTerrainInterface(
    std::shared_ptr<convex_plane_decomposition::PlanarTerrain> terrain, const std::string& layer)
    : terrain_(std::move(terrain)), layer_(layer) {
    if (!terrain_) {
        throw std::invalid_argument("Terrain map is required.");
    }
}

std::shared_ptr<TerrainInterface> GridMapTerrainInterface::snapshot() const {
    return std::make_shared<GridMapTerrainInterface>(
        std::make_shared<convex_plane_decomposition::PlanarTerrain>(*terrain_), layer_);
}

std::vector<TerrainPrism> GridMapTerrainInterface::getPrisms(const Eigen::Vector2d& minXY,
                                                             const Eigen::Vector2d& maxXY) const {
    auto result=getCollisionPrisms(minXY,maxXY);
    for (const auto& prism:result) if (!std::isfinite(prism.height))
        throw TerrainUnavailable("Unknown terrain interpolation patch at "+
                                 std::to_string(prism.minXY.x())+","+std::to_string(prism.minXY.y()));
    return result;
}

std::vector<TerrainPrism> GridMapTerrainInterface::getCollisionPrisms(const Eigen::Vector2d& minXY,
                                                                      const Eigen::Vector2d& maxXY) const {
    const auto& map = terrain_->gridMap;
    const auto layer = map.exists(certifiedElevationLayer(layer_)) ? certifiedElevationLayer(layer_) : layer_;
    if (!minXY.allFinite() || !maxXY.allFinite() || (minXY.array() > maxXY.array()).any()) {
        throw std::invalid_argument("Invalid terrain query rectangle.");
    }
    if (!map.exists(layer)) {
        throw TerrainUnavailable("Missing terrain layer: " + layer_);
    }
    const double r = map.getResolution();
    const Eigen::Vector2d origin =
        map.getPosition() - 0.5 * map.getLength().matrix() + Eigen::Vector2d::Constant(0.5 * r);
    const Eigen::Vector2i first = ((minXY - origin) / r).array().floor().cast<int>();
    const Eigen::Vector2i last = ((maxXY - origin) / r).array().floor().cast<int>();
    if ((first.array() < 0).any() || (last.array() >= map.getSize().array() - 1).any()) {
        throw TerrainUnavailable("Terrain rectangle exceeds known interpolation support.");
    }
    std::vector<TerrainPrism> result;
    result.reserve((last.x() - first.x() + 1) * (last.y() - first.y() + 1));
    for (int i = first.x(); i <= last.x(); ++i) {
        for (int j = first.y(); j <= last.y(); ++j) {
            const Eigen::Vector2d lower = origin + r * Eigen::Vector2d(i, j);
            double upper = -std::numeric_limits<double>::infinity();
            bool known=true;
            for (int dx = 0; dx < 2; ++dx) {
                for (int dy = 0; dy < 2; ++dy) {
                    const double z = map.atPosition(layer, lower + r * Eigen::Vector2d(dx, dy));
                    known &= std::isfinite(z);
                    upper = std::max(upper, z);
                }
            }
            // A bilinear patch is a convex combination of all four corner heights.
            // Partial coverage must retain BOTH facts: the observed obstacle
            // height still constrains planning, while the unknown column still
            // prevents certification. Replacing the whole patch by NaN erased
            // an observed bar whenever one neighbouring corner was occluded.
            if (!known && std::isfinite(upper))
                result.push_back({lower, lower + Eigen::Vector2d::Constant(r), upper});
            result.push_back({lower, lower + Eigen::Vector2d::Constant(r),
                              known ? upper : std::numeric_limits<double>::quiet_NaN()});
        }
    }
    return result;
}

double GridMapTerrainInterface::getHeight(double x, double y) const {
    const Eigen::Vector2d xy(x, y);
    const auto patch = getPrisms(xy, xy).front();
    const double r = terrain_->gridMap.getResolution();
    const auto layer = terrain_->gridMap.exists(certifiedElevationLayer(layer_)) ? certifiedElevationLayer(layer_) : layer_;
    const Eigen::Vector2d uv = (xy - patch.minXY) / r;
    double height = 0.0;
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            height += (i ? uv.x() : 1 - uv.x()) * (j ? uv.y() : 1 - uv.y()) *
                      terrain_->gridMap.atPosition(layer, patch.minXY + r * Eigen::Vector2d(i, j));
        }
    }
    return height;
}

double TerrainInterface::getSphereClearanceUpperBound(const Eigen::Vector2d& minXY,
                                                      const Eigen::Vector2d& maxXY, double radius, bool* completeCoverage) const {
    double bound = -std::numeric_limits<double>::infinity();
    for (const auto& prism :
         getCollisionPrisms(minXY - Eigen::Vector2d::Constant(radius), maxXY + Eigen::Vector2d::Constant(radius))) {
        const Eigen::Vector2d distance = (prism.minXY - maxXY).cwiseMax(minXY - prism.maxXY).cwiseMax(0.0);
        const double squared = distance.squaredNorm();
        if (squared <= radius * radius) {
            if (!std::isfinite(prism.height)) {
                if (!completeCoverage)
                    throw TerrainUnavailable("Sphere footprint intersects unobserved terrain column.");
                *completeCoverage = false;
                continue;
            }
            bound =
                std::max(bound, prism.height + std::sqrt(std::max(0.0, radius * radius - squared)) - radius);
        }
    }
    return bound;
}
}  // namespace ocs2::legged_robot
