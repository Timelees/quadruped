#pragma once

#include <convex_plane_decomposition/PlanarRegion.h>

#include <Eigen/Core>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace ocs2::legged_robot {

// Raw observation layer retained before SDF inpainting or temporal smoothing.
inline std::string certifiedElevationLayer(const std::string& layer) { return layer + "_certified"; }

struct TerrainPrism {
    Eigen::Vector2d minXY, maxXY;
    double height;  // occupied from below to height; NaN denotes unobserved, unbounded occupation
};

struct TerrainSegmentProximity {
    Eigen::Vector3d segment, terrain;
    double distance;
};
// Exact Euclidean closest points between a segment and a downward-unbounded
// terrain prism. Unknown columns are unbounded vertically in both directions.
TerrainSegmentProximity segmentTerrainProximity(const TerrainPrism& prism,
                                               const Eigen::Vector3d& start, const Eigen::Vector3d& end);
// Minimum Euclidean segment/prism distance minus the physical capsule radius.
// Positive is clear; a radius-expanded XY box must not create false collisions
// at an obstacle's upper edge. The complete segment is checked analytically.
double capsuleTerrainClearance(const std::vector<TerrainPrism>& prisms,
                              const Eigen::Vector3d& start, const Eigen::Vector3d& end,
                              double radius);
// First-order translation of a foot-position error ball through leg IK.
// Every point of the calf interpolates I and J_knee*J_foot^-1; the largest
// endpoint operator norm bounds the whole segment in that local model.
// Returns +infinity for a singular foot Jacobian. This is not a bound on
// nonlinear IK curvature or unmodelled base-pose errors.
double lowerLegTrackingMargin(const Eigen::Matrix3d& footJacobian,
                              const Eigen::Matrix3d& kneeJacobian, double footErrorRadius);
class TerrainUnavailable : public std::runtime_error {
   public:
    using std::runtime_error::runtime_error;
};

class TerrainInterface {
   public:
    virtual ~TerrainInterface() = default;
    virtual double getHeight(double x, double y) const = 0;
    virtual std::shared_ptr<TerrainInterface> snapshot() const { return {}; }
    // Must cover the entire requested rectangle, or throw TerrainUnavailable.
    virtual std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d& minXY,
                                                const Eigen::Vector2d& maxXY) const = 0;
    // Collision queries may retain unknown columns for horizontal separation.
    // They must never infer a finite height or free space from an unknown cell.
    virtual std::vector<TerrainPrism> getCollisionPrisms(const Eigen::Vector2d& minXY,
                                                        const Eigen::Vector2d& maxXY) const {
        return getPrisms(minXY,maxXY);
    }
    double getSphereClearanceUpperBound(const Eigen::Vector2d& minXY, const Eigen::Vector2d& maxXY,
                                        double radius, bool* completeCoverage = nullptr) const;
};

class GridMapTerrainInterface final : public TerrainInterface {
   public:
    GridMapTerrainInterface(std::shared_ptr<convex_plane_decomposition::PlanarTerrain> terrain,
                            const std::string& layer);
    double getHeight(double x, double y) const override;
    std::shared_ptr<TerrainInterface> snapshot() const override;
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d& minXY,
                                        const Eigen::Vector2d& maxXY) const override;
    std::vector<TerrainPrism> getCollisionPrisms(const Eigen::Vector2d& minXY,
                                                const Eigen::Vector2d& maxXY) const override;

   private:
    std::shared_ptr<convex_plane_decomposition::PlanarTerrain> terrain_;
    std::string layer_;
};
}  // namespace ocs2::legged_robot
