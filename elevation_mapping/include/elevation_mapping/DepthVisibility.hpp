#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"

namespace elevation_mapping {

// Calibrated organized depth pixels cover their angular footprints up to the
// first return. This is a finite-resolution sensor model, not a single-ray
// certificate or a model for arbitrary unorganized point clouds.
struct DepthFreeFrustum {
  Eigen::Matrix<double, 6, 3> normals;
  Eigen::Matrix<double, 6, 1> offsets;
  Eigen::Vector2d minXY, maxXY;
  double maxRange=0.;

  // Every point of the horizontal cell, including the spatial error ball,
  // must lie in this ONE convex observed free volume at the returned height.
  double cellHeight(const Eigen::Vector2d& centre, double halfWidth, double error) const {
    double lo=-std::numeric_limits<double>::infinity(), hi=-lo;
    for (int face=0;face<6;++face) {
      const auto n=normals.row(face);
      const double bound=offsets[face]-n.head<2>().dot(centre)-
          n.head<2>().cwiseAbs().sum()*halfWidth-error;
      if (std::abs(n.z())<1e-12) {
        if (bound<0.) return std::numeric_limits<double>::quiet_NaN();
      } else if (n.z()>0.) hi=std::min(hi,bound/n.z());
      else lo=std::max(lo,bound/n.z());
    }
    return std::isfinite(lo) && lo<=hi ? std::nextafter(lo,hi) :
        std::numeric_limits<double>::quiet_NaN();
  }
};

inline bool depthFreeFrustum(const PointCloudType& cloud, unsigned row, unsigned col,
    unsigned pixels, const Eigen::Affine3d& sensorToMap, double nearDepth, double depthError,
    DepthFreeFrustum& out) {
  if (cloud.height<=1 || cloud.size()!=size_t(cloud.width)*cloud.height || pixels<2 ||
      row+pixels>cloud.height || col+pixels>cloud.width || !sensorToMap.matrix().allFinite() ||
      !std::isfinite(nearDepth) || nearDepth<=0. || !std::isfinite(depthError) || depthError<0.) return false;
  double depth=std::numeric_limits<double>::infinity();
  double yMin=-depth,yMax=depth,zMin=-depth,zMax=depth;
  for (unsigned v=row;v<row+pixels;++v) for (unsigned u=col;u<col+pixels;++u) {
    const auto& p=cloud.at(u,v);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.x<=nearDepth) return false;
    depth=std::min(depth,double(p.x));
    // Camera convention: +X forward, +Y left, +Z up. Inset the side
    // planes to the innermost boundary ray, including pixel-direction noise.
    if (u==col) yMax=std::min(yMax,double(p.y/p.x));
    if (u==col+pixels-1) yMin=std::max(yMin,double(p.y/p.x));
    if (v==row) zMax=std::min(zMax,double(p.z/p.x));
    if (v==row+pixels-1) zMin=std::max(zMin,double(p.z/p.x));
  }
  depth-=depthError;
  if (!(yMin<yMax && zMin<zMax && depth>nearDepth)) return false;
  out.normals << -1,0,0, 1,0,0, -yMax,1,0, yMin,-1,0, -zMax,0,1, zMin,0,-1;
  out.offsets << -nearDepth,depth,0,0,0,0;
  for (int face=0;face<6;++face) {
    const double length=out.normals.row(face).norm();
    const Eigen::Vector3d normal=sensorToMap.linear()*out.normals.row(face).transpose()/length;
    out.normals.row(face)=normal.transpose();
    out.offsets[face]=out.offsets[face]/length+normal.dot(sensorToMap.translation());
  }
  out.minXY.setConstant(std::numeric_limits<double>::infinity());out.maxXY=-out.minXY;
  out.maxRange=depth*std::sqrt(1.+std::max(yMin*yMin,yMax*yMax)+std::max(zMin*zMin,zMax*zMax));
  for (double x:{nearDepth,depth}) for (double y:{yMin,yMax}) for (double z:{zMin,zMax}) {
    const Eigen::Vector3d point=sensorToMap*Eigen::Vector3d(x,x*y,x*z);
    out.minXY=out.minXY.cwiseMin(point.head<2>());out.maxXY=out.maxXY.cwiseMax(point.head<2>());
  }
  return true;
}
} // namespace elevation_mapping
