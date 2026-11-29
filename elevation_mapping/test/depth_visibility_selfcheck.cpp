#include "elevation_mapping/DepthVisibility.hpp"
#include <iostream>
#include <stdexcept>

int main() {
  using namespace elevation_mapping;
  PointCloudType cloud;cloud.width=96;cloud.height=96;cloud.resize(96*96);
  for (unsigned row=0;row<96;++row) for (unsigned col=0;col<96;++col) {
    auto& p=cloud.at(col,row);p.x=1.;p.y=(47.5-col)*.01;p.z=(47.5-row)*.01;
  }
  Eigen::Affine3d transform=Eigen::Affine3d::Identity();transform.translation().z()=.4;
  DepthFreeFrustum frustum;
  if (!depthFreeFrustum(cloud,0,0,96,transform,.05,.001,frustum)) return 1;
  const Eigen::Vector2d centre(.5,0.);
  const double height=frustum.cellHeight(centre,.01,.001);
  if (!std::isfinite(height) || height<.16 || height>.18) return 1;
  for (double x:{-.01,.01}) for (double y:{-.01,.01}) {
    const Eigen::Vector3d p(centre.x()+x,centre.y()+y,height);
    if ((frustum.normals*p-frustum.offsets).maxCoeff()>-.001+1e-12) return 1;
  }
  if (std::isfinite(frustum.cellHeight({.5,.235},.01,.001)) ||
      std::isfinite(frustum.cellHeight({.02,0.},.001,.001))) return 1;
  // One nearer return caps the whole tile; no interpolation over a depth edge.
  cloud.at(40,40).x=.4;
  if (!depthFreeFrustum(cloud,0,0,96,transform,.05,.001,frustum) ||
      std::isfinite(frustum.cellHeight(centre,.01,.001))) return 1;
  cloud.at(40,40).x=std::numeric_limits<float>::quiet_NaN();
  if (depthFreeFrustum(cloud,0,0,96,transform,.05,.001,frustum)) return 1;
  cloud.height=1;cloud.width=cloud.size();
  if (depthFreeFrustum(cloud,0,0,32,transform,.05,.001,frustum)) return 1;
  std::cout<<"Whole-cell organized-depth visibility self-check passed\n";
}
