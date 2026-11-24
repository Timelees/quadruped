/*
 * SignedDistanceFieldTest.cpp
 *
 *  Created on: Aug 25, 2017
 *      Author: Takahiro Miki, Peter Fankhauser
 *	 Institute: ETH Zurich, ANYbotics
 */

#include <gtest/gtest.h>
#include <math.h>
#include <malloc.h>

#include "grid_map_core/GridMap.hpp"
#include "grid_map_sdf/SignedDistanceField.hpp"

using namespace std;  // NOLINT
using namespace grid_map;  // NOLINT

TEST(SignedDistanceField, DistanceModelContinuity)
{
  GridMap map({"layer"});map.setGeometry(Length(1,1),.0625);
  map["layer"].setZero();
  SignedDistanceField sdf;sdf.calculateSignedDistanceField(map,"layer",.3);
  // A non-affine field exposes the jump between independently extrapolated
  // nearest-voxel planes. MPC's local cost must be the derivative of its value.
  auto& data=sdf.getData();
  for (size_t k=0;k<data.size();++k) for(int i=0;i<map.getSize().x();++i) for(int j=0;j<map.getSize().y();++j)
    data[k](i,j)=.0003*i*i*i+.007*j+.02*k;
  const Position3 boundary(0,.071,.121);
  const Position3 delta(1e-8,0,0);
  EXPECT_NEAR(sdf.getContinuousDistanceModel(boundary-delta).distance,
              sdf.getContinuousDistanceModel(boundary+delta).distance,1e-6);
  EXPECT_LT((sdf.getContinuousDistanceModel(boundary-delta).gradient-
             sdf.getContinuousDistanceModel(boundary+delta).gradient).norm(),1e-5);
  for(int axis=0;axis<3;++axis) {
    Position3 eps=Position3::Zero();eps[axis]=1e-6;
    EXPECT_NEAR((sdf.getContinuousDistanceModel(boundary+eps).distance-
                 sdf.getContinuousDistanceModel(boundary-eps).distance)/2e-6,
                 sdf.getContinuousDistanceModel(boundary).gradient[axis],1e-7);
  }
  const Position3 knot(.03125, -.03125, .125);
  for (int axis=0;axis<3;++axis) {
    Position3 delta=Position3::Zero();delta[axis]=1e-8;
    const auto left=sdf.getContinuousDistanceModel(knot-delta);
    const auto right=sdf.getContinuousDistanceModel(knot+delta);
    EXPECT_NEAR(left.distance,right.distance,1e-6);
    EXPECT_LT((left.gradient-right.gradient).norm(),1e-5);
  }
  // GridMap stores elevations at cell centres, half a cell from the map edge.
  for(size_t k=0;k<data.size();++k) for(int i=0;i<map.getSize().x();++i) for(int j=0;j<map.getSize().y();++j) {
    Position xy;map.getPosition(Index(i,j),xy);
    data[k](i,j)=.125+.25*xy.x()-.5*xy.y()+.03125*k;
  }
  for (const auto& p:{Position3(.071,-.123,.121),Position3(.1,.2,.5),Position3(.1,.2,50)}) {
    const auto model=sdf.getContinuousDistanceModel(p);
    EXPECT_NEAR(model.distance,.125+.25*p.x()-.5*p.y()+.5*p.z(),1e-7);
    EXPECT_TRUE(model.gradient.isApprox(Vector3(.25,-.5,.5),1e-5));
  }
}

#if defined(__GLIBC__)
TEST(SignedDistanceField, RepeatedBuildReleasesTransformImages)
{
  GridMap map({"layer"});
  map.setGeometry(Length(0.8, 0.8), 0.02);
  map["layer"].setConstant(0.0);
  SignedDistanceField sdf;
  for (int i=0;i<8;++i) sdf.calculateSignedDistanceField(map,"layer",0.1);
  const auto used=[]() { const auto heap=mallinfo2();return heap.uordblks+heap.hblkhd; };
  const auto before=used();
  for (int i=0;i<64;++i) sdf.calculateSignedDistanceField(map,"layer",0.1);
  const auto after=used();
  // Same-sized fields reuse their storage. The old unowned input/output images
  // leaked several MiB here; leave ample room for allocator bookkeeping.
  EXPECT_LT(after,before+1024*1024);
  EXPECT_NEAR(sdf.getDistanceAt(Position3(0,0,.06)),.06,1e-6);
}
#endif

TEST(SignedDistanceField, SwapCompletedFields)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 1.0), 0.05, Position(0.0, 0.0));
  map["layer"].setConstant(0.0);
  SignedDistanceField active;
  active.calculateSignedDistanceField(map, "layer", 0.3);

  map.setPosition(Position(0.2, 0.1));
  map["layer"].setConstant(0.1);
  SignedDistanceField pending;
  pending.calculateSignedDistanceField(map, "layer", 0.3);
  const Position3 query(0.2, 0.1, 0.2);
  const double oldDistance = active.getDistanceAt(query);
  const double newDistance = pending.getDistanceAt(query);
  const Vector3 newGradient = pending.getDistanceGradientAt(query);

  active.swap(pending);
  EXPECT_DOUBLE_EQ(active.getDistanceAt(query), newDistance);
  EXPECT_DOUBLE_EQ(pending.getDistanceAt(query), oldDistance);
  EXPECT_TRUE(active.getDistanceGradientAt(query).isApprox(newGradient));
}

TEST(SignedDistanceField, EmptyMap)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 2.0), 0.1, Position(0.0, 0.0));

  SignedDistanceField sdf;
  sdf.calculateSignedDistanceField(map, "layer", 1.0);
  Position3 position(0.0, 0.0, 0.0);

  EXPECT_NO_THROW(sdf.getDistanceAt(position));
  EXPECT_NO_THROW(sdf.getInterpolatedDistanceAt(position));
  EXPECT_NO_THROW(sdf.getDistanceGradientAt(position));
}

TEST(SignedDistanceField, GetDistanceFlat)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 2.0), 0.1, Position(0.1, 0.2));
  map["layer"].setConstant(1.0);
  map.at("layer", Index(0, 0)) = -1.0;

  SignedDistanceField sdf;
  sdf.calculateSignedDistanceField(map, "layer", 2.5);
  Position pos;
  map.getPosition(Index(9, 9), pos);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.0)), -1.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.1)), -0.9, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.2)), -0.8, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.3)), -0.7, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.4)), -0.6, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.5)), -0.5, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.6)), -0.4, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.7)), -0.3, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.8)), -0.2, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.9)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.1)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.2)), 0.2, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.3)), 0.3, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.4)), 0.4, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.5)), 0.5, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.6)), 0.6, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.7)), 0.7, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.8, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.9)), 0.9, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.0)), 1.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.1)), 1.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.2)), 1.2, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.3)), 1.3, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.4)), 1.4, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.5)), 1.5, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 10.0)), 2.5, 0.0001);
}


TEST(SignedDistanceField, GetDistance)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 2.0), 0.1, Position(0.15, 0.25));
  map["layer"].setConstant(1.0);

  map.at("layer", Index(3, 4)) = 2.0;
  map.at("layer", Index(3, 5)) = 2.0;
  map.at("layer", Index(3, 6)) = 2.0;
  map.at("layer", Index(4, 4)) = 2.0;
  map.at("layer", Index(4, 5)) = 2.0;
  map.at("layer", Index(4, 6)) = 2.0;
  map.at("layer", Index(5, 4)) = 2.0;
  map.at("layer", Index(5, 5)) = 2.0;
  map.at("layer", Index(5, 6)) = 2.0;
  map.at("layer", Index(6, 4)) = 2.0;
  map.at("layer", Index(6, 5)) = 2.0;
  map.at("layer", Index(6, 6)) = 2.0;
  map.at("layer", Index(7, 4)) = 2.0;
  map.at("layer", Index(7, 5)) = 2.0;
  map.at("layer", Index(7, 6)) = 2.0;

  SignedDistanceField sdf;
  sdf.calculateSignedDistanceField(map, "layer", 1.5);
  Position pos;

  map.getPosition(Index(5, 5), pos);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.0)), -1.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.5)), -1.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.0)), -1.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.1)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.2)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.3)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.4)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.5)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.6)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.7)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.1)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.2)), 0.2, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.3)), 0.3, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.4)), 0.4, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.5)), 0.5, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 10.0)), 1.5, 0.0001);

  map.getPosition(Index(5, 2), pos);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 0.5)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.1)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.2)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.3)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.4)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.5)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.6)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.7)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 1.9)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.0)), 0.2, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.1)), 0.3, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.2)), 0.4, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.3)), 0.5, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.4)), 0.6, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 2.5)), 0.7, 0.0001);
  EXPECT_NEAR(sdf.getDistanceAt(Vector3(pos.x(), pos.y(), 10.0)), 1.7, 0.0001);
}

TEST(SignedDistanceField, GetDistanceGradient)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 2.0), 0.1, Position(0.15, 0.25));
  map["layer"].setConstant(1.0);

  map.at("layer", Index(3, 4)) = 2.0;
  map.at("layer", Index(3, 5)) = 2.0;
  map.at("layer", Index(3, 6)) = 2.0;
  map.at("layer", Index(4, 4)) = 2.0;
  map.at("layer", Index(4, 5)) = 2.0;
  map.at("layer", Index(4, 6)) = 2.0;
  map.at("layer", Index(5, 4)) = 2.0;
  map.at("layer", Index(5, 5)) = 2.0;
  map.at("layer", Index(5, 6)) = 2.0;
  map.at("layer", Index(6, 4)) = 2.0;
  map.at("layer", Index(6, 5)) = 2.0;
  map.at("layer", Index(6, 6)) = 2.0;
  map.at("layer", Index(7, 4)) = 2.0;
  map.at("layer", Index(7, 5)) = 2.0;
  map.at("layer", Index(7, 6)) = 2.0;

  SignedDistanceField sdf;
  sdf.calculateSignedDistanceField(map, "layer", 1.5);
  Position pos;
  Vector3 gradient;

  map.getPosition(Index(5, 6), pos);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 0.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), -1, 0.0001);
  EXPECT_NEAR(gradient.z(), 0.5, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 1.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), -1, 0.0001);
  EXPECT_NEAR(gradient.z(), 0.5, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 2.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), -1.5, 0.0001);
  EXPECT_NEAR(gradient.z(), 1, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 2.2));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), -1.5, 0.0001);
  EXPECT_NEAR(gradient.z(), 1.0, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 10.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), -1.5, 0.0001);
  EXPECT_NEAR(gradient.z(), 1.0, 0.0001);
  map.getPosition(Index(2, 2), pos);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 1.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), 1, 0.0001);
  EXPECT_NEAR(gradient.z(), 0.5, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 2.0));
  EXPECT_NEAR(gradient.x(), 0.207107, 0.0001);
  EXPECT_NEAR(gradient.y(), 1.5, 0.0001);
  EXPECT_NEAR(gradient.z(), 1, 0.0001);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 2.2));
  EXPECT_NEAR(gradient.x(), 0.207107, 0.0001);
  EXPECT_NEAR(gradient.y(), 1.5, 0.0001);
  EXPECT_NEAR(gradient.z(), 1, 0.0001);
  map.getPosition(Index(12, 22), pos);
  gradient = sdf.getDistanceGradientAt(Vector3(pos.x(), pos.y(), 1.0));
  EXPECT_NEAR(gradient.x(), 0.0, 0.0001);
  EXPECT_NEAR(gradient.y(), 1.0, 0.0001);
  EXPECT_NEAR(gradient.z(), 0.5, 0.0001);
}

TEST(SignedDistanceField, GetInterpolatedDistance)
{
  GridMap map({"layer"});
  map.setGeometry(Length(1.0, 2.0), 0.1, Position(0.15, 0.25));
  map["layer"].setConstant(1.0);

  map.at("layer", Index(3, 3)) = 2.0;
  map.at("layer", Index(3, 4)) = 2.0;
  map.at("layer", Index(3, 5)) = 2.0;
  map.at("layer", Index(3, 6)) = 2.0;
  map.at("layer", Index(3, 7)) = 2.0;
  map.at("layer", Index(4, 3)) = 2.0;
  map.at("layer", Index(4, 4)) = 2.0;
  map.at("layer", Index(4, 5)) = 2.0;
  map.at("layer", Index(4, 6)) = 2.0;
  map.at("layer", Index(4, 7)) = 2.0;
  map.at("layer", Index(5, 3)) = 2.0;
  map.at("layer", Index(5, 4)) = 2.0;
  map.at("layer", Index(5, 5)) = 2.0;
  map.at("layer", Index(5, 6)) = 2.0;
  map.at("layer", Index(5, 7)) = 2.0;
  map.at("layer", Index(6, 3)) = 2.0;
  map.at("layer", Index(6, 4)) = 2.0;
  map.at("layer", Index(6, 5)) = 2.0;
  map.at("layer", Index(6, 6)) = 2.0;
  map.at("layer", Index(6, 7)) = 2.0;
  map.at("layer", Index(7, 3)) = 2.0;
  map.at("layer", Index(7, 4)) = 2.0;
  map.at("layer", Index(7, 5)) = 2.0;
  map.at("layer", Index(7, 6)) = 2.0;
  map.at("layer", Index(7, 7)) = 2.0;

  SignedDistanceField sdf;
  sdf.calculateSignedDistanceField(map, "layer", 1.5);
  Position pos;

  map.getPosition(Index(5, 5), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 0.0)), -5.05, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 0.5)), -3.05, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.0)), -1.05, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.1)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.2)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.3)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.4)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.5)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.6)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.7)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.25, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.9)), -0.1, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.1)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.2)), 0.2, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.3)), 0.3, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.4)), 0.4, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.5)), 0.5, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 10.0)), 8, 0.0001);

  map.getPosition(Index(5, 10), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 0.0)), -1.0, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 0.5)), -0.5, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.0)), 0.0, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.1)), 0.1, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.2)), 0.2, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.3)), 0.3, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.5)), 0.35, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.7)), 0.35, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.9)), 0.35, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.0)), 0.45, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.1)), 0.55, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.2)), 0.65, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.3)), 0.75, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.4)), 0.85, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 2.5)), 0.95, 0.0001);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 10.0)), 8.45, 0.0001);

  map.getPosition(Index(5, 0), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.25, 0.0001);
  map.getPosition(Index(5, 1), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.175, 0.0001);
  map.getPosition(Index(5, 2), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.025, 0.0001);
  map.getPosition(Index(5, 3), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.2, 0.0001);
  map.getPosition(Index(5, 4), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.225, 0.0001);
  map.getPosition(Index(5, 5), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.25, 0.0001);
  map.getPosition(Index(5, 6), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), -0.175, 0.0001);
  map.getPosition(Index(5, 7), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.025, 0.0001);
  map.getPosition(Index(5, 8), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.15, 0.0001);
  map.getPosition(Index(5, 9), pos);
  EXPECT_NEAR(sdf.getInterpolatedDistanceAt(Vector3(pos.x(), pos.y(), 1.8)), 0.25, 0.0001);
}
