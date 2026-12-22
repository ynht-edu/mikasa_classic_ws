#include <gtest/gtest.h>

#include <cmath>

#include "mikasa_transport/min_jerk.hpp"

using mikasa_transport::BoundaryState;
using mikasa_transport::FormationPose;
using mikasa_transport::FormationRate;
using mikasa_transport::FormationSegment;
using mikasa_transport::Quintic;

TEST(Quintic, HitsBoundaryConditions)
{
  const Quintic q({1.0, 0.5, 0.1}, {3.0, -0.2, 0.0}, 4.0);
  EXPECT_NEAR(q.position(0.0), 1.0, 1e-9);
  EXPECT_NEAR(q.velocity(0.0), 0.5, 1e-9);
  EXPECT_NEAR(q.acceleration(0.0), 0.1, 1e-9);
  EXPECT_NEAR(q.position(4.0), 3.0, 1e-9);
  EXPECT_NEAR(q.position(10.0), 3.0, 1e-9);
}

TEST(Quintic, RestToRestPeakVelocity)
{
  const Quintic q({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 2.0);
  EXPECT_NEAR(q.velocity(1.0), 1.875 / 2.0, 1e-9);
}

TEST(FormationSegment, YawTakesShortWay)
{
  FormationPose start;
  start.yaw = 170.0 * M_PI / 180.0;
  FormationPose goal;
  goal.yaw = -170.0 * M_PI / 180.0;
  const FormationSegment seg(start, FormationRate(), goal, 1.0);
  EXPECT_NEAR(seg.pose(1.0).yaw, 190.0 * M_PI / 180.0, 1e-9);
}
