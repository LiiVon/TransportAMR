/**
 * @file tracking_math_test.cpp
 * @brief （源码）。
 * @details 所属包：`robot_path_tracking`；所在层次：源码。
 */

#include "robot_path_tracking/core/tracking_math.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace
{

  TEST(TrackingMathTest, SignedLateralErrorMatchesStanleyConventionOnXAxisPath)
  {
    constexpr double path_yaw = 0.0;

    EXPECT_NEAR(robot_path_tracking::SignedLateralError(0.0, 0.0, path_yaw, 0.0, 1.0), 1.0, 1e-9);
    EXPECT_NEAR(robot_path_tracking::SignedLateralError(0.0, 0.0, path_yaw, 0.0, -1.0), -1.0, 1e-9);
  }

  TEST(TrackingMathTest, SignedLateralErrorRotatesWithPathYaw)
  {
    constexpr double path_yaw = M_PI_2;

    EXPECT_NEAR(robot_path_tracking::SignedLateralError(0.0, 0.0, path_yaw, -1.0, 0.0), 1.0, 1e-9);
    EXPECT_NEAR(robot_path_tracking::SignedLateralError(0.0, 0.0, path_yaw, 1.0, 0.0), -1.0, 1e-9);
  }

  TEST(TrackingMathTest, ForwardProjectionSeparatesForwardAndBehindTargets)
  {
    EXPECT_GT(robot_path_tracking::ForwardProjection(0.0, 1.0, 0.0), 0.0);
    EXPECT_LT(robot_path_tracking::ForwardProjection(0.0, -1.0, 0.0), 0.0);
    EXPECT_GT(robot_path_tracking::ForwardProjection(M_PI_2, 0.0, 1.0), 0.0);
    EXPECT_LT(robot_path_tracking::ForwardProjection(M_PI_2, 0.0, -1.0), 0.0);
  }

  TEST(TrackingMathTest, IsFinalWaypointReachedRequiresFinalIndexAndTolerance)
  {
    EXPECT_TRUE(robot_path_tracking::IsFinalWaypointReached(2, 3, 0.04, 0.10));
    EXPECT_FALSE(robot_path_tracking::IsFinalWaypointReached(1, 3, 0.04, 0.10));
    EXPECT_FALSE(robot_path_tracking::IsFinalWaypointReached(2, 3, 0.11, 0.10));
    EXPECT_FALSE(robot_path_tracking::IsFinalWaypointReached(0, 0, 0.0, 0.10));
  }

  TEST(TrackingMathTest, IsFinalWaypointReachedClampsNegativeToleranceToZero)
  {
    EXPECT_TRUE(robot_path_tracking::IsFinalWaypointReached(2, 3, 0.0, -0.10));
    EXPECT_FALSE(robot_path_tracking::IsFinalWaypointReached(2, 3, 0.001, -0.10));
  }
  TEST(TrackingMathTest, SelectPurePursuitTargetIndexSkipsPointsBehindRobot)
  {
    const std::vector<robot_path_tracking::PlanarPoint> path{
        {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {0.5, 0.0}};
    const auto index = robot_path_tracking::SelectPurePursuitTargetIndex(path, 0, 0.2, 0.0,
                                                                         0.0, 1.0);
    EXPECT_EQ(index, 2U);
  }

  TEST(TrackingMathTest, SelectPurePursuitTargetIndexFallsBackToClosestForwardOrEnd)
  {
    const std::vector<robot_path_tracking::PlanarPoint> path{{0.0, 0.0}, {0.2, 0.0}};
    EXPECT_EQ(robot_path_tracking::SelectPurePursuitTargetIndex(path, 0, 0.0, 0.0, 0.0, 1.0),
              1U);
    EXPECT_EQ(robot_path_tracking::SelectPurePursuitTargetIndex(path, 1, 0.5, 0.0, 0.0, 1.0),
              1U);
    EXPECT_EQ(robot_path_tracking::SelectPurePursuitTargetIndex({}, 0, 0.0, 0.0, 0.0, 1.0),
              0U);
  }

  TEST(TrackingMathTest, PurePursuitCurvatureUsesDistanceFloor)
  {
    EXPECT_NEAR(robot_path_tracking::PurePursuitCurvature(0.0, 2.0), 0.0, 1e-12);
    const double expected = 2.0 * std::sin(0.3) / 0.05;
    EXPECT_NEAR(robot_path_tracking::PurePursuitCurvature(0.3, 0.01), expected, 1e-12);
  }

  TEST(TrackingMathTest, StanleySteeringClampsAndConvertsToAngularVelocity)
  {
    const double steer = robot_path_tracking::ComputeStanleySteeringAngle(0.2, 0.5, 1.0, 0.5,
                                                                         0.2, 0.6);
    EXPECT_DOUBLE_EQ(steer, 0.6);
    const double omega = robot_path_tracking::StanleyAngularVelocity(0.3, 0.4, 0.5, 0.7);
    EXPECT_NEAR(omega, 0.4 * std::tan(0.3) / 0.5, 1e-12);
    EXPECT_DOUBLE_EQ(robot_path_tracking::StanleyAngularVelocity(0.3, 0.0, 0.5, 0.7), 0.0);
    EXPECT_DOUBLE_EQ(robot_path_tracking::StanleyAngularVelocity(0.3, 0.4, 0.0, 0.7), 0.0);
  }


}  // namespace
