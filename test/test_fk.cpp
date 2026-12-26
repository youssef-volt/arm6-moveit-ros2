// The forward-kinematics model, held to the values that can be written down without it.
//
// Two poses are checked against closed forms: every joint at zero puts the tool straight above the
// base at a height that is the sum of the link lengths, and a quarter turn about the base moves the
// shoulder offset from +x onto +y while leaving the radius alone. The rest of the file checks the
// properties the demo relies on - that the orientation error is zero for a pose against itself and a
// right angle for a quarter turn - because those are what the printed error means.
#include <cmath>
#include <cstdio>

#include <gtest/gtest.h>

#include "arm6_moveit/fk.hpp"

namespace
{
constexpr double kTolerance = 1e-12;
}

TEST(ForwardKinematics, ZeroPosePutsTheToolStraightUp)
{
  const arm6_moveit::Geometry g;
  const auto t = arm6_moveit::forward({0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, g);
  const auto p = t.translation();
  EXPECT_NEAR(p[0], g.shoulder_offset, kTolerance);
  EXPECT_NEAR(p[1], 0.0, kTolerance);
  EXPECT_NEAR(p[2],
              g.base_height + g.shoulder_height + g.upper_arm + g.forearm + g.wrist_1 + g.wrist_2 + g.tool,
              kTolerance);
}

TEST(ForwardKinematics, AQuarterTurnAboutTheBaseKeepsTheRadius)
{
  const arm6_moveit::Geometry g;
  const auto zero = arm6_moveit::forward({0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, g).translation();
  const auto turned = arm6_moveit::forward({M_PI / 2, 0.0, 0.0, 0.0, 0.0, 0.0}, g).translation();
  EXPECT_NEAR(turned[0], 0.0, 1e-12);
  EXPECT_NEAR(turned[1], g.shoulder_offset, 1e-12);
  EXPECT_NEAR(turned[2], zero[2], kTolerance);
  EXPECT_NEAR(std::hypot(zero[0], zero[1]), std::hypot(turned[0], turned[1]), kTolerance);
}

TEST(ForwardKinematics, AShoulderPitchMovesTheToolOffTheAxis)
{
  const arm6_moveit::Geometry g;
  const auto t = arm6_moveit::forward({0.0, 0.5, 0.0, 0.0, 0.0, 0.0}, g);
  const auto p = t.translation();
  // a positive pitch about y takes +z towards +x, so the tool leaves the base axis in x
  EXPECT_GT(p[0], g.shoulder_offset);
  EXPECT_LT(p[2], g.base_height + g.shoulder_height + g.upper_arm + g.forearm + g.wrist_1 + g.wrist_2 + g.tool);
}

TEST(OrientationError, ZeroForAPoseAgainstItself)
{
  const auto t = arm6_moveit::forward({0.3, -0.2, 0.7, 0.1, -0.4, 0.9});
  EXPECT_NEAR(arm6_moveit::orientation_error(t, t), 0.0, 1e-9);
}

TEST(OrientationError, ARightAngleForAQuarterTurn)
{
  const auto a = arm6_moveit::forward({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  const auto b = arm6_moveit::forward({M_PI / 2, 0.0, 0.0, 0.0, 0.0, 0.0});
  EXPECT_NEAR(arm6_moveit::orientation_error(a, b), M_PI / 2, 1e-9);
}

TEST(OrientationError, AHalfTurnIsPi)
{
  const auto a = arm6_moveit::forward({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  const auto b = arm6_moveit::forward({M_PI, 0.0, 0.0, 0.0, 0.0, 0.0});
  EXPECT_NEAR(arm6_moveit::orientation_error(a, b), M_PI, 1e-9);
}
