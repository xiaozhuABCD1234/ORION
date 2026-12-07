#include "astrall_hardware/twist_limits.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{

using astrall_hardware::clampBodyTwist;

TEST(TwistLimits, PassesThroughWithinLimits)
{
  const auto out = clampBodyTwist(0.2, -0.1, 0.3, 0.5, 0.6);
  EXPECT_DOUBLE_EQ(out.vx, 0.2);
  EXPECT_DOUBLE_EQ(out.vy, -0.1);
  EXPECT_DOUBLE_EQ(out.wz, 0.3);
}

TEST(TwistLimits, ClampsTranslationByNormPreservingDirection)
{
  // (0.6, 0.8) 模长 1.0，限到 0.5 后方向不变、模长 0.5。
  const auto out = clampBodyTwist(0.6, 0.8, 0.0, 0.5, 0.6);
  EXPECT_NEAR(std::hypot(out.vx, out.vy), 0.5, 1e-12);
  EXPECT_NEAR(out.vx, 0.3, 1e-12);
  EXPECT_NEAR(out.vy, 0.4, 1e-12);
}

TEST(TwistLimits, ClampsYawAndHandlesZeroLimit)
{
  const auto out = clampBodyTwist(0.1, 0.0, -2.0, 0.5, 0.6);
  EXPECT_DOUBLE_EQ(out.wz, -0.6);
  const auto zero = clampBodyTwist(0.3, 0.4, 0.2, 0.0, 0.6);
  EXPECT_DOUBLE_EQ(zero.vx, 0.0);
  EXPECT_DOUBLE_EQ(zero.vy, 0.0);
}

TEST(TwistLimits, NonFiniteBecomesZeroAndFlagged)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto out = clampBodyTwist(nan, 0.0, 0.0, 0.5, 0.6);
  EXPECT_FALSE(out.finite);
  EXPECT_DOUBLE_EQ(out.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.wz, 0.0);
}

}  // namespace
