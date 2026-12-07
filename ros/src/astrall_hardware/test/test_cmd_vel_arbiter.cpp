#include "astrall_hardware/cmd_vel_arbiter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{

using astrall_hardware::ArbiterConfig;
using astrall_hardware::CmdVelArbiter;
using astrall_hardware::TwistCommand;

TwistCommand make(double vx, double vy, double wz)
{
  TwistCommand command;
  command.vx = vx;
  command.vy = vy;
  command.wz = wz;
  return command;
}

TEST(CmdVelArbiter, NoInputYieldsZero)
{
  CmdVelArbiter arbiter;
  TwistCommand output = make(1.0, 2.0, 3.0);
  EXPECT_EQ(arbiter.select(10.0, &output), CmdVelArbiter::Source::kNone);
  EXPECT_DOUBLE_EQ(output.vx, 0.0);
  EXPECT_DOUBLE_EQ(output.vy, 0.0);
  EXPECT_DOUBLE_EQ(output.wz, 0.0);
}

TEST(CmdVelArbiter, FreshNavigationWinsWhenEnabled)
{
  CmdVelArbiter arbiter;
  arbiter.updateNavigation(make(0.6, 0.2, -0.4), 10.0);
  TwistCommand output;
  EXPECT_EQ(arbiter.select(10.1, &output), CmdVelArbiter::Source::kNavigation);
  EXPECT_DOUBLE_EQ(output.vx, 0.6);
  EXPECT_DOUBLE_EQ(output.vy, 0.2);
  EXPECT_DOUBLE_EQ(output.wz, -0.4);
}

TEST(CmdVelArbiter, NavigationDisabledYieldsZero)
{
  CmdVelArbiter arbiter;
  arbiter.setNavigationEnabled(false);
  arbiter.updateNavigation(make(0.6, 0.0, 0.0), 10.0);
  TwistCommand output;
  EXPECT_EQ(arbiter.select(10.05, &output), CmdVelArbiter::Source::kNone);
  EXPECT_DOUBLE_EQ(output.vx, 0.0);
}

TEST(CmdVelArbiter, ManualOverridesNavigation)
{
  CmdVelArbiter arbiter;
  arbiter.updateNavigation(make(0.6, 0.0, 0.0), 10.0);
  arbiter.updateManual(make(0.1, 0.0, 0.2), 10.05);
  TwistCommand output;
  EXPECT_EQ(arbiter.select(10.1, &output), CmdVelArbiter::Source::kManual);
  EXPECT_DOUBLE_EQ(output.vx, 0.1);
  EXPECT_DOUBLE_EQ(output.wz, 0.2);
}

TEST(CmdVelArbiter, StaleManualFallsBackToNavigation)
{
  ArbiterConfig config;
  config.manual_timeout = 0.35;
  config.nav_timeout = 0.5;
  CmdVelArbiter arbiter(config);
  arbiter.updateManual(make(0.1, 0.0, 0.2), 10.0);
  arbiter.updateNavigation(make(0.6, 0.0, 0.0), 10.4);
  TwistCommand output;
  // 遥控 0.4s 前已失效,导航 0.1s 前更新仍有效。
  EXPECT_EQ(arbiter.select(10.5, &output), CmdVelArbiter::Source::kNavigation);
  EXPECT_DOUBLE_EQ(output.vx, 0.6);
}

TEST(CmdVelArbiter, StaleNavigationYieldsZero)
{
  CmdVelArbiter arbiter;
  arbiter.updateNavigation(make(0.6, 0.0, 0.0), 10.0);
  TwistCommand output;
  EXPECT_EQ(arbiter.select(10.6, &output), CmdVelArbiter::Source::kNone);
  EXPECT_DOUBLE_EQ(output.vx, 0.0);
}

TEST(CmdVelArbiter, EstopOverridesEverything)
{
  CmdVelArbiter arbiter;
  arbiter.updateManual(make(0.1, 0.0, 0.2), 10.0);
  arbiter.updateNavigation(make(0.6, 0.0, 0.0), 10.0);
  arbiter.setEstop(true);
  TwistCommand output = make(1.0, 1.0, 1.0);
  EXPECT_EQ(arbiter.select(10.01, &output), CmdVelArbiter::Source::kNone);
  EXPECT_DOUBLE_EQ(output.vx, 0.0);
  EXPECT_DOUBLE_EQ(output.wz, 0.0);
  arbiter.setEstop(false);
  EXPECT_EQ(arbiter.select(10.02, &output), CmdVelArbiter::Source::kManual);
}

TEST(CmdVelArbiter, NonFiniteInputIsIgnored)
{
  CmdVelArbiter arbiter;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  arbiter.updateManual(make(nan, 0.0, 0.0), 10.0);
  arbiter.updateNavigation(make(0.5, 0.0, 0.0), 10.0);
  TwistCommand output;
  EXPECT_EQ(arbiter.select(10.01, &output), CmdVelArbiter::Source::kNavigation);
  EXPECT_DOUBLE_EQ(output.vx, 0.5);
}

}  // namespace
