#include "dual_arm_controllers/control_math.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace dual_arm_controllers;
namespace
{
ControlParameters parameters()
{
  ControlParameters p;
  p.gravity_gains.fill(1); p.gravity_gains_negative = p.gravity_gains;
  p.kp.fill(3); p.kd.fill(4); p.effort_limits.fill(100);
  return p;
}
}
TEST(ControlMath, DefaultsAndValidation)
{
  ControlParameters defaults;
  EXPECT_DOUBLE_EQ(defaults.kp[0], 0); EXPECT_DOUBLE_EQ(defaults.kd[6], .2);
  EXPECT_FALSE(defaults.reference_runtime);
  auto p = parameters();
  EXPECT_NO_THROW(validate_parameters(p));
  for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    p = parameters(); p.kp[4] = invalid;
    EXPECT_THROW(validate_parameters(p), std::invalid_argument);
    p = parameters(); p.kd[6] = invalid;
    EXPECT_THROW(validate_parameters(p), std::invalid_argument);
  }
  p = parameters(); p.effort_limits[2] = 0;
  EXPECT_THROW(validate_parameters(p), std::invalid_argument);
  p = parameters(); p.feedback_timeout = 0;
  EXPECT_THROW(validate_parameters(p), std::invalid_argument);
  p = parameters(); p.ramp_seconds = -1;
  EXPECT_THROW(validate_parameters(p), std::invalid_argument);
}
TEST(ControlMath, RampsMotorGainsAndGravityNotTarget)
{
  const auto p = parameters();
  AxisValues q{}, v{}, g{}, target{};
  v.fill(.5); g.fill(10); target.fill(1);
  auto command = gravity_command(p,q,v,g,target,0);
  EXPECT_DOUBLE_EQ(command.position[0], 1); EXPECT_DOUBLE_EQ(command.velocity[0], 0);
  EXPECT_DOUBLE_EQ(command.kp[0], 0); EXPECT_DOUBLE_EQ(command.kd[0], 0);
  EXPECT_DOUBLE_EQ(command.effort[0], 0);
  command = gravity_command(p,q,v,g,target,2);
  EXPECT_DOUBLE_EQ(command.kp[0], 1.5); EXPECT_DOUBLE_EQ(command.kd[0], 2);
  EXPECT_DOUBLE_EQ(command.effort[0], 5); // FF contains no host-side PD or damping.
  command = gravity_command(p,q,v,g,target,4);
  EXPECT_DOUBLE_EQ(command.kp[0], 3); EXPECT_DOUBLE_EQ(command.kd[0], 4);
  EXPECT_DOUBLE_EQ(command.effort[0], 10);
  auto instant = p; instant.ramp_seconds = 0;
  EXPECT_DOUBLE_EQ(gravity_command(instant,q,v,g,target,0).kp[0], 3);
}
TEST(ControlMath, ReferenceUsesCurrentPositionAndPreservesConfiguredGainsWithoutRampingThem)
{
  auto p = parameters(); p.reference_runtime = true;
  AxisValues q{}, v{}, g{}, target{};
  q.fill(.5); v.fill(.5); g.fill(10); target.fill(2);
  auto command = gravity_command(p,q,v,g,target,0);
  EXPECT_DOUBLE_EQ(command.position[0], .5);
  EXPECT_DOUBLE_EQ(command.velocity[0], 0);
  EXPECT_DOUBLE_EQ(command.kp[0], 3);
  EXPECT_DOUBLE_EQ(command.kd[0], 4);
  EXPECT_DOUBLE_EQ(command.effort[0], 0);
  command = gravity_command(p,q,v,g,target,2);
  EXPECT_DOUBLE_EQ(command.kp[0], 3);
  EXPECT_DOUBLE_EQ(command.kd[0], 4);
  EXPECT_DOUBLE_EQ(command.effort[0], 5);
  q[0] = -.5;
  EXPECT_DOUBLE_EQ(gravity_command(p,q,v,g,target,4).position[0], -.5);
}
TEST(ControlMath, ReferenceClampsGravityThenAddsUnrampedSoftLimitWithoutTotalTorqueFault)
{
  auto p = parameters(); p.reference_runtime = true; p.effort_limits.fill(1);
  AxisValues q{}, v{}, g{}, target{};
  q[0] = 6.30 + .125;
  q[1] = -6.30 - .125;
  q[2] = 7; q[3] = -7; q[4] = 6.29;
  g.fill(-20); v.fill(100); target.fill(1000);
  auto command = gravity_command(p,q,v,g,target,4);
  EXPECT_NEAR(command.effort[0], -2, 1e-12); // gravity -1, spring -1; no second joint clamp
  EXPECT_NEAR(command.effort[1], 0, 1e-12);  // gravity -1, spring +1
  EXPECT_DOUBLE_EQ(command.effort[2], -4);  // spring caps at -3
  EXPECT_DOUBLE_EQ(command.effort[3], 2);
  EXPECT_DOUBLE_EQ(command.effort[4], -1);  // inside deadband
  command = gravity_command(p,q,v,g,target,0);
  EXPECT_NEAR(command.effort[0], -1, 1e-12); // spring is not ramped
  EXPECT_DOUBLE_EQ(command.effort[2], -3);
  p.ramp_seconds = 1e-6;
  EXPECT_NEAR(gravity_command(p,q,v,g,target,0).effort[0], -2, 1e-12);
  g.fill(0); q = {3.14, 6.28, 6.30, 6.40, -6.40, 6.70, -6.70};
  command = gravity_command(p,q,v,g,target,0);
  EXPECT_DOUBLE_EQ(command.effort[0], 0);
  EXPECT_DOUBLE_EQ(command.effort[1], 0);
  EXPECT_NEAR(command.effort[2], 0, 1e-12);
  EXPECT_NEAR(command.effort[3], -.8, 1e-12);
  EXPECT_NEAR(command.effort[4], .8, 1e-12);
  EXPECT_DOUBLE_EQ(command.effort[5], -3);
  EXPECT_DOUBLE_EQ(command.effort[6], 3);
}
TEST(ControlMath, ClampOnlyFeedforwardAndRejectTotalTorqueOverLimit)
{
  auto p = parameters(); p.effort_limits.fill(3);
  AxisValues q{}, v{}, g{}, target{}; g.fill(20);
  EXPECT_DOUBLE_EQ(gravity_command(p,q,v,g,target,4).effort[0], 3);
  g.fill(-20);
  EXPECT_DOUBLE_EQ(gravity_command(p,q,v,g,target,4).effort[0], -3);
  g.fill(0); target[0] = 2;
  EXPECT_THROW(gravity_command(p,q,v,g,target,4), std::runtime_error);
  target.fill(0); v[0] = 1;
  EXPECT_THROW(gravity_command(p,q,v,g,target,4), std::runtime_error);
  v.fill(0); g.fill(3); target[0] = .1;
  EXPECT_THROW(gravity_command(p,q,v,g,target,4), std::runtime_error);
}
TEST(ControlMath, OverflowIsNotHiddenBySaturation)
{
  auto p = parameters(); p.gravity_gains[0] = 1e308;
  AxisValues q{}, v{}, g{}, target{}; g[0] = 1e308;
  EXPECT_THROW(gravity_command(p,q,v,g,target,4), std::runtime_error);
}
TEST(ControlMath, GravityGainBlendAndSignedPhase)
{
  EXPECT_DOUBLE_EQ(blended_gravity_gain(-1.0, 2, 4), 4);
  EXPECT_DOUBLE_EQ(blended_gravity_gain(-0.1, 2, 4), 4);
  EXPECT_DOUBLE_EQ(blended_gravity_gain(0.0, 2, 4), 3);
  EXPECT_NEAR(blended_gravity_gain(-0.05, 2, 4), 3.5, 1e-12);
  EXPECT_NEAR(blended_gravity_gain(0.05, 2, 4), 2.5, 1e-12);
  EXPECT_DOUBLE_EQ(blended_gravity_gain(0.1, 2, 4), 2);
  auto p = parameters();
  p.gravity_gains[0] = 2; p.gravity_gains_negative[0] = 4; p.gravity_phase[0] = -.4;
  AxisValues q{}, v{}, gravity{}, target{}; gravity[0] = 10;
  EXPECT_DOUBLE_EQ(gravity_positions(p, q)[0], -.4);
  EXPECT_DOUBLE_EQ(gravity_command(p,q,v,gravity,target,4).effort[0], 30);
  EXPECT_DOUBLE_EQ(q[0], 0);
  p.gravity_gains_negative[1] = -1;
  EXPECT_THROW(validate_parameters(p), std::invalid_argument);
  p = parameters(); p.gravity_phase[2] = std::numeric_limits<double>::infinity();
  EXPECT_THROW(validate_parameters(p), std::invalid_argument);
}
TEST(ControlMath, InvalidAndStaleFeedbackNeverHealthy)
{
  EXPECT_TRUE(feedback_valid(0,0,0,1,.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,0,.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,1,.11,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,1,-.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,1,.01,0,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,1,.01,8,30,.1));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(feedback_valid(nan,0,0,1,.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,nan,0,1,.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,nan,1,.01,1,30,.1));
  EXPECT_FALSE(feedback_valid(0,0,0,1,.01,1,nan,.1));
}

TEST(ControlMath, AllowStaleRelaxesOnlyFeedbackAgeUpperBound)
{
  EXPECT_TRUE(feedback_valid(0,0,0,1,1.0,1,30,.1,true));
  EXPECT_FALSE(feedback_valid(0,0,0,1,1.0,1,30,.1));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double invalid : {nan, inf}) {
    EXPECT_FALSE(feedback_valid(invalid,0,0,1,1.0,1,30,.1,true));
    EXPECT_FALSE(feedback_valid(0,invalid,0,1,1.0,1,30,.1,true));
    EXPECT_FALSE(feedback_valid(0,0,invalid,1,1.0,1,30,.1,true));
    EXPECT_FALSE(feedback_valid(0,0,0,1,invalid,1,30,.1,true));
    EXPECT_FALSE(feedback_valid(0,0,0,1,1.0,1,invalid,.1,true));
  }
  EXPECT_FALSE(feedback_valid(0,0,0,0,1.0,1,30,.1,true));
  EXPECT_FALSE(feedback_valid(0,0,0,1,1.0,0,30,.1,true));
  EXPECT_FALSE(feedback_valid(0,0,0,1,1.0,8,30,.1,true));
  EXPECT_FALSE(feedback_valid(0,0,0,1,-.01,1,30,.1,true));
}

TEST(ControlMath, ExceptionCarriesAxisAndUnchangedTorqueArithmetic)
{
  auto p = parameters(); p.effort_limits.fill(3);
  AxisValues q{}, v{}, g{}, target{};
  target[2] = 2; g[2] = 20;
  try {
    (void)gravity_command(p,q,v,g,target,2);
    FAIL() << "Expected effort limit failure";
  } catch (const CommandException & e) {
    EXPECT_EQ(e.diagnostic.axis, 2u);
    EXPECT_DOUBLE_EQ(e.diagnostic.requested_kp, 3);
    EXPECT_DOUBLE_EQ(e.diagnostic.requested_kd, 4);
    EXPECT_DOUBLE_EQ(e.diagnostic.actual_kp, 1.5);
    EXPECT_DOUBLE_EQ(e.diagnostic.actual_kd, 2);
    EXPECT_DOUBLE_EQ(e.diagnostic.ff_raw, 10);
    EXPECT_DOUBLE_EQ(e.diagnostic.ff_clamped, 3);
    EXPECT_DOUBLE_EQ(e.diagnostic.total, 6);
    EXPECT_DOUBLE_EQ(e.diagnostic.effort_limit, 3);
    EXPECT_DOUBLE_EQ(e.diagnostic.target, 2);
    EXPECT_DOUBLE_EQ(e.diagnostic.ramp, .5);
    EXPECT_NE(std::string(e.what()).find("axis=2"), std::string::npos);
    EXPECT_NE(std::string(e.what()).find("total=6"), std::string::npos);
  }
}
