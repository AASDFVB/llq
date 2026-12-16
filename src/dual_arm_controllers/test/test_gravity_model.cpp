#include "dual_arm_controllers/gravity_model.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>
using dual_arm_controllers::GravityModel;
TEST(GravityModel, ContinuousPendulumMatchesAnalyticGravity)
{
  GravityModel model(std::string(TEST_MODEL_DIR) + "/pendulum.urdf", {"hinge"});
  for (double angle : {0.0, 0.3, 1.5707963267948966, -0.8, 4.0}) {
    double gravity = 0;
    model.compute(&angle, &gravity);
    EXPECT_NEAR(gravity, -2 * 9.81 * std::cos(angle), 1e-10);
  }
}
TEST(GravityModel, NameBasedQAndVMappingWithMixedJointDimensions)
{
  GravityModel model(std::string(TEST_MODEL_DIR) + "/two_pendulums.urdf", {"z_joint", "a_joint"});
  const double q[] = {0.7, -0.2};
  double gravity[2] = {};
  model.compute(q, gravity);
  EXPECT_NEAR(gravity[0], -1.5 * 9.81 * std::cos(q[0]), 1e-10);
  EXPECT_NEAR(gravity[1], -2 * 9.81 * std::cos(q[1]), 1e-10);
}
TEST(GravityModel, RejectsMissingDuplicateAndMismatchedModel)
{
  const std::string path = std::string(TEST_MODEL_DIR) + "/two_pendulums.urdf";
  EXPECT_THROW((GravityModel(path, {"a_joint"})), std::invalid_argument);
  EXPECT_THROW((GravityModel(path, {"a_joint", "absent"})), std::invalid_argument);
  EXPECT_THROW((GravityModel(path, {"a_joint", "a_joint"})), std::invalid_argument);
  EXPECT_THROW((GravityModel("/definitely/missing.urdf", {"a_joint"})), std::exception);
}
