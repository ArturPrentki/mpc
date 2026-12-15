// OnnxPolicy with a fixed linear model (test/make_test_policy.py), and the
// full observation -> ONNX -> residual chain used by the controller.

#include "test_common.hpp"
#include "whole_body_controller/mpc/locomotion_planner.hpp"
#include "whole_body_controller/rl/onnx_policy.hpp"
#include "whole_body_controller/rl/residual_policy.hpp"

#include <gtest/gtest.h>

using namespace wbc;
using namespace wbc_test;

namespace {
const std::string kModel = std::string(WBC_TEST_DATA_DIR) + "/test_policy.onnx";
}

TEST(OnnxPolicy, RunsTheModel) {
  ASSERT_TRUE(OnnxPolicy::available());
  OnnxPolicy p;
  p.load(kModel, 61, 12);
  ASSERT_TRUE(p.loaded());
  std::vector<float> obs(61), act(12);
  for (int i = 0; i < 61; ++i) obs[i] = 0.01f * i;
  ASSERT_TRUE(p.run(obs.data(), act.data()));
  for (int k = 0; k < 12; ++k) EXPECT_NEAR(act[k], 0.5f * obs[k] + 0.1f, 1e-6);
}

TEST(OnnxPolicy, RejectsShapeMismatch) {
  OnnxPolicy p;
  EXPECT_THROW(p.load(kModel, 60, 12), std::runtime_error);
  EXPECT_THROW(p.load(kModel, 61, 16), std::runtime_error);
  EXPECT_THROW(p.load("/nonexistent.onnx", 61, 12), std::runtime_error);
  EXPECT_FALSE(p.loaded());
}

TEST(OnnxPolicy, ControllerChain) {
  RobotCase c = go2Case();
  RobotModel robot = RobotModel::fromUrdf(readFile(c.urdf_file), c.config.robot);
  LocomotionConfig loco;
  loco.gait.phase_offsets = {0.0, 0.5, 0.5, 0.0};
  LocomotionPlanner planner(robot, loco);
  ResidualPolicyIO io(planner, ResidualPolicyConfig{});
  OnnxPolicy p;
  p.load(kModel, io.observationSize(), io.actionSize());

  PolicyInput in;
  in.joint_pos = Eigen::Map<const Eigen::VectorXd>(
      c.config.robot.nominal_joint_positions.data(), 12);
  in.joint_vel = Eigen::VectorXd::Zero(12);
  std::vector<float> obs(io.observationSize()), act(io.actionSize());
  io.observe(in, obs.data());
  ASSERT_TRUE(p.run(obs.data(), act.data()));
  const PlannerResidual r = io.toResidual(act.data());
  // obs[5] = gravity z = -1 -> action 5 = 0.5 * -1 + 0.1 = -0.4 (foot 2, y)
  EXPECT_NEAR(r.foothold[2].y(), -0.4 * loco.residual_limits.foothold, 1e-6);
  // obs[8] = 0 (no base velocity) -> body height action 0.1
  EXPECT_NEAR(r.body_height, 0.1 * loco.residual_limits.body_height, 1e-6);
}
