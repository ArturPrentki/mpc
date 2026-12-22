// Tests of the residual interface of the locomotion planner and of the
// residual-policy observation/action mapping (ResidualPolicyIO).

#include "test_common.hpp"
#include "whole_body_controller/mpc/locomotion_planner.hpp"
#include "whole_body_controller/rl/residual_policy.hpp"

#include <gtest/gtest.h>

#include <limits>

using namespace wbc;
using namespace wbc_test;

namespace {

LocomotionConfig go2Locomotion() {
  LocomotionConfig l;
  l.gait.phase_offsets = {0.0, 0.5, 0.5, 0.0};
  return l;
}

struct Fixture {
  RobotCase c = go2Case();
  RobotModel robot = RobotModel::fromUrdf(readFile(c.urdf_file), c.config.robot);
  LocomotionConfig loco = go2Locomotion();

  PlannerInput standing(double t) const {
    const TargetState st = robot.standTarget(Eigen::Vector3d::Zero(), 0.0, 0.0);
    PlannerInput in;
    in.time = t;
    in.base_pos = st.q.head<3>();
    for (const auto &f : st.feet) in.feet.push_back(f.pos);
    return in;
  }
};

VelocityCommand forward(double vx) {
  VelocityCommand c;
  c.vx = vx;
  return c;
}

// Runs the planner open loop (the measured state stays standing) and returns
// the last trajectory.
std::shared_ptr<Trajectory> runPlanner(LocomotionPlanner &p, const Fixture &fx,
                                       const PlannerResidual &r, int ticks) {
  std::shared_ptr<Trajectory> traj;
  p.reset(fx.standing(0.0));
  for (int k = 0; k < ticks; ++k) traj = p.update(fx.standing(0.02 * k), forward(0.3), r);
  return traj;
}

double maxDifference(const Trajectory &a, const Trajectory &b) {
  double d = 0.0;
  EXPECT_EQ(a.points.size(), b.points.size());
  for (size_t i = 0; i < a.points.size(); ++i) {
    const auto &sa = a.points[i].state, &sb = b.points[i].state;
    d = std::max(d, (sa.q - sb.q).cwiseAbs().maxCoeff());
    for (size_t f = 0; f < sa.feet.size(); ++f) {
      d = std::max(d, (sa.feet[f].pos - sb.feet[f].pos).cwiseAbs().maxCoeff());
      d = std::max(d, (sa.feet[f].force - sb.feet[f].force).cwiseAbs().maxCoeff());
    }
  }
  return d;
}

}  // namespace

TEST(Residual, ZeroResidualMatchesPlainPlanner) {
  Fixture fx;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual zero;
  zero.foothold.assign(4, Eigen::Vector2d::Zero());
  auto ta = runPlanner(a, fx, PlannerResidual{}, 30);
  auto tb = runPlanner(b, fx, zero, 30);
  ASSERT_TRUE(ta && tb);
  EXPECT_EQ(maxDifference(*ta, *tb), 0.0);
}

TEST(Residual, NonFiniteResidualIsIgnored) {
  Fixture fx;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual bad;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  bad.foothold.assign(4, Eigen::Vector2d(nan, nan));
  bad.body_height = nan;
  bad.roll = std::numeric_limits<double>::infinity();
  bad.step_height = nan;
  auto ta = runPlanner(a, fx, PlannerResidual{}, 30);
  auto tb = runPlanner(b, fx, bad, 30);
  ASSERT_TRUE(ta && tb);
  EXPECT_EQ(maxDifference(*ta, *tb), 0.0);
}

TEST(Residual, FootholdOffsetMovesTouchdownAndIsClamped) {
  Fixture fx;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual r;
  r.foothold.assign(4, Eigen::Vector2d(1.0, 0.0));  // far beyond the limit
  auto ta = runPlanner(a, fx, PlannerResidual{}, 15);
  auto tb = runPlanner(b, fx, r, 15);
  ASSERT_TRUE(ta && tb);
  EXPECT_DOUBLE_EQ(b.residual().foothold[0].x(), fx.loco.residual_limits.foothold);
  // the end of the horizon: every swinging foot heads for a shifted foothold
  const auto &pa = ta->points.back().state, &pb = tb->points.back().state;
  int shifted = 0;
  for (int f = 0; f < 4; ++f) {
    if (pa.feet[f].contact) continue;
    const double dx = pb.feet[f].pos.x() - pa.feet[f].pos.x();
    EXPECT_GT(dx, 0.0);
    EXPECT_LE(dx, fx.loco.residual_limits.foothold + 1e-9);
    ++shifted;
  }
  EXPECT_GT(shifted, 0);
}

TEST(Residual, BodyHeightAndPitchReachTheReference) {
  Fixture fx;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual r;
  r.body_height = 0.03;
  r.pitch = 0.1;
  auto ta = runPlanner(a, fx, PlannerResidual{}, 5);
  auto tb = runPlanner(b, fx, r, 5);
  ASSERT_TRUE(ta && tb);
  // the MPC moves the predicted body toward the new reference
  const auto &qa = ta->points.back().state.q, &qb = tb->points.back().state.q;
  EXPECT_GT(qb[2] - qa[2], 0.005);
  const Eigen::Quaterniond oa(qa[6], qa[3], qa[4], qa[5]);
  const Eigen::Quaterniond ob(qb[6], qb[3], qb[4], qb[5]);
  const double pitch_a = std::asin(-oa.toRotationMatrix()(2, 0));
  const double pitch_b = std::asin(-ob.toRotationMatrix()(2, 0));
  EXPECT_GT(pitch_b - pitch_a, 0.01);
}

TEST(Residual, RejectsWrongFootCount) {
  Fixture fx;
  LocomotionPlanner p(fx.robot, fx.loco);
  PlannerResidual r;
  r.foothold.assign(3, Eigen::Vector2d::Zero());
  EXPECT_THROW(p.update(fx.standing(0.0), forward(0.0), r), std::invalid_argument);
}

TEST(ResidualPolicyIO, LayoutAndScaling) {
  Fixture fx;
  LocomotionPlanner p(fx.robot, fx.loco);
  ResidualPolicyConfig cfg;
  ResidualPolicyIO io(p, cfg);
  EXPECT_EQ(io.actionSize(), 12);
  EXPECT_EQ(io.observationSize(), 12 + 24 + 12 + 1 + 12);

  PolicyInput in;
  in.base_rot = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  in.base_lin_vel = Eigen::Vector3d(0.1, 0.0, 0.0);
  in.base_ang_vel = Eigen::Vector3d(0.0, 0.0, 0.4);
  in.joint_pos = Eigen::VectorXd::Zero(12);
  in.joint_vel = Eigen::VectorXd::Zero(12);
  in.command = forward(5.0);  // clamped to max_vx
  const Eigen::VectorXf obs = io.observe(in);
  EXPECT_NEAR(obs[2], 0.4 * cfg.ang_vel_scale, 1e-6);
  EXPECT_NEAR(obs[3], 0.0, 1e-6);  // gravity in base: (0, -sin, -cos)
  EXPECT_NEAR(obs[4], -std::sin(0.2), 1e-6);
  EXPECT_NEAR(obs[5], -std::cos(0.2), 1e-6);
  EXPECT_NEAR(obs[6], 0.1 * cfg.lin_vel_scale, 1e-6);
  EXPECT_NEAR(obs[9], fx.loco.max_vx * cfg.lin_vel_scale, 1e-6);
  // joint positions relative to nominal (hip 0, thigh 0.8, calf -1.5)
  EXPECT_NEAR(obs[12 + 1], -0.8, 1e-6);
  // not walking: phase features zero, all feet planned in contact
  for (int k = 0; k < 8; ++k) EXPECT_EQ(obs[36 + k], 0.0f);
  for (int k = 0; k < 4; ++k) EXPECT_EQ(obs[44 + k], 1.0f);
  EXPECT_EQ(obs[48], 0.0f);

  Eigen::VectorXf a = Eigen::VectorXf::Zero(12);
  a[0] = 2.0f;   // clipped to 1
  a[8] = -0.5f;  // body height
  a[10] = 1.0f;  // pitch
  const PlannerResidual r = io.toResidual(a);
  EXPECT_DOUBLE_EQ(r.foothold[0].x(), fx.loco.residual_limits.foothold);
  EXPECT_NEAR(r.body_height, -0.5 * fx.loco.residual_limits.body_height, 1e-9);
  EXPECT_NEAR(r.pitch, fx.loco.residual_limits.orientation, 1e-9);
  EXPECT_EQ(io.lastAction()[0], 1.0f);
  // previous action is part of the next observation
  EXPECT_EQ(io.observe(in)[49], 1.0f);

  io.setResidualScale(0.0);
  EXPECT_DOUBLE_EQ(io.toResidual(a).pitch, 0.0);
  EXPECT_EQ(io.lastAction()[10], 1.0f);  // the policy still sees its action
}

TEST(ResidualPolicyIO, NonFiniteActionGivesZeroResidual) {
  Fixture fx;
  LocomotionPlanner p(fx.robot, fx.loco);
  ResidualPolicyIO io(p, ResidualPolicyConfig{});
  Eigen::VectorXf a = Eigen::VectorXf::Ones(12);
  a[3] = std::numeric_limits<float>::quiet_NaN();
  const PlannerResidual r = io.toResidual(a);
  EXPECT_EQ(r.body_height, 0.0);
  EXPECT_EQ(r.foothold[0].norm(), 0.0);
  EXPECT_EQ(io.lastAction().norm(), 0.0f);
}

// ===========================================================================
// Without the MPC (RL + WBC)
// ===========================================================================
TEST(WbcPolicy, ExtraTermsAreIgnoredWithTheMpc) {
  Fixture fx;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual r;
  r.lin_acc = Eigen::Vector3d(1, 2, 3);
  r.ang_acc = Eigen::Vector3d(1, 2, 3);
  r.touchdown_height.assign(4, 0.05);
  r.gait_rate = 0.3;
  auto ta = runPlanner(a, fx, PlannerResidual{}, 30);
  auto tb = runPlanner(b, fx, r, 30);
  ASSERT_TRUE(ta && tb);
  EXPECT_EQ(maxDifference(*ta, *tb), 0.0);
}

TEST(WbcPolicy, TrajectoryFollowsTheAction) {
  Fixture fx;
  fx.loco.use_mpc = false;
  const auto &lim = fx.loco.residual_limits;
  LocomotionPlanner a(fx.robot, fx.loco), b(fx.robot, fx.loco);
  PlannerResidual r;
  r.body_height = 0.02;
  r.pitch = 0.1;
  r.lin_acc = Eigen::Vector3d(1.0, -100.0, std::nan(""));
  r.ang_acc = Eigen::Vector3d(2.0, 0.0, 100.0);
  r.touchdown_height.assign(4, 0.03);
  r.gait_rate = 0.0;
  auto ta = runPlanner(a, fx, PlannerResidual{}, 15);
  auto tb = runPlanner(b, fx, r, 15);
  ASSERT_TRUE(ta && tb);
  const auto &pa = ta->points.front().state, &pb = tb->points.front().state;
  EXPECT_EQ(pa.a.norm(), 0.0);
  EXPECT_NEAR(pb.q[2] - pa.q[2], 0.02, 1e-9);
  const Eigen::Matrix3d R =
      Eigen::Quaterniond(pb.q[6], pb.q[3], pb.q[4], pb.q[5]).toRotationMatrix();
  EXPECT_NEAR(std::asin(-R(2, 0)), 0.1, 1e-9);
  // world acceleration (yaw 0), clamped, NaN -> 0
  const Eigen::Vector3d acc = R * pb.a.head<3>();
  EXPECT_NEAR(acc.x(), 1.0, 1e-9);
  EXPECT_NEAR(acc.y(), -lim.lin_acc, 1e-9);
  EXPECT_NEAR(acc.z(), 0.0, 1e-9);
  EXPECT_NEAR((R * pb.a.segment<3>(3)).z(), lim.ang_acc, 1e-9);
  // planned contact forces are left to the WBC, at every point of the horizon
  for (const auto &p : tb->points)
    for (const auto &f : p.state.feet) EXPECT_EQ(f.force.norm(), 0.0);
  // every foot that is about to land aims at the raised touchdown height
  int swinging = 0;
  for (int f = 0; f < 4; ++f) {
    const auto &fa = ta->points.back().state.feet[f];
    const auto &fb = tb->points.back().state.feet[f];
    if (fa.contact) continue;
    ++swinging;
    EXPECT_GT(fb.pos.z(), fa.pos.z());
  }
  EXPECT_GT(swinging, 0);
}

TEST(WbcPolicy, LayoutAndScaling) {
  Fixture fx;
  fx.loco.use_mpc = false;
  const auto &lim = fx.loco.residual_limits;
  LocomotionPlanner p(fx.robot, fx.loco);
  ResidualPolicyIO io(p, ResidualPolicyConfig{});
  EXPECT_EQ(io.actionSize(), 23);
  EXPECT_EQ(io.observationSize(), 12 + 24 + 12 + 1 + 4 + 23);

  PolicyInput in;
  in.joint_pos = Eigen::VectorXd::Zero(12);
  in.joint_vel = Eigen::VectorXd::Zero(12);
  EXPECT_THROW(io.observe(in), std::invalid_argument);  // contacts missing
  in.contacts = {true, false, true, true};
  const Eigen::VectorXf obs = io.observe(in);
  EXPECT_EQ(obs[49], 1.0f);
  EXPECT_EQ(obs[50], 0.0f);
  EXPECT_EQ(obs[52], 1.0f);

  Eigen::VectorXf a(23);
  for (int k = 0; k < 23; ++k) a[k] = 0.01f * (k + 1);
  const PlannerResidual r = io.toResidual(a);
  EXPECT_NEAR(r.step_height, 0.12 * lim.step_height, 1e-7);
  EXPECT_NEAR(r.lin_acc.x(), 0.13 * lim.lin_acc, 1e-6);
  EXPECT_NEAR(r.ang_acc.z(), 0.18 * lim.ang_acc, 1e-6);
  EXPECT_NEAR(r.touchdown_height[0], 0.19 * lim.touchdown_height, 1e-7);
  EXPECT_NEAR(r.touchdown_height[3], 0.22 * lim.touchdown_height, 1e-7);
  EXPECT_NEAR(r.gait_rate, 0.23 * lim.gait_rate, 1e-7);
  EXPECT_NEAR(io.observe(in)[53 + 22], 0.23f, 1e-6);
}
