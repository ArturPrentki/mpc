#include "whole_body_controller/rl/residual_policy.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wbc {

ResidualPolicyIO::ResidualPolicyIO(const LocomotionPlanner &planner,
                                   const ResidualPolicyConfig &config)
    : planner_(planner), config_(config) {
  const RobotModel &robot = planner.robot();
  nj_ = robot.nj();
  nf_ = robot.nf();
  const bool mpc = planner.config().use_mpc;
  act_size_ = 2 * nf_ + 4 + (mpc ? 0 : 6 + nf_ + 1);
  obs_size_ = 12 + 2 * nj_ + 3 * nf_ + 1 + (mpc ? 0 : nf_) + act_size_;
  const auto &nom = robot.config().nominal_joint_positions;
  q_nominal_ = Eigen::VectorXd::Zero(nj_);
  if (static_cast<int>(nom.size()) == nj_) {
    for (int j = 0; j < nj_; ++j) q_nominal_[j] = nom[j];
  }
  last_action_ = Eigen::VectorXf::Zero(act_size_);
}

void ResidualPolicyIO::reset() { last_action_.setZero(); }

void ResidualPolicyIO::observe(const PolicyInput &in, float *obs) const {
  if (in.joint_pos.size() != nj_ || in.joint_vel.size() != nj_) {
    throw std::invalid_argument("PolicyInput joint vectors have the wrong size");
  }
  const bool mpc = planner_.config().use_mpc;
  if (!mpc && static_cast<int>(in.contacts.size()) != nf_) {
    throw std::invalid_argument("PolicyInput::contacts has the wrong size");
  }
  const auto &c = config_;
  const auto &lc = planner_.config();
  const GaitScheduler &gait = planner_.gait();
  int i = 0;
  auto put = [&](double x) { obs[i++] = static_cast<float>(x); };
  for (int k = 0; k < 3; ++k) put(in.base_ang_vel[k] * c.ang_vel_scale);
  const Eigen::Vector3d g = in.base_rot.transpose() * Eigen::Vector3d(0, 0, -1);
  for (int k = 0; k < 3; ++k) put(g[k]);
  for (int k = 0; k < 3; ++k) put(in.base_lin_vel[k] * c.lin_vel_scale);
  put(std::clamp(in.command.vx, -lc.max_vx, lc.max_vx) * c.lin_vel_scale);
  put(std::clamp(in.command.vy, -lc.max_vy, lc.max_vy) * c.lin_vel_scale);
  put(std::clamp(in.command.wz, -lc.max_wz, lc.max_wz) * c.ang_vel_scale);
  for (int j = 0; j < nj_; ++j) put(in.joint_pos[j] - q_nominal_[j]);
  for (int j = 0; j < nj_; ++j) put(in.joint_vel[j] * c.joint_vel_scale);
  const bool walking = gait.walking(in.time);
  for (int f = 0; f < nf_; ++f) {
    const double phi = 2.0 * M_PI * gait.footPhase(f, in.time);
    put(walking ? std::sin(phi) : 0.0);
    put(walking ? std::cos(phi) : 0.0);
  }
  for (int f = 0; f < nf_; ++f) put(gait.contact(f, in.time) ? 1.0 : 0.0);
  put(walking ? 1.0 : 0.0);
  if (!mpc) {
    for (int f = 0; f < nf_; ++f) put(in.contacts[f] ? 1.0 : 0.0);
  }
  for (int k = 0; k < act_size_; ++k) obs[i++] = last_action_[k];
  // Guard against NaN from the estimator reaching the network
  for (int k = 0; k < obs_size_; ++k) {
    if (!std::isfinite(obs[k])) obs[k] = 0.0f;
  }
}

Eigen::VectorXf ResidualPolicyIO::observe(const PolicyInput &in) const {
  Eigen::VectorXf obs(obs_size_);
  observe(in, obs.data());
  return obs;
}

PlannerResidual ResidualPolicyIO::toResidual(const float *action) {
  const float clip = static_cast<float>(config_.action_clip);
  bool finite = true;
  for (int k = 0; k < act_size_; ++k) finite = finite && std::isfinite(action[k]);
  for (int k = 0; k < act_size_; ++k) {
    last_action_[k] = finite ? std::clamp(action[k], -clip, clip) : 0.0f;
  }
  const auto &lim = planner_.config().residual_limits;
  const double s = config_.residual_scale;
  const Eigen::VectorXd a = last_action_.cast<double>() * s;
  PlannerResidual r;
  r.foothold.resize(nf_);
  for (int f = 0; f < nf_; ++f) {
    r.foothold[f] = Eigen::Vector2d(a[2 * f], a[2 * f + 1]) * lim.foothold;
  }
  int i = 2 * nf_;
  r.body_height = a[i++] * lim.body_height;
  r.roll = a[i++] * lim.orientation;
  r.pitch = a[i++] * lim.orientation;
  r.step_height = a[i++] * lim.step_height;
  if (!planner_.config().use_mpc) {
    for (int k = 0; k < 3; ++k) r.lin_acc[k] = a[i++] * lim.lin_acc;
    for (int k = 0; k < 3; ++k) r.ang_acc[k] = a[i++] * lim.ang_acc;
    r.touchdown_height.resize(nf_);
    for (int f = 0; f < nf_; ++f) {
      r.touchdown_height[f] = a[i++] * lim.touchdown_height;
    }
    r.gait_rate = a[i++] * lim.gait_rate;
  }
  return r;
}

}  // namespace wbc
