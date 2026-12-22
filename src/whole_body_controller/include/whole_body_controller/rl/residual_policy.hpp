#pragma once
// Observation and action definition of the learned locomotion policies:
// residuals on the MPC (docs/rl_residual.md) and, if the planner runs without
// the MPC (LocomotionConfig::use_mpc = false), RL + WBC (docs/rl_wbc.md).
//
// The policy runs at the planner rate. Each planner tick:
//
//   obs      = ResidualPolicyIO::observe(t, input)      (before the update)
//   action   = policy(obs)                              (ONNX on the robot,
//                                                        PyTorch in training)
//   residual = ResidualPolicyIO::toResidual(action)
//   traj     = LocomotionPlanner::update(planner_input, command, residual)
//
// The same code builds the observation in training (through the Python
// bindings) and on the robot (whole_body_controller), so the two can not
// drift apart. Changing the layout below invalidates trained policies: bump
// kObservationVersion when doing so.
//
// Observation (all in the base frame unless noted, joints in config order):
//   [0:3)    base angular velocity * ang_vel_scale
//   [3:6)    gravity direction (unit vector)
//   [6:9)    base linear velocity * lin_vel_scale
//   [9:12)   velocity command (vx, vy, wz), clamped to the planner limits,
//            * (lin_vel_scale, lin_vel_scale, ang_vel_scale)
//   nj       joint position - nominal joint position
//   nj       joint velocity * joint_vel_scale
//   2 nf     sin, cos of 2 pi * foot gait phase (0 while not walking)
//   nf       planned contact of each foot at t (1 / 0)
//   1        walking (1 / 0)
//   nf       without the MPC only: detected contact of each foot (1 / 0)
//   na       previous action (clipped)
//
// Action (na = 2 nf + 4), each in [-1, 1] and scaled by the planner's
// residual limits (LocomotionConfig::residual_limits):
//   2 nf     foothold offset x, y per foot (yaw-aligned base frame)
//   1        body height
//   2        body roll, pitch
//   1        step height
// Without the MPC (na = 3 nf + 11) followed by:
//   3        base linear acceleration (yaw-aligned base frame)
//   3        base angular acceleration (yaw-aligned base frame)
//   nf       touchdown height per foot
//   1        stepping frequency

#include "whole_body_controller/mpc/locomotion_planner.hpp"

#include <Eigen/Dense>

namespace wbc {

constexpr int kObservationVersion = 1;

struct ResidualPolicyConfig {
  double lin_vel_scale = 2.0;
  double ang_vel_scale = 0.25;
  double joint_vel_scale = 0.05;
  double action_clip = 1.0;  // actions are clipped to [-clip, clip] first
  // Multiplies the residual (not the stored previous action). Use < 1 to
  // phase a policy in on hardware; 0 gives the plain planner.
  double residual_scale = 1.0;
};

struct PolicyInput {
  double time = 0.0;
  Eigen::Matrix3d base_rot = Eigen::Matrix3d::Identity();  // world <- base
  Eigen::Vector3d base_lin_vel = Eigen::Vector3d::Zero();  // LOCAL
  Eigen::Vector3d base_ang_vel = Eigen::Vector3d::Zero();  // LOCAL
  Eigen::VectorXd joint_pos;  // config order
  Eigen::VectorXd joint_vel;  // config order
  std::vector<bool> contacts; // detected, per foot (only without the MPC)
  VelocityCommand command;
};

class ResidualPolicyIO {
public:
  ResidualPolicyIO(const LocomotionPlanner &planner,
                   const ResidualPolicyConfig &config);

  int observationSize() const { return obs_size_; }
  int actionSize() const { return act_size_; }
  const ResidualPolicyConfig &config() const { return config_; }
  void setResidualScale(double s) { config_.residual_scale = s; }

  // Clears the previous action (call on reset / activation).
  void reset();

  // Writes observationSize() values.
  void observe(const PolicyInput &input, float *obs) const;
  Eigen::VectorXf observe(const PolicyInput &input) const;

  // Takes actionSize() values, stores them as the previous action and
  // returns the residual for the planner. Non-finite actions give a zero
  // residual (and are stored as zero).
  PlannerResidual toResidual(const float *action);
  PlannerResidual toResidual(const Eigen::VectorXf &action) {
    return toResidual(action.data());
  }

  const Eigen::VectorXf &lastAction() const { return last_action_; }

private:
  const LocomotionPlanner &planner_;
  ResidualPolicyConfig config_;
  int nj_, nf_, obs_size_, act_size_;
  Eigen::VectorXd q_nominal_;
  Eigen::VectorXf last_action_;
};

}  // namespace wbc
