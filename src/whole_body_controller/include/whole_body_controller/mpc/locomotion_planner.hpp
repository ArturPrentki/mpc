#pragma once
// Turns a velocity command and the measured state into a reference trajectory
// for the WBC:
//
//   command smoothing -> gait timing -> footholds -> swing trajectories ->
//   SRBD convex MPC -> dense Trajectory (base, feet, contact forces)
//
// With LocomotionConfig::use_mpc = false the MPC is left out: the trajectory
// is the reference itself plus a base acceleration from a learned policy, and
// the WBC finds the contact forces (RL + WBC, docs/rl_wbc.md).
//
// Called at the MPC rate (e.g. 50 Hz) from a non-real-time thread. Everything
// robot-specific comes from RobotModel (URDF) and the config.

#include "whole_body_controller/mpc/gait_scheduler.hpp"
#include "whole_body_controller/mpc/srbd_mpc.hpp"
#include "whole_body_controller/mpc/swing_trajectory.hpp"
#include "whole_body_controller/robot_model.hpp"
#include "whole_body_controller/trajectory_interpolator.hpp"

#include <memory>
#include <vector>

namespace wbc {

struct VelocityCommand {
  double vx = 0.0;  // [m/s]   base yaw frame
  double vy = 0.0;  // [m/s]   base yaw frame
  double wz = 0.0;  // [rad/s]
};

// Corrections added to the planner's references, e.g. by a learned policy
// (residual RL). All zero (the default) leaves the planner unchanged. Values
// are clamped to the limits in LocomotionConfig::residual_limits; non-finite
// values are treated as zero.
struct PlannerResidual {
  // Foothold offset per foot in the yaw-aligned base frame [m] (x, y).
  // Empty means zero for every foot.
  std::vector<Eigen::Vector2d> foothold;
  double body_height = 0.0;  // [m] added to the body height reference
  double roll = 0.0;         // [rad] body roll reference
  double pitch = 0.0;        // [rad] body pitch reference
  double step_height = 0.0;  // [m] added to the swing apex height

  // Only used without the MPC (LocomotionConfig::use_mpc = false).
  // Base acceleration feed-forward in the yaw-aligned base frame.
  Eigen::Vector3d lin_acc = Eigen::Vector3d::Zero();  // [m/s^2]
  Eigen::Vector3d ang_acc = Eigen::Vector3d::Zero();  // [rad/s^2]
  // Touchdown height per foot relative to the estimated ground [m]. Empty
  // means zero for every foot.
  std::vector<double> touchdown_height;
  double gait_rate = 0.0;  // relative change of the stepping frequency
};

struct ResidualLimits {
  double foothold = 0.06;     // [m] per axis
  double body_height = 0.04;  // [m]
  double orientation = 0.15;  // [rad] roll and pitch
  double step_height = 0.04;  // [m]
  // Only used without the MPC
  double lin_acc = 4.0;            // [m/s^2] per axis
  double ang_acc = 15.0;           // [rad/s^2] per axis
  double touchdown_height = 0.05;  // [m]
  double gait_rate = 0.3;          // fraction of the stepping frequency, < 1
};

struct LocomotionConfig {
  GaitConfig gait;
  double step_height = 0.08;  // [m]
  bool use_mpc = true;
  SrbdMpcConfig mpc;

  // Footholds: nominal stance under the hips + v * T_stance / 2 +
  // feedback_gain * sqrt(h/g) * (v_measured - v_command) + centrifugal term,
  // clamped to max_foothold_offset around the nominal stance.
  double foothold_feedback_gain = 0.5;
  double max_foothold_offset = 0.15;  // [m]

  // Command limits and smoothing
  double max_vx = 0.6, max_vy = 0.3, max_wz = 1.0;
  double max_lin_acc = 1.0;  // [m/s^2]
  double max_yaw_acc = 2.0;  // [rad/s^2]
  double active_threshold = 0.02;  // |command| that starts the gait
  double stop_delay = 0.5;  // [s] zero command before the gait stops
  bool always_walk = false; // keep stepping in place at zero command
  // While standing, start stepping (to catch the robot) when the body's
  // horizontal speed exceeds this [m/s]; 0 disables.
  double push_recovery_velocity = 0.15;

  double body_height_offset = 0.0;  // [m] added to the nominal height

  ResidualLimits residual_limits;
  double min_step_height = 0.02;  // [m] lower bound with a residual

  double output_dt = 0.005;       // [s] spacing of the trajectory points
  double output_horizon = 0.25;   // [s] length of the trajectory sent
};

// Measured state used by the planner (snapshot from the control loop).
struct PlannerInput {
  double time = 0.0;
  Eigen::Vector3d base_pos = Eigen::Vector3d::Zero();
  Eigen::Matrix3d base_rot = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 6, 1> base_vel_world =
      Eigen::Matrix<double, 6, 1>::Zero();  // [lin; ang], world
  std::vector<Eigen::Vector3d> feet;        // measured foot positions, world
  std::vector<bool> contacts;               // detected contacts (policy only)
};

class LocomotionPlanner {
public:
  LocomotionPlanner(const RobotModel &robot, const LocomotionConfig &config);

  // Call when the controller activates (robot standing on all feet).
  void reset(const PlannerInput &input);

  // Returns nullptr if the MPC failed (the WBC then keeps/fades the
  // last one). Never without the MPC.
  std::shared_ptr<Trajectory> update(const PlannerInput &input,
                                     const VelocityCommand &command,
                                     const PlannerResidual &residual = {});

  const GaitScheduler &gait() const { return gait_; }
  const LocomotionConfig &config() const { return config_; }
  const RobotModel &robot() const { return robot_; }
  // The residual used by the last update(), after clamping.
  const PlannerResidual &residual() const { return residual_; }

private:
  std::shared_ptr<Trajectory> solveMpc(const PlannerInput &input);
  std::shared_ptr<Trajectory> directTrajectory() const;
  void setFootTargets(double t, TargetState &state) const;
  struct Reference {
    Eigen::Vector3d base;  // base position (world)
    double yaw;
    Eigen::Vector3d v;     // base linear velocity (world)
  };
  Reference reference(double tau) const;
  Eigen::Vector3d foothold(int foot, double touchdown_time) const;
  // Foot position at absolute time t (stance: fixed point, swing: curve)
  SwingSample footAt(int foot, double t) const;
  void updateCommand(double t, const VelocityCommand &request, bool pushed);
  void setResidual(const PlannerResidual &residual);
  // Body position and heading that put the nominal stance on the given feet
  // (least-squares fit of the nominal foot pattern to the feet).
  void fitStanceAnchor(const std::vector<Eigen::Vector3d> &feet,
                       Eigen::Vector2d &xy, double &yaw) const;

  const RobotModel &robot_;
  LocomotionConfig config_;
  GaitScheduler gait_;
  std::unique_ptr<SrbdMpc> mpc_;  // null if !use_mpc
  int nf_;

  // Planning context of the current update
  double t_ = 0.0;
  double yaw0_ = 0.0;
  Eigen::Vector3d base0_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_meas_ = Eigen::Vector3d::Zero();
  double ground_z_ = 0.0;

  VelocityCommand cmd_;
  PlannerResidual residual_;
  double step_height_ = 0.0;  // with the residual
  double last_time_ = 0.0;
  double inactive_since_ = 0.0;
  bool initialized_ = false;

  std::vector<Eigen::Vector3d> stance_pos_;   // last stance position per foot
  std::vector<Eigen::Vector3d> swing_start_;  // liftoff position per foot
  std::vector<double> swing_liftoff_;         // liftoff time of that swing
};

}  // namespace wbc
