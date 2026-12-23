// Python bindings of wbc_core for reinforcement learning.
//
// BatchedLocomotion runs N independent copies of the robot's locomotion stack
// (LocomotionPlanner + WbcCore + ResidualPolicyIO), the same C++ code as the
// ros2_control controller, in parallel (OpenMP) with the GIL released.
//
// Per environment step of the training loop:
//   obs = observe()                # policy observation (from the last state)
//   ok  = plan(actions)            # residual -> MPC -> trajectory  (50 Hz)
//                                  # (no MPC if loco_config.use_mpc = false)
// observe() and plan() use the state and time of the last control() (or
// reset()), like the controller's planner thread uses the last snapshot.
//   for each physics step:
//     cmd = control(time, q, v, tau_meas)   # WBC                   (500 Hz)
//     tau = tau_ff + kp (q_des - q) + kd (v_des - v)  -> simulator
//
// All arrays are numpy, row = environment. State arrays use the Pinocchio
// layout (q: base pos, quat xyzw, joints in Pinocchio order; v: LOCAL base
// twist, joints); joint arrays outside q/v use the config order
// (`joint_names`). Use pinocchio_joint_names / joint_names to map.

#include "test_common.hpp"  // ContactSim (CPU reference simulator)
#include "whole_body_controller/mpc/locomotion_planner.hpp"
#include "whole_body_controller/rl/residual_policy.hpp"
#include "whole_body_controller/wbc_core.hpp"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace py = pybind11;
using namespace wbc;

namespace {

using ArrayD = py::array_t<double, py::array::c_style | py::array::forcecast>;
using ArrayF = py::array_t<float, py::array::c_style | py::array::forcecast>;
using ArrayI = py::array_t<int64_t, py::array::c_style | py::array::forcecast>;

void checkShape(const py::array &a, std::vector<py::ssize_t> shape,
                const char *name) {
  bool ok = a.ndim() == static_cast<py::ssize_t>(shape.size());
  for (size_t i = 0; ok && i < shape.size(); ++i) ok = a.shape(i) == shape[i];
  if (!ok) {
    std::string want = "(";
    for (size_t i = 0; i < shape.size(); ++i)
      want += std::to_string(shape[i]) + (i + 1 < shape.size() ? ", " : ")");
    throw std::invalid_argument(std::string(name) + " must have shape " + want);
  }
}

class BatchedLocomotion {
public:
  BatchedLocomotion(const std::string &urdf, const CoreConfig &core_config,
                    const LocomotionConfig &loco_config,
                    const ResidualPolicyConfig &policy_config, int num_envs,
                    int num_threads)
      : n_(num_envs), threads_(num_threads) {
    if (n_ <= 0) throw std::invalid_argument("num_envs must be positive");
    envs_.resize(n_);
    for (auto &e : envs_) {
      e.core = std::make_unique<WbcCore>(urdf, core_config);
      e.planner = std::make_unique<LocomotionPlanner>(e.core->robot(),
                                                       loco_config);
      e.io = std::make_unique<ResidualPolicyIO>(*e.planner, policy_config);
      const auto &r = e.core->robot();
      e.s.resize(r.nq(), r.nv(), r.nj(), r.nf());
      e.qj.setZero(r.nj());
      e.vj.setZero(r.nj());
    }
    const RobotModel &r = robot();
    nq_ = r.nq();
    nv_ = r.nv();
    nj_ = r.nj();
    nf_ = r.nf();
    no_ = envs_[0].io->observationSize();
    na_ = envs_[0].io->actionSize();
  }

  const RobotModel &robot() const { return envs_[0].core->robot(); }
  int numEnvs() const { return n_; }

  // Activates the controller of the given environments at time 0 with the
  // robot standing on all feet in state (q, v).
  void reset(const ArrayI &ids, const ArrayD &q, const ArrayD &v) {
    const auto k = ids.size();
    checkShape(q, {k, nq_}, "q");
    checkShape(v, {k, nv_}, "v");
    const int64_t *id = ids.data();
    for (py::ssize_t i = 0; i < k; ++i) {
      if (id[i] < 0 || id[i] >= n_) throw std::out_of_range("env id");
    }
    const double *qp = q.data(), *vp = v.data();
    py::gil_scoped_release release;
    parallelFor(static_cast<int>(k), [&](int i) {
      Env &e = envs_[id[i]];
      e.s.q = Eigen::Map<const Eigen::VectorXd>(qp + i * nq_, nq_);
      e.s.v = Eigen::Map<const Eigen::VectorXd>(vp + i * nv_, nv_);
      e.s.tau_meas.setZero();
      e.time = 0.0;
      e.core->activate(0.0, e.s);
      e.planner->reset(plannerInput(e));
      e.io->reset();
      e.plan_ok = true;
      e.error.clear();
    });
  }

  void setCommands(const ArrayD &cmd) {
    checkShape(cmd, {n_, 3}, "commands");
    const double *c = cmd.data();
    for (int i = 0; i < n_; ++i) {
      envs_[i].cmd.vx = c[3 * i];
      envs_[i].cmd.vy = c[3 * i + 1];
      envs_[i].cmd.wz = c[3 * i + 2];
    }
  }

  // Residual-policy observation from the state of the last control() (or
  // reset()).
  py::array_t<float> observe() {
    py::array_t<float> obs({static_cast<py::ssize_t>(n_),
                            static_cast<py::ssize_t>(no_)});
    float *o = obs.mutable_data();
    {
      py::gil_scoped_release release;
      parallelFor(n_, [&](int i) {
        Env &e = envs_[i];
        e.io->observe(policyInput(e, e.time), o + i * no_);
      });
    }
    return obs;
  }

  // One planner tick with the given policy actions (actionSize() each,
  // in [-1, 1]). Returns whether the MPC succeeded per environment.
  py::array_t<bool> plan(const ArrayF &actions) {
    checkShape(actions, {n_, na_}, "actions");
    py::array_t<bool> ok(n_);
    bool *okp = ok.mutable_data();
    const float *a = actions.data();
    {
      py::gil_scoped_release release;
      parallelFor(n_, [&](int i) {
        Env &e = envs_[i];
        try {
          const PlannerResidual r = e.io->toResidual(a + i * na_);
          const PlannerInput in = plannerInput(e);
          auto traj = e.planner->update(in, e.cmd, r);
          e.plan_ok = traj != nullptr;
          if (traj) e.core->setTrajectory(std::move(traj));
        } catch (const std::exception &ex) {
          e.plan_ok = false;
          e.error = ex.what();
        }
        okp[i] = e.plan_ok;
      });
    }
    return ok;
  }

  // One WBC tick. tau_meas: joint torques the drives produced (config
  // order). Returns (tau_ff, q_des, v_des, kp, kd), each (N, nj), config
  // order, and the safety state (0 OK, 1 HOLDING, 2 DAMPING).
  py::tuple control(const ArrayD &time, const ArrayD &q, const ArrayD &v,
                    const ArrayD &tau_meas) {
    checkShape(time, {n_}, "time");
    checkShape(q, {n_, nq_}, "q");
    checkShape(v, {n_, nv_}, "v");
    checkShape(tau_meas, {n_, nj_}, "tau_meas");
    std::vector<py::ssize_t> shape{n_, nj_};
    py::array_t<double> tau(shape), qd(shape), vd(shape), kp(shape), kd(shape);
    py::array_t<int8_t> safety(n_);
    double *tp = tau.mutable_data(), *qdp = qd.mutable_data(),
           *vdp = vd.mutable_data(), *kpp = kp.mutable_data(),
           *kdp = kd.mutable_data();
    int8_t *sp = safety.mutable_data();
    const double *t = time.data(), *qp = q.data(), *vp = v.data(),
                 *taup = tau_meas.data();
    {
      py::gil_scoped_release release;
      parallelFor(n_, [&](int i) {
        Env &e = envs_[i];
        e.s.q = Eigen::Map<const Eigen::VectorXd>(qp + i * nq_, nq_);
        e.s.v = Eigen::Map<const Eigen::VectorXd>(vp + i * nv_, nv_);
        e.s.tau_meas = Eigen::Map<const Eigen::VectorXd>(taup + i * nj_, nj_);
        e.time = t[i];
        const JointCommand &c = e.core->update(t[i], e.s);
        Eigen::Map<Eigen::VectorXd>(tp + i * nj_, nj_) = c.tau_ff;
        Eigen::Map<Eigen::VectorXd>(qdp + i * nj_, nj_) = c.q_des;
        Eigen::Map<Eigen::VectorXd>(vdp + i * nj_, nj_) = c.v_des;
        Eigen::Map<Eigen::VectorXd>(kpp + i * nj_, nj_) = c.kp;
        Eigen::Map<Eigen::VectorXd>(kdp + i * nj_, nj_) = c.kd;
        sp[i] = static_cast<int8_t>(e.core->safetyState());
      });
    }
    return py::make_tuple(tau, qd, vd, kp, kd, safety);
  }

  // --- diagnostics (state of the last control()) ---------------------------
  py::array_t<bool> plannedContacts() const {
    return feetFlags([](const Env &e, int f) {
      return e.core->target().feet[f].contact;
    });
  }
  py::array_t<bool> detectedContacts() const {
    return feetFlags([](const Env &e, int f) { return e.s.feet[f].contact; });
  }
  py::array_t<double> feetPositions() const {
    py::array_t<double> out({static_cast<py::ssize_t>(n_),
                             static_cast<py::ssize_t>(nf_), py::ssize_t(3)});
    double *p = out.mutable_data();
    for (int i = 0; i < n_; ++i)
      for (int f = 0; f < nf_; ++f)
        for (int k = 0; k < 3; ++k)
          p[(i * nf_ + f) * 3 + k] = envs_[i].s.feet[f].pos[k];
    return out;
  }
  py::array_t<double> targetFeetPositions() const {
    py::array_t<double> out({static_cast<py::ssize_t>(n_),
                             static_cast<py::ssize_t>(nf_), py::ssize_t(3)});
    double *p = out.mutable_data();
    for (int i = 0; i < n_; ++i)
      for (int f = 0; f < nf_; ++f)
        for (int k = 0; k < 3; ++k)
          p[(i * nf_ + f) * 3 + k] = envs_[i].core->target().feet[f].pos[k];
    return out;
  }
  // Reference base position (world) and orientation (xyzw) of the WBC
  py::array_t<double> targetBasePose() const {
    py::array_t<double> out({static_cast<py::ssize_t>(n_), py::ssize_t(7)});
    double *p = out.mutable_data();
    for (int i = 0; i < n_; ++i)
      for (int k = 0; k < 7; ++k) p[i * 7 + k] = envs_[i].core->target().q[k];
    return out;
  }
  py::array_t<bool> wbcOk() const {
    py::array_t<bool> out(n_);
    for (int i = 0; i < n_; ++i) out.mutable_data()[i] = envs_[i].core->wbcOk();
    return out;
  }
  // 0 TRACKING, 1 FADING, 2 EXPIRED
  py::array_t<int8_t> referenceMode() const {
    py::array_t<int8_t> out(n_);
    for (int i = 0; i < n_; ++i)
      out.mutable_data()[i] =
          static_cast<int8_t>(envs_[i].core->referenceMode());
    return out;
  }
  py::array_t<bool> walking() const {
    py::array_t<bool> out(n_);
    for (int i = 0; i < n_; ++i)
      out.mutable_data()[i] = envs_[i].planner->gait().walking(envs_[i].time);
    return out;
  }
  std::vector<std::string> errors() const {
    std::vector<std::string> out;
    for (const auto &e : envs_) out.push_back(e.error);
    return out;
  }

  int nq() const { return nq_; }
  int nv() const { return nv_; }
  int nj() const { return nj_; }
  int nf() const { return nf_; }
  int observationSize() const { return no_; }
  int actionSize() const { return na_; }
  void setResidualScale(double s) {
    for (auto &e : envs_) e.io->setResidualScale(s);
  }

private:
  struct Env {
    std::unique_ptr<WbcCore> core;
    std::unique_ptr<LocomotionPlanner> planner;
    std::unique_ptr<ResidualPolicyIO> io;
    SystemState s;
    Eigen::VectorXd qj, vj;
    VelocityCommand cmd;
    double time = 0.0;
    bool plan_ok = true;
    std::string error;
  };

  template <class F> void parallelFor(int count, F &&fn) {
#ifdef _OPENMP
    const int t = threads_ > 0 ? threads_ : omp_get_max_threads();
#pragma omp parallel for schedule(dynamic, 4) num_threads(t)
    for (int i = 0; i < count; ++i) fn(i);
#else
    for (int i = 0; i < count; ++i) fn(i);
#endif
  }

  static PlannerInput plannerInput(const Env &e) {
    PlannerInput in;
    in.time = e.time;
    in.base_pos = e.s.base_pos;
    in.base_rot = e.s.base_rot;
    in.base_vel_world = e.s.base_vel_world;
    for (const auto &f : e.s.feet) in.feet.push_back(f.pos);
    return in;
  }

  PolicyInput policyInput(Env &e, double t) const {
    const RobotModel &r = e.core->robot();
    PolicyInput in;
    in.time = t;
    in.base_rot = e.s.base_rot;
    in.base_lin_vel = e.s.v.head<3>();
    in.base_ang_vel = e.s.v.segment<3>(3);
    r.jointsFromQ(e.s.q, e.qj);
    r.jointsFromV(e.s.v, e.vj);
    in.joint_pos = e.qj;
    in.joint_vel = e.vj;
    in.command = e.cmd;
    for (const auto &f : e.s.feet) in.contacts.push_back(f.contact);
    return in;
  }

  template <class F> py::array_t<bool> feetFlags(F &&fn) const {
    py::array_t<bool> out({static_cast<py::ssize_t>(n_),
                           static_cast<py::ssize_t>(nf_)});
    bool *p = out.mutable_data();
    for (int i = 0; i < n_; ++i)
      for (int f = 0; f < nf_; ++f) p[i * nf_ + f] = fn(envs_[i], f);
    return out;
  }

  int n_, threads_;
  int nq_ = 0, nv_ = 0, nj_ = 0, nf_ = 0, no_ = 0, na_ = 0;
  std::vector<Env> envs_;
};

// Single-environment CPU simulator (the closed-loop test simulator):
// rigid unilateral point contacts on flat ground, drive-side PD.
class PySim {
public:
  PySim(const std::string &urdf, const RobotConfig &config)
      : robot_(RobotModel::fromUrdf(urdf, config)), sim_(robot_) {}
  void reset(const Eigen::VectorXd &q) {
    sim_.setState(q);
    for (int f = 0; f < robot_.nf(); ++f) sim_.pin(f);
    sim_.setGround(0.0);
  }
  void step(const Eigen::VectorXd &tau_ff, const Eigen::VectorXd &q_des,
            const Eigen::VectorXd &v_des, const Eigen::VectorXd &kp,
            const Eigen::VectorXd &kd, double dt) {
    JointCommand c;
    c.tau_ff = tau_ff;
    c.q_des = q_des;
    c.v_des = v_des;
    c.kp = kp;
    c.kd = kd;
    sim_.step(c, dt);
  }
  void setStep(double x, double height) { sim_.setStep(x, height); }
  void setArmature(double a) { sim_.armature = a; }
  void push(const Eigen::Vector3d &dv) { sim_.push(dv, Eigen::Vector3d::Zero()); }
  Eigen::VectorXd q() const { return sim_.q; }
  Eigen::VectorXd v() const { return sim_.v; }
  Eigen::VectorXd tau() const { return sim_.tau_applied; }
  std::vector<bool> contacts() const {
    std::vector<bool> c;
    for (int f = 0; f < robot_.nf(); ++f) c.push_back(sim_.pinned(f));
    return c;
  }

private:
  RobotModel robot_;
  wbc_test::ContactSim sim_;
};

}  // namespace

PYBIND11_MODULE(_wbc, m) {
  m.doc() = "Batched whole-body controller + MPC (wbc_core) for RL";
  m.attr("OBSERVATION_VERSION") = kObservationVersion;

  py::class_<RobotConfig>(m, "RobotConfig")
      .def(py::init<>())
      .def_readwrite("base_frame", &RobotConfig::base_frame)
      .def_readwrite("foot_frames", &RobotConfig::foot_frames)
      .def_readwrite("joint_names", &RobotConfig::joint_names)
      .def_readwrite("nominal_joint_positions",
                     &RobotConfig::nominal_joint_positions)
      .def_readwrite("nominal_height", &RobotConfig::nominal_height);

#define RW(cls, f) .def_readwrite(#f, &cls::f)
  py::class_<WbicConfig>(m, "WbicConfig")
      .def(py::init<>())
      RW(WbicConfig, kp_base_lin) RW(WbicConfig, kd_base_lin)
      RW(WbicConfig, kp_base_ang) RW(WbicConfig, kd_base_ang)
      RW(WbicConfig, kp_swing) RW(WbicConfig, kd_swing)
      RW(WbicConfig, kp_posture) RW(WbicConfig, kd_posture)
      RW(WbicConfig, late_touchdown_velocity) RW(WbicConfig, mu)
      RW(WbicConfig, fz_min) RW(WbicConfig, fz_max)
      RW(WbicConfig, torque_limit_scale) RW(WbicConfig, weight_floating_base)
      RW(WbicConfig, weight_force) RW(WbicConfig, pinv_threshold)
      RW(WbicConfig, joint_kp_stance) RW(WbicConfig, joint_kd_stance)
      RW(WbicConfig, joint_kp_swing) RW(WbicConfig, joint_kd_swing)
      RW(WbicConfig, control_dt);
  py::class_<ContactDetectionConfig>(m, "ContactDetectionConfig")
      .def(py::init<>())
      RW(ContactDetectionConfig, enabled)
      RW(ContactDetectionConfig, touchdown_force)
      RW(ContactDetectionConfig, liftoff_force)
      RW(ContactDetectionConfig, activation_grace_time)
      RW(ContactDetectionConfig, stall_velocity_ratio)
      RW(ContactDetectionConfig, stall_time)
      RW(ContactDetectionConfig, min_stance_time)
      RW(ContactDetectionConfig, early_touchdown);
  py::class_<SafetyConfig>(m, "SafetyConfig")
      .def(py::init<>())
      RW(SafetyConfig, max_tilt) RW(SafetyConfig, hold_time)
      RW(SafetyConfig, damping_kd);
  py::class_<CoreConfig>(m, "CoreConfig")
      .def(py::init<>())
      RW(CoreConfig, robot) RW(CoreConfig, wbic) RW(CoreConfig, contact)
      RW(CoreConfig, safety) RW(CoreConfig, fade_time);
  py::class_<GaitConfig>(m, "GaitConfig")
      .def(py::init<>())
      RW(GaitConfig, cycle_time) RW(GaitConfig, duty_factor)
      RW(GaitConfig, phase_offsets);
  py::class_<SrbdMpcConfig>(m, "SrbdMpcConfig")
      .def(py::init<>())
      RW(SrbdMpcConfig, horizon) RW(SrbdMpcConfig, dt) RW(SrbdMpcConfig, mu)
      RW(SrbdMpcConfig, fz_max) RW(SrbdMpcConfig, state_weights)
      RW(SrbdMpcConfig, force_weight);
  py::class_<ResidualLimits>(m, "ResidualLimits")
      .def(py::init<>())
      RW(ResidualLimits, foothold) RW(ResidualLimits, body_height)
      RW(ResidualLimits, orientation) RW(ResidualLimits, step_height)
      RW(ResidualLimits, lin_acc) RW(ResidualLimits, ang_acc)
      RW(ResidualLimits, touchdown_height) RW(ResidualLimits, gait_rate);
  py::class_<LocomotionConfig>(m, "LocomotionConfig")
      .def(py::init<>())
      RW(LocomotionConfig, gait) RW(LocomotionConfig, step_height)
      RW(LocomotionConfig, use_mpc) RW(LocomotionConfig, mpc)
      RW(LocomotionConfig, foothold_feedback_gain)
      RW(LocomotionConfig, max_foothold_offset) RW(LocomotionConfig, max_vx)
      RW(LocomotionConfig, max_vy) RW(LocomotionConfig, max_wz)
      RW(LocomotionConfig, max_lin_acc) RW(LocomotionConfig, max_yaw_acc)
      RW(LocomotionConfig, active_threshold) RW(LocomotionConfig, stop_delay)
      RW(LocomotionConfig, always_walk)
      RW(LocomotionConfig, push_recovery_velocity)
      RW(LocomotionConfig, body_height_offset)
      RW(LocomotionConfig, residual_limits)
      RW(LocomotionConfig, min_step_height) RW(LocomotionConfig, output_dt)
      RW(LocomotionConfig, output_horizon);
  py::class_<ResidualPolicyConfig>(m, "ResidualPolicyConfig")
      .def(py::init<>())
      RW(ResidualPolicyConfig, lin_vel_scale)
      RW(ResidualPolicyConfig, ang_vel_scale)
      RW(ResidualPolicyConfig, joint_vel_scale)
      RW(ResidualPolicyConfig, action_clip)
      RW(ResidualPolicyConfig, residual_scale);
#undef RW

  py::class_<BatchedLocomotion>(m, "BatchedLocomotion")
      .def(py::init<const std::string &, const CoreConfig &,
                    const LocomotionConfig &, const ResidualPolicyConfig &,
                    int, int>(),
           py::arg("urdf"), py::arg("core_config"), py::arg("loco_config"),
           py::arg("policy_config"), py::arg("num_envs"),
           py::arg("num_threads") = 0)
      .def_property_readonly("num_envs", &BatchedLocomotion::numEnvs)
      .def_property_readonly("nq", &BatchedLocomotion::nq)
      .def_property_readonly("nv", &BatchedLocomotion::nv)
      .def_property_readonly("nj", &BatchedLocomotion::nj)
      .def_property_readonly("nf", &BatchedLocomotion::nf)
      .def_property_readonly("observation_size",
                             &BatchedLocomotion::observationSize)
      .def_property_readonly("action_size", &BatchedLocomotion::actionSize)
      .def_property_readonly(
          "joint_names",
          [](const BatchedLocomotion &b) { return b.robot().config().joint_names; })
      .def_property_readonly(
          "foot_frames",
          [](const BatchedLocomotion &b) { return b.robot().config().foot_frames; })
      .def_property_readonly(
          "pinocchio_joint_names",
          [](const BatchedLocomotion &b) {
            // actuated joints in q order (skips universe and the free flyer)
            const auto &m = b.robot().model();
            std::vector<std::pair<int, std::string>> j;
            for (int i = 0; i < b.nj(); ++i)
              j.emplace_back(b.robot().jointQIdx(i),
                             b.robot().config().joint_names[i]);
            std::sort(j.begin(), j.end());
            std::vector<std::string> out;
            for (auto &p : j) out.push_back(p.second);
            (void)m;
            return out;
          })
      .def_property_readonly(
          "config_to_q_index",
          [](const BatchedLocomotion &b) {
            std::vector<int> idx;
            for (int i = 0; i < b.nj(); ++i) idx.push_back(b.robot().jointQIdx(i));
            return idx;
          })
      .def_property_readonly(
          "effort_limits",
          [](const BatchedLocomotion &b) { return b.robot().effortLimits(); })
      .def_property_readonly(
          "nominal_height",
          [](const BatchedLocomotion &b) { return b.robot().nominalHeight(); })
      .def_property_readonly(
          "total_mass",
          [](const BatchedLocomotion &b) { return b.robot().totalMass(); })
      .def(
          "stand_configuration",
          [](const BatchedLocomotion &b, double x, double y, double yaw,
             double ground_z) {
            return b.robot()
                .standTarget(Eigen::Vector3d(x, y, 0.0), yaw, ground_z)
                .q;
          },
          py::arg("x") = 0.0, py::arg("y") = 0.0, py::arg("yaw") = 0.0,
          py::arg("ground_z") = 0.0,
          "Standing configuration q (feet on the ground at ground_z)")
      .def("reset", &BatchedLocomotion::reset, py::arg("env_ids"), py::arg("q"),
           py::arg("v"))
      .def("set_commands", &BatchedLocomotion::setCommands)
      .def("observe", &BatchedLocomotion::observe)
      .def("plan", &BatchedLocomotion::plan, py::arg("actions"))
      .def("control", &BatchedLocomotion::control, py::arg("time"),
           py::arg("q"), py::arg("v"), py::arg("tau_meas"))
      .def("planned_contacts", &BatchedLocomotion::plannedContacts)
      .def("detected_contacts", &BatchedLocomotion::detectedContacts)
      .def("feet_positions", &BatchedLocomotion::feetPositions)
      .def("target_feet_positions", &BatchedLocomotion::targetFeetPositions)
      .def("target_base_pose", &BatchedLocomotion::targetBasePose)
      .def("wbc_ok", &BatchedLocomotion::wbcOk)
      .def("reference_mode", &BatchedLocomotion::referenceMode)
      .def("walking", &BatchedLocomotion::walking)
      .def("errors", &BatchedLocomotion::errors)
      .def("set_residual_scale", &BatchedLocomotion::setResidualScale);

  py::class_<PySim>(m, "ContactSim")
      .def(py::init<const std::string &, const RobotConfig &>())
      .def("reset", &PySim::reset)
      .def("step", &PySim::step)
      .def("push", &PySim::push)
      .def("set_armature", &PySim::setArmature, py::arg("inertia"),
           "Reflected motor inertia of every joint [kg m^2], 0 by default")
      .def("set_step", &PySim::setStep, py::arg("x"), py::arg("height"),
           "Raises the ground by height [m] from world x on")
      .def_property_readonly("q", &PySim::q)
      .def_property_readonly("v", &PySim::v)
      .def_property_readonly("tau", &PySim::tau)
      .def_property_readonly("contacts", &PySim::contacts);
}
