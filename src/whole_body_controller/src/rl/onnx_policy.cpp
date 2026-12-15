#include "whole_body_controller/rl/onnx_policy.hpp"

#include <stdexcept>
#include <vector>

#ifdef WBC_HAVE_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace wbc {

#ifdef WBC_HAVE_ONNXRUNTIME

struct OnnxPolicy::Impl {
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "residual_policy"};
  std::unique_ptr<Ort::Session> session;
  Ort::MemoryInfo memory =
      Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::string input_name, output_name;
  int n_obs = 0, n_act = 0;
  std::vector<float> obs, act;
};

OnnxPolicy::OnnxPolicy() : impl_(std::make_unique<Impl>()) {}
OnnxPolicy::~OnnxPolicy() = default;
bool OnnxPolicy::available() { return true; }
bool OnnxPolicy::loaded() const { return impl_->session != nullptr; }

namespace {
int64_t lastDim(const std::vector<int64_t> &shape) {
  return shape.empty() ? -1 : shape.back();
}
}  // namespace

void OnnxPolicy::load(const std::string &path, int n_obs, int n_act) {
  auto &m = *impl_;
  m.session.reset();
  Ort::SessionOptions opt;
  opt.SetIntraOpNumThreads(1);
  opt.SetInterOpNumThreads(1);
  opt.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  try {
    auto session = std::make_unique<Ort::Session>(m.env, path.c_str(), opt);
    if (session->GetInputCount() != 1 || session->GetOutputCount() != 1) {
      throw std::runtime_error("expected one input and one output");
    }
    Ort::AllocatorWithDefaultOptions alloc;
    m.input_name = session->GetInputNameAllocated(0, alloc).get();
    m.output_name = session->GetOutputNameAllocated(0, alloc).get();
    const auto in_shape =
        session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    const auto out_shape =
        session->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (lastDim(in_shape) != n_obs || lastDim(out_shape) != n_act) {
      throw std::runtime_error(
          "policy shape mismatch: model has " + std::to_string(lastDim(in_shape)) +
          " inputs / " + std::to_string(lastDim(out_shape)) +
          " outputs, controller expects " + std::to_string(n_obs) + " / " +
          std::to_string(n_act) +
          " (different robot or observation layout?)");
    }
    m.session = std::move(session);
  } catch (const Ort::Exception &e) {
    throw std::runtime_error(std::string("ONNX Runtime: ") + e.what());
  }
  m.n_obs = n_obs;
  m.n_act = n_act;
  m.obs.assign(n_obs, 0.0f);
  m.act.assign(n_act, 0.0f);
}

bool OnnxPolicy::run(const float *obs, float *act) {
  auto &m = *impl_;
  if (!m.session) return false;
  std::copy(obs, obs + m.n_obs, m.obs.begin());
  const int64_t in_shape[2] = {1, m.n_obs};
  const int64_t out_shape[2] = {1, m.n_act};
  try {
    Ort::Value in = Ort::Value::CreateTensor<float>(m.memory, m.obs.data(),
                                                    m.obs.size(), in_shape, 2);
    Ort::Value out = Ort::Value::CreateTensor<float>(
        m.memory, m.act.data(), m.act.size(), out_shape, 2);
    const char *in_names[] = {m.input_name.c_str()};
    const char *out_names[] = {m.output_name.c_str()};
    m.session->Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, &out,
                   1);
  } catch (const Ort::Exception &) {
    return false;
  }
  std::copy(m.act.begin(), m.act.end(), act);
  return true;
}

#else  // no ONNX Runtime

struct OnnxPolicy::Impl {};
OnnxPolicy::OnnxPolicy() : impl_(std::make_unique<Impl>()) {}
OnnxPolicy::~OnnxPolicy() = default;
bool OnnxPolicy::available() { return false; }
bool OnnxPolicy::loaded() const { return false; }
void OnnxPolicy::load(const std::string &, int, int) {
  throw std::runtime_error(
      "whole_body_controller was built without ONNX Runtime; rebuild with "
      "ONNX Runtime installed (or -DONNXRUNTIME_ROOT=<dir>) to use rl.enabled");
}
bool OnnxPolicy::run(const float *, float *) { return false; }

#endif

}  // namespace wbc
