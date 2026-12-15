#pragma once
// Runs an exported residual policy (ONNX, one input [1, n_obs] and one
// output [1, n_act]) with ONNX Runtime on the CPU, single-threaded.
// Only available when the package was built with ONNX Runtime
// (WBC_HAVE_ONNXRUNTIME); otherwise load() throws.

#include <memory>
#include <string>

namespace wbc {

class OnnxPolicy {
public:
  OnnxPolicy();
  ~OnnxPolicy();
  OnnxPolicy(const OnnxPolicy &) = delete;
  OnnxPolicy &operator=(const OnnxPolicy &) = delete;

  static bool available();

  // Throws std::runtime_error if the file cannot be loaded or its input /
  // output shapes are not [1, n_obs] / [1, n_act].
  void load(const std::string &path, int n_obs, int n_act);
  bool loaded() const;

  // obs: n_obs values, act: n_act values. Returns false on an inference error.
  bool run(const float *obs, float *act);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc
