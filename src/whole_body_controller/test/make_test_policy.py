"""Writes test/data/test_policy.onnx: a fixed linear 'policy' used by
test_onnx_policy (actions = clip(W obs + b), W[k, k] = 0.5, b = 0.1).

python3 test/make_test_policy.py  (needs `pip install onnx numpy`)
"""
import os

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

N_OBS, N_ACT = 61, 12  # Go2: see ResidualPolicyIO
W = np.zeros((N_OBS, N_ACT), np.float32)
for k in range(N_ACT):
    W[k, k] = 0.5
B = np.full(N_ACT, 0.1, np.float32)

graph = helper.make_graph(
    [helper.make_node("MatMul", ["obs", "W"], ["y"]),
     helper.make_node("Add", ["y", "B"], ["actions"])],
    "test_policy",
    [helper.make_tensor_value_info("obs", TensorProto.FLOAT, [1, N_OBS])],
    [helper.make_tensor_value_info("actions", TensorProto.FLOAT, [1, N_ACT])],
    [numpy_helper.from_array(W, "W"), numpy_helper.from_array(B, "B")])
model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)])
model.ir_version = 8
onnx.checker.check_model(model)
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "test_policy.onnx")
onnx.save(model, out)
print("wrote", out)
