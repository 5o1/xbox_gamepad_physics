"""Derive the a5 pre-step hook patch, applied after a3 SAPIEN.patch and the a4 flag patch.

a5 = a4 plus a generic per-step callback hook and a step counter on PhysxSystem,
both inert by default:
- `register_pre_step_callback(callable) -> handle` / `unregister_pre_step_callback(handle)`:
  callbacks run in registration order at the start of every CPU `step()` and GPU
  `step_start()`, before PhysX simulates. With none registered, the cost is one
  empty-vector branch in C++ and no Python transition.
- `register_pre_step_band_callback(articulation, lower, upper, callable) -> handle` and
  `set_pre_step_bands(handle, lower, upper)`: a band-gated variant (CPU PhysX). Before
  the step, C++ compares the articulation's joint positions with the bands and calls
  back only when some position is <= lower or >= upper, so steps inside the bands
  cost no Python transition. Bands may be updated from inside a callback.
- `step_count` / `get_step_count()`: completed CPU steps or started GPU steps.

Run on the build host:

    python3 make_a5_patch.py --tree A4_TREE --output OUT

`A4_TREE` is a git tree of the touched SAPIEN files with a3 SAPIEN.patch and the a4
flag patch applied and committed. The script edits copies, then writes the
canonical `git diff` as `OUT/sapien-a5-hook.patch`.
"""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess

EDITS = {
    "include/sapien/physx/physx_system.h": [
        ("#include <set>\n", "#include <Eigen/Core>\n#include <functional>\n#include <set>\n#include <utility>\n#include <vector>\n"),
        ("  bool getEnableExternalForcesEveryIteration() const;\n",
         "  bool getEnableExternalForcesEveryIteration() const;\n\n"
         "  // Pre-step callbacks run in registration order at the start of every CPU step()\n"
         "  // and GPU stepStart(), before PhysX simulates. With none registered the cost is\n"
         "  // one empty-vector branch. Adding or removing during the callbacks throws.\n"
         "  int addPreStepCallback(std::function<void()> callback);\n"
         "  // Band-gated variant (CPU only): the callback runs only when some joint position of\n"
         "  // the articulation is <= lower or >= upper. Bands may change inside callbacks.\n"
         "  int addPreStepBandCallback(std::shared_ptr<PhysxArticulation> articulation,\n"
         "                             Eigen::VectorXf lower, Eigen::VectorXf upper,\n"
         "                             std::function<void()> callback);\n"
         "  void setPreStepBands(int id, Eigen::VectorXf lower, Eigen::VectorXf upper);\n"
         "  void removePreStepCallback(int id);\n"
         "  uint64_t getStepCount() const { return mStepCount; }\n"),
        ("  float mTimestep{0.01f};\n\n  ::physx::PxDefaultCpuDispatcher *mPxCPUDispatcher;\n",
         "  float mTimestep{0.01f};\n\n"
         "  void runPreStepCallbacks() {\n"
         "    if (mPreStepCallbacks.empty()) {\n"
         "      return;\n"
         "    }\n"
         "    runPreStepCallbacksSlow();\n"
         "  }\n"
         "  void runPreStepCallbacksSlow();\n"
         "  struct PreStepCallback {\n"
         "    int id;\n"
         "    std::function<void()> callback;\n"
         "    std::shared_ptr<PhysxArticulation> articulation; // null: unconditional\n"
         "    Eigen::VectorXf lower;\n"
         "    Eigen::VectorXf upper;\n"
         "  };\n"
         "  std::vector<PreStepCallback> mPreStepCallbacks;\n"
         "  int mNextPreStepCallbackId{1};\n"
         "  bool mRunningPreStepCallbacks{false};\n"
         "  uint64_t mStepCount{0};\n\n"
         "  ::physx::PxDefaultCpuDispatcher *mPxCPUDispatcher;\n"),
    ],
    "src/physx/physx_system.cpp": [
        ("bool PhysxSystem::getEnableExternalForcesEveryIteration() const {\n"
         "  return mPxScene->getFlags().isSet(PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS);\n"
         "}\n",
         "bool PhysxSystem::getEnableExternalForcesEveryIteration() const {\n"
         "  return mPxScene->getFlags().isSet(PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS);\n"
         "}\n\n"
         "int PhysxSystem::addPreStepCallback(std::function<void()> callback) {\n"
         "  if (!callback) {\n"
         "    throw std::invalid_argument(\"pre-step callback must be callable\");\n"
         "  }\n"
         "  if (mRunningPreStepCallbacks) {\n"
         "    throw std::runtime_error(\"cannot add a pre-step callback while callbacks run\");\n"
         "  }\n"
         "  int id = mNextPreStepCallbackId++;\n"
         "  mPreStepCallbacks.push_back({id, std::move(callback), nullptr, {}, {}});\n"
         "  return id;\n"
         "}\n\n"
         "int PhysxSystem::addPreStepBandCallback(std::shared_ptr<PhysxArticulation> articulation,\n"
         "                                        Eigen::VectorXf lower, Eigen::VectorXf upper,\n"
         "                                        std::function<void()> callback) {\n"
         "  if (!callback || !articulation) {\n"
         "    throw std::invalid_argument(\"band callback needs an articulation and a callable\");\n"
         "  }\n"
         "  if (dynamic_cast<PhysxSystemGpu *>(this)) {\n"
         "    throw std::runtime_error(\"band callbacks require a CPU PhysX system\");\n"
         "  }\n"
         "  if (mRunningPreStepCallbacks) {\n"
         "    throw std::runtime_error(\"cannot add a pre-step callback while callbacks run\");\n"
         "  }\n"
         "  uint32_t dof = articulation->getDof();\n"
         "  if (lower.size() != dof || upper.size() != dof) {\n"
         "    throw std::invalid_argument(\"band size must equal the articulation dof\");\n"
         "  }\n"
         "  int id = mNextPreStepCallbackId++;\n"
         "  mPreStepCallbacks.push_back(\n"
         "      {id, std::move(callback), std::move(articulation), std::move(lower), std::move(upper)});\n"
         "  return id;\n"
         "}\n\n"
         "void PhysxSystem::setPreStepBands(int id, Eigen::VectorXf lower, Eigen::VectorXf upper) {\n"
         "  for (auto &entry : mPreStepCallbacks) {\n"
         "    if (entry.id == id) {\n"
         "      if (!entry.articulation) {\n"
         "        throw std::invalid_argument(\"handle is not a band callback\");\n"
         "      }\n"
         "      if (lower.size() != entry.lower.size() || upper.size() != entry.upper.size()) {\n"
         "        throw std::invalid_argument(\"band size must equal the articulation dof\");\n"
         "      }\n"
         "      entry.lower = std::move(lower);\n"
         "      entry.upper = std::move(upper);\n"
         "      return;\n"
         "    }\n"
         "  }\n"
         "  throw std::invalid_argument(\"unknown pre-step callback handle\");\n"
         "}\n\n"
         "void PhysxSystem::removePreStepCallback(int id) {\n"
         "  if (mRunningPreStepCallbacks) {\n"
         "    throw std::runtime_error(\"cannot remove a pre-step callback while callbacks run\");\n"
         "  }\n"
         "  for (auto it = mPreStepCallbacks.begin(); it != mPreStepCallbacks.end(); ++it) {\n"
         "    if (it->id == id) {\n"
         "      mPreStepCallbacks.erase(it);\n"
         "      return;\n"
         "    }\n"
         "  }\n"
         "  throw std::invalid_argument(\"unknown pre-step callback handle\");\n"
         "}\n\n"
         "void PhysxSystem::runPreStepCallbacksSlow() {\n"
         "  mRunningPreStepCallbacks = true;\n"
         "  try {\n"
         "    for (auto &entry : mPreStepCallbacks) {\n"
         "      if (entry.articulation) {\n"
         "        Eigen::VectorXf q = entry.articulation->getQpos();\n"
         "        if (q.size() != entry.lower.size()) {\n"
         "          throw std::runtime_error(\"band size no longer matches the articulation dof\");\n"
         "        }\n"
         "        bool outside = false;\n"
         "        for (Eigen::Index i = 0; i < q.size(); ++i) {\n"
         "          if (q[i] <= entry.lower[i] || q[i] >= entry.upper[i]) {\n"
         "            outside = true;\n"
         "            break;\n"
         "          }\n"
         "        }\n"
         "        if (!outside) {\n"
         "          continue;\n"
         "        }\n"
         "      }\n"
         "      entry.callback();\n"
         "    }\n"
         "  } catch (...) {\n"
         "    mRunningPreStepCallbacks = false;\n"
         "    throw;\n"
         "  }\n"
         "  mRunningPreStepCallbacks = false;\n"
         "}\n"),
        ("void PhysxSystemCpu::step() {\n  mPxScene->simulate(mTimestep);\n  mPxScene->fetchResults(true);\n",
         "void PhysxSystemCpu::step() {\n  runPreStepCallbacks();\n  mPxScene->simulate(mTimestep);\n"
         "  mPxScene->fetchResults(true);\n  ++mStepCount;\n"),
        ("void PhysxSystemGpu::stepStart() {\n  checkGpuIdle();\n  mContactUpToDate = false;\n  ++mTotalSteps;\n"
         "  mPxScene->simulate(mTimestep);\n",
         "void PhysxSystemGpu::stepStart() {\n  checkGpuIdle();\n  runPreStepCallbacks();\n"
         "  mContactUpToDate = false;\n  ++mTotalSteps;\n  mPxScene->simulate(mTimestep);\n  ++mStepCount;\n"),
    ],
    "python/pybind/physx.cpp": [
        ("           \"Read the creation-time external-force flag from PxScene::getFlags().\")\n",
         "           \"Read the creation-time external-force flag from PxScene::getFlags().\")\n"
         "      .def(\n"
         "          \"register_pre_step_callback\",\n"
         "          [](PhysxSystem &system, py::function callback) {\n"
         "            // Hold and release the Python callable only with the GIL.\n"
         "            auto holder = std::shared_ptr<py::function>(\n"
         "                new py::function(std::move(callback)), [](py::function *f) {\n"
         "                  py::gil_scoped_acquire gil;\n"
         "                  delete f;\n"
         "                });\n"
         "            return system.addPreStepCallback([holder]() {\n"
         "              py::gil_scoped_acquire gil;\n"
         "              (*holder)();\n"
         "            });\n"
         "          },\n"
         "          py::arg(\"callback\"),\n"
         "          \"Call callback() at the start of every step (CPU step, GPU step_start) before \"\n"
         "          \"PhysX simulates, in registration order; returns a handle. An exception \"\n"
         "          \"propagates out of step before simulation.\")\n"
         "      .def(\n"
         "          \"register_pre_step_band_callback\",\n"
         "          [](PhysxSystem &system, std::shared_ptr<PhysxArticulation> articulation,\n"
         "             Eigen::VectorXf lower, Eigen::VectorXf upper, py::function callback) {\n"
         "            auto holder = std::shared_ptr<py::function>(\n"
         "                new py::function(std::move(callback)), [](py::function *f) {\n"
         "                  py::gil_scoped_acquire gil;\n"
         "                  delete f;\n"
         "                });\n"
         "            return system.addPreStepBandCallback(\n"
         "                std::move(articulation), std::move(lower), std::move(upper), [holder]() {\n"
         "                  py::gil_scoped_acquire gil;\n"
         "                  (*holder)();\n"
         "                });\n"
         "          },\n"
         "          py::arg(\"articulation\"), py::arg(\"lower\"), py::arg(\"upper\"), py::arg(\"callback\"),\n"
         "          \"CPU only. Before each step, call callback() only if some joint position of \"\n"
         "          \"articulation is <= lower or >= upper (arrays of length dof); returns a handle \"\n"
         "          \"shared with register_pre_step_callback.\")\n"
         "      .def(\"set_pre_step_bands\", &PhysxSystem::setPreStepBands, py::arg(\"handle\"),\n"
         "           py::arg(\"lower\"), py::arg(\"upper\"),\n"
         "           \"Replace a band callback's bands; allowed inside callbacks.\")\n"
         "      .def(\"unregister_pre_step_callback\", &PhysxSystem::removePreStepCallback,\n"
         "           py::arg(\"handle\"))\n"
         "      .def_property_readonly(\"step_count\", &PhysxSystem::getStepCount)\n"
         "      .def(\"get_step_count\", &PhysxSystem::getStepCount,\n"
         "           \"Completed CPU step() calls or started GPU step_start() calls.\")\n"),
    ],
    "python/py_package/pysapien/physx.pyi": [
        ("class PhysxSystem(sapien.pysapien.System):\n    def get_enable_external_forces_every_iteration(self) -> bool:\n        ...\n",
         "class PhysxSystem(sapien.pysapien.System):\n    def get_enable_external_forces_every_iteration(self) -> bool:\n        ...\n"
         "    def get_step_count(self) -> int:\n        ...\n"
         "    def register_pre_step_band_callback(self, articulation: PhysxArticulation, lower: numpy.ndarray, upper: numpy.ndarray, callback: typing.Callable[[], None]) -> int:\n        ...\n"
         "    def register_pre_step_callback(self, callback: typing.Callable[[], None]) -> int:\n        ...\n"
         "    def set_pre_step_bands(self, handle: int, lower: numpy.ndarray, upper: numpy.ndarray) -> None:\n        ...\n"
         "    def unregister_pre_step_callback(self, handle: int) -> None:\n        ...\n"
         "    @property\n    def step_count(self) -> int:\n        ...\n"),
    ],
    "setup.py": [('version = "3.0.3+concon.physx5.6.1.a4"', 'version = "3.0.3+concon.physx5.6.1.a5"')],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    tree = args.output / "scratch"
    shutil.copytree(args.tree, tree)
    git = ["git", "-C", str(tree), "-c", "user.name=a5", "-c", "user.email=a5@localhost"]
    assert not subprocess.check_output([*git, "status", "--porcelain"], text=True).strip(), "a4 tree must be committed"
    for path, edits in EDITS.items():
        file = tree / path
        text = file.read_text()
        for old, new in edits:
            assert text.count(old) == 1, (path, old[:60])
            text = text.replace(old, new)
        file.write_text(text)
    subprocess.run([*git, "diff", "--check"], check=True)
    patch = subprocess.check_output([*git, "diff", "--no-color", "--full-index"])
    assert b"cfm" not in patch.lower()
    (args.output / "sapien-a5-hook.patch").write_bytes(patch)
    print(hashlib.sha256(patch).hexdigest(), len(patch))


if __name__ == "__main__":
    main()
