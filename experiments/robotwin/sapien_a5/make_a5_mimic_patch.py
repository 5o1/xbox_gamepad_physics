"""Derive the a5 rev3 native mimic-joint patch, applied after sapien-a5-hook.patch.

Owner decision (2026-11-30): "并入 a5，推迟发布" (fold into a5, delay publication). It binds
PhysX 5.6.1's existing articulation mimic joints, which SAPIEN 3.0.3 does not expose:

- ``PhysxArticulation.create_mimic_joint(joint_a, axis_a, joint_b, axis_b, gear_ratio, offset,
  natural_frequency=0, damping_ratio=0) -> int`` wraps
  ``PxArticulationReducedCoordinate::createMimicJoint``. PhysX enforces
  ``qA + gear_ratio * qB + offset = 0``; it is a hard constraint when ``natural_frequency`` or
  ``damping_ratio`` is <= 0. Axes are "auto" (prismatic -> x, revolute -> twist), "twist",
  "swing1", "swing2", "x", "y" or "z".
- ``remove_mimic_joint(handle)`` releases it; ``get_mimic_joints()`` / ``mimic_joints`` read back
  every mimic joint created through this API, with the parameters read from PhysX.
- PhysX allows creating and releasing mimic joints only while the articulation is outside a
  scene. As ``create_fixed_tendon`` already does, the binding removes the articulation from its
  PhysX scene for the call and adds it back.
- ``URDFLoader.native_mimic_joints`` (default False) and ``ArticulationBuilder.native_mimic_joints``:
  when True, each URDF ``<mimic>`` becomes one native mimic joint with A = the mimicking joint
  (follower), B = the mimicked joint (leader), gear_ratio = -multiplier and
  offset = -URDF offset, so that q_follower = multiplier * q_leader + offset. When False (the
  default) the existing fixed-tendon code runs unchanged.

Run on a clean, committed tree that already has a3 SAPIEN.patch, the a4 flag patch and the a5
hook patch applied:

    python3 make_a5_mimic_patch.py --tree A5_TREE --output sapien-a5-mimic.patch

The tree is edited in place and the canonical ``git diff --full-index`` is written to OUTPUT.
"""
import argparse
import hashlib
from pathlib import Path
import subprocess

HEADER_DECL = '''  void createFixedTendon(std::vector<std::shared_ptr<PhysxArticulationLinkComponent>> const &chain,
                         std::vector<float> const &coefficients,
                         std::vector<float> const &recipCoefficients, float restLength,
                         float offset, float stiffness, float damping, float low, float high,
                         float limitStiffness);
'''

EDITS = {
    "include/sapien/physx/articulation.h": [
        ("#include <memory>\n#include <vector>\n", "#include <memory>\n#include <string>\n#include <vector>\n"),
        (HEADER_DECL, HEADER_DECL + '''
  struct MimicJointInfo {
    int handle;
    std::string jointA;
    std::string axisA;
    std::string jointB;
    std::string axisB;
    float gearRatio;
    float offset;
    float naturalFrequency;
    float dampingRatio;
  };

  // Native PhysX mimic joint enforcing qA + gearRatio * qB + offset = 0; a hard constraint
  // when naturalFrequency or dampingRatio is <= 0. Axis: "auto", "twist", "swing1",
  // "swing2", "x", "y" or "z". Like fixed tendons, the articulation is taken out of its
  // PhysX scene for the call.
  int createMimicJoint(std::shared_ptr<PhysxArticulationJoint> jointA, std::string const &axisA,
                       std::shared_ptr<PhysxArticulationJoint> jointB, std::string const &axisB,
                       float gearRatio, float offset, float naturalFrequency, float dampingRatio);
  void removeMimicJoint(int handle);
  std::vector<MimicJointInfo> getMimicJoints() const;
'''),
        ("  uint32_t mLinksAddedToScene{};\n", '''  uint32_t mLinksAddedToScene{};

  std::vector<std::pair<int, ::physx::PxArticulationMimicJoint *>> mMimicJoints;
  int mNextMimicJointHandle{1};
'''),
    ],
    "src/physx/articulation.cpp": [
        ("PhysxArticulation::~PhysxArticulation() {", '''// PhysxArticulationJoint::getPxJoint() is private; the joint's PhysX object is the inbound
// joint of its child link (as create_fixed_tendon uses it). Null for the root.
static PxArticulationJointReducedCoordinate *pxJointOf(PhysxArticulationJoint const &joint) {
  auto link = joint.getChildLink();
  return link ? link->getPxActor()->getInboundJoint() : nullptr;
}

static PxArticulationAxis::Enum mimicAxis(PhysxArticulationJoint const &joint,
                                          std::string const &axis) {
  if (axis == "auto") {
    switch (joint.getType()) {
    case PxArticulationJointType::ePRISMATIC:
      return PxArticulationAxis::eX;
    case PxArticulationJointType::eREVOLUTE:
    case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
      return PxArticulationAxis::eTWIST;
    default:
      throw std::runtime_error(
          "failed to create mimic joint: axis \\"auto\\" requires a prismatic or revolute joint");
    }
  }
  if (axis == "twist") {
    return PxArticulationAxis::eTWIST;
  }
  if (axis == "swing1") {
    return PxArticulationAxis::eSWING1;
  }
  if (axis == "swing2") {
    return PxArticulationAxis::eSWING2;
  }
  if (axis == "x") {
    return PxArticulationAxis::eX;
  }
  if (axis == "y") {
    return PxArticulationAxis::eY;
  }
  if (axis == "z") {
    return PxArticulationAxis::eZ;
  }
  throw std::runtime_error("failed to create mimic joint: unknown axis \\"" + axis + "\\"");
}

static std::string mimicAxisName(PxArticulationAxis::Enum axis) {
  switch (axis) {
  case PxArticulationAxis::eTWIST:
    return "twist";
  case PxArticulationAxis::eSWING1:
    return "swing1";
  case PxArticulationAxis::eSWING2:
    return "swing2";
  case PxArticulationAxis::eX:
    return "x";
  case PxArticulationAxis::eY:
    return "y";
  case PxArticulationAxis::eZ:
    return "z";
  default:
    return "unknown";
  }
}

int PhysxArticulation::createMimicJoint(std::shared_ptr<PhysxArticulationJoint> jointA,
                                        std::string const &axisA,
                                        std::shared_ptr<PhysxArticulationJoint> jointB,
                                        std::string const &axisB, float gearRatio, float offset,
                                        float naturalFrequency, float dampingRatio) {
  if (!jointA || !jointB) {
    throw std::runtime_error("failed to create mimic joint: both joints are required");
  }
  for (auto const &joint : {jointA, jointB}) {
    if (!joint->getChildLink() || joint->getChildLink()->getArticulation().get() != this) {
      throw std::runtime_error(
          "failed to create mimic joint: the joint does not belong to this articulation");
    }
    if (!pxJointOf(*joint)) {
      throw std::runtime_error("failed to create mimic joint: the root link has no joint");
    }
  }
  auto a = mimicAxis(*jointA, axisA);
  auto b = mimicAxis(*jointB, axisB);
  if (jointA == jointB && a == b) {
    throw std::runtime_error("failed to create mimic joint: joint_a and joint_b are the same axis");
  }
  for (auto const &[joint, axis] : {std::pair{jointA, a}, std::pair{jointB, b}}) {
    if (pxJointOf(*joint)->getMotion(axis) == PxArticulationMotion::eLOCKED) {
      throw std::runtime_error("failed to create mimic joint: the axis of joint \\"" +
                               joint->getName() + "\\" is locked");
    }
  }

  PxScene *scene = mPxArticulation->getScene();
  if (scene) {
    scene->removeArticulation(*mPxArticulation);
  }
  auto mimic = mPxArticulation->createMimicJoint(*pxJointOf(*jointA), a, *pxJointOf(*jointB), b,
                                                 gearRatio, offset, naturalFrequency,
                                                 dampingRatio);
  if (scene) {
    scene->addArticulation(*mPxArticulation);
  }
  if (!mimic) {
    throw std::runtime_error("failed to create mimic joint: PhysX rejected the joint pair");
  }
  int handle = mNextMimicJointHandle++;
  mMimicJoints.push_back({handle, mimic});
  return handle;
}

void PhysxArticulation::removeMimicJoint(int handle) {
  for (auto it = mMimicJoints.begin(); it != mMimicJoints.end(); ++it) {
    if (it->first == handle) {
      PxScene *scene = mPxArticulation->getScene();
      if (scene) {
        scene->removeArticulation(*mPxArticulation);
      }
      it->second->release();
      if (scene) {
        scene->addArticulation(*mPxArticulation);
      }
      mMimicJoints.erase(it);
      return;
    }
  }
  throw std::runtime_error("unknown mimic joint handle");
}

std::vector<PhysxArticulation::MimicJointInfo> PhysxArticulation::getMimicJoints() const {
  auto joints = getJoints();
  auto nameOf = [&](PxArticulationJointReducedCoordinate const &pxJoint) {
    for (auto const &joint : joints) {
      if (pxJointOf(*joint) == &pxJoint) {
        return joint->getName();
      }
    }
    return std::string();
  };
  std::vector<MimicJointInfo> result;
  for (auto const &[handle, mimic] : mMimicJoints) {
    result.push_back({handle, nameOf(mimic->getJointA()), mimicAxisName(mimic->getAxisA()),
                      nameOf(mimic->getJointB()), mimicAxisName(mimic->getAxisB()),
                      mimic->getGearRatio(), mimic->getOffset(), mimic->getNaturalFrequency(),
                      mimic->getDampingRatio()});
  }
  return result;
}

PhysxArticulation::~PhysxArticulation() {'''),
    ],
    "python/pybind/physx.cpp": [
        ('''           py::arg("low") = -PX_MAX_F32, py::arg("high") = PX_MAX_F32,
           py::arg("limit_stiffness") = 0)
''', '''           py::arg("low") = -PX_MAX_F32, py::arg("high") = PX_MAX_F32,
           py::arg("limit_stiffness") = 0)

      .def("create_mimic_joint", &PhysxArticulation::createMimicJoint, py::arg("joint_a"),
           py::arg("axis_a"), py::arg("joint_b"), py::arg("axis_b"), py::arg("gear_ratio"),
           py::arg("offset"), py::arg("natural_frequency") = 0.f, py::arg("damping_ratio") = 0.f,
           "Create a native PhysX mimic joint enforcing q_a + gear_ratio * q_b + offset = 0. "
           "It is a hard constraint when natural_frequency or damping_ratio is <= 0. Axes: "
           "\\"auto\\" (prismatic -> x, revolute -> twist), \\"twist\\", \\"swing1\\", \\"swing2\\", "
           "\\"x\\", \\"y\\" or \\"z\\". Returns a handle. The articulation is taken out of its "
           "PhysX scene for the call, as for fixed tendons.")
      .def("remove_mimic_joint", &PhysxArticulation::removeMimicJoint, py::arg("handle"),
           "Release a mimic joint created by create_mimic_joint.")
      .def(
          "get_mimic_joints",
          [](PhysxArticulation &a) {
            py::list out;
            for (auto const &m : a.getMimicJoints()) {
              py::dict d;
              d["handle"] = m.handle;
              d["joint_a"] = m.jointA;
              d["axis_a"] = m.axisA;
              d["joint_b"] = m.jointB;
              d["axis_b"] = m.axisB;
              d["gear_ratio"] = m.gearRatio;
              d["offset"] = m.offset;
              d["natural_frequency"] = m.naturalFrequency;
              d["damping_ratio"] = m.dampingRatio;
              out.append(d);
            }
            return out;
          },
          "Mimic joints created by create_mimic_joint, with parameters read back from PhysX.")
      .def_property_readonly("mimic_joints", [](PhysxArticulation &a) {
        py::list out;
        for (auto const &m : a.getMimicJoints()) {
          py::dict d;
          d["handle"] = m.handle;
          d["joint_a"] = m.jointA;
          d["axis_a"] = m.axisA;
          d["joint_b"] = m.jointB;
          d["axis_b"] = m.axisB;
          d["gear_ratio"] = m.gearRatio;
          d["offset"] = m.offset;
          d["natural_frequency"] = m.naturalFrequency;
          d["damping_ratio"] = m.dampingRatio;
          out.append(d);
        }
        return out;
      })
'''),
    ],
    "python/py_package/pysapien/physx.pyi": [
        ('''    def create_fixed_tendon(self, link_chain: list[PhysxArticulationLinkComponent], coefficients: list[float], recip_coefficients: list[float], rest_length: float = 0, offset: float = 0, stiffness: float = 0, damping: float = 0, low: float = -3.4028234663852886e+38, high: float = 3.4028234663852886e+38, limit_stiffness: float = 0) -> None:
        ...
''', '''    def create_fixed_tendon(self, link_chain: list[PhysxArticulationLinkComponent], coefficients: list[float], recip_coefficients: list[float], rest_length: float = 0, offset: float = 0, stiffness: float = 0, damping: float = 0, low: float = -3.4028234663852886e+38, high: float = 3.4028234663852886e+38, limit_stiffness: float = 0) -> None:
        ...
    def create_mimic_joint(self, joint_a: PhysxArticulationJoint, axis_a: str, joint_b: PhysxArticulationJoint, axis_b: str, gear_ratio: float, offset: float, natural_frequency: float = 0.0, damping_ratio: float = 0.0) -> int:
        """
        Create a native PhysX mimic joint enforcing q_a + gear_ratio * q_b + offset = 0.
        """
'''),
        ('''    def get_links(self) -> list[PhysxArticulationLinkComponent]:
        ...
    def get_name(self) -> str:
''', '''    def get_links(self) -> list[PhysxArticulationLinkComponent]:
        ...
    def get_mimic_joints(self) -> list[dict]:
        """
        Mimic joints created by create_mimic_joint, with parameters read back from PhysX.
        """
    def get_name(self) -> str:
'''),
        ('''    def get_solver_velocity_iterations(self) -> int:
        ...
    def set_name(self, name: str) -> None:
''', '''    def get_solver_velocity_iterations(self) -> int:
        ...
    def remove_mimic_joint(self, handle: int) -> None:
        """
        Release a mimic joint created by create_mimic_joint.
        """
    def set_name(self, name: str) -> None:
'''),
        ('''    @property
    def links(self) -> list[PhysxArticulationLinkComponent]:
        ...
''', '''    @property
    def links(self) -> list[PhysxArticulationLinkComponent]:
        ...
    @property
    def mimic_joints(self) -> list[dict]:
        ...
'''),
    ],
    "python/py_package/wrapper/articulation_builder.py": [
        ('''        self.link_builders: List[LinkBuilder] = []
        self.mimic_joint_records: List[MimicJointRecord] = []
''', '''        self.link_builders: List[LinkBuilder] = []
        self.mimic_joint_records: List[MimicJointRecord] = []
        # False (default): <mimic> records become fixed tendons as before. True: native
        # PhysX mimic joints (A = mimicking joint, B = mimicked joint, gear = -multiplier,
        # offset = -offset), so that q_joint = multiplier * q_mimic + offset.
        self.native_mimic_joints = False
'''),
        ('''        if build_mimic_joints:
            for mimic in self.mimic_joint_records:''', '''        if build_mimic_joints and self.native_mimic_joints:
            for mimic in self.mimic_joint_records:
                articulation.create_mimic_joint(
                    articulation.find_joint_by_name(mimic.joint),
                    "auto",
                    articulation.find_joint_by_name(mimic.mimic),
                    "auto",
                    -mimic.multiplier,
                    -mimic.offset,
                )
        elif build_mimic_joints:
            for mimic in self.mimic_joint_records:'''),
    ],
    "python/py_package/wrapper/urdf_loader.py": [
        ('''        self.collision_is_visual = False
        self.revolute_unwrapped = False
''', '''        self.collision_is_visual = False
        self.revolute_unwrapped = False
        # Build URDF <mimic> as native PhysX mimic joints instead of fixed tendons.
        self.native_mimic_joints = False
'''),
        ('''    def _parse_articulation(self, root, fix_base):
        builder = self.scene.create_articulation_builder()
''', '''    def _parse_articulation(self, root, fix_base):
        builder = self.scene.create_articulation_builder()
        builder.native_mimic_joints = self.native_mimic_joints
'''),
    ],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tree", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    git = ["git", "-C", str(args.tree)]
    assert not subprocess.check_output([*git, "status", "--porcelain"], text=True).strip(), "tree must be clean"
    for path, edits in EDITS.items():
        file = args.tree / path
        text = file.read_text()
        for old, new in edits:
            assert text.count(old) == 1, (path, old[:70], text.count(old))
            text = text.replace(old, new)
        file.write_text(text)
    subprocess.run([*git, "diff", "--check"], check=True)
    patch = subprocess.check_output([*git, "diff", "--no-color", "--full-index"])
    args.output.write_bytes(patch)
    print(hashlib.sha256(patch).hexdigest(), len(patch))


if __name__ == "__main__":
    main()
