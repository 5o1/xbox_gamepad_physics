// Checkout-only diagnostic extension, exact PhysX 5.6.1 headers. No engine patch.
#include "../adapter/source_review/solver_readback.cpp"
#include "PxScene.h"
#include "PxArticulationReducedCoordinate.h"

extern "C" unsigned rc_scene_flags(std::uintptr_t address, int enable) {
  using namespace physx;
  auto *link = static_cast<PxArticulationLink *>(reinterpret_cast<PxActor *>(address));
  auto *scene = link->getScene();
  if (enable >= 0)
    scene->setFlag(PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS, enable != 0);
  return unsigned(scene->getFlags());
}

extern "C" double rc_mass(std::uintptr_t address) {
  using namespace physx;
  auto *link = static_cast<PxArticulationLink *>(reinterpret_cast<PxActor *>(address));
  auto &art = link->getArticulation();
  auto *cache = art.createCache();
  art.commonInit();
  art.computeMassMatrix(*cache);
  double mass = cache->massMatrix[0]; // fixed base, exactly one DOF
  // Cache release is an out-of-line, hidden SDK symbol in this wheel. This
  // diagnostic is called once in the short-lived D-pad process; retain the
  // cache until process exit instead of binding a private allocator.
  return mass;
}
