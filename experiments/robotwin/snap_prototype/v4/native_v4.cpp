// Checkout-only diagnostic extension for protocol v4. Reuses rc/native.cpp unchanged and adds
// one read-only getter. No engine patch; compile with ../rc/build.py flags (see build_v4.py).
#include "../rc/native.cpp"

// Read-only: the public PxArticulationLink::getCfmScale(), valid before the first step (the
// solver-array readback slot 15 exists only after the articulation has been simulated). The
// l2dev1 wheel exposed the same value as PhysxArticulationLinkComponent.get_cfm_scale().
extern "C" int v4_get_cfm_scale(std::uintptr_t address, float *out) {
  using namespace physx;
  auto *api = static_cast<PxArticulationLink *>(reinterpret_cast<PxActor *>(address));
  *out = api->getCfmScale();
  return 1;
}
