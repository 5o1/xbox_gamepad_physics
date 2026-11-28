// Read-only diagnostic: PhysX 5.6.1 5ca9f472105a90d70d957c243cb0ef36fe251a9f headers.
// Pass SAPIEN link._physx_pointer after scene.step(). No mutation and no shared-env build.
#include <cstdint>
#define private public
#include "NpArticulationLink.h"
#include "ScBodySim.h"
#include "ScArticulationSim.h"
// Diagnostic translation unit only: expose read-only solver arrays in the exact header.
// Access specifiers do not change layout; SDK files and runtime binaries remain untouched.
#include "DyFeatherstoneArticulation.h"
#undef private

namespace {
bool find_link(physx::Dy::ArticulationData &data, unsigned id, unsigned target,
               unsigned &ci, unsigned &li) {
  const auto &jd = data.getJointData(id);
  if (id == target) return true;
  ci += jd.nbDof;
  for (unsigned d = 0; d < jd.nbDof; ++d)
    if (jd.dofLimitMask & (1u << d)) ++li;
  const auto &link = data.getLink(id);
  for (unsigned c = 0; c < link.mNumChildren; ++c)
    if (find_link(data, link.mChildrenStartIndex + c, target, ci, li)) return true;
  return false;
}
}
extern "C" int bottom_solver_readback(std::uintptr_t address, float *out) {
  using namespace physx;
  auto *api = static_cast<PxArticulationLink *>(reinterpret_cast<PxActor *>(address));
  auto *link = static_cast<NpArticulationLink *>(api);
  auto *sim = static_cast<Sc::BodySim *>(link->getCore().Sc::ActorCore::getSim());
  if (!sim || !sim->getArticulation()) return -1;
  auto &data = sim->getArticulation()->getLowLevelArticulation()->getArticulationData();
  const unsigned id = api->getLinkIndex();
  unsigned ci=0, li=0;
  if (!find_link(data,0,id,ci,li)) return -2;
  const auto &jd = data.getJointData(id);
  if (jd.nbDof != 1 || ci >= data.mInternalConstraints.size()) return -3;
  const auto &c = data.mInternalConstraints[ci];
  out[0]=id; out[1]=ci; out[2]=li; out[3]=jd.jointOffset;
  out[4]=c.driveImpulse; out[5]=c.driveMaxImpulse;
  out[6]=c.response; out[7]=c.recipResponse;
  out[8]=data.getLink(id).cfm;
  out[9]=data.getLink(data.getLink(id).parent).cfm;
  out[10]=out[11]=0.f;
  if (jd.dofLimitMask & 1u) {
    if (li >= data.mInternalLimits.size()) return -4;
    const auto &lim = data.mInternalLimits[li];
    out[10]=lim.lowImpulse; out[11]=lim.highImpulse;
  }
  out[12]=data.getJointPositions()[jd.jointOffset];
  out[13]=data.getJointVelocities()[jd.jointOffset];
  out[14]=data.getJointNewVelocities()[jd.jointOffset];
  out[15]=data.getLink(id).bodyCore->cfmScale;
  return 1;
}

// Diagnostic-only, process-local override via official public virtual API.
// Caller must invoke outside scene.step(); does not change any asset/default.
extern "C" int bottom_set_cfm_scale(std::uintptr_t address, float scale) {
  using namespace physx;
  auto *api = static_cast<PxArticulationLink *>(reinterpret_cast<PxActor *>(address));
  api->setCfmScale(scale);
  return api->getCfmScale() == scale ? 1 : 0;
}
