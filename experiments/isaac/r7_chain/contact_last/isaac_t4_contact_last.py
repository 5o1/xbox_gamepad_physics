"""Diagnostic only: Isaac T4 (tests.acceptance.isaac.stick_click) with physxScene:solveArticulationContactLast
and optional solver iteration overrides. Not an acceptance configuration.

Environment:
  XGP_CONTACT_LAST=0|1        Isaac Lab PhysxCfg.solve_articulation_contact_last
  XGP_GAMEPAD_ITERS=p,v       /World/Gamepad PhysxArticulationAPI iteration counts before sim.reset (default: authored)
  XGP_PROBE_ITERS=p,v         iteration counts of the probe body (v1 /World/Probe rigid body or v2 rig root)
  XGP_EXT_FORCES=0|1          Isaac Lab PhysxCfg.enable_external_forces_every_iteration (default: unchanged)
Writes <output>/contact_last_variant.json with the readback.
"""
import json
import os
import sys
from pathlib import Path

import isaaclab.app as app_module

OUTPUT = Path(sys.argv[sys.argv.index('--output') + 1])
CONTACT_LAST = os.environ.get('XGP_CONTACT_LAST', '0') == '1'
GAMEPAD_ITERS = os.environ.get('XGP_GAMEPAD_ITERS')
PROBE_ITERS = os.environ.get('XGP_PROBE_ITERS')
EXT_FORCES = os.environ.get('XGP_EXT_FORCES')
RECORD = {'contact_last_requested': CONTACT_LAST, 'gamepad_iterations_requested': GAMEPAD_ITERS,
          'probe_iterations_requested': PROBE_ITERS, 'external_forces_every_iteration_requested': EXT_FORCES}
_launcher_init = app_module.AppLauncher.__init__


def _counts(text):
    return [int(x) for x in text.split(',')]


def launcher_init(self, *args, **kwargs):
    _launcher_init(self, *args, **kwargs)
    import isaaclab.sim as sim_module
    context = sim_module.SimulationContext
    original_init, original_reset = context.__init__, context.reset

    def init(sim, cfg=None, *a, **k):
        if cfg is not None:
            cfg.physx.solve_articulation_contact_last = CONTACT_LAST
            if EXT_FORCES is not None:
                cfg.physx.enable_external_forces_every_iteration = EXT_FORCES == '1'
        original_init(sim, cfg, *a, **k)

    def reset(sim, *a, **k):
        import omni.usd
        from pxr import PhysxSchema
        stage = omni.usd.get_context().get_stage()
        if not RECORD.get('applied'):
            if GAMEPAD_ITERS:
                api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath('/World/Gamepad'))
                p, v = _counts(GAMEPAD_ITERS)
                api.GetSolverPositionIterationCountAttr().Set(p)
                api.GetSolverVelocityIterationCountAttr().Set(v)
            if PROBE_ITERS:
                p, v = _counts(PROBE_ITERS)
                for path in ('/World/Probe', '/World/ProbeRig'):
                    prim = stage.GetPrimAtPath(path)
                    if not prim.IsValid():
                        continue
                    if prim.HasAPI(PhysxSchema.PhysxArticulationAPI):
                        api = PhysxSchema.PhysxArticulationAPI(prim)
                    else:
                        api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                    api.CreateSolverPositionIterationCountAttr(p)
                    api.CreateSolverVelocityIterationCountAttr(v)
            RECORD['applied'] = True
        out = original_reset(sim, *a, **k)
        scene = stage.GetPrimAtPath(sim.cfg.physics_prim_path)
        attr = scene.GetAttribute('physxScene:solveArticulationContactLast')
        gamepad = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath('/World/Gamepad'))
        ext = scene.GetAttribute('physxScene:enableExternalForcesEveryIteration')
        RECORD['readback'] = {'solveArticulationContactLast': attr.Get() if attr else None,
                              'enableExternalForcesEveryIteration': ext.Get() if ext else None,
                              'cfg_external_forces_every_iteration': sim.cfg.physx.enable_external_forces_every_iteration,
                              'device': str(sim.device),
                              'gamepad_iterations': [gamepad.GetSolverPositionIterationCountAttr().Get(),
                                                     gamepad.GetSolverVelocityIterationCountAttr().Get()]}
        for path in ('/World/Probe', '/World/ProbeRig'):
            prim = stage.GetPrimAtPath(path)
            if prim.IsValid():
                api = PhysxSchema.PhysxArticulationAPI(prim) if prim.HasAPI(PhysxSchema.PhysxArticulationAPI) \
                    else PhysxSchema.PhysxRigidBodyAPI(prim)
                RECORD['readback']['probe_iterations'] = [api.GetSolverPositionIterationCountAttr().Get(),
                                                          api.GetSolverVelocityIterationCountAttr().Get()]
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / 'contact_last_variant.json').write_text(json.dumps(RECORD, indent=1) + '\n')
        return out

    context.__init__ = init
    context.reset = reset


app_module.AppLauncher.__init__ = launcher_init

if __name__ == '__main__':
    from tests.acceptance.isaac import stick_click
    stick_click.main()
