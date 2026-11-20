"""Task R L1 experiments around the unchanged frozen v2 execution loop."""
import argparse
import gc
import hashlib
from pathlib import Path
import time

import numpy as np

from experiments.common.snap_prototype import protocol
from ..rc.full_v2 import V2Model, case_run
from ..rc.run import Native
from ..run_sapien import save_json


CANDIDATES = {
    'baseline': dict(compensate=False, zero_velocity=False),
    'l1a': dict(compensate=True, zero_velocity=False),
    'l1c': dict(compensate=False, zero_velocity=True),
    'l1a_l1c': dict(compensate=True, zero_velocity=True),
}


def touching(scene, button_link, presser):
    if presser is None:
        return False
    return any(bool(c.points) and
               ((c.bodies[0] is button_link and c.bodies[1] is presser) or
                (c.bodies[1] is button_link and c.bodies[0] is presser))
               for c in scene.get_contacts())


class ExperimentModel(V2Model):
    def __init__(self, btn, dt, candidate, urdf, adapter):
        self.candidate = candidate
        self.factors = CANDIDATES[candidate]
        policy = (10, 1) if dt == .001 else (64, 16)
        iterations = (policy[0], 0 if self.factors['zero_velocity'] else policy[1])
        super().__init__(btn, dt, 'main', urdf, adapter, iterations=iterations,
                         scene_options={'enable_external_forces_every_iteration': True})
        self.joint.set_drive_properties(0., 0., force_limit=self.force_limit, mode='force')
        self.scene.step()
        self.free_mass = adapter.mass(self.link)
        self.free_response = 1./self.free_mass
        self.art.set_qpos([0.])
        self.art.set_qvel([0.])
        self.art.set_qf([0.])
        self.gains = []
        self.step_times = []
        step = self.scene.step

        def timed_step():
            wall, cpu = time.perf_counter_ns(), time.process_time_ns()
            result = step()
            self.step_times.append((time.perf_counter_ns()-wall, time.process_time_ns()-cpu))
            return result

        self.scene.step = timed_step

    def set_drive(self, k, target):
        contact = touching(self.scene, self.link, self.probe) if self.factors['compensate'] else False
        h = self.dt/self.iterations[0]
        ar = h*(h*k+self.btn.damping)*self.free_response
        scale = 1./(1.-ar) if contact else 1.
        self.joint.set_drive_properties(scale*k, scale*self.btn.damping,
                                        force_limit=self.force_limit, mode='force')
        self.joint.set_drive_target(target)
        self.joint.set_drive_velocity_target(0.)
        self.gains.append((float(contact), scale, k, self.btn.damping,
                           float(self.joint.stiffness), float(self.joint.damping)))

    def metadata(self):
        result = super().metadata()
        gains = np.asarray(self.gains)
        timing = np.asarray(self.step_times)
        result.update(experiment_factors=self.factors,
                      external_force_flag_readback=bool(self.scene.physx_system.get_enable_external_forces_every_iteration()),
                      free_mass_matrix=[[self.free_mass]], free_inverse_mass_matrix=[[self.free_response]],
                      compensation_contact_steps=int(np.sum(gains[:, 0])),
                      compensation_scale_min=float(np.min(gains[:, 1])),
                      compensation_scale_max=float(np.max(gains[:, 1])),
                      compensation_rule='Previous-step contacts between button link and presser; s=1/(1-h*(h*k+c)*r) from nominal gains, else s=1.',
                      compensation_island_basis='Single dynamic gamepad articulation. Kinematic probe adds no count, including its preserved nominal velocity count.',
                      physics_wall_us_per_step=float(np.mean(timing[:, 0])/1000),
                      physics_cpu_us_per_step=float(np.mean(timing[:, 1])/1000),
                      physics_timed_steps=len(timing))
        return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--candidate', choices=CANDIDATES, required=True)
    p.add_argument('--buttons', nargs='+', choices=protocol.BUTTONS, default=protocol.BUTTONS)
    p.add_argument('--dt', nargs='+', type=float, choices=(.001, .004), default=(.001, .004))
    p.add_argument('--cases', nargs='+', choices=protocol.CASES+protocol.PROBE_CASES,
                   default=protocol.CASES+protocol.PROBE_CASES)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    adapter = Native(a.library)
    held = {}

    def factory(btn, dt, candidate, args, native):
        held['model'] = ExperimentModel(btn, dt, candidate, args.urdf, native)
        return held['model']

    rows = []
    for dt in a.dt:
        for name in a.buttons:
            for case in a.cases:
                row = case_run(a, adapter, a.candidate, name, dt, case, model_factory=factory)
                m = held.pop('model')
                extra = str(Path(row['raw_trace']).with_suffix(''))+'.controller.npz'
                np.savez_compressed(a.output/extra, gains=np.asarray(m.gains), timing_ns=np.asarray(m.step_times))
                row['controller_trace'] = extra
                row['gain_fields'] = ['previous_contact', 'scale', 'nominal_k', 'nominal_c', 'readback_k', 'readback_c']
                save_json(a.output/Path(row['raw_trace']).with_suffix('.json'), row)
                rows.append(row)
                save_json(a.output/f'{a.candidate}_index.json', rows)
                del m
                gc.collect()
    sources = {str(f): hashlib.sha256(f.read_bytes()).hexdigest()
               for top in ('experiments/common/snap_prototype', 'experiments/robotwin/snap_prototype')
               for f in Path(top).rglob('*') if f.is_file() and f.suffix in ('.py', '.json', '.cpp')}
    save_json(a.output/f'{a.candidate}_sources.json', sources)


if __name__ == '__main__':
    main()
