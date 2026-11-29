"""Ruling S-1: full frozen v2 snap matrix, with explicit L1 overrides only."""
import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
import sapien
from experiments.common.snap_prototype import metrics, protocol
from ..model import Model
from ..run_sapien import save_json
from ..snap_drive import SnapDrive
from .run import Native, run_one


GROUPS = ('tgs_1_1', 'pgs', 'baseline')


class V2Model(Model):
    def create_probe(self, radius):
        super().create_probe(radius)
        # S-1 changes the button articulation only. Preserve Phase 1 probe
        # settings, including when the candidate articulation uses 1/1.
        policy = (10, 1) if self.dt == .001 else (64, 16)
        self.probe.set_solver_position_iterations(policy[0])
        self.probe.set_solver_velocity_iterations(policy[1])
        if self.btn.kind == 'revolute':
            gap = .0001 / self.btn.lever_m
            center, _ = self.arc(-gap)
            self.probe.entity.set_pose(sapien.Pose(center))

    def arc(self, s):
        # Model's joint frame has press axis +X, arm +Y, and the contacting
        # underside's outward normal -Z. The shared defaults use another frame.
        return protocol.dpad_probe_pose(s, self.radius, self.btn.lever_m,
                                        axis=(1., 0., 0.),
                                        cap_normal=(0., 0., -1.))

    def move_probe(self, s):
        if self.btn.kind == 'revolute':
            center, _ = self.arc(s)
            self.probe.set_kinematic_target(sapien.Pose(center))
        else:
            super().move_probe(s)


def case_run(a, adapter, candidate, name, dt, case, model_factory=None):
    btn = protocol.button(name, a.urdf)
    probe = case.startswith('C5')
    profile = (protocol.probe_profile if probe else protocol.load_profile)(case, btn, dt)
    m = (model_factory(btn,dt,candidate,a,adapter) if model_factory else
         V2Model(btn, dt, 'main', a.urdf, adapter,
                 enable_tgs=candidate != 'pgs',
                 iterations=(1, 1) if candidate == 'tgs_1_1' else None))
    if probe:
        m.create_probe(profile.radius_m)
    relay = protocol.Relay(btn)
    drive = SnapDrive(m, protocol.branch_linear, relay)
    keys = ('q', 'v', 'z', 'P_meas', 'qf_after', 'drive_force',
            'limit_impulse', 'cfm_scale', 'drive_cap_fraction')
    if getattr(relay, 'drive', None) is not None:  # protocol v4.1: record the drive in effect
        keys += ('drive_k', 'drive_target')
    tr = {key: np.empty(profile.n_steps, dtype=np.int8 if key == 'z' else float)
          for key in keys}
    tr['t'] = profile.t.copy()
    tr['P_cmd'] = np.zeros(profile.n_steps) if probe else profile.P.copy()
    if probe:
        tr['probe_s'] = profile.s.copy()
    started = time.perf_counter()
    for n, load in enumerate(tr['P_cmd']):
        result = drive.step(float(load), float(profile.s[n]) if probe else None)
        for key, value in result.items():
            tr[key][n] = value
    elapsed = time.perf_counter() - started
    # Preserve the complete frozen case identifier, including decimal points.
    stem = Path(candidate) / f'dt{round(1000*dt)}' / name / case
    dest = a.output / stem
    dest.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(dest)+'.npz', **tr)
    meta = m.metadata()
    meta.update(candidate=candidate, case_id=case, protocol_version=2, z0=0,
                raw_trace=str(stem)+'.npz', phases=profile.phases,
                affinity=sorted(os.sched_getaffinity(0)),
                drive_readback_by_state=drive.readback,
                actual_iterations=[m.art.get_solver_position_iterations(),
                                   m.art.get_solver_velocity_iterations()],
                scene_enable_tgs=bool(m.scene.physx_system.config.enable_tgs),
                scene_gravity=m.scene.physx_system.config.gravity.tolist(),
                wall_seconds=elapsed, wall_us_per_step=elapsed/profile.n_steps*1e6,
                effective_rtf=profile.n_steps*dt/elapsed,
                max_drive_cap_fraction=float(np.max(tr['drive_cap_fraction'])))
    if probe:
        meta.update(load_application='native kinematic sphere contact; generalized contact impulse / dt',
                    probe_radius_m=profile.radius_m,
                    probe_iterations=[m.probe.get_solver_position_iterations(),
                                      m.probe.get_solver_velocity_iterations()],
                    dpad_arc=('shared dpad_probe_pose, axis +X / cap normal -Z in fixture frame'
                              if btn.kind == 'revolute' else None))
    meta['metrics'] = metrics.evaluate(tr, btn, case, dt, meta, protocol_version=2)
    save_json(Path(str(dest)+'.json'), meta)
    m.close()
    del m, tr
    gc.collect()
    print(candidate, dt, name, case, meta['metrics']['pass'], f'{elapsed:.3f}s', flush=True)
    return meta


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--groups', nargs='+', choices=GROUPS, default=list(GROUPS))
    p.add_argument('--cases', nargs='+')
    p.add_argument('--buttons', nargs='+', choices=protocol.BUTTONS, default=protocol.BUTTONS)
    p.add_argument('--dt', nargs='+', type=float, choices=(.001, .004), default=(.001, .004))
    p.add_argument('--length-only', action='store_true')
    a = p.parse_args()
    # Must precede scene, system, material, engine singleton or other SAPIEN object.
    engine = sapien.physx.PhysxEngine(1., .2) if a.length_only else None
    adapter = Native(a.library)
    a.output.mkdir(parents=True, exist_ok=True)
    if a.length_only:
        rows = [run_one(a, adapter, 'baseline', name, dt, case)
                for dt in a.dt for name in a.buttons
                for case in ('RC1_H', 'RC1_L', 'RC2_bottom', 'RC2_tap')]
        save_json(a.output/'length1_index.json', rows)
        save_json(a.output/'engine_request.json', dict(tolerance_length=1., tolerance_speed=.2,
                                                     constructed_before_any_other_sapien_object=True))
        return
    cases = protocol.CASES + protocol.PROBE_CASES
    if a.cases:
        unknown = set(a.cases)-set(cases)
        if unknown:
            p.error(f'Unknown cases: {unknown}')
        cases = tuple(c for c in cases if c in a.cases)
    for candidate in a.groups:
        rows = []
        for dt in a.dt:
            for name in a.buttons:
                for case in cases:
                    rows.append(case_run(a, adapter, candidate, name, dt, case))
                    save_json(a.output/f'{candidate}_index.json', rows)
    sources = [*Path('experiments/robotwin/snap_prototype').rglob('*.py'),
               *Path('experiments/robotwin/snap_prototype').rglob('*.cpp'),
               *Path('experiments/common/snap_prototype').glob('*')]
    save_json(a.output/'executed_source.json',
              {str(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in sources if f.is_file()})


if __name__ == '__main__':
    main()
