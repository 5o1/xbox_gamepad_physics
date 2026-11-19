"""Three bounded D-pad diagnostics: inertia, force axis, corrected map."""
import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np
from experiments.common.snap_prototype import protocol
from ..reproduce_map import fixed_point
from ..run_sapien import save_json
from .run import Native, create, run_one


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    adapter = Native(a.library)
    btn = protocol.button('Dpad_up', a.urdf)
    m = create(btn, .001, 'baseline', a.urdf, adapter)
    m.scene.step()
    actual = adapter.mass(m.link)
    result = dict(attempt1=dict(protocol_inertia_kg_m2=btn.inertia,
                               physx_mass_matrix_kg_m2=actual,
                               link_mass_kg=float(m.link.mass),
                               principal_kg_m2=m.link.inertia.tolist(),
                               com_pose=m.link.cmass_local_pose.to_transformation_matrix().tolist(),
                               friction=float(m.joint.get_friction()),
                               friction_params=[float(x) for x in m.joint.get_friction_params()]))
    m.close()
    # Independent free kick: no spring, damping, gravity or limit contact.
    free = []
    for path in ('qf', 'point', 'wrench'):
        m = create(btn, .001, 'baseline', a.urdf, adapter)
        m.art.set_qpos([.5 * btn.T])
        m.joint.set_drive_properties(0, 0, force_limit=1e6, mode='force')
        load = .001 * btn.Fp
        transform = m.link.entity.pose.to_transformation_matrix()
        rotation, origin = transform[:3, :3], transform[:3, 3]
        r = rotation @ m.load_point
        force = rotation @ m.press * load / btn.lever_m
        measured = float(np.cross(r, force) @ rotation[:, 0])
        if path == 'qf':
            m.art.set_qf([load])
        elif path == 'point':
            m.link.add_force_at_point(force, origin + r)
        else:
            com = rotation @ m.inertial['com']
            m.link.add_force_torque(force, np.cross(r - com, force))
        m.scene.step()
        velocity = float(m.art.get_qvel()[0])
        free.append(dict(path=path, commanded_Nm=load, projected_Nm=measured,
                         measured_v_rad_s=velocity, expected_v_using_mass_matrix=load*.001/actual,
                         inferred_inertia_kg_m2=load*.001/velocity,
                         fixed_world_z_torque_ratio=float(np.cross(r, np.array([0, 0, load/btn.lever_m])) @ rotation[:, 0] / load)))
        m.close()
    result['attempt2'] = free
    maps = []
    corrected = replace(btn, inertia=actual)
    for case, z, factor in (('RC1_H', 0, .6), ('RC1_L', 1, .55)):
        meta = run_one(a, adapter, 'baseline', btn.name, .001, case)
        state, trajectory = fixed_point(corrected, z, factor*btn.Fp, .001, 10)
        maps.append(dict(branch=case, measured_q_over_T=meta['q_tail_mean_over_T'],
                         original_map_q_over_T=meta['map_q_over_T'],
                         actual_inertia_map_q_over_T=float(state[0]/btn.T),
                         actual_inertia_map_delta_over_T=float(abs(state[0]/btn.T-meta['q_tail_mean_over_T'])),
                         native_response=meta['tail_native_mean'][6],
                         native_recip_response=meta['tail_native_mean'][7],
                         cfm=meta['tail_native_mean'][8],
                         predicted_substep_min_over_T=float(min(trajectory)/btn.T),
                         predicted_substep_max_over_T=float(max(trajectory)/btn.T)))
    result['attempt3'] = maps
    save_json(a.output/'dpad_diagnostics.json', result)
    print(result, flush=True)


if __name__ == '__main__':
    main()
