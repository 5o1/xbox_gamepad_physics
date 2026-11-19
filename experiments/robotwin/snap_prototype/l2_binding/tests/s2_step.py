"""S2 rc.run.step copy with only unused native-pointer diagnostics removed."""
import time
import numpy as np
from experiments.common.snap_prototype import protocol

def step(m, cfg, z, load, path):
    k, target = protocol.branch_linear(m.btn, z)
    mode = cfg.get('mode', 'force')
    scale = m.btn.inertia if mode == 'acceleration' else 1.0
    m.joint.set_drive_properties(k / scale, m.btn.damping / scale,
                                 force_limit=1e6, mode=mode)
    m.joint.set_drive_target(target + load / k if cfg.get('implicit') else target)
    m.joint.set_drive_velocity_target(0)
    m.art.set_qf([0])
    if cfg.get('implicit'):
        measured = k * (float(m.joint.get_drive_target()[0]) - target)
    elif path == 'qf':
        m.art.set_qf([load])
        measured = float(m.art.get_qf()[0])
    else:
        transform = m.link.entity.pose.to_transformation_matrix()
        rotation, origin = transform[:3, :3], transform[:3, 3]
        if m.btn.kind == 'prismatic':
            force, point = rotation[:, 0] * load, origin
            measured = float(force @ rotation[:, 0])
        else:
            point = origin + rotation @ m.load_point
            force = rotation @ m.press * (load / m.btn.lever_m)
            measured = float(np.cross(point - origin, force) @ rotation[:, 0])
        if path == 'point':
            m.link.add_force_at_point(force, point)
        elif path == 'wrench':
            com = origin + rotation @ m.inertial['com']
            m.link.add_force_torque(force, np.cross(point - com, force))
        else:
            raise ValueError(path)
    started = time.perf_counter_ns()
    m.scene.step()
    elapsed_us = (time.perf_counter_ns() - started) / 1000
    return dict(q=float(m.art.get_qpos()[0]), v=float(m.art.get_qvel()[0]),
                P_meas=measured, z=z, scene_step_us=elapsed_us)
