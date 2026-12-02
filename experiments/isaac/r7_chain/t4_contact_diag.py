"""Diagnostic-only observer around the tracked Isaac runner; scoring is unchanged.

Runs tests.acceptance.isaac.stick_click.main() with the same arguments (meant for
--test T4). The tracked code builds, steps, records trace.jsonl and scores
result.json. This wrapper only reads extra state:

1. After every IsaacPressExecutor.sample(): PhysX tensor rigid-contact views for
   left_stick, right_stick and controller_body, each filtered against every other
   gamepad body with colliders and the probe (per-pair force, points, normals,
   separations) plus the unfiltered net contact force of the sensor body, and
   native joint readbacks of both stick chains. -> diag_contacts.jsonl
   (The omni.physx contact report is empty here: Isaac Lab 2.3.2 always sets
   /physics/disableContactProcessing=True.)
2. On the first reset_case() (after sim.reset, before the press): the collider
   prims of every link with their authored approximation/SDF/offset attributes,
   and the clearance between each stick collider and every controller_body
   collider at rest and with the stick translated along its click axis over
   0..0.4 mm, measured two ways: native cooked-SDF queries of the controller_body
   shapes at stick surface samples, and exact CPU point-triangle distances both
   ways between the authored triangle meshes. -> diag_geometry.json
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

from tests.acceptance.isaac import executor as _executor
from tests.acceptance.isaac import stick_click

OUTPUT = Path(sys.argv[sys.argv.index('--output') + 1])
OFFSETS_M = [i * .00005 for i in range(9)]  # 0..0.4 mm click travel
STICKS = ('left', 'right')
_original_sample = _executor.IsaacPressExecutor.sample
_original_reset = _executor.IsaacPressExecutor.reset_case
_state = {'geometry_done': False, 'sink': None, 'samples': 0}


def _vec(v):
    return [float(v[0]), float(v[1]), float(v[2])]


def _matrix(prim):
    from pxr import Usd, UsdGeom
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype=float)


def _apply(m, points):
    return np.c_[points, np.ones(len(points))] @ m


def _surface_samples(points, faces):
    tri = points[faces]
    samples = [points, tri.mean(1)]
    for i, j in ((0, 1), (1, 2), (2, 0)):
        samples.append((tri[:, i] + tri[:, j]) / 2)
    return np.concatenate(samples)


def _mesh(prim):
    from pxr import UsdGeom
    mesh = UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    if not (counts == 3).all():
        raise ValueError('triangle meshes expected')
    return points, indices.reshape(-1, 3)


def _geometry(executor):
    import torch
    import omni.usd
    from pxr import UsdPhysics
    from xbox_gamepad_physics.backends.common.transforms import rotate
    from xbox_gamepad_physics.isaac.guide_clearance import SdfShapeCollection, _point_distances
    stage = omni.usd.get_context().get_stage()
    art = executor.gamepad.articulation
    motion = executor.gamepad.motion
    root = '/World/Gamepad/Links/'
    colliders = {}
    for link in art.body_names:
        rows = []
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if path.startswith(root + link + '/') and prim.HasAPI(UsdPhysics.CollisionAPI):
                attributes = {a.GetName(): a.Get() for a in prim.GetAttributes()
                              if any(s in a.GetName() for s in ('approximation', 'SDF', 'sdf', 'contactOffset', 'restOffset'))}
                points, faces = _mesh(prim)
                rows.append({'path': path, 'vertices': len(points), 'triangles': len(faces),
                             'attributes': {k: (v if isinstance(v, (int, float, str, bool)) or v is None else str(v))
                                            for k, v in attributes.items()}})
        colliders[link] = rows
    body = stage.GetPrimAtPath(root + 'controller_body')
    body_inverse = np.linalg.inv(_matrix(body))
    shell = [stage.GetPrimAtPath(r['path']) for r in colliders['controller_body']]
    shell_meshes = []
    for prim in shell:
        points, faces = _mesh(prim)
        to_body = _matrix(prim) @ body_inverse
        shell_meshes.append({'path': str(prim.GetPath()), 'local': points, 'faces': faces,
                             'body': _apply(to_body, points)[:, :3], 'from_body': np.linalg.inv(to_body)})
    result = {'colliders': colliders, 'frame': 'controller_body (authored neutral USD pose)', 'offsets_m': OFFSETS_M,
              'method': {'native_sdf': 'omni.physics.tensors SDF shape view of each controller_body collider, queried at stick surface samples (vertices, triangle centroids, edge midpoints) expressed in that collider prim frame; min over shapes',
                         'exact': 'CPU point-triangle distance (xbox_gamepad_physics.isaac.guide_clearance._point_distances) from stick samples to controller_body triangles and from controller_body samples within 25 mm of the click origin to stick triangles; min of both',
                         'contact_offset_m': 2e-4}}
    checks = {}
    for side in STICKS:
        joint = motion.joint_by_name[side + '_stick_click']
        axis = np.asarray(rotate(joint.origin_orientation_wxyz, joint.axis), dtype=float)
        origin = np.asarray(joint.origin, dtype=float)
        stick_rows = []
        for r in colliders[side + '_stick']:
            prim = stage.GetPrimAtPath(r['path'])
            points, faces = _mesh(prim)
            body_points = _apply(_matrix(prim) @ body_inverse, points)[:, :3]
            stick_rows.append((r['path'], body_points, faces))
        samples = np.concatenate([_surface_samples(p, f) for _, p, f in stick_rows])
        triangles = np.concatenate([p[f] for _, p, f in stick_rows])
        shell_samples = np.concatenate([_surface_samples(m['body'], m['faces']) for m in shell_meshes])
        crop = np.linalg.norm(shell_samples - origin, axis=1) < .025
        shell_samples = shell_samples[crop]
        shell_triangles = np.concatenate([m['body'][m['faces']] for m in shell_meshes])
        tri_crop = (np.linalg.norm(shell_triangles - origin, axis=2) < .03).any(1)
        shell_triangles = shell_triangles[tri_crop]
        per_offset = []
        view = SdfShapeCollection([m['path'] for m in shell_meshes], len(samples))
        for d in OFFSETS_M:
            moved = samples + d * axis
            local = []
            for m in shell_meshes:
                local.append(_apply(m['from_body'], moved)[:, :3])
            query = torch.tensor(np.asarray(local, dtype=np.float32), device=art.device)
            native = view.get_sdf_and_gradients(query)[:, :, -1].cpu().numpy()
            native_min = native.min(0)
            k = int(native_min.argmin())
            exact_a = _point_distances(moved, shell_triangles)
            exact_b = _point_distances(shell_samples, triangles + d * axis)
            ia, ib = int(exact_a.argmin()), int(exact_b.argmin())
            per_offset.append({
                'click_travel_m': d,
                'native_sdf_min_m': float(native_min.min()), 'native_sdf_min_point_body_m': moved[k].tolist(),
                'native_sdf_min_shape': shell_meshes[int(native[:, k].argmin())]['path'],
                'native_samples_below_contact_offset': int((native_min < 2e-4).sum()),
                'native_samples_penetrating': int((native_min < 0).sum()),
                'exact_min_m': float(min(exact_a.min(), exact_b.min())),
                'exact_stick_to_body_min_m': float(exact_a.min()), 'exact_stick_point_body_m': moved[ia].tolist(),
                'exact_body_to_stick_min_m': float(exact_b.min()), 'exact_body_point_body_m': shell_samples[ib].tolist(),
                'exact_samples_below_contact_offset': int((exact_a < 2e-4).sum() + (exact_b < 2e-4).sum())})
        # Frame sanity: each shell SDF queried at its own vertices should be ~0.
        own = []
        for i, m in enumerate(shell_meshes):
            pts = np.zeros((len(shell_meshes), len(samples), 3), dtype=np.float32)
            n = min(len(samples), len(m['local']))
            pts[i, :n] = m['local'][:n]
            own.append(float(np.abs(view.get_sdf_and_gradients(torch.tensor(pts, device=art.device))[i, :n, -1].cpu().numpy()).max()))
        checks[side] = {'click_axis_body': axis.tolist(), 'click_origin_body_m': origin.tolist(),
                        'stick_colliders': [p for p, _, _ in stick_rows], 'stick_samples': len(samples),
                        'body_samples_within_25mm': int(len(shell_samples)), 'body_triangles_within_30mm': int(len(shell_triangles)),
                        'native_frame_check_max_abs_sdf_at_own_vertices_m': own, 'clearance': per_offset}
    result['sticks'] = checks
    arrays = {}
    for side in STICKS:
        origin = np.asarray(checks[side]['click_origin_body_m'])
        stick = np.concatenate([_apply(_matrix(stage.GetPrimAtPath(p)) @ body_inverse, _mesh(stage.GetPrimAtPath(p))[0])[:, :3][_mesh(stage.GetPrimAtPath(p))[1]]
                                for p in checks[side]['stick_colliders']])
        body = np.concatenate([m['body'][m['faces']] for m in shell_meshes])
        arrays[side + '_stick_triangles_body_m'] = stick
        arrays[side + '_body_triangles_within_30mm_body_m'] = body[(np.linalg.norm(body - origin, axis=2) < .03).any(1)]
        arrays[side + '_click_axis_body'] = np.asarray(checks[side]['click_axis_body'])
        arrays[side + '_click_origin_body_m'] = origin
    np.savez(OUTPUT / 'diag_meshes.npz', **arrays)
    (OUTPUT / 'diag_geometry.json').write_text(json.dumps(result, indent=1) + '\n')
    print('DIAG_GEOMETRY ' + json.dumps({s: [round(r['exact_min_m'] * 1e3, 4) for r in c['clearance']] for s, c in checks.items()}), flush=True)


SENSORS = ('left_stick', 'right_stick', 'controller_body')


def _contact_views(executor):
    """Tensor rigid-contact views: Isaac Lab 2.3.2 forces /physics/disableContactProcessing=True,
    so the omni.physx contact report is empty (observed); the tensor contact buffer is what the
    tracked ContactSensor reads. Each sensor body is filtered against every other gamepad body
    that has colliders and the probe; the unfiltered net force covers any other partner."""
    import omni.physics.tensors as tensors
    import omni.usd
    from pxr import UsdPhysics
    stage = omni.usd.get_context().get_stage()
    art = executor.gamepad.articulation
    root = '/World/Gamepad/Links/'
    with_colliders = [n for n in art.body_names if any(
        str(p.GetPath()).startswith(root + n + '/') and p.HasAPI(UsdPhysics.CollisionAPI) for p in stage.Traverse())]
    sim_view = tensors.create_simulation_view('torch')
    sim_view.set_subspace_roots('/')
    views = {}
    for sensor in SENSORS:
        filters = [root + n for n in with_colliders if n != sensor] + ['/World/Probe']
        view = sim_view.create_rigid_contact_view(root + sensor, filter_patterns=filters, max_contact_data_count=8192)
        views[sensor] = (view, filters)
    _state['views'] = views
    _state['sim_view'] = sim_view
    _state['filters_meta'] = {s: f for s, (_, f) in views.items()}


def _pairs(executor):
    dt = executor.dt_s
    out = []
    for sensor, (view, filters) in _state['views'].items():
        net = view.get_net_contact_forces(dt).reshape(-1, 3)[0].cpu().numpy()
        matrix = view.get_contact_force_matrix(dt).reshape(len(filters), 3).cpu().numpy()
        forces, points, normals, separations, counts, starts = view.get_contact_data(dt)
        counts = counts.reshape(-1).cpu().numpy()
        starts = starts.reshape(-1).cpu().numpy()
        forces, points = forces.reshape(-1).cpu().numpy(), points.reshape(-1, 3).cpu().numpy()
        normals, separations = normals.reshape(-1, 3).cpu().numpy(), separations.reshape(-1).cpu().numpy()
        pairs = []
        for i, name in enumerate(filters):
            n = int(counts[i])
            if n == 0 and not np.any(matrix[i]):
                continue
            s = int(starts[i])
            pairs.append({'other': name, 'force_matrix_n': matrix[i].tolist(), 'force_norm_n': float(np.linalg.norm(matrix[i])),
                          'points': n, 'contacts': [{'position_m': points[k].tolist(), 'normal': normals[k].tolist(),
                                                     'normal_force_n': float(forces[k]), 'separation_m': float(separations[k])}
                                                    for k in range(s, s + n)]})
        if pairs or np.any(net):
            out.append({'sensor': sensor, 'net_force_n': net.tolist(), 'net_force_norm_n': float(np.linalg.norm(net)),
                        'filtered_sum_n': matrix.sum(0).tolist(), 'pairs': pairs})
    return out


def _observe(executor, substep=None):
    import diag_common
    probe = executor.probe
    return {'sample': _state['samples'], 'substep': substep, 'pairs': _pairs(executor),
            'probe_pos_w': probe.data.root_pos_w[0].cpu().tolist(), 'probe_lin_vel_w': probe.data.root_lin_vel_w[0].cpu().tolist(),
            **diag_common.joint_state(executor.gamepad.articulation)}


def reset_case(self, suite, case):
    first = not _state['geometry_done']
    if first:
        _state['geometry_done'] = True
        _geometry(self)
        _contact_views(self)
        (OUTPUT / 'diag_contact_views.json').write_text(json.dumps(_state['filters_meta'], indent=1) + '\n')
    out = _original_reset(self, suite, case)
    if first:
        if CLICK_MAX_VELOCITY is not None:
            _set_click_max_velocity(self.gamepad.articulation)
        import diag_common
        diag_common.dump(OUTPUT / 'diag_static.json', {'variant': VARIANT, 'physics': diag_common.physics_record(self.simulation),
                                                       **diag_common.static_record(self.gamepad.articulation)})
    return out


def sample(self):
    row = _original_sample(self)
    if _state['sink'] is None:
        _state['sink'] = (OUTPUT / 'diag_contacts.jsonl').open('w')
    record = _observe(self)
    _state['sink'].write(json.dumps(record) + '\n')
    _state['samples'] += 1
    return row


# Diagnostic variants (environment): XGP_DIAG_PROBE_OFFSET_M="dx,dy,dz" translates every
# case's point_m/start_m/pivot_m (world = body frame here, root orientation identity);
# XGP_DIAG_DISABLE_CONE=1 sets physics:jointEnabled=False on the shaft-limit spherical joints
# in this run's authored USD copy and bypasses verify_native_cones in this process only.
import dataclasses
import os
VARIANT = {'probe_offset_m': None, 'cone_disabled': False}
if os.environ.get('XGP_DIAG_PROBE_OFFSET_M'):
    from tests.acceptance import cases as _cases
    _offset = [float(x) for x in os.environ['XGP_DIAG_PROBE_OFFSET_M'].split(',')]
    VARIANT['probe_offset_m'] = _offset
    _load_suite = _cases.load_suite

    def _offset_suite(path=None):
        suite = _load_suite(path)
        moved = []
        for case in suite.cases:
            plan = dict(case.plan)
            for key in ('point_m', 'start_m', 'pivot_m'):
                plan[key] = [a + b for a, b in zip(plan[key], _offset)]
            moved.append(dataclasses.replace(case, plan=plan))
        return dataclasses.replace(suite, cases=tuple(moved))
    _cases.load_suite = _offset_suite
if os.environ.get('XGP_DIAG_DISABLE_CONE') == '1':
    import diag_common
    import xbox_gamepad_physics.isaac as _isaac
    import xbox_gamepad_physics.isaac.articulation as _articulation
    import xbox_gamepad_physics.isaac.constraints as _constraints
    VARIANT['cone_disabled'] = True
    _build = _isaac.build_usd

    def _build_without_cone(*args, **kwargs):
        artifact = _build(*args, **kwargs)
        VARIANT['cone_prims_disabled_in_usd_copy'] = diag_common.disable_cones(artifact.usd_path)
        return artifact
    _isaac.build_usd = _build_without_cone
    _articulation.verify_native_cones = lambda *a, **k: None
    _constraints.verify_native_cones = lambda *a, **k: None
    VARIANT['bypassed_in_process'] = 'xbox_gamepad_physics.isaac.{articulation,constraints}.verify_native_cones'

if os.environ.get('XGP_DIAG_VELOCITY_ITERATIONS'):
    import xbox_gamepad_physics.isaac as _isaac_v
    VARIANT['articulation_velocity_iterations'] = int(os.environ['XGP_DIAG_VELOCITY_ITERATIONS'])
    _build_v = _isaac_v.build_usd

    def _build_with_velocity_iterations(*args, **kwargs):
        from pxr import Usd, PhysxSchema
        artifact = _build_v(*args, **kwargs)
        stage = Usd.Stage.Open(str(artifact.usd_path))
        api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath(artifact.root_prim_path))
        VARIANT['authored_velocity_iterations_before'] = api.GetSolverVelocityIterationCountAttr().Get()
        api.GetSolverVelocityIterationCountAttr().Set(VARIANT['articulation_velocity_iterations'])
        stage.GetRootLayer().Save()
        return artifact
    _isaac_v.build_usd = _build_with_velocity_iterations
CLICK_MAX_VELOCITY = float(os.environ['XGP_DIAG_CLICK_MAX_VELOCITY']) if os.environ.get('XGP_DIAG_CLICK_MAX_VELOCITY') else None
VARIANT['click_max_velocity_runtime_m_s'] = CLICK_MAX_VELOCITY


def _set_click_max_velocity(art):
    import torch
    view = art.root_physx_view
    values = view.get_dof_max_velocities().clone()
    for side in STICKS:
        values[:, art.joint_names.index(side + '_stick_click')] = CLICK_MAX_VELOCITY
    view.set_dof_max_velocities(values, torch.arange(values.shape[0], dtype=torch.int32, device=values.device))
    VARIANT['click_max_velocity_readback'] = {side: float(view.get_dof_max_velocities()[0, art.joint_names.index(side + '_stick_click')])
                                              for side in STICKS}

SUITE_SETTINGS_SCALE = {}
if os.environ.get('XGP_DIAG_PROBE_GAIN_SCALE'):
    SUITE_SETTINGS_SCALE.update(stiffness_n_m=float(os.environ['XGP_DIAG_PROBE_GAIN_SCALE']),
                                damping_ns_m=float(os.environ['XGP_DIAG_PROBE_GAIN_SCALE']))
if os.environ.get('XGP_DIAG_PROBE_MASS_SCALE'):
    SUITE_SETTINGS_SCALE['mass_kg'] = float(os.environ['XGP_DIAG_PROBE_MASS_SCALE'])
if SUITE_SETTINGS_SCALE:
    from tests.acceptance import cases as _cases_s
    VARIANT['suite_settings_scale'] = dict(SUITE_SETTINGS_SCALE)
    _load_suite_s = _cases_s.load_suite

    def _scaled_suite(path=None):
        suite = _load_suite_s(path)
        settings = dict(suite.settings)
        for key, scale in SUITE_SETTINGS_SCALE.items():
            settings[key] = settings[key] * scale
        VARIANT['suite_settings_used'] = {k: settings[k] for k in SUITE_SETTINGS_SCALE}
        return dataclasses.replace(suite, settings=settings)
    _cases_s.load_suite = _scaled_suite
SUBSTEPS = int(os.environ.get('XGP_DIAG_PHYSICS_SUBSTEPS', '1'))
if SUBSTEPS > 1:
    # Physics dt = protocol dt (pass a diagnostic protocol copy with dt_s/SUBSTEPS); the press
    # controller, probe PD force and scoring keep the frozen 4 ms sample (suite fixture dt).
    VARIANT['physics_substeps_per_sample'] = SUBSTEPS
    _original_init = _executor.IsaacPressExecutor.__init__

    def _init(self, **kwargs):
        _original_init(self, **kwargs)
        self.physics_dt_s = self.dt_s
        self.dt_s = self.dt_s * SUBSTEPS

    def _step(self, dt_s):
        if abs(dt_s - self.dt_s) > 1e-12:
            raise ValueError('unexpected shared runner timestep')
        from xbox_gamepad_physics.isaac.stepping import step
        for k in range(SUBSTEPS):
            self.probe.write_data_to_sim()
            step(self.simulation, gamepads=(self.gamepad,), render=False)
            self.probe.update(self.physics_dt_s)
            if _state.get('views') and k < SUBSTEPS - 1:
                if _state.get('sub_sink') is None:
                    _state['sub_sink'] = (OUTPUT / 'diag_substeps.jsonl').open('w')
                _state['sub_sink'].write(json.dumps(_observe(self, substep=k)) + '\n')
        for sensor in self.sensors.values():
            sensor.update(dt_s, force_recompute=True)
        self._step_count += 1
    _executor.IsaacPressExecutor.__init__ = _init
    _executor.IsaacPressExecutor.step = _step


def _author_copy(name, edit):
    import xbox_gamepad_physics.isaac as _isaac_x
    previous = _isaac_x.build_usd

    def wrapped(*args, **kwargs):
        from pxr import Usd
        artifact = previous(*args, **kwargs)
        stage = Usd.Stage.Open(str(artifact.usd_path))
        VARIANT[name] = edit(stage, artifact)
        stage.GetRootLayer().Save()
        return artifact
    _isaac_x.build_usd = wrapped


if os.environ.get('XGP_DIAG_POSITION_ITERATIONS'):
    def _position_iterations(stage, artifact):
        from pxr import PhysxSchema
        api = PhysxSchema.PhysxArticulationAPI(stage.GetPrimAtPath(artifact.root_prim_path))
        before = api.GetSolverPositionIterationCountAttr().Get()
        api.GetSolverPositionIterationCountAttr().Set(int(os.environ['XGP_DIAG_POSITION_ITERATIONS']))
        return {'before': before, 'after': api.GetSolverPositionIterationCountAttr().Get()}
    _author_copy('articulation_position_iterations', _position_iterations)
if os.environ.get('XGP_DIAG_CLICK_LIMIT_API'):
    # "stiffness,damping" authored with PhysxLimitAPI:linear on both click joints. The installed
    # schema documents PhysxLimitAPI as unsupported for articulation joints; this checks that.
    def _limit_api(stage, artifact):
        from pxr import PhysxSchema
        k, c = (float(x) for x in os.environ['XGP_DIAG_CLICK_LIMIT_API'].split(','))
        out = {}
        for side in STICKS:
            prim = stage.GetPrimAtPath(artifact.joint_paths[side + '_stick_click'])
            api = PhysxSchema.PhysxLimitAPI.Apply(prim, 'linear')
            api.CreateStiffnessAttr(k)
            api.CreateDampingAttr(c)
            api.CreateRestitutionAttr(0.)
            out[side] = {'stiffness': k, 'damping': c, 'restitution': 0.}
        return out
    _author_copy('click_physx_limit_api', _limit_api)

_executor.IsaacPressExecutor.reset_case = reset_case
_executor.IsaacPressExecutor.sample = sample

if __name__ == '__main__':
    OUTPUT.mkdir(parents=True, exist_ok=True)
    try:
        code = stick_click.main()
    finally:
        if _state['sink'] is not None:
            _state['sink'].close()
        if _state.get('sub_sink') is not None:
            _state['sub_sink'].close()
    raise SystemExit(code)
