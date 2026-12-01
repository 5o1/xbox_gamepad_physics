"""SAPIEN a5 GPU lifecycle, generalized force ownership, and render binding."""

from __future__ import annotations

from contextlib import contextmanager
from weakref import WeakKeyDictionary, ref
import warnings

import torch

from .articulation import XboxOneSArticulation
from .errors import SceneCompatibilityError
from .snap import ARMED, RELEASED, SCRIPTED, SNAP, UNARMED, advance, drive_of, snap_bands
from ..backends.common.handle import ResetRequest
from ..backends.common.model import Pose


_systems = WeakKeyDictionary()
_hook_types = set()


class PreloadWarning(RuntimeWarning):
    """An unloaded click moved far enough to warrant checking qf ownership."""


def gpu_force_composer(system):
    """Return the system's owner for all direct-GPU generalized force writes."""
    from sapien.physx import PhysxGpuSystem

    if not isinstance(system, PhysxGpuSystem):
        raise TypeError("expected a PhysxGpuSystem")
    cls = PhysxGpuSystem
    if cls not in _hook_types:
        previous = cls.gpu_init

        def gpu_init(current, *args, **kwargs):
            state = _systems.get(current)
            if state is not None:
                state.ready = False
            result = previous(current, *args, **kwargs)
            if state is not None:
                state._post_init()
            return result

        cls.gpu_init = gpu_init
        _hook_types.add(cls)
    state = _systems.get(system)
    if state is None:
        state = GpuForceComposer(system)
        _systems[system] = state
    return state


class GpuForceComposer:
    """One live registry per system. CUDA views belong to its current init."""

    def __init__(self, system):
        self._system = ref(system)
        self.device = torch.device("cuda", system.device.cuda_id)
        self.stream = torch.cuda.current_stream(self.device)
        self.generation = 0
        self.ready = False
        self.rows = {}
        self.pads = {}
        self.external = {}
        self.last_qf = None
        self.q_step = None
        self.init_step = None
        self.relay = _GpuSnapRelay(self)
        self.callback = self.system.register_pre_step_callback(self._pre_step)

    @property
    def system(self):
        system = self._system()
        if system is None:
            raise SceneCompatibilityError("the SAPIEN GPU system has been destroyed")
        return system

    def register(self, pad, visual):
        self.ready = False
        self.pads[pad.articulation] = _PadRegistration(pad, visual)

    def require_ready(self):
        if not self.ready:
            raise SceneCompatibilityError("call PhysxGpuSystem.gpu_init() before GPU handle use")

    @contextmanager
    def use_stream(self):
        caller = torch.cuda.current_stream(self.device)
        if caller != self.stream:
            self.stream.wait_stream(caller)
        try:
            with torch.cuda.stream(self.stream):
                yield
        finally:
            if caller != self.stream:
                caller.wait_stream(self.stream)

    def view(self, name):
        return getattr(self.system, f"cuda_{name}").torch()

    def qpos(self):
        step = self.system.step_count
        if self.q_step != step:
            self.system.gpu_fetch_articulation_qpos()
            self.q_step = step
        return self.view("articulation_qpos")

    def _post_init(self):
        system = self.system
        system.gpu_set_cuda_stream(self.stream.cuda_stream)
        with self.use_stream():
            roots = [link for link in system.articulation_link_components if link.is_root]
            self.rows = {root.articulation: i for i, root in enumerate(roots)}
            self.pads = {art: reg for art, reg in self.pads.items() if art in self.rows}
            self.external = {art: qf for art, qf in self.external.items() if art in self.rows}
            if len(self.rows) != self.view("articulation_qf").shape[0]:
                raise SceneCompatibilityError("GPU articulation rows do not match the native allocation")
            self.q_step = None
            self.init_step = system.step_count
            if self.pads:
                self.qpos()
                system.gpu_fetch_articulation_qvel()
            new_pads = []
            for art, reg in self.pads.items():
                for name, body in reg.visuals.items():
                    link = art.find_link_by_name(name)
                    for shape in body.render_shapes:
                        shape.set_gpu_pose_batch_index(link.gpu_pose_index)
                if reg.preload:
                    row = self.rows[art]
                    columns = [reg.columns[name] for name in reg.preload]
                    reg.warm_q = self.view("articulation_qpos")[row, columns].cpu().tolist()
                    reg.warm_qd = self.view("articulation_qvel")[row, columns].cpu().tolist()
                if not reg.initialized:
                    new_pads.append((art, reg))
                reg.quiet_steps = 0
                reg.monitor_after_step = self.init_step + 1
                reg.preload_suspect = False
            if new_pads:
                self.restore_targets(new_pads, all_snap=True)
            self.relay.rebuild()
            self._publish_qf(self.external)
            self.stream.synchronize()
            for _, reg in new_pads:
                reg.initialized = True
        self.generation += 1
        self.ready = True

    def _is_owned(self, articulation):
        owner = articulation.root.entity.scene
        return owner is not None and owner.physx_system is self.system

    def apply_qf(self, efforts):
        """Replace each submitted articulation's external effort and retain other rows."""
        with self.use_stream():
            checked = {}
            for art, value in efforts.items():
                if not self._is_owned(art) or (self.ready and art not in self.rows):
                    raise ValueError("qf articulation does not belong to the current GPU system")
                if (not isinstance(value, torch.Tensor) or value.device != self.device
                        or value.dtype != torch.float32 or value.shape != (art.dof,)):
                    raise ValueError("external qf must be one CUDA float32 value per DOF")
                if not bool(torch.isfinite(value).all()):
                    raise ValueError("external qf must be finite")
                checked[art] = value.detach().clone()
            merged = self.external | checked
            if self.ready:
                self._publish_qf(merged)
            self.external = merged

    def _publish_qf(self, external):
        buffer = self.view("articulation_qf")
        buffer.zero_()
        for art, qf in external.items():
            buffer[self.rows[art], :art.dof] = qf
        for art, reg in self.pads.items():
            for name, preload in reg.preload.items():
                buffer[self.rows[art], reg.columns[name]] += preload
        if self.rows:
            self.system.gpu_apply_articulation_qf()
        self.last_qf = buffer.clone()

    def restore_targets(self, registrations, *, all_snap=False):
        """Restore an idle pad's passive targets and rebind scripted snap joints."""
        changes = []
        qpos = self.qpos()
        for art, reg in registrations:
            row = self.rows[art]
            for name, target in reg.passive.items():
                if name not in reg.laws:
                    changes.append((row, reg.columns[name], target))
                elif all_snap or reg.modes[name] == SCRIPTED:
                    q = float(qpos[row, reg.columns[name]])
                    reg.modes[name] = SNAP
                    changes.append((row, reg.columns[name], reg.resync(name, q)))
        self.write_targets(changes)

    def write_targets(self, changes):
        if changes:
            rows, columns, targets = zip(*changes)
            self.system.gpu_fetch_articulation_target_qpos()
            buffer = self.view("articulation_target_qpos")
            buffer[list(rows), list(columns)] = buffer.new_tensor(targets)
            self.system.gpu_apply_articulation_target_position()

    def _pre_step(self):
        self.require_ready()
        with self.use_stream():
            self.relay.check()
        if self.system.step_count == self.init_step:
            return
        step = self.system.step_count
        monitored = [(art, reg) for art, reg in self.pads.items()
                     if reg.idle and reg.preload and step >= reg.monitor_after_step]
        if not monitored:
            return
        with self.use_stream():
            buffer = self.qpos()
            rows, columns = zip(*[(self.rows[art], reg.columns[name])
                                  for art, reg in monitored for name in reg.preload])
            q = buffer[list(rows), list(columns)]
            commanded = self.last_qf[list(rows), list(columns)]
            expected = q.new_tensor([preload for _, reg in monitored for preload in reg.preload.values()])
            suspect = ((q > _UNLOADED_CLICK_TRAVEL_M) & (commanded == expected)).cpu().tolist()
        start = 0
        for _, reg in monitored:
            end = start + len(reg.preload)
            reg.quiet_steps = reg.quiet_steps + 1 if any(suspect[start:end]) else 0
            start = end
            if reg.quiet_steps >= 2 and not reg.preload_suspect:
                reg.preload_suspect = True
                warnings.warn("Unloaded L3/R3 travel suggests lost click preload. Check direct qf writes.",
                              PreloadWarning, stacklevel=2)


# Below the unloaded no-preload equilibrium at both production timesteps.
# Sample only explicit steps that callers declare unloaded.
_UNLOADED_CLICK_TRAVEL_M = 25e-6


class _GpuSnapRelay:
    """One device-side band test followed by sparse native drive changes."""

    def __init__(self, state):
        self.state = state
        self.entries = ()
        self.slots = {}
        self.pending = set()

    def rebuild(self):
        self.entries = tuple((self.state.rows[art], reg.columns[name], reg, name)
                             for art, reg in self.state.pads.items() for name in reg.laws)
        self.slots = {(reg, name): index for index, (_, _, reg, name) in enumerate(self.entries)}
        self.pending.clear()
        for reg, name in self.slots:
            reg.relay = self
        if self.entries:
            rows, columns, _, _ = zip(*self.entries)
            self.rows = torch.tensor(rows, device=self.state.device, dtype=torch.int64)
            self.columns = torch.tensor(columns, device=self.state.device, dtype=torch.int64)
            self.bounds = torch.tensor([reg.bands(name) for _, _, reg, name in self.entries],
                                       device=self.state.device, dtype=torch.float32)

    def touch(self, reg, name):
        key = (reg, name)
        if key in self.slots:
            self.pending.add(self.slots[key])

    def check(self):
        if not self.entries:
            return
        if self.pending:
            slots = sorted(self.pending)
            self.bounds[slots] = self.bounds.new_tensor(
                [self.entries[slot][2].bands(self.entries[slot][3]) for slot in slots])
            self.pending.clear()
        q = self.state.qpos()[self.rows, self.columns]
        candidates = torch.nonzero((q <= self.bounds[:, 0]) | (q >= self.bounds[:, 1])).flatten()
        if not candidates.numel():
            return
        changes = []
        for index, q_value in zip(candidates.tolist(), q[candidates].tolist()):
            row, column, reg, name = self.entries[index]
            previous = reg.states[name]
            state, side = advance(reg.laws[name], *previous, q_value)
            if (state, side) != previous:
                previous_target = reg.written[name][1]
                target = reg.set_snap_state(name, state, side)
                if target != previous_target:
                    changes.append((row, column, target))
        self.state.write_targets(changes)


class _PadRegistration:
    def __init__(self, pad, visual):
        self.handle = ref(pad)
        self.columns = {name: binding.qpos_offset for name, binding in pad._bindings.items()}
        self.preload = pad._generalized_preload_n.copy()
        self.visuals = visual.components if visual is not None else {}
        self.laws = pad._laws
        self.production = pad._production
        self.passive = pad._passive_targets
        self.joints = {name: binding.joint for name, binding in pad._bindings.items()}
        self.states = {name: (RELEASED, 1) for name in self.laws}
        self.modes = dict.fromkeys(self.laws, SNAP)
        self.written = {name: drive_of(law, RELEASED, 1) for name, law in self.laws.items()}
        self.relay = None
        self.initialized = False
        self.warm_q = self.warm_qd = None
        self.idle = self.preload_suspect = False
        self.quiet_steps = 0
        self.monitor_after_step = 0

    def script(self, name):
        if name in self.laws and self.modes[name] != SCRIPTED:
            self.modes[name] = SCRIPTED
            self.written[name] = None
            drive = self.production[name]
            self.joints[name].set_drive_properties(drive.stiffness, drive.damping, force_limit=drive.force_limit)
            if self.relay is not None:
                self.relay.touch(self, name)

    def bands(self, name):
        if self.modes[name] == SCRIPTED:
            return -float("inf"), float("inf")
        return snap_bands(self.laws[name], *self.states[name])

    def resync(self, name, q):
        law = self.laws[name]
        side = -1 if law.two_sided and q < 0 else 1
        signed = q * side
        if signed >= max(law.q_r, law.q_p):
            state = ARMED
        elif signed >= law.q_p:
            state = UNARMED
        else:
            state = RELEASED
        return self.set_snap_state(name, state, side)

    def set_snap_state(self, name, state, side):
        law = self.laws[name]
        if state == UNARMED and law.q_r <= law.q_p:
            state = ARMED
        self.states[name] = state, side
        stiffness, target = drive_of(law, state, side)
        previous = self.written[name]
        if previous is None or previous[0] != stiffness:
            self.joints[name].set_drive_properties(stiffness, law.damping, force_limit=law.force_limit)
        self.written[name] = stiffness, target
        if self.relay is not None:
            self.relay.touch(self, name)
        return target


class GpuGamepad(XboxOneSArticulation):
    """Scalar view of a GPU pad. Full-batch operations use bind_gpu_batch."""

    _read_construction_qpos = False
    capabilities = frozenset({"named_joints", "signals", "birth_fixed_free", "runtime_root_switch_gpu"})

    def _configure_gpu(self, gpu, motion, production, laws, visual):
        self._gpu = gpu
        self._system_owner = self._scene.physx_system
        self._motion = motion
        self._production = production
        self._laws = {law.joint: law for law in laws}
        for law in laws:
            stiffness, _ = drive_of(law, RELEASED, 1)
            joint = self._binding(law.joint).joint
            joint.set_drive_properties(stiffness, law.damping, force_limit=law.force_limit)
        gpu.register(self, visual)

    @property
    def _batch(self):
        from .gpu_batch import RoboTwinGpuBatchedGamepadHandle

        batch = getattr(self, "_single_batch", None)
        if batch is None:
            batch = self._single_batch = RoboTwinGpuBatchedGamepadHandle((self,))
        return batch

    def joint_positions(self):
        return dict(zip(self.joint_names, self._batch.joint_positions()[0].tolist()))

    def joint_position(self, name):
        return self.joint_positions()[name]

    def joint_velocity(self, name):
        return float(self._batch.joint_velocities()[0, self._binding(name).qpos_offset])

    def set_joint_positions(self, positions):
        self._batch.set_joint_positions(self._batch.pack_scalar(positions))

    def set_joint_target(self, name, target):
        self._batch.set_joint_targets(self._batch.pack_scalar({name: target}))

    def root_pose(self):
        values = self._batch.root_poses()[0].tolist()
        return Pose(tuple(values[:3]), tuple(values[3:]))

    def root_twist(self):
        values = self._batch.root_twists()[0].tolist()
        return tuple(values[:3]), tuple(values[3:])

    def set_root_fixed(self, fixed):
        records = self._batch.set_root_fixed(fixed)
        return records.get(0)

    def restore_passive_targets(self):
        self._batch.restore_passive_targets()

    def reset(self, request):
        def root_pose():
            pose = request.root_pose
            return self._batch.tensor([*pose.position_m, *pose.orientation_wxyz])[None]

        self._batch._reset(ResetRequest(
            root_pose=root_pose() if request.root_pose is not None else None,
            root_twist=self._batch.tensor([*request.root_twist[0], *request.root_twist[1]])[None]
            if request.root_twist is not None else None,
            joint_positions=self._batch.pack_scalar(request.joint_positions)
            if request.joint_positions is not None else None,
            joint_velocities=self._batch.pack_scalar(request.joint_velocities)
            if request.joint_velocities is not None else None,
            targets=request.targets,
        ), None, preserve_state=True)

    def set_preload_check_idle(self, idle=True):
        self._batch.set_preload_check_idle(idle=idle)

    def snap_modes(self):
        return dict(self._gpu.pads[self.articulation].modes)

    def snap_states(self):
        names = {RELEASED: "released", UNARMED: "pressing", ARMED: "pressed"}
        return {name: names.get(state, "releasing")
                for name, (state, _) in self._gpu.pads[self.articulation].states.items()}


class GpuRenderBinding:
    """Bind loaded pad visuals to a5's CUDA render pose source."""

    def __init__(self, batch, cameras, picture_names):
        self._batch = batch
        self._cameras = tuple(cameras)
        self._picture_names = tuple(picture_names)
        self._generation = 0
        self._group = None
        self._camera_group = None

    def update_render(self):
        """Fetch local body poses, publish them to render systems, and return the camera group."""
        from sapien.render import RenderSystemGroup

        gpu = self._batch._gpu
        gpu.require_ready()
        with gpu.use_stream():
            if self._generation != gpu.generation:
                renderers = tuple(dict.fromkeys(pad._scene.render_system for pad in self._batch._pads))
                self._group = RenderSystemGroup(list(renderers))
                self._group.set_cuda_stream(gpu.stream.cuda_stream)
                self._group.set_cuda_poses(gpu.system.cuda_rigid_body_data)
                self._camera_group = (self._group.create_camera_group(self._cameras, self._picture_names)
                                      if self._cameras else None)
                self._generation = gpu.generation
            gpu.system.gpu_fetch_rigid_dynamic_data()
            gpu.system.gpu_fetch_articulation_link_data()
            self._group.update_render()
        return self._camera_group


def diagnose_gpu_scene(scene):
    """Show live state for registered pads owned by just this sub-scene."""
    from .diagnostics import _LOADS_ATTRIBUTE

    gpu = _systems.get(scene.physx_system)
    records = getattr(scene, _LOADS_ATTRIBUTE, {})
    gamepads, findings = [], []
    for art, record in records.items():
        if art.root.entity.scene != scene:
            continue
        entry = {"name": art.name, "profile": record["profile"], "collision": record["collision"],
                 "via_load_into_scene": True}
        if gpu is not None and gpu.ready and art in gpu.pads:
            pad = gpu.pads[art].handle()
            if pad is not None:
                entry["gpu"] = pad._batch.diagnostics()[0]
            if gpu.pads[art].preload_suspect:
                findings.append({"code": "gpu_click_preload_suspect", "severity": "warning",
                                 "message": "Unloaded click travel suggests lost qf preload."})
        else:
            findings.append({"code": "gpu_init_pending", "severity": "info",
                             "message": "Call gpu_init() before requesting live GPU data."})
        gamepads.append(entry)
    return {"gamepads": gamepads, "findings": findings}
