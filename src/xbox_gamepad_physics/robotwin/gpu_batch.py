"""Named CUDA batches over caller-owned SAPIEN articulation rows."""

from __future__ import annotations

import math

import torch

from .errors import SceneCompatibilityError
from .gpu import GpuGamepad, GpuRenderBinding, _UNLOADED_CLICK_TRAVEL_M
from ..backends.common.handle import ResetRequest, validate_env_ids
from ..backends.common.signals_torch import NamedJointBatch, TorchSignalMapper
from ..state import CHANNEL_NAMES


def bind_gpu_batch(pads):
    batch = RoboTwinGpuBatchedGamepadHandle(tuple(pads))
    batch._gpu.require_ready()
    return batch


def bind_gpu_render(pads, *, cameras=(), picture_names=("Color",)):
    """Bind SAPIEN render systems with optional caller-ordered batched cameras."""
    return GpuRenderBinding(bind_gpu_batch(pads), cameras, picture_names)


class RoboTwinGpuBatchedGamepadHandle:
    """A named view of homogeneous pads in one live GPU physics system."""

    asset_id = "xbox_one_s"
    backend = "robotwin"
    dtype = torch.float32

    def __init__(self, pads):
        if not pads or any(not isinstance(pad, GpuGamepad) for pad in pads):
            raise TypeError("expected one or more GPU gamepads")
        first = pads[0]
        self._gpu = first._gpu
        self._pads = pads
        self.num_envs = len(pads)
        self.profile = first.profile
        self.device = self._gpu.device
        self.joint_names = first.joint_names
        self._joint_ids = {name: i for i, name in enumerate(self.joint_names)}
        self._arts = tuple(pad.articulation for pad in pads)
        if len(set(self._arts)) != self.num_envs:
            raise ValueError("batch contains duplicate gamepads")
        if any(pad._gpu is not self._gpu or pad.profile != self.profile
               or pad.joint_names != self.joint_names for pad in pads):
            raise ValueError("GPU gamepads must share the system, profile, and joint layout")
        motion = first._motion
        self._limits = self.tensor([(motion.joint_by_name[name].lower, motion.joint_by_name[name].upper)
                                    for name in self.joint_names])
        self._cones = []
        for record in motion.joint_space_constraints:
            if record.get("type") == "shaft_tilt_limit":
                side = record["moving_link"].split("_", 1)[0]
                columns = tuple(self._joint_ids[f"{side}_stick_{axis}"] for axis in ("x", "y"))
                self._cones.append((columns, math.cos(record["max_angle_rad"])))
        self._mapper = TorchSignalMapper(motion, self.joint_names, device=self.device,
                                         dtype=self.dtype, decision_mode="float64")

    def tensor(self, data):
        return torch.as_tensor(data, device=self.device, dtype=self.dtype)

    def _ids(self, env_ids):
        if isinstance(env_ids, torch.Tensor):
            if env_ids.dtype != torch.int64 or env_ids.device != self.device or env_ids.ndim != 1:
                raise ValueError("env_ids tensor must be one-dimensional CUDA int64 on the handle device")
            env_ids = env_ids.tolist()
        return validate_env_ids(env_ids, self.num_envs)

    def _rows(self, ids):
        self._gpu.require_ready()
        try:
            return [self._gpu.rows[self._arts[index]] for index in ids]
        except KeyError as exc:
            raise SceneCompatibilityError("selected GPU gamepad has been removed from its scene") from exc

    def _checked(self, value, shape):
        if (not isinstance(value, torch.Tensor) or value.device != self.device
                or value.dtype != self.dtype or value.shape != shape):
            raise ValueError(f"expected CUDA float32 tensor of shape {shape} on {self.device}")
        if not bool(torch.isfinite(value).all()):
            raise ValueError("GPU gamepad tensor values must be finite")
        return value

    def _named(self, value, count):
        if isinstance(value, NamedJointBatch):
            names, values = tuple(value.names), value.values
        else:
            names, values = self.joint_names, value
        if len(set(names)) != len(names) or not set(names) <= self._joint_ids.keys():
            raise ValueError("unknown or duplicate joint columns")
        return names, [self._joint_ids[name] for name in names], self._checked(values, (count, len(names)))

    def pack_scalar(self, values):
        return NamedJointBatch(tuple(values), self.tensor(list(values.values()))[None])

    def joint_positions(self, env_ids=None, *, copy=True):
        rows = self._rows(self._ids(env_ids))
        with self._gpu.use_stream():
            data = self._gpu.qpos()[rows, :len(self.joint_names)]
            return data.clone() if copy else data

    def joint_velocities(self, env_ids=None, *, copy=True):
        rows = self._rows(self._ids(env_ids))
        with self._gpu.use_stream():
            self._gpu.system.gpu_fetch_articulation_qvel()
            data = self._gpu.view("articulation_qvel")[rows, :len(self.joint_names)]
            return data.clone() if copy else data

    def gamepad_state(self, env_ids=None, *, task_mask=None, copy=True):
        positions = self.joint_positions(env_ids, copy=False)
        return self._mapper.encode(positions, task_mask=task_mask)

    def _check_positions(self, q, columns):
        selected = q[:, columns]
        limits = self._limits[columns]
        if bool(((selected < limits[:, 0]) | (selected > limits[:, 1])).any()):
            raise ValueError("requested joint position is outside its travel")
        for (x, y), minimum_cosine in self._cones:
            if x in columns or y in columns:
                cosine = q[:, x].cos() * q[:, y].cos()
                if bool((cosine + 8 * torch.finfo(self.dtype).eps < minimum_cosine).any()):
                    raise ValueError("requested joint position exceeds the native shaft cone")

    def _mark_teleport(self, ids):
        for index in ids:
            reg = self._gpu.pads[self._arts[index]]
            reg.quiet_steps = 0
            reg.monitor_after_step = self._gpu.system.step_count + 1

    def set_joint_positions(self, positions, env_ids=None):
        ids = self._ids(env_ids)
        rows = self._rows(ids)
        with self._gpu.use_stream():
            _, columns, values = self._named(positions, len(rows))
            if rows and columns:
                self._gpu.q_step = None
                buffer = self._gpu.qpos()
                q = buffer[rows, :len(self.joint_names)]
                q[:, columns] = values
                self._check_positions(q, columns)
                buffer[rows, :q.shape[1]] = q
                self._gpu.system.gpu_apply_articulation_qpos()
                self._gpu.system.gpu_update_articulation_kinematics()
                self._mark_teleport(ids)

    def set_joint_targets(self, targets, env_ids=None):
        ids = self._ids(env_ids)
        rows = self._rows(ids)
        with self._gpu.use_stream():
            names, columns, values = self._named(targets, len(rows))
            if rows and columns:
                system = self._gpu.system
                system.gpu_fetch_articulation_target_qpos()
                buffer = self._gpu.view("articulation_target_qpos")
                for index in ids:
                    reg = self._gpu.pads[self._arts[index]]
                    for name in names:
                        reg.script(name)
                buffer[torch.tensor(rows, device=self.device)[:, None], columns] = values
                system.gpu_apply_articulation_target_position()

    def set_gamepad_state(self, state, env_ids=None):
        self.set_joint_positions(self._mapper.decode_joint_targets(state), env_ids)

    def set_gamepad_targets(self, state, env_ids=None):
        self.set_joint_targets(self._mapper.decode_joint_targets(state), env_ids)

    def set_physical_events(self, events, env_ids=None):
        self.set_joint_positions(self._mapper.decode_event_targets(events), env_ids)

    def _root_data(self):
        self._gpu.system.gpu_fetch_articulation_link_data()
        return self._gpu.view("articulation_link_data")

    def root_poses(self, env_ids=None, *, copy=True):
        rows = self._rows(self._ids(env_ids))
        with self._gpu.use_stream():
            return self._root_data()[rows, 0, :7]

    def root_twists(self, env_ids=None, *, copy=True):
        rows = self._rows(self._ids(env_ids))
        with self._gpu.use_stream():
            return self._root_data()[rows, 0, 7:13]

    def root_fixed(self, env_ids=None):
        ids = self._ids(env_ids)
        self._rows(ids)
        return tuple(self._pads[i].root_fixed for i in ids)

    def set_root_fixed(self, fixed, env_ids=None):
        if type(fixed) is not bool:
            raise TypeError("fixed must be bool")
        ids = self._ids(env_ids)
        rows = self._rows(ids)
        switches = [(i, row) for i, row in zip(ids, rows) if self._pads[i].root_fixed != fixed]
        if not switches:
            return {}
        indices, changed_rows = zip(*switches)
        with self._gpu.use_stream():
            roots = self._root_data()
            poses = roots[list(changed_rows), 0, :7].tolist()
            positions = self.joint_positions(indices).tolist()
            self._gpu.system.gpu_fetch_articulation_target_qpos()
            targets = self._gpu.view("articulation_target_qpos")[list(changed_rows), :len(self.joint_names)].tolist()
            for i in indices:
                self._arts[i].root.joint.type = "fixed" if fixed else "free"
                if self._pads[i].root_fixed != fixed:
                    raise SceneCompatibilityError("SAPIEN did not change the GPU root type")
            if not fixed:
                roots[list(changed_rows), 0, 7:13] = 0
                self._gpu.system.gpu_apply_articulation_root_data()
                self._gpu.system.gpu_update_articulation_kinematics()
            for i in indices:
                self._arts[i].root.wake_up()
        return {
            i: {"from": "moving" if fixed else "fixed", "to": "fixed" if fixed else "moving",
                "pose": pose, "joint_positions": dict(zip(self.joint_names, q)),
                "drive_targets": dict(zip(self.joint_names, targets_row)),
                "signal_delta": dict.fromkeys(CHANNEL_NAMES, 0.0)}
            for i, pose, q, targets_row in zip(indices, poses, positions, targets)
        }

    def restore_passive_targets(self, env_ids=None):
        ids = self._ids(env_ids)
        self._rows(ids)
        with self._gpu.use_stream():
            self._gpu.restore_targets((self._arts[i], self._gpu.pads[self._arts[i]]) for i in ids)

    def reset(self, request=ResetRequest(), env_ids=None):
        self._reset(request, env_ids, preserve_state=False)

    def _reset(self, request, env_ids, *, preserve_state):
        ids = self._ids(env_ids)
        rows = self._rows(ids)
        count, width = len(ids), len(self.joint_names)
        system = self._gpu.system
        if request.targets not in ("passive", "retain", "preserve"):
            raise ValueError("reset targets must be passive, retain, or preserve")
        with self._gpu.use_stream():
            self._gpu.q_step = None
            q_buffer = self._gpu.qpos()
            system.gpu_fetch_articulation_qvel()
            v_buffer = self._gpu.view("articulation_qvel")
            q = q_buffer[rows, :width] if preserve_state else q_buffer.new_zeros((count, width))
            v = v_buffer[rows, :width] if preserve_state else v_buffer.new_zeros((count, width))
            changed = [] if preserve_state else list(range(width))
            if request.joint_positions is not None:
                _, columns, values = self._named(request.joint_positions, count)
                q[:, columns] = values
                if preserve_state:
                    changed = columns
            if changed:
                self._check_positions(q, changed)
            if request.joint_velocities is not None:
                _, columns, values = self._named(request.joint_velocities, count)
                v[:, columns] = values
            pose, twist = request.root_pose, request.root_twist
            if pose is not None:
                self._checked(pose, (count, 7))
                norm = pose[:, 3:].norm(dim=1)
                if not bool(torch.isclose(norm, torch.ones_like(norm), rtol=1e-6, atol=1e-6).all()):
                    raise ValueError("root orientation quaternions must be normalized")
            if twist is not None:
                self._checked(twist, (count, 6))
                fixed = [i for i, is_fixed in enumerate(self.root_fixed(ids)) if is_fixed]
                if fixed and bool(twist[fixed].any()):
                    raise ValueError("fixed roots cannot receive nonzero root velocities")
            if not rows:
                return
            try:
                if pose is not None or twist is not None:
                    root_buffer = self._root_data()
                    if pose is not None:
                        root_buffer[rows, 0, :7] = pose
                    if twist is not None:
                        root_buffer[rows, 0, 7:13] = twist
                    system.gpu_apply_articulation_root_data()
                q_buffer[rows, :width] = q
                v_buffer[rows, :width] = v
                system.gpu_apply_articulation_qpos()
                system.gpu_apply_articulation_qvel()
                system.gpu_update_articulation_kinematics()
                self._mark_teleport(ids)
                if request.targets == "passive":
                    self._gpu.restore_targets(((self._arts[i], self._gpu.pads[self._arts[i]]) for i in ids),
                                              all_snap=not preserve_state)
                for i in ids:
                    self._arts[i].root.wake_up()
            except Exception:
                self._gpu.ready = False
                raise

    def set_preload_check_idle(self, env_ids=None, *, idle=True):
        """Declare selected click joints physically unloaded for a diagnostic check."""
        if type(idle) is not bool:
            raise TypeError("idle must be bool")
        ids = self._ids(env_ids)
        self._rows(ids)
        for i in ids:
            reg = self._gpu.pads[self._arts[i]]
            reg.idle = idle
            reg.quiet_steps = 0
            reg.preload_suspect = False

    def diagnostics(self, env_ids=None):
        ids = self._ids(env_ids)
        rows = self._rows(ids)
        q, v = self.joint_positions(ids).tolist(), self.joint_velocities(ids).tolist()
        root = self.root_poses(ids).tolist()
        with self._gpu.use_stream():
            system = self._gpu.system
            system.gpu_fetch_articulation_target_qpos()
            system.gpu_fetch_articulation_target_qvel()
            targets = self._gpu.view("articulation_target_qpos")[rows, :len(self.joint_names)].tolist()
            speeds = self._gpu.view("articulation_target_qvel")[rows, :len(self.joint_names)].tolist()
            qf = self._gpu.last_qf[rows, :len(self.joint_names)].tolist()
        result = []
        for index, i in enumerate(ids):
            pad = self._pads[i]
            reg = self._gpu.pads[pad.articulation]
            result.append({
                "env_id": i, "row": rows[index], "generation": self._gpu.generation,
                "timestep_s": system.timestep, "enable_tgs": bool(system.config.enable_tgs),
                "enable_external_forces_every_iteration": system.get_enable_external_forces_every_iteration(),
                "solver_iterations": (pad.articulation.get_solver_position_iterations(),
                                      pad.articulation.get_solver_velocity_iterations()),
                "root_fixed": pad.root_fixed, "root_pose": root[index],
                "joint_positions": dict(zip(self.joint_names, q[index])),
                "joint_velocities": dict(zip(self.joint_names, v[index])),
                "position_targets": dict(zip(self.joint_names, targets[index])),
                "velocity_targets": dict(zip(self.joint_names, speeds[index])),
                "commanded_qf": dict(zip(self.joint_names, qf[index])),
                "commanded_preload_n": reg.preload.copy(),
                "snap_modes": pad.snap_modes(), "snap_states": pad.snap_states(),
                "warm_click_q_m": dict(zip(reg.preload, reg.warm_q or ())),
                "warm_click_qd_m_s": dict(zip(reg.preload, reg.warm_qd or ())),
                "preload_check": {"declared_idle": reg.idle, "suspect": reg.preload_suspect,
                                  "threshold_m": _UNLOADED_CLICK_TRAVEL_M},
            })
        return result

    def select(self, env_id):
        validate_env_ids((env_id,), self.num_envs)
        return self._pads[env_id]
