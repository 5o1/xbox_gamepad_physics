"""Snap-switch relay for the digital buttons (owner decisions 2026-11-29).

Each snap joint follows the dual-branch law of ``references/full_controls.json``
``snap_switch_model``: a released branch H and a pressed branch L, both realized
by the joint's native linear drive (stiffness and target), switched by an armed
relay evaluated on the joint position read at the start of every physics step:

- released -> pressing (pressed branch, unarmed) when q >= q_p;
- pressing -> pressed (armed) when q >= q_r;
- pressing -> released when q < q_p (an aborted press);
- pressed -> releasing when q <= q_r;
- releasing -> released when q < q_a; releasing -> pressed when q >= q_v (pressed again
  before the key returned). Pressing is disabled while releasing, so a key still above
  q_p right after the release returns instead of pressing again. While releasing above
  q_r the drive is the pressed branch (the reference unload path there), so a load that
  rises again after a release rests on it instead of cycling between q_r and q_v.

While releasing, the drive follows the reference unload segment [u_a, u_r] as a
staircase of flat plateaus (owner 2026-11-30, "修"): force levels rise from f_release to
the released branch at u_a in steps of at most ``max_level_step``, with a plateau
boundary at the contact threshold r_on = (u_p + u_v) / 2. A position-held release
therefore feels steps of at most that size instead of the jump from f_release to the
released branch at u_r. PhysX drives need a non-negative stiffness (a falling segment
would need a negative one, which is also unstable), so each plateau is a drive with a
small positive stiffness and a distant target.

When u_r <= u_p the arming is immediate. The D-pad rocker joints are two-sided: the law
is mirrored for q < 0.

Per step the hot path is one batched ``get_qpos()`` per articulation and three
in-place numpy comparisons against preallocated band arrays; drives are written
only for joints whose drive changed (a branch switch or a plateau boundary). One callback per scene updates every pad.
On SAPIEN builds with ``PhysxSystem.register_pre_step_callback`` (a5) the relay
runs automatically before each step. Without the hook (a3, a4, upstream SAPIEN) and on
GPU PhysX the snap law is disabled at load: the buttons keep the production linear
drive, bitwise as before the relay existed, and a ``SnapUpdateWarning`` says so. On
CPU builds without the hook a caller can opt in with ``pad.enable_snap(manual=True)``;
from then on it must call ``update_snap(scene)`` (or ``pad.update_snap()``) before
every ``scene.step()``, otherwise the buttons stay on their last snap branch.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Mapping
import warnings

SNAP_RECORD_KEY = "snap_switch_model"
HOOK_REGISTER = "register_pre_step_callback"
BAND_REGISTER = "register_pre_step_band_callback"
SNAP = "snap"
SCRIPTED = "scripted"
PRODUCTION = "production"  # snap law disabled: production linear drive (no hook, or GPU)
_SCENE_ATTRIBUTE = "_xbox_gamepad_physics_snap_relay"
# Relay drive force limit: at least this factor times the largest branch force the
# law can request (the released branch at the release point or the pressed branch
# at full travel), so the drive never clips the law.
FORCE_LIMIT_MARGIN = 1.05

# RECOVERING: releasing above q_r (pressed branch); RECOVERING + 1 + j: releasing on plateau j.
RELEASED, UNARMED, ARMED, RECOVERING = 0, 1, 2, 3


class SnapUpdateWarning(RuntimeWarning):
    """The snap relay cannot run automatically, or cannot run on this scene."""


@dataclass(frozen=True)
class SnapLaw:
    """One joint's relay law in joint coordinates (positive side)."""

    joint: str
    family: str
    two_sided: bool
    q_p: float
    q_r: float
    q_v: float
    k_released: float
    target_released: float
    k_pressed: float
    target_pressed: float
    damping: float
    force_limit: float
    q_a: float = 0.0
    # Releasing plateaus, top (next to q_r) to bottom (ending at q_a): lower boundary,
    # stiffness and target of each, positive side.
    plateau_lower: tuple = ()
    plateau_k: tuple = ()
    plateau_target: tuple = ()


def packaged_snap_record() -> Mapping[str, Any]:
    reference = Path(__file__).resolve().parents[1] / "build_data" / "references" / "full_controls.json"
    return json.loads(reference.read_text(encoding="utf-8"))[SNAP_RECORD_KEY]


def _value(record, key):
    return float(record[key]["value"])


def release_plateaus(u_p, u_v, u_r, u_a, f_rel, f0, max_step):
    """The releasing staircase in travel fractions and Fp: [(u_lower, u_upper, level)],
    top plateau first. Levels approximate the reference unload segment
    f(u) = f_rel + A (1 + cos(pi (u - u_a) / (u_r - u_a))), A = (f_H(u_a) - f_rel) / 2,
    which rises from f_rel at u_r to the released branch f_H(u_a) at u_a. Each part of
    the force range (above and below r_on) is split into equal sub-ranges of at most
    max_step; a plateau's level is its sub-range midpoint, so every boundary step is at
    most max_step, and plateau boundaries sit where the reference curve crosses the
    sub-range edges (one of them at r_on)."""
    f_ha = f0 + (1 - f0) * u_a / u_p
    if not (0 < u_a < u_r and f_ha > f_rel and max_step > 0):
        raise ValueError("release plateaus need 0 < u_a < u_r and f_H(u_a) > f_release")
    amp = (f_ha - f_rel) / 2

    def ref_inverse(force):
        c = min(1.0, max(-1.0, (force - f_rel) / amp - 1.0))
        return u_a + (u_r - u_a) * math.acos(c) / math.pi

    r_on = (u_p + u_v) / 2
    parts = [(f_rel, f_ha)]
    exact = {}  # force edge -> exact travel (the part boundary lies at r_on)
    if u_a < r_on < u_r:
        f_on = f_rel + amp * (1 + math.cos(math.pi * (r_on - u_a) / (u_r - u_a)))
        parts = [(f_rel, f_on), (f_on, f_ha)]
        exact[f_on] = r_on
    edges = [f_rel]
    for lo, hi in parts:
        n = max(1, math.ceil((hi - lo) / max_step - 1e-12))
        edges += [lo + (i + 1) * (hi - lo) / n for i in range(n - 1)] + [hi]
    travel = [u_r] + [exact.get(e, ref_inverse(e)) for e in edges[1:-1]] + [u_a]
    # Plateau j spans forces [edges[j], edges[j + 1]] and travel [travel[j + 1], travel[j]].
    return [(travel[j + 1], travel[j], (edges[j] + edges[j + 1]) / 2) for j in range(len(edges) - 1)]


def drive_of(law: "SnapLaw", state: int, side: int) -> tuple[float, float]:
    """The (stiffness, target) the relay writes for a state, in joint coordinates."""
    if state in (UNARMED, ARMED):
        return law.k_pressed, law.target_pressed * side
    if state == RECOVERING and law.plateau_k:
        return law.k_pressed, law.target_pressed * side
    if state > RECOVERING and law.plateau_k:
        j = state - RECOVERING - 1
        return law.plateau_k[j], law.plateau_target[j] * side
    return law.k_released, law.target_released * (side if law.two_sided else 1)


def snap_laws(record: Mapping[str, Any], limits: Mapping[str, tuple[float, float]],
              production: Mapping[str, Any]) -> tuple[SnapLaw, ...]:
    """Build the laws for every snap joint present in ``limits``.

    ``limits`` maps joint name to (lower, upper); ``production`` maps joint name
    to the production drive record (``damping`` and ``force_limit`` attributes).
    """

    steps = record["release_unload_steps"]
    max_step = _value(steps, "max_level_step")
    plateau_fraction = _value(steps, "plateau_stiffness_fraction")
    laws = []
    for family, spec in record["families"].items():
        u_p, u_v, u_r = (_value(spec, k) for k in ("u_p_peak", "u_v_valley", "u_r_release"))
        f_v, f_rel, f0 = (_value(spec, k) for k in ("f_valley", "f_release", "f_preload"))
        u_a = _value(spec, "u_a_unload_rejoin")
        plateaus = release_plateaus(u_p, u_v, u_r, u_a, f_rel, f0, max_step)
        if not (0 < u_p < u_v < 1 and 0 < u_r < u_v and 0 <= f0 < 1 and 0 < f_rel < f_v < 1):
            raise ValueError(f"snap family {family!r} has an invalid shape")
        s_l = (f_v - f_rel) / (u_v - u_r)
        for joint in spec["joints"]:
            if joint not in limits:
                continue
            lower, upper = limits[joint]
            two_sided = lower < 0 < upper
            if not two_sided and not math.isclose(lower, 0.0, abs_tol=1e-12):
                raise ValueError(f"snap joint {joint!r} must start at 0 or be symmetric")
            travel = upper if two_sided else upper - lower
            fp = _value(record["peak_force"], joint)
            k_h = fp * (1 - f0) / (u_p * travel)
            k_l = s_l * fp / travel
            f_max = max(f0 + (1 - f0) * u_r / u_p, f_v + s_l * (1 - u_v))
            drive = production[joint]
            k_s = plateau_fraction * k_h
            laws.append(SnapLaw(
                joint=joint, family=family, two_sided=two_sided, q_p=u_p * travel, q_r=u_r * travel,
                q_v=u_v * travel,
                k_released=k_h, target_released=-f0 * fp / k_h,
                k_pressed=k_l, target_pressed=u_v * travel - f_v * fp / k_l,
                damping=float(drive.damping),
                force_limit=max(float(drive.force_limit), FORCE_LIMIT_MARGIN * f_max * fp),
                q_a=u_a * travel,
                plateau_lower=tuple(lower * travel for lower, _, _ in plateaus),
                plateau_k=tuple(k_s for _ in plateaus),
                # Restoring force level * Fp at the plateau's middle: k_s (q_mid - target).
                plateau_target=tuple((lower + upper) / 2 * travel - level * fp / k_s
                                     for lower, upper, level in plateaus),
            ))
    return tuple(laws)


def _next(law, state, side, q):
    """One relay transition from the joint position q (joint coordinates)."""
    signed = q * side
    if state == RELEASED:
        if q >= law.q_p:
            return UNARMED, 1
        if law.two_sided and q <= -law.q_p:
            return UNARMED, -1
        return RELEASED, side
    if state == UNARMED:
        if signed >= law.q_r and law.q_r > 0:
            return ARMED, side
        if signed < law.q_p:
            return RELEASED, side
        return UNARMED, side
    if state == ARMED:
        return (_releasing(law, signed), side) if signed <= law.q_r else (ARMED, side)
    if signed < law.q_a:
        return RELEASED, side
    if signed >= law.q_v:
        return ARMED, side
    return _releasing(law, signed), side


def _releasing(law, signed):
    """Releasing state for a position at or above q_a: the pressed branch above q_r,
    otherwise the plateau containing it (positions are re-evaluated on every switch)."""
    if signed > law.q_r or not law.plateau_lower:
        return RECOVERING
    for j, lower in enumerate(law.plateau_lower):
        if signed >= lower:
            return RECOVERING + 1 + j
    return RECOVERING + len(law.plateau_lower)


def advance(law: SnapLaw, state: int, side: int, q: float) -> tuple[int, int]:
    """The relay's state after reading q at the start of a step (production rule).

    A large press may cross the press and the arming point in one step, and a release
    may already lie below q_p (immediate arming when u_r <= u_p)."""
    new_state, new_side = _next(law, state, side, q)
    if new_state == UNARMED or new_state >= RECOVERING:
        after = _next(law, new_state, new_side, q)
        if (new_state, after[0]) == (UNARMED, ARMED) or (new_state >= RECOVERING and after[0] == RELEASED):
            new_state, new_side = after
    return new_state, new_side


def pressed_branch(state: int) -> bool:
    return state in (UNARMED, ARMED)


class PadRelay:
    """Relay state of one gamepad articulation. Not thread-safe; CPU PhysX."""

    def __init__(self, articulation, laws, joints, offsets, production, enabled=True):
        import numpy as np

        self._np = np
        self._get_qpos = articulation.get_qpos
        self._le, self._ge, self._count = np.less_equal, np.greater_equal, np.count_nonzero
        q = np.asarray(self._get_qpos())
        self._lo = np.full(q.shape, -np.inf, dtype=q.dtype)
        self._hi = np.full(q.shape, np.inf, dtype=q.dtype)
        self._below = np.empty(q.shape, dtype=bool)
        self._above = np.empty(q.shape, dtype=bool)
        self._laws = {offsets[law.joint]: law for law in laws}
        self._joints = {offsets[law.joint]: joints[law.joint] for law in laws}
        self._production = {offsets[law.joint]: production[law.joint] for law in laws}
        self._offset_by_name = {law.joint: offsets[law.joint] for law in laws}
        self._state = {offset: RELEASED for offset in self._laws}
        self._side = {offset: 1 for offset in self._laws}
        self._written = {offset: None for offset in self._laws}  # (stiffness, target) last written
        self._band_sink = None  # callable(lo, hi) pushing the bands to a C++ band gate
        self._enabled = bool(enabled)
        self.automatic = False  # set by attach(): the scene runs the relay before each step
        self.gpu = False  # set by attach(): GPU PhysX scene, snap law unavailable
        self._mode = {offset: (SNAP if self._enabled else PRODUCTION) for offset in self._laws}
        if self._enabled:
            for offset in self._laws:
                self._resync(offset, float(q[offset]))

    @property
    def enabled(self) -> bool:
        return self._enabled

    def enable(self) -> None:
        """Switch the snap law on (writes the snap drives, re-synced from the positions)."""
        if self._enabled:
            return
        self._enabled = True
        q = self._get_qpos()
        for offset in self._laws:
            self._resync(offset, float(q[offset]))
        self._push_bands()

    # Hot path ---------------------------------------------------------------
    def check(self) -> None:
        q = self._get_qpos()
        below, above = self._below, self._above
        if self._count(self._le(q, self._lo, out=below)) or self._count(self._ge(q, self._hi, out=above)):
            self._ge(q, self._hi, out=above)
            self._np.logical_or(below, above, out=below)
            self._switch(q)

    # Slow path --------------------------------------------------------------
    def _switch(self, q) -> None:
        for offset in self._np.flatnonzero(self._below):
            offset = int(offset)
            if offset not in self._laws or self._mode[offset] != SNAP:
                continue
            state, side = self._state[offset], self._side[offset]
            new_state, new_side = advance(self._laws[offset], state, side, float(q[offset]))
            if (new_state, new_side) != (state, side):
                self._apply(offset, new_state, new_side)
        self._push_bands()

    def _push_bands(self) -> None:
        if self._band_sink is not None:
            self._band_sink(self._lo, self._hi)

    def _bands(self, law, state, side):
        inf = math.inf
        if state == RELEASED:
            return (-law.q_p if law.two_sided else -inf), law.q_p
        if state == UNARMED:
            lo, hi = law.q_p, law.q_r
        elif state == ARMED:
            lo, hi = law.q_r, inf
        elif state == RECOVERING or not law.plateau_lower:  # releasing on the pressed branch
            lo, hi = (law.q_r, law.q_v) if law.plateau_lower else (law.q_a, law.q_v)
        else:  # releasing on plateau j: leave it below its lower or above its upper boundary
            j = state - RECOVERING - 1
            lo = law.plateau_lower[j]
            hi = law.q_r if j == 0 else law.plateau_lower[j - 1]
        if side < 0:
            lo, hi = -hi, -lo
        return lo, hi

    def _apply(self, offset, state, side) -> None:
        law = self._laws[offset]
        self._state[offset], self._side[offset] = state, side
        lo, hi = self._bands(law, state, side)
        if state == UNARMED and law.q_r <= law.q_p:
            # Arming is immediate when the release point lies below the press point.
            self._state[offset] = state = ARMED
            lo, hi = self._bands(law, state, side)
        self._lo[offset], self._hi[offset] = lo, hi
        drive = drive_of(law, state, side)
        if self._written[offset] == drive:
            return  # e.g. arming: same drive, only the bands change
        self._written[offset] = drive
        joint = self._joints[offset]
        joint.set_drive_properties(drive[0], law.damping, force_limit=law.force_limit)
        joint.set_drive_target(drive[1])

    def _resync(self, offset, q) -> None:
        law = self._laws[offset]
        side = -1 if (law.two_sided and q < 0) else 1
        signed = q * side
        if signed >= max(law.q_r, law.q_p):
            state = ARMED
        elif signed >= law.q_p:
            state = UNARMED
        else:
            state = RELEASED
        self._mode[offset] = SNAP
        self._apply(offset, state, side)

    # Handle integration -----------------------------------------------------
    def joint_names(self) -> tuple[str, ...]:
        return tuple(self._offset_by_name)

    def active_joint_names(self) -> tuple[str, ...]:
        """Snap joints whose drives the relay owns: all of them when enabled, none otherwise."""
        return tuple(self._offset_by_name) if self._enabled else ()

    def modes(self) -> dict[str, str]:
        return {name: self._mode[offset] for name, offset in self._offset_by_name.items()}

    def states(self) -> dict[str, str]:
        if not self._enabled:
            return {}
        names = {RELEASED: "released", UNARMED: "pressing", ARMED: "pressed"}
        return {name: names.get(self._state[offset], "releasing") for name, offset in self._offset_by_name.items()}

    def script(self, name: str) -> None:
        """Hand one joint to scripted targets: production linear drive, relay off."""
        offset = self._offset_by_name.get(name)
        if not self._enabled or offset is None or self._mode[offset] == SCRIPTED:
            return  # disabled: the production drive is already in place
        self._mode[offset] = SCRIPTED
        self._written[offset] = None
        self._lo[offset], self._hi[offset] = -math.inf, math.inf
        drive = self._production[offset]
        self._joints[offset].set_drive_properties(drive.stiffness, drive.damping, force_limit=drive.force_limit)
        self._push_bands()

    def restore(self) -> None:
        """Return every scripted joint to the snap law, re-synced from its position."""
        if not self._enabled:
            return
        q = self._get_qpos()
        changed = False
        for offset, mode in self._mode.items():
            if mode == SCRIPTED:
                self._resync(offset, float(q[offset]))
                changed = True
        if changed:
            self._push_bands()


class SceneSnapRelay:
    """The scene's relay. With the band gate (a5) each pad registers a C++ band check
    and Python runs only on steps where some snap joint leaves its band; with only the
    plain hook one callback per scene checks every pad; otherwise updates are manual."""

    def __init__(self, system):
        self.pads: list[PadRelay] = []
        self.system = system
        self.handle = None
        self.band_handles: list[int] = []
        self.band_gate = callable(getattr(system, BAND_REGISTER, None))
        register = getattr(system, HOOK_REGISTER, None)
        if not self.band_gate and callable(register):
            self.handle = register(self.step)

    @property
    def automatic(self) -> bool:
        return self.band_gate or self.handle is not None

    def add(self, pad: PadRelay, articulation) -> None:
        self.pads.append(pad)
        if self.band_gate:
            handle = getattr(self.system, BAND_REGISTER)(articulation, pad._lo, pad._hi, pad.check)
            setter = self.system.set_pre_step_bands
            pad._band_sink = lambda lo, hi, handle=handle: setter(handle, lo, hi)
            self.band_handles.append(handle)

    def step(self) -> None:
        for pad in self.pads:
            if pad.enabled:
                pad.check()


def attach(scene, articulation, laws, joints, offsets, production, *, sapien_version=None) -> PadRelay:
    """Register a pad with its scene's relay; warn when it cannot run automatically."""

    system = getattr(scene, "physx_system", None)
    if type(system).__name__ == "PhysxGpuSystem":
        pad = PadRelay(articulation, laws, joints, offsets, production, enabled=False)
        pad.gpu = True
        warnings.warn(
            "The snap-switch relay supports CPU PhysX only; on this GPU scene the snap law is disabled "
            "and the buttons keep the production linear drive. Loading continues.",
            SnapUpdateWarning, stacklevel=3)
        return pad
    relay = getattr(scene, _SCENE_ATTRIBUTE, None)
    if relay is None:
        relay = SceneSnapRelay(system)
        setattr(scene, _SCENE_ATTRIBUTE, relay)
    pad = PadRelay(articulation, laws, joints, offsets, production, enabled=relay.automatic)
    pad.automatic = relay.automatic
    relay.add(pad, articulation)
    if not relay.automatic and len(relay.pads) == 1:
        warnings.warn(
            f"SAPIEN {sapien_version or '(unknown)'} has no PhysxSystem.{HOOK_REGISTER} (added in "
            "3.0.3+concon.physx5.6.1.a5), so the snap law is disabled: the buttons keep the production "
            "linear drive (no snap) while signals still follow travel. To use the snap law, call "
            "pad.enable_snap(manual=True) and then xbox_gamepad_physics.robotwin.update_snap(scene) "
            "before every scene.step(). Loading continues.",
            SnapUpdateWarning, stacklevel=3)
    return pad


def update_snap(scene) -> None:
    """Manual relay update for SAPIEN builds without the pre-step hook (a3, a4); it advances
    only pads that opted in with ``enable_snap(manual=True)``."""

    relay = getattr(getattr(scene, "scene", scene), _SCENE_ATTRIBUTE, None)
    if relay is not None and not relay.automatic:
        relay.step()
