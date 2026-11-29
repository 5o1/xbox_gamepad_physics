"""Armed snap relay: state machine, drive writes and scene registration, without SAPIEN."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
import warnings

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from xbox_gamepad_physics.robotwin import snap

T = 1e-3
PRODUCTION = SimpleNamespace(stiffness=1500.0, damping=0.05, force_limit=3.0)


class Joint:
    def __init__(self):
        self.writes = []

    def set_drive_properties(self, stiffness, damping, *, force_limit):
        self.writes.append(("drive", stiffness, damping, force_limit))

    def set_drive_target(self, target):
        self.writes.append(("target", target))


class Articulation:
    def __init__(self, n=2):
        self.q = np.zeros(n, dtype=np.float32)

    def get_qpos(self):
        return self.q.copy()


def record(u_r=0.6, f0=0.3, dpad=False, u_p=0.35):
    def p(value):
        return {"value": value, "unit": "1", "evidence": [], "missing_reason": None}
    family = {"joints": ["dpad" if dpad else "button"], "u_p_peak": p(u_p), "u_v_valley": p(0.75),
              "u_r_release": p(u_r), "u_a_unload_rejoin": p(0.25), "f_valley": p(0.5),
              "f_release": p(0.35), "f_preload": p(f0)}
    return {"families": {"f": family},
            "peak_force": {"dpad" if dpad else "button": {"value": 1.0, "unit": "N", "evidence": []}},
            "release_unload_steps": {"max_level_step": p(0.1), "plateau_stiffness_fraction": p(0.001)}}


def make(u_r=0.6, f0=0.3, dpad=False, u_p=0.35):
    name = "dpad" if dpad else "button"
    limits = {name: (-T, T) if dpad else (0.0, T)}
    laws = snap.snap_laws(record(u_r, f0, dpad, u_p), limits, {name: PRODUCTION})
    art, joint = Articulation(), Joint()
    pad = snap.PadRelay(art, laws, {name: joint}, {name: 1}, {name: PRODUCTION})
    return pad, art, joint, laws[0], name


def step(pad, art, u):
    art.q[1] = u * T
    pad.check()
    return pad.states()


class SnapLawTest(unittest.TestCase):
    def test_branch_drives_reproduce_the_force_curve(self):
        _, _, _, law, _ = make()
        force = lambda k, target, u: k * (u * T - target)  # restoring force in N
        self.assertAlmostEqual(force(law.k_released, law.target_released, 0.0), 0.3)
        self.assertAlmostEqual(force(law.k_released, law.target_released, 0.35), 1.0)
        self.assertAlmostEqual(force(law.k_pressed, law.target_pressed, 0.75), 0.5)
        self.assertAlmostEqual(force(law.k_pressed, law.target_pressed, 0.6), 0.35)
        self.assertGreater(force(law.k_pressed, law.target_pressed, 0.35), 0)  # no pull-in above u_p
        self.assertGreaterEqual(law.force_limit, PRODUCTION.force_limit)
        self.assertGreaterEqual(law.force_limit, snap.FORCE_LIMIT_MARGIN * (0.3 + 0.7 * 0.6 / 0.35))


class ArmedRelayTest(unittest.TestCase):
    def test_press_arm_release_and_no_writes_while_steady(self):
        pad, art, joint, law, name = make()
        joint.writes.clear()
        for _ in range(5):
            self.assertEqual(step(pad, art, 0.2)[name], "released")
        self.assertEqual(joint.writes, [])
        self.assertEqual(step(pad, art, 0.36)[name], "pressing")
        self.assertEqual(joint.writes[-1], ("target", law.target_pressed))
        self.assertEqual(step(pad, art, 0.55)[name], "pressing")  # q <= q_r but not armed: no release
        writes = len(joint.writes)
        self.assertEqual(step(pad, art, 0.61)[name], "pressed")
        self.assertEqual(step(pad, art, 0.9)[name], "pressed")
        self.assertEqual(len(joint.writes), writes)  # arming keeps the pressed branch: no write
        self.assertEqual(step(pad, art, 0.59)[name], "releasing")
        self.assertEqual(joint.writes[-1], ("target", law.plateau_target[0]))
        writes = len(joint.writes)
        # Still above u_p right after the release: no press until the key is back below u_a.
        self.assertEqual(step(pad, art, 0.59)[name], "releasing")
        self.assertEqual(len(joint.writes), writes)  # same plateau: no write
        self.assertEqual(step(pad, art, 0.4)[name], "releasing")
        self.assertEqual(joint.writes[-1], ("target", snap.drive_of(law, snap._releasing(law, 0.4 * T), 1)[1]))
        self.assertEqual(step(pad, art, 0.3)[name], "releasing")  # below u_p, above u_a
        self.assertEqual(step(pad, art, 0.2)[name], "released")
        self.assertEqual(joint.writes[-1], ("target", law.target_released))
        self.assertEqual(step(pad, art, 0.36)[name], "pressing")

    def test_pressed_again_while_releasing(self):
        pad, art, joint, law, name = make()
        for u in (0.4, 0.7, 0.59):
            step(pad, art, u)
        self.assertEqual(pad.states()[name], "releasing")
        self.assertEqual(step(pad, art, 0.7)[name], "releasing")  # below u_v: hysteresis
        self.assertEqual(step(pad, art, 0.76)[name], "pressed")
        self.assertEqual(joint.writes[-1], ("target", law.target_pressed))

    def test_aborted_press_returns_released_below_u_p(self):
        pad, art, joint, law, name = make()
        self.assertEqual(step(pad, art, 0.4)[name], "pressing")
        self.assertEqual(step(pad, art, 0.5)[name], "pressing")
        self.assertEqual(step(pad, art, 0.34)[name], "released")
        self.assertEqual(joint.writes[-1], ("target", law.target_released))

    def test_immediate_arming_when_release_is_below_press(self):
        pad, art, _, _, name = make(u_r=0.3)
        self.assertEqual(step(pad, art, 0.36)[name], "pressed")
        self.assertEqual(step(pad, art, 0.31)[name], "pressed")
        self.assertEqual(step(pad, art, 0.29)[name], "releasing")  # on the unload staircase
        self.assertEqual(step(pad, art, 0.24)[name], "released")  # below u_a

    def test_large_jump_crosses_press_and_arm_in_one_step(self):
        pad, art, _, _, name = make()
        self.assertEqual(step(pad, art, 0.95)[name], "pressed")

    def test_two_sided_rocker_mirrors_the_law(self):
        pad, art, joint, law, name = make(f0=0.0, dpad=True)
        self.assertEqual(law.target_released, 0.0)
        self.assertEqual(step(pad, art, -0.2)[name], "released")
        self.assertEqual(step(pad, art, -0.36)[name], "pressing")
        self.assertEqual(joint.writes[-1], ("target", -law.target_pressed))
        self.assertEqual(step(pad, art, -0.7)[name], "pressed")
        self.assertEqual(step(pad, art, -0.59)[name], "releasing")
        self.assertEqual(step(pad, art, 0.0)[name], "released")
        self.assertEqual(step(pad, art, 0.4)[name], "pressing")
        self.assertEqual(joint.writes[-1], ("target", law.target_pressed))


class ReleaseStaircaseTest(unittest.TestCase):
    """Releasing follows the reference unload segment as flat plateaus (owner 2026-11-30)."""

    def restoring(self, law, state, u, side=1):
        k, target = snap.drive_of(law, state, side)
        return k * (u * T * side - target) * side  # in Fp (Fp = 1 N here)

    def check_family(self, f0, dpad, u_p=0.35, u_v=0.75):
        _, _, _, law, _ = make(f0=f0, dpad=dpad, u_p=u_p)
        plateaus = snap.release_plateaus(u_p, u_v, 0.6, 0.25, 0.35, f0, 0.1)
        r_on = (u_p + u_v) / 2
        f_ha = f0 + (1 - f0) * 0.25 / u_p
        self.assertAlmostEqual(plateaus[0][1], 0.6)
        self.assertAlmostEqual(plateaus[-1][0], 0.25)
        self.assertIn(r_on, [lower for lower, _, _ in plateaus])  # a boundary exactly at r_on
        for (lower, upper, level), j in zip(plateaus, range(len(plateaus))):
            self.assertLess(lower, upper)
            self.assertFalse(lower < r_on < upper, "a plateau spans r_on")
            self.assertAlmostEqual(self.restoring(law, snap.RECOVERING + 1 + j, (lower + upper) / 2), level, places=9)
        # Walk a position-held release from u_r to below u_a: every force step is <= 0.1 Fp
        # (plus the tiny plateau slope), where it was f_H(u_r) - f_release before.
        u_values = [0.6 - i * 1e-4 for i in range(3600)]
        state, side, forces = snap.ARMED, 1, [self.restoring(law, snap.ARMED, 0.6)]
        for u in u_values:
            state, side = snap.advance(law, state, side, u * T)
            forces.append(self.restoring(law, state, u))
        steps = [b - a for a, b in zip(forces, forces[1:])]
        self.assertLessEqual(max(steps), 0.1 + 1e-3)
        self.assertGreater(min(steps), -1e-3)  # rises monotonically on the way back
        self.assertEqual(state, snap.RELEASED)
        self.assertAlmostEqual(forces[-1], f0 + (1 - f0) * u_values[-1] / u_p, places=9)
        self.assertLessEqual(abs(f_ha - plateaus[-1][2]), 0.1)
        return plateaus

    def test_rubber_dome_staircase(self):
        plateaus = self.check_family(0.3, False)
        self.assertEqual(len(plateaus), 6)

    def test_dpad_staircase(self):
        plateaus = self.check_family(0.0, True, u_p=0.4)
        self.assertEqual(len(plateaus), 4)

    def test_load_rising_after_a_release_rests_on_the_pressed_branch(self):
        pad, art, joint, law, name = make()
        for u in (0.4, 0.9, 0.59):
            step(pad, art, u)
        self.assertEqual(pad.states()[name], "releasing")
        # Pushed back above u_r while releasing: the pressed branch, not a plateau, so a
        # rising load rests there instead of cycling between u_r and u_v.
        self.assertEqual(step(pad, art, 0.65)[name], "releasing")
        self.assertEqual(snap.drive_of(law, pad._state[1], 1), (law.k_pressed, law.target_pressed))
        self.assertEqual(step(pad, art, 0.59)[name], "releasing")
        self.assertEqual(snap.drive_of(law, pad._state[1], 1), (law.plateau_k[0], law.plateau_target[0]))

    def test_one_write_per_plateau_during_a_release(self):
        pad, art, joint, law, name = make()
        for u in (0.4, 0.9):
            step(pad, art, u)
        joint.writes.clear()
        for i in range(700):
            step(pad, art, 0.9 - i * 1e-3)
        self.assertEqual(pad.states()[name], "released")
        targets = [w for w in joint.writes if w[0] == "target"]
        self.assertEqual(len(targets), len(law.plateau_lower) + 1)  # each plateau, then the released branch


class ScriptedModeTest(unittest.TestCase):
    def test_round_trip_resyncs_from_the_held_position(self):
        pad, art, joint, law, name = make()
        pad.script(name)
        self.assertEqual(pad.modes()[name], snap.SCRIPTED)
        self.assertEqual(joint.writes[-1], ("drive", PRODUCTION.stiffness, PRODUCTION.damping, PRODUCTION.force_limit))
        writes = len(joint.writes)
        for u in (0.5, 0.9, 0.1):
            step(pad, art, u)
        self.assertEqual(len(joint.writes), writes)  # the relay leaves scripted joints alone
        for held, expected in ((0.45, "pressing"), (0.8, "pressed"), (0.1, "released")):
            pad.script(name)
            art.q[1] = held * T
            pad.restore()
            self.assertEqual(pad.modes()[name], snap.SNAP)
            self.assertEqual(pad.states()[name], expected, held)


class SceneRegistrationTest(unittest.TestCase):
    def _attach(self, system):
        scene = SimpleNamespace(physx_system=system)
        _, _, _, law, name = make()
        art, joint = Articulation(), Joint()
        self.joint = joint
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            pad = snap.attach(scene, art, (law,), {name: joint}, {name: 1}, {name: PRODUCTION}, sapien_version="x")
        return scene, pad, art, [w for w in caught if issubclass(w.category, snap.SnapUpdateWarning)]

    def test_hook_registers_one_callback_per_scene(self):
        callbacks = []
        system = SimpleNamespace(register_pre_step_callback=lambda f: callbacks.append(f) or len(callbacks))
        scene, pad, art, caught = self._attach(system)
        self.assertEqual(caught, [])
        relay = getattr(scene, snap._SCENE_ATTRIBUTE)
        self.assertTrue(relay.automatic)
        self.assertEqual(len(callbacks), 1)
        _, _, _, law, name = make()
        second = snap.attach(scene, Articulation(), (law,), {name: Joint()}, {name: 1}, {name: PRODUCTION})
        self.assertEqual(len(callbacks), 1)
        self.assertEqual(relay.pads, [pad, second])
        art.q[1] = 0.9 * T
        callbacks[0]()
        self.assertEqual(pad.states()["button"], "pressed")

    def test_band_gate_registers_per_pad_and_pushes_bands_on_switch(self):
        registered, pushed = [], []

        def register(articulation, lo, hi, callback):
            registered.append((articulation, lo.copy(), hi.copy(), callback))
            return len(registered)

        system = SimpleNamespace(register_pre_step_band_callback=register,
                                 set_pre_step_bands=lambda handle, lo, hi: pushed.append((handle, lo.copy(), hi.copy())),
                                 register_pre_step_callback=lambda f: self.fail("plain hook used with a band gate"))
        scene, pad, art, caught = self._attach(system)
        self.assertEqual(caught, [])
        self.assertTrue(getattr(scene, snap._SCENE_ATTRIBUTE).automatic)
        _, lo, hi, callback = registered[0]
        self.assertEqual(float(hi[1]), np.float32(0.35 * T))
        art.q[1] = 0.9 * T
        callback()  # what C++ calls when q leaves the band
        self.assertEqual(pad.states()["button"], "pressed")
        handle, lo, hi = pushed[-1]
        self.assertEqual(handle, 1)
        self.assertEqual(float(lo[1]), np.float32(0.6 * T))
        self.assertTrue(math.isinf(float(hi[1])))

    def test_no_hook_keeps_the_production_drive_until_manual_opt_in(self):
        scene, pad, art, caught = self._attach(SimpleNamespace())
        self.assertEqual(len(caught), 1)
        self.assertIn("enable_snap(manual=True)", str(caught[0].message))
        self.assertIn("update_snap(scene)", str(caught[0].message))
        # Disabled: no drive writes at load, so the loader's production drive stays as it was.
        self.assertEqual(self.joint.writes, [])
        self.assertFalse(pad.enabled)
        self.assertEqual(pad.modes(), {"button": snap.PRODUCTION})
        self.assertEqual(pad.states(), {})
        self.assertEqual(pad.active_joint_names(), ())
        art.q[1] = 0.9 * T
        snap.update_snap(scene)  # does nothing for a pad that did not opt in
        pad.script("button")
        pad.restore()
        self.assertEqual(self.joint.writes, [])
        # Opt-in: the snap law is written, re-synced from the position, and update_snap drives it.
        pad.enable()
        self.assertEqual(pad.modes(), {"button": snap.SNAP})
        self.assertEqual(pad.states()["button"], "pressed")
        self.assertNotEqual(self.joint.writes, [])
        art.q[1] = 0.5 * T
        snap.update_snap(scene)
        self.assertEqual(pad.states()["button"], "releasing")

    def test_gpu_scene_keeps_the_production_drive(self):
        class PhysxGpuSystem:
            pass
        scene, pad, art, caught = self._attach(PhysxGpuSystem())
        self.assertEqual(len(caught), 1)
        self.assertIn("CPU PhysX only", str(caught[0].message))
        self.assertTrue(pad.gpu)
        self.assertFalse(pad.enabled)
        self.assertEqual(self.joint.writes, [])
        self.assertEqual(pad.modes(), {"button": snap.PRODUCTION})


if __name__ == "__main__":
    unittest.main()
