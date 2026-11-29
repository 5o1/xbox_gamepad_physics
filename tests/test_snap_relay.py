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


def record(u_r=0.6, f0=0.3, dpad=False):
    def p(value):
        return {"value": value, "unit": "1", "evidence": [], "missing_reason": None}
    family = {"joints": ["dpad" if dpad else "button"], "u_p_peak": p(0.35), "u_v_valley": p(0.75),
              "u_r_release": p(u_r), "u_a_unload_rejoin": p(0.25), "f_valley": p(0.5),
              "f_release": p(0.35), "f_preload": p(f0)}
    return {"families": {"f": family},
            "peak_force": {"dpad" if dpad else "button": {"value": 1.0, "unit": "N", "evidence": []}}}


def make(u_r=0.6, f0=0.3, dpad=False):
    name = "dpad" if dpad else "button"
    limits = {name: (-T, T) if dpad else (0.0, T)}
    laws = snap.snap_laws(record(u_r, f0, dpad), limits, {name: PRODUCTION})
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
        self.assertEqual(joint.writes[-1], ("target", law.target_released))
        writes = len(joint.writes)
        # Still above u_p right after the release: no press until the key is back below u_p.
        self.assertEqual(step(pad, art, 0.59)[name], "releasing")
        self.assertEqual(step(pad, art, 0.4)[name], "releasing")
        self.assertEqual(step(pad, art, 0.2)[name], "released")
        self.assertEqual(len(joint.writes), writes)  # same released branch: no write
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
        self.assertEqual(step(pad, art, 0.29)[name], "released")  # releasing ends at once below u_p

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

    def test_no_hook_warns_and_update_snap_drives_the_relay(self):
        scene, pad, art, caught = self._attach(SimpleNamespace())
        self.assertEqual(len(caught), 1)
        self.assertIn("update_snap(scene)", str(caught[0].message))
        art.q[1] = 0.9 * T
        snap.update_snap(scene)
        self.assertEqual(pad.states()["button"], "pressed")


if __name__ == "__main__":
    unittest.main()
