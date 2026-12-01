"""Snap relay on the built pad (SAPIEN a5): A and D-pad up contact-flip regression.

CPU PhysX, 1 ms, option on, no renderer. A quasi-static joint-force ramp 0 -> 2 Fp -> 0
(0.001 Fp per step) on each control must give the relay sequence released -> pressing ->
pressed -> releasing -> released, exactly two contact flips, and transitions at the loads
of the snap law: pressing when the load reaches the peak (1.0 Fp at u_p), releasing when it
falls to f_release (0.35 Fp). The tolerance (0.05 Fp = 50 ramp steps) covers the dynamic lag.
"""
from importlib import metadata
from pathlib import Path
import sys
import unittest
import warnings

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from xbox_gamepad_physics.robotwin.physical import NATIVE_D6_SAPIEN_VERSION

HOOK_VERSIONS = ("3.0.3+concon.physx5.6.1.a5", NATIVE_D6_SAPIEN_VERSION)
try:
    INSTALLED = metadata.version("sapien")
except metadata.PackageNotFoundError:
    INSTALLED = None

SEQUENCE = ["released", "pressing", "pressed", "releasing", "released"]
RAMP = 2000  # steps from 0 to 2 Fp and back
TOLERANCE_FP = 0.05


@unittest.skipUnless(INSTALLED in HOOK_VERSIONS, "requires a SAPIEN wheel with native pre-step callbacks")
class PadSnapFlipTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from xbox_gamepad_physics.errors import ResourceNotFoundError
        from xbox_gamepad_physics.resources import resource_path
        try:
            resource_path("robotwin", "full_controls", "mobility.urdf", prepare=False)
        except ResourceNotFoundError as error:
            raise unittest.SkipTest(f"built full_controls resources are unavailable: {error}")
        import numpy as np
        import sapien
        from xbox_gamepad_physics.robotwin import load_into_scene
        cls.np = np
        sapien.physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=True)
        try:
            scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        finally:
            sapien.physx.set_scene_config()
        scene.set_timestep(0.001)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            cls.pad = load_into_scene(scene, sapien.Pose([0, 0, 0.1]), True, attach_visual=False)
        cls.scene = scene
        from xbox_gamepad_physics.robotwin.snap import packaged_snap_record
        cls.record = packaged_snap_record()

    def _ramp(self, joint, channel, sign, peak_key):
        np, pad, art = self.np, self.pad, self.pad.articulation
        fp = float(self.record["peak_force"][peak_key]["value"])
        index = pad._binding(joint).qpos_offset
        base = np.asarray(art.get_qf(), dtype=np.float32).copy()
        states, contacts, levels, travel = [], [], [], []
        for i in range(2 * RAMP):
            level = 2.0 * (i / RAMP if i < RAMP else (2 * RAMP - i) / RAMP)
            qf = base.copy()
            qf[index] += sign * level * fp
            art.set_qf(qf)
            self.scene.step()
            states.append(pad.snap_states()[joint])
            contacts.append(pad.gamepad_state().channel(channel))
            levels.append(level)
            travel.append(pad.travel()[channel])
        art.set_qf(base)
        for _ in range(200):
            self.scene.step()
        changes = [i for i in range(len(states)) if i == 0 or states[i] != states[i - 1]]
        return states, changes, contacts, levels, travel

    def _check(self, joint, channel, sign, peak_key, family):
        states, changes, contacts, levels, travel = self._ramp(joint, channel, sign, peak_key)
        self.assertEqual([states[i] for i in changes], SEQUENCE)
        flips = sum(1 for a, b in zip(contacts, contacts[1:]) if a != b)
        self.assertEqual(flips, 2)
        self.assertEqual(contacts[-1], 0.0)
        self.assertGreaterEqual(max(travel), 0.99)
        f_release = float(self.record["families"][family]["f_release"]["value"])
        self.assertAlmostEqual(levels[changes[1]], 1.0, delta=TOLERANCE_FP)       # pressing at the peak
        self.assertAlmostEqual(levels[changes[3]], f_release, delta=TOLERANCE_FP)  # releasing at f_release
        # The contact closes while the key is pressed and opens only after the release began.
        on = next(i for i in range(1, len(contacts)) if contacts[i] != contacts[i - 1])
        off = next(i for i in range(on + 1, len(contacts)) if contacts[i] != contacts[i - 1])
        self.assertIn(states[on], ("pressing", "pressed"))
        self.assertGreaterEqual(off, changes[3])

    def test_a_button(self):
        self._check("a_press", "south", 1.0, "a_press", "rubber_dome_v1")

    def test_dpad_up(self):
        self._check("dpad_vertical", "dpad_up", -1.0, "dpad_vertical", "dpad_metal_dome_v1")


@unittest.skipUnless(INSTALLED in HOOK_VERSIONS, "requires a SAPIEN wheel with native pre-step callbacks")
class PadReleaseSweepTest(unittest.TestCase):
    """Owner 2026-11-30 ("修"): the releasing staircase must not create a rest at r_on.

    A quasi-static joint-force sweep 0 -> 1.2 Fp (1 s), hold 0.2 s, 1.2 Fp -> 0 (2 s), at 1 and
    4 ms. A rest is |du| < 1e-4 per step for 20 ms with u inside (u_a, u_r); none may occur
    (a falling load leaves every plateau), in particular none within 0.01 of r_on."""

    def sweep(self, dt, joint, channel, sign):
        from xbox_gamepad_physics.errors import ResourceNotFoundError
        from xbox_gamepad_physics.resources import resource_path
        try:
            resource_path("robotwin", "full_controls", "mobility.urdf", prepare=False)
        except ResourceNotFoundError as error:
            self.skipTest(f"built full_controls resources are unavailable: {error}")
        import numpy as np
        import sapien
        from xbox_gamepad_physics.robotwin import load_into_scene
        from xbox_gamepad_physics.robotwin.snap import packaged_snap_record
        record = packaged_snap_record()
        sapien.physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=True)
        try:
            scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        finally:
            sapien.physx.set_scene_config()
        scene.set_timestep(dt)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            pad = load_into_scene(scene, sapien.Pose([0, 0, 0.1]), True, attach_visual=False)
        law = next(law for law in pad._snap._laws.values() if law.joint == joint)
        spec = record["families"][law.family]
        u_p, u_v = (float(spec[k]["value"]) for k in ("u_p_peak", "u_v_valley"))
        travel, r_on = law.q_v / u_v, (u_p + u_v) / 2
        u_a, u_r = law.q_a / travel, law.q_r / travel
        fp = float(record["peak_force"][joint]["value"])
        art = pad.articulation
        index = pad._binding(joint).qpos_offset
        base = np.asarray(art.get_qf(), dtype=np.float32).copy()
        n1, n2, n3 = int(1.0 / dt), int(0.2 / dt), int(2.0 / dt)
        loads = [1.2 * i / n1 for i in range(n1)] + [1.2] * n2 + [1.2 * (1 - i / n3) for i in range(n3)] + [0.0] * int(0.3 / dt)
        u, states, contacts = [], [], []
        for level in loads:
            qf = base.copy()
            qf[index] += sign * level * fp
            art.set_qf(qf)
            scene.step()
            u.append(abs(float(art.get_qpos()[index])) / travel)
            states.append(pad.snap_states()[joint])
            contacts.append(pad.gamepad_state().channel(channel))
        u = np.asarray(u)
        still = np.r_[False, np.abs(np.diff(u)) < 1e-4] & (u > u_a) & (u < u_r)
        window, rests, i = max(1, int(0.02 / dt)), [], 0
        while i < len(u):
            if still[i]:
                j = i
                while j < len(u) and still[j]:
                    j += 1
                if j - i >= window:
                    rests.append((round(i * dt, 3), round((j - i) * dt, 3), float(np.mean(u[i:j])), float(np.mean(loads[i:j]))))
                i = j
            else:
                i += 1
        sequence = [s for k, s in enumerate(states) if k == 0 or s != states[k - 1]]
        self.assertEqual(sequence, ["released", "pressing", "pressed", "releasing", "released"])
        self.assertEqual(sum(1 for a, b in zip(contacts, contacts[1:]) if a != b), 2)
        self.assertFalse(any(abs(r[2] - r_on) < 0.01 for r in rests), f"rest at r_on: {rests}")
        self.assertEqual(rests, [], "rests inside (u_a, u_r) as (start s, seconds, u, load Fp)")

    def test_a_button_1ms(self):
        self.sweep(0.001, "a_press", "south", 1.0)

    def test_a_button_4ms(self):
        self.sweep(0.004, "a_press", "south", 1.0)

    def test_dpad_up_1ms(self):
        self.sweep(0.001, "dpad_vertical", "dpad_up", -1.0)

    def test_dpad_up_4ms(self):
        self.sweep(0.004, "dpad_vertical", "dpad_up", -1.0)


def _has_pre_step_hook():
    try:
        import sapien
    except ImportError:
        return None
    return hasattr(sapien.physx.PhysxSystem, "register_pre_step_callback")


@unittest.skipUnless(_has_pre_step_hook() is False, "requires a SAPIEN build without the pre-step hook (a3, a4)")
class PadWithoutHookTest(unittest.TestCase):
    """Without the pre-step hook the snap law is disabled at load: the snap buttons keep the
    production linear drive exactly; enable_snap(manual=True) plus update_snap() opts in."""

    def setUp(self):
        from xbox_gamepad_physics.errors import ResourceNotFoundError
        from xbox_gamepad_physics.resources import resource_path
        try:
            resource_path("robotwin", "full_controls", "mobility.urdf", prepare=False)
        except ResourceNotFoundError as error:
            self.skipTest(f"built full_controls resources are unavailable: {error}")
        import sapien
        from xbox_gamepad_physics.robotwin import SnapUpdateWarning, load_into_scene
        self.sapien = sapien
        self.scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        self.scene.set_timestep(0.001)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            self.pad = load_into_scene(self.scene, sapien.Pose([0, 0, 0.1]), True, attach_visual=False)
        self.snap_warnings = [str(w.message) for w in caught if issubclass(w.category, SnapUpdateWarning)]

    def test_production_drive_is_kept_and_reported(self):
        pad = self.pad
        self.assertEqual(len(self.snap_warnings), 1)
        self.assertIn("enable_snap(manual=True)", self.snap_warnings[0])
        modes = pad.snap_modes()
        self.assertEqual(len(modes), 12)
        self.assertEqual(set(modes.values()), {"production"})
        self.assertEqual(pad.snap_states(), {})
        relay = pad._snap
        for name, offset in relay._offset_by_name.items():
            joint, drive = relay._joints[offset], relay._production[offset]
            self.assertEqual(float(joint.stiffness), float(self._f32(drive.stiffness)), name)
            self.assertEqual(float(joint.damping), float(self._f32(drive.damping)), name)
            self.assertEqual(float(joint.force_limit), float(self._f32(drive.force_limit)), name)
            self.assertEqual(float(joint.get_drive_target()[0]), float(self._f32(pad._passive_targets[name])), name)

    @staticmethod
    def _f32(value):
        import numpy as np
        return np.float32(value)

    def test_manual_opt_in_runs_the_snap_law(self):
        import numpy as np
        from xbox_gamepad_physics.robotwin import update_snap
        from xbox_gamepad_physics.robotwin.snap import packaged_snap_record
        pad = self.pad
        with self.assertRaises(ValueError):
            pad.enable_snap()
        pad.enable_snap(manual=True)
        self.assertEqual(set(pad.snap_modes().values()), {"snap"})
        relay = pad._snap
        offset = relay._offset_by_name["a_press"]
        law = relay._laws[offset]
        self.assertAlmostEqual(float(relay._joints[offset].stiffness), law.k_released, places=2)
        fp = float(packaged_snap_record()["peak_force"]["a_press"]["value"])
        art, index = pad.articulation, pad._binding("a_press").qpos_offset
        base = np.asarray(art.get_qf(), dtype=np.float32).copy()
        states = []
        for i in range(4000):
            level = 2.0 * (i / 2000 if i < 2000 else (4000 - i) / 2000)
            qf = base.copy()
            qf[index] += level * fp
            art.set_qf(qf)
            update_snap(self.scene)
            self.scene.step()
            states.append(pad.snap_states()["a_press"])
        sequence = [s for k, s in enumerate(states) if k == 0 or s != states[k - 1]]
        self.assertEqual(sequence, ["released", "pressing", "pressed", "releasing", "released"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
