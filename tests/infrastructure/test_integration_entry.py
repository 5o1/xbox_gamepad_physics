"""The public integration path is discoverable and diagnostics are read-only."""
import contextlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from xbox_gamepad_physics import cli, integration
from xbox_gamepad_physics.robotwin import diagnostics, scene as public_scene


class BoundSceneConfig:
    enable_external_forces_every_iteration = False

    def __init__(self, tgs):
        self.enable_tgs = tgs
        self.enable_external_forces_every_iteration = False
        self.gravity = (0.0, 0.0, -9.81)


class UnboundSceneConfig:
    def __init__(self, tgs):
        self.enable_tgs = tgs
        self.gravity = (0.0, 0.0, -9.81)


class FakeScenePhysx:
    """Global PhysX scene config holder recording every set_scene_config call."""

    def __init__(self, *, tgs, bound=True):
        self.PhysxSceneConfig = BoundSceneConfig if bound else UnboundSceneConfig
        self.current = self.PhysxSceneConfig(tgs)
        self.calls = []

    def get_scene_config(self):
        return self.current

    def set_scene_config(self, config):
        self.calls.append(config.enable_external_forces_every_iteration)
        self.current = config


class Entity:
    def __init__(self, name="", components=(), pose=None):
        self.name, self.components, self.pose = name, components, pose


class Articulation:
    name = "test"

    def __init__(self, entity):
        self.entity = entity

    def get_links(self):
        return [NS(name="controller_body", entity=self.entity)]

    def get_active_joints(self):
        return [NS(name="left_stick_x")]


class DiagnosticTest(unittest.TestCase):
    def make_scene(self):
        root = Entity("controller_body", pose=NS(p=[0, 0, 0.8]))
        art = Articulation(root)
        scene = NS(create_urdf_loader=lambda: None,
                   get_all_articulations=lambda: [art], get_entities=lambda: [root])
        fake = NS(physx=NS(PhysxCollisionShapePlane=type("Plane", (), {}),
                          PhysxRigidStaticComponent=type("Static", (), {}),
                          PhysxCollisionShapeBox=type("Box", (), {})),
                  render=NS(get_camera_shader_dir=lambda: "/shaders/default"))
        return scene, art, fake

    def test_direct_urdf_and_official_load_are_distinguished(self):
        scene, art, fake = self.make_scene()
        with mock.patch.object(diagnostics, "require_sapien", return_value=fake):
            result = diagnostics.diagnose_scene(scene)
            self.assertFalse(result["gamepads"][0]["via_load_into_scene"])
            self.assertIn("direct_urdf", [item["code"] for item in result["findings"]])
            diagnostics._mark_loaded(scene, art, profile="full_controls", collision="sdf", attach_visual=True)
            before = dict(scene.__dict__)
            result = diagnostics.diagnose_scene(scene)
            self.assertEqual(result["findings"], [])
            self.assertTrue(result["gamepads"][0]["via_load_into_scene"])
            self.assertEqual(scene.__dict__, before)

    def test_add_ground_below_sdf_and_direct_mesh_are_reported(self):
        scene, art, fake = self.make_scene()
        diagnostics._mark_loaded(scene, art, profile="full_controls", collision="sdf", attach_visual=True)
        plane = fake.physx.PhysxCollisionShapePlane()
        plane.local_pose = object()
        class PlanePose:
            p = [0, 0, 0]
            def __mul__(self, other):
                return self
            def to_transformation_matrix(self):
                return [[0, 0, 0, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]]
        ground = Entity("ground", [NS(collision_shapes=[plane])], PlanePose())
        raw = Entity("raw", [NS(render_shapes=[NS(filename="/resources/common/xbox_one_s/sim_visual/body.obj")])])
        scene.get_entities = lambda: [art.entity, ground, raw]
        with mock.patch.object(diagnostics, "require_sapien", return_value=fake):
            result = diagnostics.diagnose_scene(scene)
        self.assertEqual({item["code"] for item in result["findings"]}, {"sdf_plane_support", "direct_mesh"})
        self.assertEqual(result["rendering"]["mode"], "raster")

    def test_coacd_does_not_claim_sdf_plane_problem(self):
        scene, art, fake = self.make_scene()
        diagnostics._mark_loaded(scene, art, profile="full_controls", collision="coacd", attach_visual=True)
        fake.render.get_camera_shader_dir = lambda: "/shaders/rt"
        with mock.patch.object(diagnostics, "require_sapien", return_value=fake):
            result = diagnostics.diagnose_scene(scene)
        self.assertEqual(result["findings"], [])
        self.assertEqual(result["rendering"]["mode"], "ray_tracing")

    def test_raw_urdf_plane_warns_without_claiming_sdf_collision(self):
        scene, art, fake = self.make_scene()
        plane = fake.physx.PhysxCollisionShapePlane()
        plane.local_pose = None
        class Pose:
            p = [0, 0, 0]
            def __mul__(self, other): return self
            def to_transformation_matrix(self):
                return [[0, 0, 0, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]]
        ground = Entity("ground", [NS(collision_shapes=[plane])], Pose())
        scene.get_entities = lambda: [art.entity, ground]
        with mock.patch.object(diagnostics, "require_sapien", return_value=fake):
            result = diagnostics.diagnose_scene(scene)
        self.assertEqual({item["code"] for item in result["findings"]}, {"direct_urdf", "sdf_plane_support"})
        self.assertEqual(result["gamepads"][0]["collision"], "unknown")
        self.assertIn("unverified", result["findings"][-1]["message"])
        diagnostics._mark_loaded(scene, art, profile="left_stick", collision="coacd", attach_visual=True)
        with mock.patch.object(diagnostics, "require_sapien", return_value=fake):
            self.assertEqual(diagnostics.diagnose_scene(scene)["findings"], [])

    def test_table_box_intercepts_ground_plane_below_gamepad(self):
        scene, art, fake = self.make_scene()
        diagnostics._mark_loaded(scene, art, profile="full_controls", collision="sdf", attach_visual=True)
        class Pose:
            def __init__(self, p): self.p = p
            def __mul__(self, other): return self
            def to_transformation_matrix(self):
                return [[1, 0, 0, self.p[0]], [0, 1, 0, self.p[1]], [0, 0, 1, self.p[2]], [0, 0, 0, 1]]
        shape = fake.physx.PhysxCollisionShapeBox()
        shape.local_pose = None
        shape.half_size = [.6, .35, .025]
        body = fake.physx.PhysxRigidStaticComponent()
        body.collision_shapes = [shape]
        table = Entity("table", [body], Pose([0, 0, .715]))
        self.assertTrue(diagnostics._box_support_between([table], [0, 0, .8], [0, 0, 1], .8, fake.physx))
        self.assertFalse(diagnostics._box_support_between([table], [1, 0, .8], [0, 0, 1], .8, fake.physx))
        self.assertFalse(diagnostics._box_support_between([table], [0, 0, .8], [0, 0, 1], .02, fake.physx))


class EntryPointTest(unittest.TestCase):



    def test_guide_and_help_expose_the_correct_path(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(cli.main(["guide"]), 0)
        for token in ("load_into_scene", "example export", "GLOBAL", "static box", "channel name"):
            self.assertIn(token, output.getvalue())
        rendered = output.getvalue()
        for backend in ("robotwin", "mujoco", "isaac"):
            self.assertIn("--backend " + backend, rendered)
        self.assertLess(rendered.index("MuJoCo:"), rendered.index("1. Environment"))
        self.assertIn("Isaac (preview)", rendered)
        help_text = cli._parser().format_help()
        for token in ("guide", "example export"):
            self.assertIn(token, help_text[:700])

    def test_mujoco_guide_documents_caller_compilation(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(cli.main(["guide", "--backend", "mujoco"]), 0)
        for token in ("3.17.0", "parent.compile()", "binding.bind(model, data)", "contact acceptance", "fixed_root", "channel name"):
            self.assertIn(token, output.getvalue())
        self.assertNotIn("SDF requires", output.getvalue())


    def _create_with_fake_physx(self, physx, *, scene_error=None):
        sapien = mock.MagicMock()
        sapien.physx = physx
        seen = []

        def scene():
            seen.append(getattr(physx.current, "enable_external_forces_every_iteration", None))
            if scene_error:
                raise scene_error
            return mock.MagicMock()

        sapien.Scene.side_effect = scene
        with mock.patch.object(public_scene, "require_sapien", return_value=sapien):
            public_scene.create_scene(render=False, lighting=False)
        return seen

    def test_public_scene_enables_external_forces_only_for_creation(self):
        physx = FakeScenePhysx(tgs=True)
        before = physx.current
        self.assertEqual(self._create_with_fake_physx(physx), [True])
        self.assertEqual(physx.calls, [True, False])
        self.assertIs(physx.current.enable_tgs, True)
        self.assertEqual(vars(physx.current), vars(before))
        self.assertIsNot(physx.current, before)

    def test_public_scene_restores_config_when_creation_fails(self):
        physx = FakeScenePhysx(tgs=True)
        with self.assertRaisesRegex(RuntimeError, "boom"):
            self._create_with_fake_physx(physx, scene_error=RuntimeError("boom"))
        self.assertEqual(physx.calls, [True, False])
        self.assertIs(physx.current.enable_external_forces_every_iteration, False)

    def test_public_scene_rendered_path_passes_option_in_its_config(self):
        physx = FakeScenePhysx(tgs=True)
        before = physx.current
        sapien = mock.MagicMock()
        sapien.physx = physx
        sapien.SceneConfig = lambda: BoundSceneConfig(True)
        engine = sapien.Engine.return_value
        engine.create_scene.side_effect = lambda config: physx.set_scene_config(config) or mock.MagicMock()
        with mock.patch.object(public_scene, "require_sapien", return_value=sapien):
            public_scene.create_scene(render=True, lighting=False)
        passed = engine.create_scene.call_args.args[0]
        self.assertIs(passed.enable_external_forces_every_iteration, True)
        self.assertEqual(physx.calls, [True, True, False])
        self.assertEqual(vars(physx.current), vars(before))

    def test_public_scene_leaves_pgs_and_unbound_builds_unchanged(self):
        pgs = FakeScenePhysx(tgs=False)
        self.assertEqual(self._create_with_fake_physx(pgs), [False])
        self.assertEqual(pgs.calls, [False])  # restore only; the option is never set
        unbound = FakeScenePhysx(tgs=True, bound=False)
        self.assertEqual(self._create_with_fake_physx(unbound), [None])
        self.assertEqual(unbound.calls, [])
        # A sapien module without a physx submodule (as in render-only fakes) is unbound too.
        sapien = mock.MagicMock(spec=["Scene", "Engine", "SapienRenderer", "SceneConfig"])
        with mock.patch.object(public_scene, "require_sapien", return_value=sapien):
            public_scene.create_scene(render=False, lighting=False)
        sapien.Scene.assert_called_once_with()

    def test_guide_documents_external_forces_option(self):
        for token in ("enable_external_forces_every_iteration=True", "recommended_scene_config",
                      "SceneFlagWarning"):
            self.assertIn(token, integration.GUIDE)

    def test_public_scene_does_not_apply_global_settings(self):
        sapien = mock.MagicMock()
        with mock.patch.object(public_scene, "require_sapien", return_value=sapien):
            result = public_scene.create_scene()
        self.assertIs(result, sapien.Engine.return_value.create_scene.return_value)
        self.assertEqual(sapien.render.mock_calls, [])
        sapien.physx.set_sdf_config.assert_not_called()
