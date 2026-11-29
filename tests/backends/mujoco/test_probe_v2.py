"""ruling20 v2 probe construction on MuJoCo: registered drives, implicit terms, no applied force."""
from types import SimpleNamespace

import pytest

from tests.acceptance import load_suite
from tests.acceptance.cases import V2_PATH
from tests.acceptance.mujoco.executor import MujocoPressExecutor


class Handle:
    def __init__(self, model, data):
        pass


def probe_only_asset(**kwargs):
    import mujoco
    from xbox_gamepad_physics.mujoco.numerics import sdf_policy
    return SimpleNamespace(spec=mujoco.MjSpec.from_string("<mujoco/>"), sdf_policy=sdf_policy(),
                           bind=lambda model, data: Handle(model, data))


@pytest.fixture
def executor():
    pytest.importorskip("mujoco")
    suite = load_suite(V2_PATH)
    e = MujocoPressExecutor(spec_factory=probe_only_asset)
    e.reset_case(suite, suite.case("LT"))
    return suite, e


def test_registered_drives_and_implicit_integrator(executor):
    import mujoco
    suite, e = executor
    readback = e.probe_drive_readback()
    for axis in readback["axes"]:
        assert axis["kp"] == 3000.0
        assert axis["bias"] == [0.0, -3000.0, 0.0]
        assert axis["forcerange"] == [-16.0, 16.0]
        assert axis["forcelimited"] == 1
        assert axis["joint_type"] == int(mujoco.mjtJoint.mjJNT_SLIDE)
        assert axis["joint_damping"] == 12.0
    assert [a["joint_axis"] for a in readback["axes"]] == [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    assert readback["ball_joint_type"] == int(mujoco.mjtJoint.mjJNT_BALL)
    assert readback["gravcomp"] == 1.0
    assert readback["mass"] == pytest.approx(.05)
    assert readback["inertia"] == pytest.approx([2*.05*.004**2/5]*3)
    assert readback["integrator"] == int(mujoco.mjtIntegrator.mjINT_DISCRETE)
    assert e.mapping["drive_source"] == "tests/acceptance/data/ruling20_sdf303_v2.json"
    assert e.ball_state()["position_m"] == pytest.approx(e.drive.anchor, abs=1e-12)


def test_follows_a_target_with_no_applied_force(executor):
    suite, e = executor
    target = [a + .002*d for a, d in zip(e.drive.anchor, e.drive.frame[2])]
    e.command_probe_target(target)
    for _ in range(250):
        e.step(.004)
    assert e.ball_state()["position_m"] == pytest.approx(target, abs=2e-6)
    assert not e.data.qfrc_applied.any()
    assert not e.data.xfrc_applied.any()
    assert list(e.data.ctrl) == pytest.approx(e.drive.axis_targets(target))
