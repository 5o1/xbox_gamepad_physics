"""Integrity and public behavior of the opt-in a6 cap-letter pack."""

from hashlib import sha256
import json
from pathlib import Path

import pytest

from xbox_gamepad_physics.robotwin import cap_letters


def test_template_stock_receipt():
    version, = cap_letters.SUPPORTED_VERSIONS
    template = cap_letters.TEMPLATE_ROOT / version
    record = json.loads((template / "stock-sha256.json").read_text())
    assert record["sapien_version"] == version
    stock_files = set(record["files"])
    assert len(stock_files) == 39
    assert all((template / path).is_file() for path in stock_files)
    changed = {name for name, digest in record["files"].items()
               if sha256((template / name).read_bytes()).hexdigest() != digest}
    assert changed == {
        "default/gbuffer.frag", "default/gbuffer1.frag", "rt/camera.rchit",
        "rt/camera.rahit", "rt/push_constant.glsl", "rt/shading.glsl",
    }
    for notice in ("LICENSE.txt", "SAPIEN-NOTICE.txt", "SVULKAN2-NOTICE.txt"):
        assert (template / notice).stat().st_size > 0
    assert not list(template.rglob("*.png"))
    assert not list(template.rglob("xgp_asset.glsl"))
    assert not list(template.rglob("xgp_image.glsl"))
    assert not list(template.rglob("relief_data.glsl"))
    assert (template / "common/relief.glsl").is_file()


def test_stock_validation_identifies_modified_file(tmp_path):
    installed, = cap_letters.SUPPORTED_VERSIONS
    stock = tmp_path / "stock"
    shader = stock / "rt" / "camera.rgen"
    shader.parent.mkdir(parents=True)
    shader.write_bytes(b"stock")
    record = tmp_path / "stock-sha256.json"
    record.write_text(json.dumps({"sapien_version": installed,
                                  "files": {"rt/camera.rgen": sha256(b"stock").hexdigest()}}))

    cap_letters._check_stock_files(stock, record, installed)
    shader.write_bytes(b"modified")
    with pytest.raises(cap_letters.CapLetterPackError, match="rt/camera.rgen.*expected.*found"):
        cap_letters._check_stock_files(stock, record, installed)
    shader.unlink()
    with pytest.raises(cap_letters.CapLetterPackError, match="rt/camera.rgen.*missing"):
        cap_letters._check_stock_files(stock, record, installed)


def test_public_shader_kind_and_version(monkeypatch):
    with pytest.raises(ValueError, match="'default' or 'rt'"):
        cap_letters.shader_directory("raster")
    with pytest.raises(ValueError, match="'default' or 'rt'"):
        cap_letters.bind_cap_letters(None, None, kind="raster")
    monkeypatch.setattr(cap_letters, "version", lambda name: "3.0.3")
    with pytest.raises(cap_letters.CapLetterPackError, match="3.0.3.*Supported versions: 3.1.0"):
        cap_letters.shader_directory("rt")


@pytest.mark.parametrize(("kind", "marker"), (("default", "gbuffer.vert"), ("rt", "camera.rgen")))
def test_public_resolves_assembled_pack(tmp_path, monkeypatch, kind, marker):
    import sys
    from types import SimpleNamespace

    installed, = cap_letters.SUPPORTED_VERSIONS
    monkeypatch.setattr(cap_letters, "version", lambda name: installed)
    monkeypatch.setitem(sys.modules, "sapien", SimpleNamespace(__file__=str(tmp_path / "sapien" / "__init__.py")))
    stock_checks = []
    def stock_check(*args):
        stock_checks.append(args)
        return (f"{kind}/{marker}",)

    monkeypatch.setattr(cap_letters, "_check_stock_files", stock_check)
    requested = []
    monkeypatch.setattr(cap_letters, "prepare_resources", lambda **kwargs: requested.append(kwargs))
    resolved = []

    def resource_path(*parts, **kwargs):
        resolved.append(parts)
        return tmp_path.joinpath(*parts)

    monkeypatch.setattr(cap_letters, "resource_path", resource_path)
    parts = ("robotwin", "xbox_one_s", "cap_letters", "shader_packs", installed, kind, marker)
    path = tmp_path.joinpath(*parts)
    includes = ["common/xgp_layer.glsl", "common/xgp_asset.glsl", "common/relief.glsl",
                "common/relief_data.glsl", f"{kind}/xgp_ids.glsl"]
    for relative in (f"{kind}/{marker}", *includes):
        member = path.parent.parent / relative
        member.parent.mkdir(parents=True, exist_ok=True)
        member.touch()
    assert cap_letters.shader_directory(kind) == path.parent
    assert resolved == [parts]
    assert stock_checks[0][0] == tmp_path / "sapien" / "vulkan_shader"
    assert stock_checks[0][2] == installed
    assert requested == [{"targets": ("robotwin_cap_letters",)}]

    path.unlink()
    with pytest.raises(cap_letters.CapLetterPackError, match=marker):
        cap_letters.shader_directory(kind)


def test_evidence_controls_relief_bottom(tmp_path):
    import numpy as np

    from xbox_gamepad_physics.builders import build_robotwin_cap_letters as builder
    from xbox_gamepad_physics.builders.paths import DATA_ROOT

    record = DATA_ROOT / "references/xbox_one_s_abxy_letter_thickness.json"
    checkout = Path(__file__).resolve().parents[1] / "references" / record.name
    if checkout.is_file():
        assert record.read_bytes() == checkout.read_bytes()
    thickness, evidence = builder._thickness(record)
    assert thickness == evidence["value"] == 2.0
    assert evidence["sha256"] == sha256(record.read_bytes()).hexdigest()
    changed = tmp_path / record.name
    changed.write_text(json.dumps({**json.loads(record.read_text()), "value": 2.75}))
    revised, evidence2 = builder._thickness(changed)
    assert evidence2["sha256"] != evidence["sha256"]

    top = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
    cap = top + [0, 0, 1]
    files = [tmp_path / f"{name}.npz" for name in ("first", "again", "changed")]
    for path, value in zip(files, (thickness, thickness, revised)):
        builder._write_grid(path, top, cap, {"low": [0, 0], "span": [1, 1]}, value, 1.)
    assert files[0].read_bytes() == files[1].read_bytes()
    with np.load(files[0]) as original, np.load(files[2]) as updated:
        np.testing.assert_array_equal(original["mask"], updated["mask"])
        np.testing.assert_array_equal(original["top_depth_mm"], updated["top_depth_mm"])
        mask = original["mask"]
        np.testing.assert_allclose(updated["bottom_depth_mm"][mask] - original["bottom_depth_mm"][mask],
                                   revised - thickness, rtol=0, atol=1e-12)


@pytest.mark.parametrize("kind", ("default", "rt"))
def test_bind_uses_baked_thickness_and_shape_ids(tmp_path, monkeypatch, kind):
    import sys
    from types import SimpleNamespace

    class Camera:
        def __init__(self, scene):
            self.entity = SimpleNamespace(scene=scene)
            self.properties = {}

        def set_property(self, name, value):
            self.properties[name] = value

    class Body:
        pass

    render = SimpleNamespace(RenderCameraComponent=Camera, RenderBodyComponent=Body)
    monkeypatch.setitem(sys.modules, "sapien.render", render)
    monkeypatch.setattr(cap_letters, "_sapien_version", lambda: cap_letters.SUPPORTED_VERSIONS[0])
    manifest = tmp_path / "layers.json"
    monkeypatch.setattr(cap_letters, "_resource_file", lambda *args: manifest)
    scene = object()
    camera = Camera(scene)
    links = []
    records = {}
    expected = {}
    for i, key in enumerate(cap_letters.KEYS, start=1):
        records[key] = {"cap": f"{key}.gltf", "opaque": f"{key}_opaque.gltf"}
        body = Body()
        body.render_shapes = [
            SimpleNamespace(filename=filename, per_scene_id=2*i+j, parts=[object()])
            for j, filename in enumerate(records[key].values())
        ]
        links.append(SimpleNamespace(name=key.lower(),
                                     entity=SimpleNamespace(scene=scene, components=[body])))
        expected[f"xgpCap{key}"] = 2*i
        expected[f"xgpOpaque{key}"] = 2*i+1
    pad = SimpleNamespace(articulation=SimpleNamespace(get_links=lambda: links))

    for thickness in (2.0, 2.75):
        manifest.write_text(json.dumps({"thickness_mm": thickness, "keys": records}))
        cap_letters.bind_cap_letters(camera, pad, kind=kind)
        assert camera.properties == {"reliefThicknessMM": thickness, **expected}

    camera.entity.scene = object()
    with pytest.raises(ValueError, match="camera's scene"):
        cap_letters.bind_cap_letters(camera, pad, kind=kind)
