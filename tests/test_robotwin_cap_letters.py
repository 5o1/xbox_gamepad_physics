"""Integrity and public behavior of the opt-in a6 cap-letter pack."""

from hashlib import sha256
import json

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
    includes = ["common/xgp_layer.glsl", "common/xgp_asset.glsl", f"{kind}/xgp_ids.glsl"]
    if kind == "rt":
        includes.append("rt/xgp_image.glsl")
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
