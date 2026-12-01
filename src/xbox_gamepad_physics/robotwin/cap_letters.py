"""Camera-local shader packs for the Xbox One S recessed ABXY letter layer."""

from __future__ import annotations

import hashlib
from importlib.metadata import PackageNotFoundError, version
import json
from pathlib import Path
from typing import TYPE_CHECKING, Literal

from ..errors import ResourceError
from ..resources import prepare_resources, resource_path

if TYPE_CHECKING:
    from sapien.render import RenderCameraComponent

    from .articulation import XboxOneSArticulation

ShaderKind = Literal["default", "rt"]
KEYS = "ABXY"
NODE = "robotwin_cap_letters"
TEMPLATE_ROOT = Path(__file__).with_name("cap_letter_templates")
SUPPORTED_VERSIONS = ("3.1.0.dev0+concon.physx5.11.a6",)
STOCK_DIRS = ("common", "default", "rt")


class CapLetterPackError(RuntimeError):
    """The installed renderer or its cap-letter shader pack is unavailable."""


def _check_kind(kind: ShaderKind) -> None:
    if kind not in ("default", "rt"):
        raise ValueError(f"cap letters shader kind must be 'default' or 'rt', got {kind!r}")


def _sapien_version() -> str:
    supported = ", ".join(SUPPORTED_VERSIONS)
    try:
        installed = version("sapien")
    except PackageNotFoundError as error:
        raise CapLetterPackError(f"SAPIEN is missing. Supported versions: {supported}") from error
    if installed not in SUPPORTED_VERSIONS:
        raise CapLetterPackError(
            f"Unsupported SAPIEN version {installed}. Supported versions: {supported}"
        )
    return installed


def _check_stock_files(stock: Path, record: Path, installed: str) -> tuple[str, ...]:
    try:
        data = json.loads(record.read_text(encoding="utf-8"))
        expected = data["files"]
        if data["sapien_version"] != installed or not isinstance(expected, dict) or not expected:
            raise ValueError("stock file record does not match the installed SAPIEN version")
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise CapLetterPackError(f"Cannot read SAPIEN {installed} stock file record {record}: {error}") from error

    differences = []
    actual = {path.relative_to(stock).as_posix(): path
              for folder in STOCK_DIRS for path in (stock / folder).rglob("*") if path.is_file()}
    for name, digest in sorted(expected.items()):
        if name not in actual:
            differences.append(f"{name} (missing; expected {digest})")
            continue
        try:
            observed = hashlib.sha256(actual[name].read_bytes()).hexdigest()
        except OSError as error:
            differences.append(f"{name} ({error})")
            continue
        if digest != observed:
            differences.append(f"{name} (expected {digest}, found {observed})")
    differences.extend(f"{name} (unrecorded)" for name in sorted(actual.keys() - expected.keys()))
    if differences:
        raise CapLetterPackError(
            f"SAPIEN {installed} stock shader mismatch in {stock}: " + ", ".join(differences)
        )
    return tuple(expected)


def _resource_file(*parts: str) -> Path:
    return resource_path("robotwin", "xbox_one_s", "cap_letters", *parts,
                         must_exist=False, prepare=False)


def shader_directory(kind: ShaderKind, /) -> Path:
    """Prepare and verify one shader directory for a caller-created camera."""
    _check_kind(kind)
    installed = _sapien_version()
    import sapien

    template = TEMPLATE_ROOT / installed
    record = template / "stock-sha256.json"
    expected = _check_stock_files(Path(sapien.__file__).resolve().parent / "vulkan_shader", record, installed)

    try:
        prepare_resources(targets=(NODE,))
    except ResourceError as error:
        raise CapLetterPackError(f"Cannot prepare SAPIEN {installed} {kind} cap-letter pack: {error}") from error
    marker = "gbuffer.vert" if kind == "default" else "camera.rgen"
    directory = _resource_file("shader_packs", installed, kind, marker).parent
    includes = ("common/xgp_layer.glsl", "common/xgp_asset.glsl", f"{kind}/xgp_ids.glsl")
    if kind == "rt":
        includes += ("rt/xgp_image.glsl",)
    paths = [name for name in expected if name.startswith(("common/", kind + "/"))]
    missing = [name for name in (*paths, *includes) if not (directory.parent / name).is_file()]
    if missing:
        raise CapLetterPackError(
            f"SAPIEN {installed} {kind} cap-letter pack in {directory.parent} is missing " + ", ".join(missing)
        )
    return directory


def bind_cap_letters(camera: RenderCameraComponent, pad: XboxOneSArticulation, *,
                     kind: ShaderKind) -> None:
    """Bind one pad to an attached camera using the matching pack before capture.

    Use shader_directory(kind) when constructing the camera. Bind again if
    SAPIEN removes and re-adds the camera or pad.
    """
    _check_kind(kind)
    installed = _sapien_version()
    from sapien.render import RenderBodyComponent, RenderCameraComponent

    if not isinstance(camera, RenderCameraComponent) or camera.entity is None or camera.entity.scene is None:
        raise ValueError("cap letters require a camera attached to a scene")
    scene = camera.entity.scene
    manifest = _resource_file("layers.json")
    try:
        data = json.loads(manifest.read_text(encoding="utf-8"))["keys"]
        records = {key: {field: data[key][field] for field in ("cap", "opaque", "image")} for key in KEYS}
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise CapLetterPackError(f"Cannot read SAPIEN {installed} cap-letter resources {manifest}: {error}") from error

    ids = {}
    for key in KEYS:
        links = [link for link in pad.articulation.get_links() if link.name == key.lower()]
        if len(links) != 1 or links[0].entity.scene is not scene:
            raise ValueError(f"cap letters require one {key} link in the camera's scene")
        shapes = [shape for component in links[0].entity.components
                  if isinstance(component, RenderBodyComponent)
                  for shape in component.render_shapes]
        for role, filename_field in (("Cap", "cap"), ("Opaque", "opaque")):
            filename = records[key][filename_field]
            matches = [shape for shape in shapes if Path(getattr(shape, "filename", "")).name == filename]
            if len(matches) != 1 or len(matches[0].parts) != 1:
                raise ValueError(f"cap letters require one {key} {role.lower()} shape matching {filename}")
            ids[f"xgp{role}{key}"] = matches[0].per_scene_id
    if len(set(ids.values())) != len(ids) or any(not 0 < value < 2**31 for value in ids.values()):
        raise ValueError(f"cap letters require distinct nonzero signed 32-bit shape IDs: {ids}")

    try:
        if kind == "default":
            import numpy as np
            from PIL import Image
            from sapien.render import RenderTexture

            textures = {}
            for key in KEYS:
                with Image.open(manifest.parent / records[key]["image"]) as image:
                    pixels = np.array(image.convert("RGBA"))
                textures[f"XgpGlyph{key}"] = RenderTexture(
                    pixels, 2, "R8G8B8A8Unorm", mipmap_levels=1,
                    filter_mode="linear", address_mode="edge", srgb=True,
                )
            for name, texture in textures.items():
                camera.set_texture(name, texture)
        for name, value in ids.items():
            camera.set_property(name, value)
    except (OSError, RuntimeError, TypeError) as error:
        raise CapLetterPackError(f"Cannot bind SAPIEN {installed} {kind} cap-letter pack: {error}") from error
