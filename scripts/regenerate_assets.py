#!/usr/bin/env python3
"""Regenerate stale versioned assets on a maintainer CPU node.

Normal user builds never call Blender or CoACD. Use --force in a scratch asset
copy to check every generation recipe; recorded matching fingerprints are reused.
A failed stage stops downstream work.
Existing config pins are changed only with --update-config.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from xbox_gamepad_physics.asset_versions import (
    AssetVersions, find_version_by_fingerprint, make_version, publish_version, version_id,
)

BLENDER = Path("<blender-root>/blender")
STAGES = ("static_visual", "visual_meshbase", "collision_meshbase", "collision_coacd")
GENERATORS = {
    "static_visual": "scripts/export_xbox_one_s_visual_parts.py",
    "visual_meshbase": "scripts/build_visual_meshbase.py",
    "collision_meshbase": "scripts/build_collision_meshbase.py",
    "collision_coacd": "src/xbox_gamepad_physics/builders/maintainer_coacd.py",
}


def git_blob(path: Path) -> str:
    """Git's blob identity, including in source-only node copies without .git."""
    content = path.read_bytes()
    return hashlib.sha1(b"blob " + str(len(content)).encode() + b"\0" + content).hexdigest()


def generator_blobs(stage: str) -> dict[str, str]:
    paths = [GENERATORS[stage], "scripts/regenerate_assets.py",
             "src/xbox_gamepad_physics/asset_versions.py"]
    if stage in {"collision_meshbase", "collision_coacd"}:
        paths.extend("src/xbox_gamepad_physics/builders/" + name + ".py" for name in (
            "build_resources", "build_kinematics", "export_sim_visual_assets", "common_collision"))
    return {name: git_blob(ROOT / name) for name in sorted(set(paths))}


def tool_versions(stage: str, blender: Path) -> dict[str, str]:
    tools = {"python": ".".join(map(str, sys.version_info[:3]))}
    if stage == "static_visual":
        expression = ("import bpy, io_scene_gltf2, json; "
                      "print('XGP_TOOLCHAIN=' + json.dumps({'blender': '.'.join(map(str, bpy.app.version)), "
                      "'gltf_addon': '.'.join(map(str, io_scene_gltf2.bl_info['version']))}))")
        output = subprocess.check_output(
            [str(blender), "--background", "--python-exit-code", "1", "--python-expr", expression],
            text=True, env={**os.environ, "CUDA_VISIBLE_DEVICES": ""})
        record = next(line.split("=", 1)[1] for line in output.splitlines() if line.startswith("XGP_TOOLCHAIN="))
        tools.update(json.loads(record))
        if tools["blender"] != "4.5.9" or tools["gltf_addon"] != "4.5.51":
            raise ValueError(f"requires Blender 4.5.9 and glTF add-on 4.5.51; found {tools}")
    packages = {
        "static_visual": (), "visual_meshbase": ("numpy", "Pillow"),
        "collision_meshbase": ("numpy", "trimesh"),
        "collision_coacd": ("numpy", "coacd"),
    }[stage]
    for package in packages:
        tools[package] = importlib.metadata.version(package)
    if stage == "collision_coacd" and tools["coacd"] != "1.0.14":
        raise ValueError(f"requires coacd 1.0.14, found {tools['coacd']}")
    return tools


def newest_compatible(asset_root: Path, name: str, upstream: dict) -> Path | None:
    versions = []
    for record in (asset_root / name).glob("*/version.json"):
        info = json.loads(record.read_text())
        if info.get("upstream") == upstream:
            versions.append((info.get("created") or "", info["version"], record.parent))
    return max(versions)[2] if versions else None


def write_config(path: Path, config: dict):
    path.write_text(json.dumps(config, indent=2) + "\n")


def version_readme(stage: str, output: Path, upstream: dict):
    if (output / "README.md").is_file():
        return
    (output / "README.md").write_text(
        f"# Xbox One S {stage}\n\n"
        f"Automatically generated from `{json.dumps(upstream, sort_keys=True)}`. "
        "See version.json and manifest.json (or inventory.json) for generator, "
        "toolchain and file provenance. Model by BatonyRobson under "
        "[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode).\n\n"
        "This is a generated candidate, with no new appearance or contact-physics "
        "approval implied. Existing versions remain intact; select a version in "
        "resource_versions.json to roll back. Regenerate with "
        "`python3 scripts/regenerate_assets.py`.\n")


def regenerate(asset_root: Path, work_dir: Path, *, blender: Path = BLENDER,
               force: bool = False, through: str = "collision_coacd",
               update_config: bool = False, force_resource: str | None = None) -> dict:
    asset_root, work_dir = asset_root.resolve(), work_dir.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    initial = json.loads((asset_root / "resource_versions.json").read_text())
    report = {"asset_root": str(asset_root), "stages": [], "failure": None}
    # The staging config follows generated resources without modifying user pins.
    with tempfile.TemporaryDirectory(prefix="chain-", dir=work_dir) as directory:
        inputs = Path(directory) / "inputs"
        working = inputs / "assets/xbox_one_s"
        working.mkdir(parents=True)
        for child in asset_root.iterdir():
            if child.name != "resource_versions.json":
                (working / child.name).symlink_to(child, target_is_directory=child.is_dir())
        config = json.loads(json.dumps(initial))
        config_path = working / "resource_versions.json"
        write_config(config_path, config)
        for stage in STAGES:
            try:
                versions = AssetVersions(working)
                upstream = versions.upstream(stage)
                latest = newest_compatible(asset_root, stage, upstream)
                if latest is not None and not force and stage != force_resource:
                    selected = latest
                    action = "reuse latest compatible"
                else:
                    tools = tool_versions(stage, blender)
                    parameters = {}
                    if stage == "static_visual":
                        parameters = {"frame": 0, "disable_bone_shape": True}
                    if stage == "collision_coacd":
                        policy = ROOT / "src/xbox_gamepad_physics/build_data/references/full_controls.json"
                        parameters = json.loads(policy.read_text())["collision_policy"]["coacd"]
                    blobs = generator_blobs(stage)
                    identifier = version_id(GENERATORS[stage], blobs,
                                            tools, parameters, upstream)
                    destination = asset_root / stage / identifier
                    fingerprint = identifier.rsplit("-", 1)[1]
                    selected = find_version_by_fingerprint(asset_root, stage, fingerprint)
                    if selected is not None:
                        action = "reuse fingerprint"
                    else:
                        with tempfile.TemporaryDirectory(prefix=stage + "-", dir=work_dir) as temporary:
                            output = Path(temporary) / "resource"
                            if stage == "static_visual":
                                command = [str(blender), "--background", "--python-exit-code", "1",
                                           "--python", str(ROOT / GENERATORS[stage]), "--",
                                           "--asset-root", str(working), "--output", str(output)]
                                subprocess.run(command, check=True, cwd=ROOT,
                                               env={**os.environ, "CUDA_VISIBLE_DEVICES": ""})
                            elif stage == "visual_meshbase":
                                from build_visual_meshbase import build
                                build(output, asset_root=working)
                            elif stage == "collision_meshbase":
                                from xbox_gamepad_physics.builders.build_resources import build as dag_build
                                from build_collision_meshbase import build
                                resources = Path(temporary) / "resources"
                                # Only the kinematics -> sim_visual closure is requested.
                                dag_build(resources, inputs=inputs, targets=("sim_visual",))
                                build(output, resources / "common/xbox_one_s/visual")
                            else:
                                from xbox_gamepad_physics.builders.maintainer_coacd import build
                                build(output, meshbase=versions.resolve("collision_meshbase"))
                            version_readme(stage, output, upstream)
                            write_config(output / "generation_recipe.json", {
                                "generator path": GENERATORS[stage], "generator git blob ids": blobs,
                                "tool versions": tools, "parameters": parameters, "upstream versions": upstream,
                            })
                            make_version(output, stage, identifier, upstream,
                                         GENERATORS[stage], tools,
                                         "Automatically regenerated; no new visual/contact approval implied. "
                                         "git_commit is null because source-only copies need not include Git metadata; "
                                         "generation_recipe.json records the generator Git blob identities.",
                                         fingerprint=fingerprint)
                            selected = publish_version(output, destination)
                        action = "generated"
                # A source-only store may not have had this resource directory
                # when the temporary resolver view was constructed.
                if not (working / stage).exists():
                    (working / stage).symlink_to(asset_root / stage, target_is_directory=True)
                config.setdefault("resources", {})[stage] = {"version": selected.name}
                write_config(config_path, config)
                report["stages"].append({"resource": stage, "version": selected.name,
                                         "upstream": upstream, "action": action})
                print(f"{stage}: {action}: {selected.name}", flush=True)
                if stage == through:
                    break
            except Exception as error:
                report["failure"] = {"resource": stage, "type": type(error).__name__, "message": str(error)}
                report["resolved_config"] = config
                write_config(work_dir / "regeneration_report.json", report)
                print(f"Regeneration stopped at {stage}: {type(error).__name__}: {error}. "
                      "Downstream resources were not generated and the input config was not changed.",
                      file=sys.stderr, flush=True)
                raise
        report["resolved_config"] = config
        if update_config:
            write_config(asset_root / "resource_versions.json", config)
        write_config(work_dir / "regeneration_report.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-root", type=Path, default=ROOT / "assets/xbox_one_s")
    parser.add_argument("--work-dir", type=Path, default=ROOT / "build/regeneration")
    parser.add_argument("--blender", type=Path, default=BLENDER)
    parser.add_argument("--force", action="store_true", help="check every generation recipe; reuse recorded matching fingerprints")
    parser.add_argument("--force-resource", choices=STAGES, help="regenerate one stage even if a compatible version exists")
    parser.add_argument("--through", choices=STAGES, default="collision_coacd")
    parser.add_argument("--update-config", action="store_true", help="pin completed outputs after the entire requested chain succeeds")
    args = parser.parse_args()
    try:
        regenerate(**vars(args))
    except Exception:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
