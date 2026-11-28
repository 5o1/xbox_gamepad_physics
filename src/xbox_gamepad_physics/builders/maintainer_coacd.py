"""Generate versionable CoACD inputs in the layout consumed by common_collision.

This maintainer-only module never runs during user resource builds. Geometry
helpers are shared with the consumer so there is only one OBJ/shell convention.
"""
from __future__ import annotations

import argparse
import importlib.metadata
import inspect
import json
import os
from pathlib import Path
import tempfile

import numpy as np

from .paths import ROOT, DATA_ROOT
from .common_collision import read_obj, face_shells, write_hulls
from .coacd_containment import repair_obj
from xbox_gamepad_physics.asset_versions import publish_version, resolve_asset

ASSETS = ROOT / "assets/xbox_one_s"
POLICY = DATA_ROOT / "references/full_controls.json"


def _build(output: Path, *, meshbase: Path, policy: Path):
    os.environ["OMP_NUM_THREADS"] = "1"
    import coacd

    version = importlib.metadata.version("coacd")
    source = json.loads(policy.read_text())["collision_policy"]
    if version != source["coacd"]["version"]:
        raise ValueError(f"requires coacd {source['coacd']['version']}; found {version}")
    (output / "meshes").mkdir(parents=True)
    defaults = {name: p.default for name, p in inspect.signature(coacd.run_coacd).parameters.items()
                if name != "mesh"}
    parameters = {**defaults, **source["coacd"]["parameters"]}
    manifest = {
        "schema_version": 1, "units": "m", "coordinate_frame": "simulation",
        "method": source["method"], "collision_policy": source,
        "coacd": {"version": version, "parameters": parameters, "threads": 1},
        "components": {}, "required_files": [],
        "containment": {
            "method": "H1 deterministic source-vertex hull growth",
            "tolerance_m": 1e-5,
            "assignment": "smallest true Euclidean outside distance; lowest hull ordinal on exact ties",
            "serialization": "unchanged OBJ bytes on no-op; canonical outward faces and .17g coordinates after growth",
            "continuous_surface_certificate": None,
            "limitation": "The vertex/halfspace gate does not certify continuous triangle surfaces or solid interiors.",
            "changed_components": [],
        },
        "notes": "Regenerated geometry; no contact-physics or visual approval is implied.",
    }
    # Historical approximation errors apply to the old hulls, not this output.
    manifest["collision_policy"] = {
        **source, "uncertainty_by_component": None,
        "uncertainty_reason": "Approximation error has not been measured for these regenerated hulls.",
    }
    meshes = json.loads((meshbase / "manifest.json").read_text())["meshes"]
    for component, relative in meshes.items():
        vertices, faces = read_obj(meshbase / relative)
        shells, hulls, settings = face_shells(faces), [], []
        thresholds = source["coacd"]["thresholds"].get(component)
        if thresholds is not None and len(thresholds) != len(shells):
            raise ValueError(f"{component}: policy has {len(thresholds)} per-shell thresholds "
                             f"but meshbase has {len(shells)} shells")
        for k, indices in enumerate(shells):
            selected = faces[indices]
            used, inverse = np.unique(selected, return_inverse=True)
            threshold = (thresholds[k] if thresholds is not None
                         else source["coacd"]["default_threshold"])
            config = {**parameters, "threshold": threshold}
            parts = coacd.run_coacd(
                coacd.Mesh(vertices[used], inverse.reshape(-1, 3).astype(np.int32)), **config)
            if not parts:
                raise ValueError(f"{component}, shell {k}: CoACD returned no hulls")
            hulls.extend(parts)
            settings.append({"shell": k, "face_count": len(indices),
                             "threshold": threshold, "hull_count": len(parts)})
        relative = f"meshes/{component}.obj"
        write_hulls(output / relative, hulls)
        original_payload = (output / relative).read_bytes()
        payload, containment = repair_obj(vertices, original_payload)
        if payload != original_payload:
            (output / relative).write_bytes(payload)
            manifest["containment"]["changed_components"].append(component)
        manifest["components"][component] = {
            "file": relative, "coacd": [f"coacd/{component}.obj"],
            "shell_count": len(shells), "hull_count": len(hulls),
            "max_hull_vertices": max(row["new_vertices"] for row in containment["per_hull"]),
            "shells": settings, "containment": containment,
        }
        manifest["required_files"].append(relative)
        print(f"{component}: {len(shells)} shells, {len(hulls)} hulls", flush=True)
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (output / "README.md").write_text(
        "# Xbox One S CoACD resource\n\n"
        "Generated automatically from the selected collision_meshbase. Model by "
        "BatonyRobson, licensed under [CC BY 4.0]"
        "(https://creativecommons.org/licenses/by/4.0/legalcode).\n\n"
        "`manifest.json` records the policy, actual CoACD defaults, thresholds and "
        "per-shell hull counts. `components.*.file` points to the source hull OBJ; "
        "`coacd` names its runtime destination. User builds copy these hulls and "
        "derive SDF shells from meshbase; they never run CoACD.\n\n"
        "H1 checks every source meshbase vertex against the hull union at the unchanged "
        "10 um normalized-halfspace tolerance. Missed vertices are assigned in batches "
        "to the hull with the smallest true Euclidean outside distance, with lowest "
        "ordinal on exact ties, then those hulls are grown by a convex hull and rechecked. "
        "The manifest records changed components/hulls and growth. A no-op retains "
        "the original CoACD OBJ bytes. This vertex gate is not a continuous-triangle "
        "surface or solid-interior containment certificate.\n\n"
        "Regenerate with `python3 scripts/regenerate_assets.py --through collision_coacd`. "
        "A new version does not imply appearance, contact or hardware validation. "
        "Previous versions remain available through resource_versions.json.\n")
    return manifest


def build(output, *, meshbase=None, policy=POLICY, asset_root=ASSETS):
    """Write one immutable candidate; an identical existing output is reused."""
    meshbase = Path(meshbase) if meshbase is not None else resolve_asset(asset_root, "collision_meshbase")
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".coacd-", dir=output.parent) as directory:
        staged = Path(directory) / "resource"
        manifest = _build(staged, meshbase=meshbase, policy=Path(policy))
        publish_version(staged, output)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="new immutable candidate directory")
    parser.add_argument("--asset-root", type=Path, default=ASSETS)
    parser.add_argument("--meshbase", type=Path)
    parser.add_argument("--policy", type=Path, default=POLICY)
    build(**vars(parser.parse_args()))


if __name__ == "__main__":
    main()
