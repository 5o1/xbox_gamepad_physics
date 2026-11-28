"""Coordinate Blender correction, lossless transplant and provenance export.

Production normals use N2t. Polygon-based N2w remains available only through
the NumPy comparison API, outside this production pipeline.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import os
import shutil
import numpy as np

from .transplant import transplant
from .normals_numpy import export_normals
from .verification import tangent_check
from .versioning import generator_identity, sha256, version_id, write_version

GENERATOR = "scripts/build_shell_correction.py"


def run_blender(blender, script, arguments, log):
    command = [str(blender), "-b", "--python-exit-code", "1", "--python", str(script),
               "--", *map(str, arguments)]
    with Path(log).open("w", encoding="utf-8") as stream:
        subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT, check=True,
                       env={**os.environ, "PYTHONHASHSEED": "0"})
    # Logs are published with the version; Blender prints its add-on library
    # paths, which would record the maintainer's install location.
    install = str(Path(shutil.which(str(blender)) or blender).resolve().parent)
    text = Path(log).read_text(encoding="utf-8")
    Path(log).write_text(text.replace(install, "<blender-root>"), encoding="utf-8")


def build(source, data, output, blender, source_version="upstream", created=None, evidence_dir=None):
    source, data = Path(source).resolve(), Path(data).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"Missing author GLB: {source}")
    root = Path(__file__).resolve().parents[4]
    parameters = json.loads((data / "parameters.json").read_text(encoding="utf-8"))
    normal_method = parameters.get("normal_method", "N2t")
    if normal_method != "N2t":
        raise ValueError("Production normal_method must be N2t; use the NumPy comparison API for N2w")
    data_manifest = json.loads((data / "version.json").read_text(encoding="utf-8"))
    source_manifest = source.parent / "version.json"
    if source_manifest.is_file():
        source_version = json.loads(source_manifest.read_text(encoding="utf-8"))["version"]
    upstream = {"source": source_version, "shell_correction_data": data_manifest["version"]}
    module = Path(__file__).parent
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    # Large intermediate exports stay next to the requested output, never in HOME.
    with tempfile.TemporaryDirectory(prefix=".shell-correction-", dir=output.parent) as scratch:
        scratch = Path(scratch)
        run_blender(blender, module / "blender_stage.py", [source, data, scratch], scratch / "build.log")
        tools = json.loads((scratch / "tools.json").read_text())
        tools["numpy"] = np.__version__
        blobs, commit = generator_identity(root)
        version, fingerprint = version_id(GENERATOR, blobs, tools, parameters, upstream, created)
        output = Path(str(output).replace("{version}", version))
        if output.name != version:
            raise ValueError(f"Output version directory must be named {version}; use a literal {{version}} placeholder")
        if output.exists():
            raise FileExistsError(f"Refusing to overwrite existing version directory: {output}")
        corrected = scratch / "xbox_one_s_controllergamepad_animated.corrected.glb"
        pre_normal = scratch / "pre_normal.glb"
        stats = {"stage": json.loads((scratch / "stage.json").read_text()),
                 "transplant": transplant(source, scratch / "body_corrected.glb",
                                          scratch / "body_upstream_roundtrip.glb", pre_normal)}
        tolerance = parameters["parameters"]["AUTHORED_NORMAL_CONTINUITY_DEGREES"]["value"]
        stats["shading_normals"] = export_normals(
            pre_normal, source, corrected, method=normal_method,
            continuity_tolerance_degrees=tolerance)
        stats["pre_normal_sha256"] = sha256(pre_normal)
        if evidence_dir is not None:
            evidence = Path(evidence_dir)
            evidence.mkdir(parents=True, exist_ok=False)
            for name in ("pre_normal.glb", "body_corrected.glb", "stage.json"):
                shutil.copyfile(scratch / name, evidence / name)
        run_blender(blender, module / "verify_blender.py", [source, corrected, scratch / "verify.json"],
                    scratch / "verify.log")
        stats["verification"] = json.loads((scratch / "verify.json").read_text())
        stats["tangent_convention"] = {"source": tangent_check(source), "corrected": tangent_check(corrected)}
        stats["inputs"] = {"source_sha256": sha256(source),
                           "displacement_sha256": sha256(data / "v10b_displacement.npz"),
                           "parameters_sha256": sha256(data / "parameters.json")}
        stats["version_fingerprint"] = fingerprint
        output.mkdir()
        (output / corrected.name).write_bytes(corrected.read_bytes())
        (output / "stats.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
        (output / "build.log").write_text((scratch / "build.log").read_text(), encoding="utf-8")
        (output / "verify.log").write_text((scratch / "verify.log").read_text(), encoding="utf-8")
        write_version(output, "corrected_source", version, GENERATOR, commit, tools, upstream,
                      f"Only the Controller Body primitive is replaced. Deterministic NumPy {normal_method} normals follow the historical geometry export. "
                      "Tangents are transported to the new normal plane with author-convention handedness. "
                      "UV patches are temporary, independently switchable defaults. Geometry export is not contact validation.", created)
    return output


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--data", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path,
                        help="Version directory; use {version} for the deterministic version id")
    parser.add_argument("--blender", required=True, type=Path)
    parser.add_argument("--source-version", default="upstream")
    parser.add_argument("--created", help="Reproducible creation date (YYYY-MM-DD); default local date")
    parser.add_argument("--evidence-dir", type=Path, help="New node-only directory for pre-normal geometry exports")
    args = parser.parse_args(argv)
    print(build(args.source, args.data, args.output, args.blender, args.source_version, args.created, args.evidence_dir))
