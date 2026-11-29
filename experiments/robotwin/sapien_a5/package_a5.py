"""Assemble the a5 (rev3) release assets in the a4 layout (never publishes).

    python3 package_a5.py --root BUILD_ROOT --output OUT \
        --patch SAPIEN-a4-flag=../sapien_a4/sapien-a4-flag.patch \
        --patch SAPIEN-a5-hook=sapien-a5-hook.patch --patch SAPIEN-a5-mimic=sapien-a5-mimic.patch \
        [--private-token STRING ...]

OUT/public receives the repaired wheel, the source bundle tarball, the three SAPIEN patches
(applied in the given order after a3's SAPIEN.patch) and INPUT_HASHES.json. The source bundle
is a3's published bundle with these edits only: the patches are added under patches/ and listed
in INPUTS.json `extra_patches`, prepare_sources.py applies listed extra patches,
build_sapien.sh names the a5 wheel, and the README gains an a5 preface. a3's SAPIEN.patch and
PhysX.patch stay byte-identical. OUT/private receives SCAN.json (a byte scan of the wheel and the
source bundle for the build root and every --private-token, and every ELF RPATH/RUNPATH) and
build-logs-private.tar.gz; neither is published.
"""
import argparse
import gzip
import hashlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import zipfile

VERSION = "3.0.3+concon.physx5.6.1.a5"
WHEEL = "sapien-3.0.3+concon.physx5.6.1.a5-cp310-cp310-manylinux_2_35_x86_64.whl"
SOURCE = "sapien-3.0.3-concon-physx5.6.1-a5-source"
A3_PATCHES = {
    "patches/SAPIEN.patch": "6680d3baab97d555e8e3b4a716668d259cba30dac44e0763f19a3e6005a8dcdf",
    "patches/PhysX.patch": "c72d1f07c33549bfe692c0eee637ab1188e7f814d4bb61efe60f62e403337394",
}
PREFACE = """# a5 delta (3.0.3+concon.physx5.6.1.a5)

a5 = the a3 recipe below plus three SAPIEN patches, applied in this order after
`patches/SAPIEN.patch` (`INPUTS.json` `extra_patches`):

1. `patches/SAPIEN-a4-flag.patch` (a4): the opt-in scene option
   `enable_external_forces_every_iteration` (PhysX
   `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`, default False, TGS only) and its readback
   `PhysxSystem.get_enable_external_forces_every_iteration()`.
2. `patches/SAPIEN-a5-hook.patch`: `PhysxSystem.register_pre_step_callback` /
   `unregister_pre_step_callback`, the CPU band-gated `register_pre_step_band_callback` /
   `set_pre_step_bands`, and `step_count` / `get_step_count()`; inert when nothing is registered.
3. `patches/SAPIEN-a5-mimic.patch`: native PhysX mimic joints on `PhysxArticulation`
   (`create_mimic_joint`, `remove_mimic_joint`, `get_mimic_joints`) and the opt-in
   `URDFLoader.native_mimic_joints` switch; URDF `<mimic>` still builds fixed tendons by default.

The PhysX patch and SDK sources are a3's, unchanged. Everything below describes a3 and applies
unchanged, with a5 in place of a3 in the wheel name.

"""


def sha(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def replace_once(path, old, new):
    text = path.read_text()
    assert text.count(old) == 1, (path, old)
    path.write_text(text.replace(old, new))


def scan(name, data, hits, private):
    for token in private:
        if token in data:
            hits.append({"member": name, "token": token.decode()})


def deterministic_tar(source_dir, top, output):
    raw = io.BytesIO()
    with tarfile.open(fileobj=raw, mode="w", format=tarfile.PAX_FORMAT) as archive:
        for path in sorted(source_dir.rglob("*")):
            info = archive.gettarinfo(str(path), arcname=f"{top}/{path.relative_to(source_dir)}")
            info.uid = info.gid = 0
            info.uname = info.gname = ""
            info.mtime = 0
            info.mode = 0o755 if path.is_dir() or info.mode & 0o111 else 0o644
            if path.is_file():
                with open(path, "rb") as stream:
                    archive.addfile(info, stream)
            else:
                archive.addfile(info)
    with open(output, "wb") as handle:
        with gzip.GzipFile(filename="", mode="wb", fileobj=handle, mtime=0) as stream:
            stream.write(raw.getvalue())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--patch", action="append", required=True,
                        help="NAME=PATH in application order after a3's SAPIEN.patch; repeatable")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--private-token", action="append", default=[],
                        help="extra byte string that must not appear (host names, user roots); repeatable")
    args = parser.parse_args()
    root, out = args.root.resolve(), args.output.resolve()
    patches = [(name, Path(path).resolve()) for name, path in (item.split("=", 1) for item in args.patch)]
    private = sorted({str(args.root).encode(), str(root).encode(), *(t.encode() for t in args.private_token)})
    public, private_dir = out / "public", out / "private"
    public.mkdir(parents=True, exist_ok=False)
    private_dir.mkdir()
    provenance = json.loads((root / "prepare-provenance.json").read_text())
    for name, path in patches:
        assert provenance[path.name] == sha(path), (path.name, "differs from the patch the build used")
        shutil.copy2(path, public / f"{name}.patch")
    shutil.copy2(root / "wheelhouse" / WHEEL, public / WHEEL)

    hits = []
    with tempfile.TemporaryDirectory(dir=root) as scratch:
        bundle = Path(scratch) / SOURCE
        shutil.copytree(root / "source_bundle", bundle)
        for name, digest in A3_PATCHES.items():
            assert sha(bundle / name) == digest, name
        extra = []
        for name, path in patches:
            shutil.copy2(path, bundle / f"patches/{name}.patch")
            extra.append(f"patches/{name}.patch")
        inputs = json.loads((bundle / "INPUTS.json").read_text())
        inputs["version"] = VERSION
        inputs["projects"]["SAPIEN"]["extra_patches"] = extra
        (bundle / "INPUTS.json").write_text(json.dumps(inputs, indent=2) + "\n")
        replace_once(
            bundle / "scripts/prepare_sources.py",
            " if not already:subprocess.run(['git','-C',str(target),'apply',str(patch)],check=True)\n",
            " if not already:subprocess.run(['git','-C',str(target),'apply',str(patch)],check=True)\n"
            " for extra in record.get('extra_patches',[]):\n"
            "  extra=bundle/extra\n"
            "  if subprocess.run(['git','-C',str(target),'apply','--reverse','--check',str(extra)],capture_output=True).returncode:\n"
            "   subprocess.run(['git','-C',str(target),'apply',str(extra)],check=True)\n",
        )
        replace_once(bundle / "scripts/build_sapien.sh", "sapien-3.0.3+concon.physx5.6.1.a3-", "sapien-3.0.3+concon.physx5.6.1.a5-")
        readme = bundle / "README.md"
        readme.write_text(PREFACE + readme.read_text())
        manifest = [
            {"file": str(path.relative_to(bundle)), "bytes": path.stat().st_size, "sha256": sha(path)}
            for path in sorted(bundle.rglob("*"))
            if path.is_file() and path.name != "EXPORT_MANIFEST.json"
        ]
        (bundle / "EXPORT_MANIFEST.json").write_text(json.dumps(manifest, indent=2) + "\n")
        for path in sorted(bundle.rglob("*")):
            if path.is_file():
                scan(f"{SOURCE}/{path.relative_to(bundle)}", path.read_bytes(), hits, private)
        deterministic_tar(bundle, SOURCE, public / f"{SOURCE}.tar.gz")

    rpaths = {}
    with zipfile.ZipFile(public / WHEEL) as wheel, tempfile.TemporaryDirectory(dir=root) as scratch:
        for member in wheel.namelist():
            data = wheel.read(member)
            scan(member, data, hits, private)
            if data[:4] == b"\x7fELF":
                target = Path(scratch) / "elf"
                target.write_bytes(data)
                dynamic = subprocess.run(["readelf", "-d", str(target)], capture_output=True, text=True).stdout
                rpaths[member] = [line.split("[", 1)[1].rstrip("]") for line in dynamic.splitlines()
                                  if "(RPATH)" in line or "(RUNPATH)" in line]
    absolute = {name: values for name, values in rpaths.items() if any(v.startswith("/") for v in values)}

    toolchain = (root / "evidence/toolchain.txt").read_text() if (root / "evidence/toolchain.txt").exists() else ""
    (public / "INPUT_HASHES.json").write_text(json.dumps(dict(
        version=VERSION, base="3.0.3+concon.physx5.6.1.a3",
        patches_in_order=[{"file": f"{name}.patch", "sha256": sha(public / f"{name}.patch")} for name, _ in patches],
        prepare_provenance={k: v for k, v in provenance.items() if k != "sdk_binaries"},
        sdk_binaries=provenance.get("sdk_binaries"),
        toolchain=[line for line in toolchain.splitlines()
                   if line.startswith(("Python ", "gcc-12", "g++-11", "Cuda compilation", "ldd ", "cmake==",
                                       "ninja==", "auditwheel==", "patchelf==", "setuptools==", "wheel=="))],
    ), indent=2) + "\n")
    with tarfile.open(private_dir / "build-logs-private.tar.gz", "w:gz") as logs:
        for name in ("prepare.log", "clone-venv.log", "build.log", "build.exit", "prepare-provenance.json"):
            if (root / name).exists():
                logs.add(root / name, arcname=f"build-logs/{name}")
    (private_dir / "SCAN.json").write_text(json.dumps(dict(
        token_count=len(private), hits=hits, elf_rpaths=rpaths, absolute_rpaths=absolute,
        wheel_sha256=sha(public / WHEEL), source_sha256=sha(public / f"{SOURCE}.tar.gz")), indent=2) + "\n")
    print(json.dumps(dict(wheel=sha(public / WHEEL), source=sha(public / f"{SOURCE}.tar.gz"),
                          hits=hits, absolute_rpaths=absolute, elf_count=len(rpaths)), indent=2))
    raise SystemExit(1 if hits or absolute else 0)


if __name__ == "__main__":
    main()
