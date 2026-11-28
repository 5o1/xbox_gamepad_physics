"""Assemble the a4 artifacts in the a3 release layout (never publishes).

    python3 package_a4.py --root BUILD_ROOT --patch sapien-a4-flag.patch --output OUT

OUT receives the repaired wheel, the source bundle tarball, the patch, input
hashes, a private build-log archive, ENGINE.json and SHA256SUMS. The source
bundle is a3's published bundle with three edits only: the a4 patch is added
under patches/ and listed in INPUTS.json as an extra SAPIEN patch,
prepare_sources.py applies listed extra patches, build_sapien.sh names the a4
wheel, and the README gains an a4 preface. a3's SAPIEN.patch and PhysX.patch
stay byte-identical. A byte scan reports occurrences of the build root and of every
`--private-token` in both archives, and lists every ELF RPATH/RUNPATH in the wheel.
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

VERSION = "3.0.3+concon.physx5.6.1.a4"
WHEEL = "sapien-3.0.3+concon.physx5.6.1.a4-cp310-cp310-manylinux_2_35_x86_64.whl"
SOURCE = "sapien-3.0.3-concon-physx5.6.1-a4-source"
A3_PATCHES = {
    "patches/SAPIEN.patch": "6680d3baab97d555e8e3b4a716668d259cba30dac44e0763f19a3e6005a8dcdf",
    "patches/PhysX.patch": "c72d1f07c33549bfe692c0eee637ab1188e7f814d4bb61efe60f62e403337394",
}
PREFACE = """# a4 delta (3.0.3+concon.physx5.6.1.a4)

a4 = the a3 recipe below plus one opt-in scene option,
`enable_external_forces_every_iteration` (PhysX
`eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`, fixed at scene creation), and its
readback `PhysxSystem.get_enable_external_forces_every_iteration()`. The default
is False, as upstream; enabling it with `enable_tgs=False` raises `ValueError`
before either PhysX system creates a scene. `patches/SAPIEN-a4-flag.patch` is
applied after `patches/SAPIEN.patch` (`INPUTS.json` `extra_patches`). The PhysX
patch and SDK sources are a3's, unchanged; no simulation default changes.
Everything below describes a3 and applies unchanged, with a4 in place of a3 in
the wheel name.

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
    parser.add_argument("--patch", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--private-token", action="append", default=[],
                        help="extra byte string that must not appear (host names, user roots); repeatable")
    args = parser.parse_args()
    root, out = args.root.resolve(), args.output.resolve()
    # The build root (logical and resolved) plus caller-named private strings.
    private = sorted({str(args.root).encode(), str(root).encode(), *(t.encode() for t in args.private_token)})
    out.mkdir(parents=True, exist_ok=False)
    shutil.copy2(root / "wheelhouse" / WHEEL, out / WHEEL)
    shutil.copy2(args.patch, out / "SAPIEN-a4-flag.patch")

    with tempfile.TemporaryDirectory(dir=root) as scratch:
        bundle = Path(scratch) / SOURCE
        shutil.copytree(root / "source_bundle", bundle)
        for name, digest in A3_PATCHES.items():
            assert sha(bundle / name) == digest, name
        shutil.copy2(args.patch, bundle / "patches/SAPIEN-a4-flag.patch")
        inputs = json.loads((bundle / "INPUTS.json").read_text())
        inputs["version"] = VERSION
        inputs["projects"]["SAPIEN"]["extra_patches"] = ["patches/SAPIEN-a4-flag.patch"]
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
        replace_once(bundle / "scripts/build_sapien.sh", "sapien-3.0.3+concon.physx5.6.1.a3-", "sapien-3.0.3+concon.physx5.6.1.a4-")
        readme = bundle / "README.md"
        readme.write_text(PREFACE + readme.read_text())
        manifest = [
            {"file": str(path.relative_to(bundle)), "bytes": path.stat().st_size, "sha256": sha(path)}
            for path in sorted(bundle.rglob("*"))
            if path.is_file() and path.name != "EXPORT_MANIFEST.json"
        ]
        (bundle / "EXPORT_MANIFEST.json").write_text(json.dumps(manifest, indent=2) + "\n")
        hits = []
        for path in sorted(bundle.rglob("*")):
            if path.is_file():
                scan(f"{SOURCE}/{path.relative_to(bundle)}", path.read_bytes(), hits, private)
        deterministic_tar(bundle, SOURCE, out / f"{SOURCE}.tar.gz")

    rpaths = {}
    with zipfile.ZipFile(out / WHEEL) as wheel, tempfile.TemporaryDirectory(dir=root) as scratch:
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

    for name in ("INPUTS.json", "DEPENDENCIES.json", "CUDA_INPUTS.json"):
        shutil.copy2(root / name, out / f"a3-{name}")
    provenance = json.loads((root / "prepare-provenance.json").read_text())
    toolchain = (root / "evidence/toolchain.txt").read_text()
    (out / "INPUT_HASHES.json").write_text(json.dumps(dict(
        version=VERSION, base="3.0.3+concon.physx5.6.1.a3", prepare_provenance=provenance,
        toolchain=[line for line in toolchain.splitlines()
                   if line.startswith(("Python ", "gcc-12", "g++-11", "Cuda compilation", "ldd ", "cmake==",
                                       "ninja==", "auditwheel==", "patchelf==", "setuptools==", "wheel=="))],
    ), indent=2) + "\n")
    with tarfile.open(out / "build-logs-private.tar.gz", "w:gz") as logs:
        for name in ("prepare.log", "clone-venv.log", "build.log", "build.exit", "evidence/toolchain.txt",
                     "evidence/host_load_before.txt", "prepare-provenance.json"):
            logs.add(root / name, arcname=f"build-logs/{name}")
    public = [WHEEL, f"{SOURCE}.tar.gz", "SAPIEN-a4-flag.patch", "INPUT_HASHES.json",
              "a3-INPUTS.json", "a3-DEPENDENCIES.json", "a3-CUDA_INPUTS.json"]
    engine = dict(
        version=VERSION, published=False,
        wheel=dict(file=WHEEL, sha256=sha(out / WHEEL), python="cp310", platform="manylinux_2_35_x86_64"),
        source_bundle=dict(file=f"{SOURCE}.tar.gz", sha256=sha(out / f"{SOURCE}.tar.gz")),
        patches=dict(**{name: digest for name, digest in A3_PATCHES.items()},
                     **{"patches/SAPIEN-a4-flag.patch": sha(out / "SAPIEN-a4-flag.patch")}),
        private_scan=dict(token_count=len(private), hits=hits), elf_rpaths=rpaths, absolute_rpaths=absolute,
        private_files=["build-logs-private.tar.gz"],
    )
    (out / "ENGINE.json").write_text(json.dumps(engine, indent=2) + "\n")
    public.append("ENGINE.json")
    (out / "SHA256SUMS").write_text("".join(f"{sha(out / name)}  {name}\n" for name in public))
    print(json.dumps(dict(wheel=engine["wheel"], source=engine["source_bundle"], hits=hits,
                          absolute_rpaths=absolute, elf_count=len(rpaths)), indent=2))


if __name__ == "__main__":
    main()
