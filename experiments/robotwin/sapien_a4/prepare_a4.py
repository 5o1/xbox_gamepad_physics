"""Prepare a fresh a4 build root from the a3 seed, bundle and read-only caches.

Same cached route as `../snap_prototype/l2_binding/prepare_cached.py` (l2dev1),
with two differences: the SAPIEN delta is `sapien-a4-flag.patch` and the wheel
version is a4. The a3 inputs are checked against their published hashes, the
PhysX patch is applied unchanged and every patched PhysX file is compared with
the cached a3 SDK source before its binaries are reused. No previous SAPIEN
binary build directory is reused.

    python3 prepare_a4.py --root BUILD_ROOT --cache A3_CACHE --patch sapien-a4-flag.patch
    # a5 and later: list every SAPIEN delta after a3 in order, and name the version.
    python3 prepare_a4.py --root BUILD_ROOT --cache A3_CACHE --version a5 \
        --patch sapien-a4-flag.patch --patch ../sapien_a5/sapien-a5-hook.patch

BUILD_ROOT must already contain `a3-bundle.tar.gz` and `a3-reconstructed.tar.gz`.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile

A3 = {
    "a3-bundle.tar.gz": "463e54e80397fe64e67f1726330bb228f764754d43b6e75d69c51c61930118a7",
    "a3-reconstructed.tar.gz": "c9471c630aff6b1c4254e23f972e52a277f9147f4031f459104dbfe64b6395ef",
    "source_bundle/INPUTS.json": "15fbf9ef81df27fccc5bc57986597a544cca2e4d1f17714e28aa2cf396bbfeb0",
    "source_bundle/DEPENDENCIES.json": "ef44c116656b271ab87ce1111df2faac9d7ba982a7cf56d9639b6caa820de36d",
    "source_bundle/patches/SAPIEN.patch": "6680d3baab97d555e8e3b4a716668d259cba30dac44e0763f19a3e6005a8dcdf",
    "source_bundle/patches/PhysX.patch": "c72d1f07c33549bfe692c0eee637ab1188e7f814d4bb61efe60f62e403337394",
}
A3_WHEEL = "sapien-3.0.3+concon.physx5.6.1.a3-"


def run(*args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def sha(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--cache", type=Path, required=True)
    parser.add_argument("--patch", type=Path, action="append", required=True,
                        help="SAPIEN delta applied after a3's SAPIEN.patch; repeat in order")
    parser.add_argument("--version", default="a4", help="local version suffix, e.g. a4 or a5")
    args = parser.parse_args()
    root, cache = args.root.resolve(), args.cache.resolve()
    patches = [patch.resolve() for patch in args.patch]
    new_wheel = f"sapien-3.0.3+concon.physx5.6.1.{args.version}-"
    for name in ("a3-bundle.tar.gz", "a3-reconstructed.tar.gz"):
        assert sha(root / name) == A3[name], name
    with tarfile.open(root / "a3-bundle.tar.gz") as archive:
        archive.extractall(root)
    with tarfile.open(root / "a3-reconstructed.tar.gz") as archive:
        archive.extractall(root)
    for name, digest in A3.items():
        assert sha(root / name) == digest, name
    bundle = root / "source_bundle"
    inputs = json.loads((bundle / "INPUTS.json").read_text())
    commit = inputs["projects"]["PhysX"]["commit"]
    head = subprocess.check_output(["git", "-C", cache / "PhysX", "rev-parse", "HEAD"], text=True).strip()
    assert head == commit, (head, commit)
    physx = root / "PhysX"
    physx.mkdir()
    archive = subprocess.Popen(["git", "-C", cache / "PhysX", "archive", commit], stdout=subprocess.PIPE)
    with tarfile.open(fileobj=archive.stdout, mode="r|") as stream:
        stream.extractall(physx)
    assert archive.wait() == 0
    run("git", "-C", str(physx), "apply", str(bundle / "patches/PhysX.patch"))
    numstat = subprocess.check_output(["git", "apply", "--numstat", str(bundle / "patches/PhysX.patch")], text=True)
    for row in numstat.splitlines():
        path = row.split("\t")[-1]
        assert (physx / path).read_bytes() == (cache / "PhysX" / path).read_bytes(), path
    shutil.copytree(cache / "PhysX/physx/bin", physx / "physx/bin")
    shutil.copytree(cache / "deps", root / "deps", symlinks=False)
    shutil.copytree(bundle / "scripts", root / "scripts")
    shutil.copytree(bundle / "licenses", root / "SAPIEN/python/py_package/licenses", dirs_exist_ok=True)
    shutil.copy2(bundle / "THIRD_PARTY_NOTICES.md", root / "SAPIEN/python/py_package/THIRD_PARTY_NOTICES.md")
    for name in ("INPUTS.json", "DEPENDENCIES.json", "CUDA_INPUTS.json"):
        shutil.copy2(bundle / name, root / name)
    run("python3", str(bundle / "scripts/fetch_dependencies.py"), "--root", str(root), "--check-only")
    for patch in patches:
        run("git", "-C", str(root / "SAPIEN"), "apply", "--check", str(patch))
        run("git", "-C", str(root / "SAPIEN"), "apply", str(patch))
    script = root / "scripts/build_sapien.sh"
    text = script.read_text()
    assert text.count(A3_WHEEL) == 1
    script.write_text(text.replace(A3_WHEEL, new_wheel))
    manifest = {name: sha(root / name) for name in A3}
    for patch in patches:
        manifest[patch.name] = sha(patch)
    manifest["sdk_binaries"] = {
        str(path.relative_to(physx)): sha(path)
        for path in sorted((physx / "physx/bin/linux.x86_64/release").glob("*"))
        if path.is_file()
    }
    manifest["build_script_change"] = f"{A3_WHEEL} -> {new_wheel} in scripts/build_sapien.sh (repair filename only)"
    (root / "prepare-provenance.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Fresh a3 sources + {len(patches)} SAPIEN delta(s) for {args.version}; PhysX patch unchanged; "
          "cached SDK/dependencies verified")


if __name__ == "__main__":
    main()
