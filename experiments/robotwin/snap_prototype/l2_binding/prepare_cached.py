"""Prepare a fresh a3+L2 build using explicitly supplied read-only a3 caches.

The reconstructed SAPIEN seed is made from INPUTS.json's git archive plus the
unchanged a3 patch, pinned submodule archives, and no working-tree port files.
Run in the dedicated task directory after transferring that seed and bundle.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tarfile

p = argparse.ArgumentParser()
p.add_argument('--root', type=Path, required=True)
p.add_argument('--cache', type=Path, required=True)
a = p.parse_args()
r, cache = a.root.resolve(), a.cache.resolve()

def run(*args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

with tarfile.open(r / 'a3-bundle.tar.gz') as tf:
    tf.extractall(r)
with tarfile.open(r / 'a3-reconstructed.tar.gz') as tf:
    tf.extractall(r)
b = r / 'source_bundle'
inputs = json.loads((b / 'INPUTS.json').read_text())
assert subprocess.check_output(['git', '-C', cache / 'PhysX', 'rev-parse', 'HEAD'], text=True).strip() == inputs['projects']['PhysX']['commit']
physx = r / 'PhysX'
physx.mkdir()
archive = subprocess.Popen(['git', '-C', cache / 'PhysX', 'archive', inputs['projects']['PhysX']['commit']], stdout=subprocess.PIPE)
with tarfile.open(fileobj=archive.stdout, mode='r|') as tf:
    tf.extractall(physx)
assert archive.wait() == 0
run('git', '-C', str(physx), 'apply', str(b / 'patches/PhysX.patch'))
# Compare every patched PhysX file with the known a3 SDK source before reuse.
paths = subprocess.check_output(['git', 'apply', '--numstat', str(b / 'patches/PhysX.patch')], text=True)
for row in paths.splitlines():
    path = row.split('\t')[-1]
    assert (physx / path).read_bytes() == (cache / 'PhysX' / path).read_bytes(), path
shutil.copytree(cache / 'PhysX/physx/bin', physx / 'physx/bin')
shutil.copytree(cache / 'deps', r / 'deps', symlinks=False)
shutil.copytree(b / 'scripts', r / 'scripts')
shutil.copytree(b / 'licenses', r / 'SAPIEN/python/py_package/licenses', dirs_exist_ok=True)
shutil.copy2(b / 'THIRD_PARTY_NOTICES.md', r / 'SAPIEN/python/py_package/THIRD_PARTY_NOTICES.md')
for name in ('INPUTS.json', 'DEPENDENCIES.json', 'CUDA_INPUTS.json'):
    shutil.copy2(b / name, r / name)
run('python3', str(b / 'scripts/fetch_dependencies.py'), '--root', str(r), '--check-only')
run('git', '-C', str(r / 'SAPIEN'), 'apply', '--check', str(r / 'l2_binding/sapien-l2-bindings.patch'))
run('git', '-C', str(r / 'SAPIEN'), 'apply', str(r / 'l2_binding/sapien-l2-bindings.patch'))
script = r / 'scripts/build_sapien.sh'
script.write_text(script.read_text().replace('sapien-3.0.3+concon.physx5.6.1.a3-', 'sapien-3.0.3+concon.physx5.6.1.a3.l2dev1-'))
manifest = {str(f.relative_to(r)): sha(f) for f in [r / 'a3-reconstructed.tar.gz', r / 'a3-bundle.tar.gz', b / 'patches/SAPIEN.patch', b / 'patches/PhysX.patch', r / 'l2_binding/sapien-l2-bindings.patch']}
manifest['sdk_binaries'] = {str(f.relative_to(physx)): sha(f) for f in sorted((physx / 'physx/bin/linux.x86_64/release').glob('*')) if f.is_file()}
(r / 'prepare-provenance.json').write_text(json.dumps(manifest, indent=2) + '\n')
print('Fresh a3 sources + L2; PhysX patch unchanged; cached SDK/dependencies verified')
