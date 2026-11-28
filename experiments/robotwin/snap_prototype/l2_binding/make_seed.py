"""Reconstruct a3 from pinned git objects in a read-only upstream checkout.

Equivalent to prepare_sources.py without downloading git objects already cached
locally. The checkout's working files (including uncommitted port work) are never
read. Only git archive at the fixed upstream/submodule commits is used.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tarfile

p = argparse.ArgumentParser()
p.add_argument('--checkout', type=Path, required=True)
p.add_argument('--bundle', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=False)
inputs = json.loads((a.bundle / 'INPUTS.json').read_text())
lock = json.loads((a.bundle / 'DEPENDENCIES.json').read_text())

def extract(repo, commit, target):
    target.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen(['git', '-C', repo, 'archive', commit], stdout=subprocess.PIPE)
    with tarfile.open(fileobj=proc.stdout, mode='r|') as tf:
        tf.extractall(target)
    assert proc.wait() == 0

extract(a.checkout, inputs['projects']['SAPIEN']['commit'], a.output / 'SAPIEN')
subprocess.run(['git', '-C', a.output / 'SAPIEN', 'apply', a.bundle.resolve() / 'patches/SAPIEN.patch'], check=True)
for path, name in (('3rd_party/sapien-vulkan-2', 'svulkan2'),
                   ('3rd_party/sapien-vulkan-2/3rd_party/googletest', 'googletest'),
                   ('3rd_party/simsense', 'simsense')):
    extract(a.checkout / path, lock['submodules'][name], a.output / 'SAPIEN' / path)
with tarfile.open(a.output / 'a3-reconstructed.tar.gz', 'w:gz') as tf:
    tf.add(a.output / 'SAPIEN', arcname='SAPIEN')
print(a.output / 'a3-reconstructed.tar.gz')
