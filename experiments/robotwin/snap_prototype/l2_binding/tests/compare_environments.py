"""Verify that the runtime clone changed only the installed SAPIEN version."""
import argparse
import json
from pathlib import Path
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--source-python', type=Path, required=True)
p.add_argument('--new-python', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
probe = '''import importlib.metadata as m,json;print(json.dumps({d.metadata["Name"].lower().replace("_","-"):d.version for d in m.distributions()},sort_keys=True))'''
versions = {}
for name, python in (('a3', a.source_python), ('l2', a.new_python)):
    freeze = subprocess.check_output([python, '-m', 'pip', 'freeze'], text=True)
    (a.output / (name + '.freeze.txt')).write_text(freeze)
    versions[name] = json.loads(subprocess.check_output([python, '-c', probe], text=True))
changed = {k: [versions['a3'].get(k), versions['l2'].get(k)] for k in sorted(versions['a3'].keys() | versions['l2'].keys()) if versions['a3'].get(k) != versions['l2'].get(k)}
result = dict(changed=changed, source_packages=len(versions['a3']), new_packages=len(versions['l2']), versions=versions)
(a.output / 'environment_comparison.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(changed))
assert changed == {'sapien': ['3.0.3+concon.physx5.6.1.a3', '3.0.3+concon.physx5.6.1.a3.l2dev1']}
