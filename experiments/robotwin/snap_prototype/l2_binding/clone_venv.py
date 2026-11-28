"""Clone installed packages as ordinary files into a fresh Python 3.10 venv.

No downloads and no writes into the source environment. Recreate entry points
with the destination interpreter instead of retaining source-venv shebangs.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--source-python', type=Path, required=True)
p.add_argument('--target', type=Path, required=True)
p.add_argument('--omit-sapien', action='store_true')
a = p.parse_args()
assert not a.target.exists(), 'destination must be new'
probe = 'import json,sysconfig;print(json.dumps(dict(site=sysconfig.get_path("purelib"),scripts=sysconfig.get_path("scripts"))))'
source_paths = json.loads(subprocess.check_output([a.source_python, '-c', probe], text=True))
site = Path(source_paths['site'])
subprocess.run([a.source_python, '-m', 'venv', '--without-pip', a.target], check=True)
python = a.target / 'bin/python'
target = Path(json.loads(subprocess.check_output([python, '-c', probe], text=True))['site'])
for item in site.iterdir():
    if a.omit_sapien and (item.name == 'sapien' or item.name.startswith('sapien-')):
        continue
    if item.is_dir():
        shutil.copytree(item, target / item.name, symlinks=False, dirs_exist_ok=True)
    else:
        shutil.copy2(item, target / item.name)
# pip's vendored distlib writes scripts and handles entry points correctly.
script = '''
from importlib.metadata import distributions
from pip._vendor.distlib.scripts import ScriptMaker
import sys
maker = ScriptMaker(None, sys.argv[1])
maker.executable = sys.executable
maker.variants = {''}
for d in distributions():
    for ep in d.entry_points:
        if ep.group == 'console_scripts':
            maker.make(ep.name + ' = ' + ep.value)
'''
subprocess.run([python, '-c', script, a.target / 'bin'], check=True)
# Wheel .data/scripts may contain native executables without console entry points
# (notably patchelf). Copy these as well; keep the new venv's activation scripts.
for item in Path(source_paths['scripts']).iterdir():
    destination = a.target / 'bin' / item.name
    if destination.exists() or item.name.startswith(('python', 'activate', 'Activate')) or not item.is_file():
        continue
    data = item.read_bytes()
    if data.startswith(b'#!'):
        first, sep, rest = data.partition(b'\n')
        if b'python' in first:
            data = b'#!' + str(python.absolute()).encode() + b'\n' + rest
    destination.write_bytes(data)
    shutil.copymode(item, destination)
print(a.target)
