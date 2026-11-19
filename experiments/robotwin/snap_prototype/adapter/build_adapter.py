"""Build checkout-only diagnostic adapter against exact a3 PhysX headers."""
import argparse
from pathlib import Path
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--sdk', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
includes = [a.sdk/'physx/include']
includes += sorted(d for d in (a.sdk/'physx').rglob('*') if d.is_dir() and 'windows' not in d.parts)
cmd = ['g++', '-std=c++17', '-O2', '-fno-devirtualize', '-fno-devirtualize-speculatively',
       '-shared', '-fPIC', '-DNDEBUG', '-DPX_PHYSX_STATIC_LIB', '-DPX_PUBLIC_RELEASE=1',
       *[v for d in includes for v in ['-I', str(d)]],
       str(Path(__file__).with_name('source_review')/'solver_readback.cpp'), '-o', str(a.output)]
raise SystemExit(subprocess.run(cmd).returncode)
