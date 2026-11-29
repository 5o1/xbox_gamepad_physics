"""Compile the v4 diagnostic shared object (rc/native.cpp + one read-only getter) in the run mirror."""
import argparse
from pathlib import Path
import subprocess


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--sdk', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    includes = [a.sdk / 'physx/include']
    includes += sorted(d for d in (a.sdk / 'physx').rglob('*')
                       if d.is_dir() and 'windows' not in d.parts)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    cmd = ['g++', '-std=c++17', '-O2', '-fno-devirtualize',
           '-fno-devirtualize-speculatively', '-shared', '-fPIC', '-DNDEBUG',
           '-DPX_PHYSX_STATIC_LIB', '-DPX_PUBLIC_RELEASE=1',
           *[v for d in includes for v in ['-I', str(d)]],
           str(Path(__file__).with_name('native_v4.cpp')), '-o', str(a.output)]
    raise SystemExit(subprocess.run(cmd).returncode)


if __name__ == '__main__':
    main()
