"""Package only approved inputs; never run resource builders or CoACD."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from xbox_gamepad_physics.resources import package_version,release_url
from xbox_gamepad_physics.asset_versions import AssetVersions


def input_files(root: Path = ROOT) -> list[tuple[Path,str]]:
    asset='assets/xbox_one_s/'
    names=[asset+'README.md',asset+'approved_render.json',asset+'resource_versions.json',
           asset+'render/README.md',
           asset+'render/Xbox_One_S_approved_cycles.blend',
           asset+'render/boiler_room_vertical_fov35_strength_1p0.png',
           asset+'render/boiler_room_vertical_fov35_strength_1p0_r7.png','LICENSE']
    versions=AssetVersions(root/asset)
    # Every resource the resolver selects, so a new stage cannot be left out.
    resources=[name for name,path in versions.resolve_all().items() if path is not None]
    # Ship only the selected versions. Old versions remain available in the
    # checkout for rollback, but are not copied into a release input archive.
    for resource in resources:
        directory=versions.resolve(resource)
        names.extend(path.relative_to(root).as_posix()
                     for path in sorted(directory.rglob('*')) if path.is_file())
    files=[(root/name,name) for name in names]
    files.append((root/asset/'THIRD_PARTY_NOTICES.md','THIRD_PARTY_NOTICES.md'))
    for path,name in files:
        if not path.is_file():raise FileNotFoundError(f'missing approved input: {name}')
        if not path.resolve().is_relative_to(root.resolve()):raise ValueError('input leaves repository')
    return sorted(files,key=lambda pair:pair[1])


def package(output: Path = ROOT/'dist') -> Path:
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    archive=output/f'xbox_gamepad_physics-resources-{package_version()}.zip'
    files=input_files()
    with zipfile.ZipFile(archive.with_suffix('.zip.tmp'),'w',compression=zipfile.ZIP_DEFLATED) as z:
        for path,name in files:z.write(path,name)
    archive.with_suffix('.zip.tmp').replace(archive)
    digest=hashlib.sha256(archive.read_bytes()).hexdigest()
    lock={'kind':'inputs','format_version':1,'version':package_version(),'url':release_url(),
          'sha256':digest,'files':[name for _,name in files]}
    for path in (output/'_resource_lock.json',ROOT/'src/xbox_gamepad_physics/_resource_lock.json'):
        path.write_text(json.dumps(lock,indent=2)+'\n')
    (output/'SHA256SUMS').write_text(f'{digest}  {archive.name}\n')
    print(json.dumps({'archive':str(archive),'files':len(files),'input_bytes':sum(p.stat().st_size for p,_ in files),'zip_bytes':archive.stat().st_size}))
    return archive


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=ROOT/'dist')
    package(p.parse_args().output.resolve())

if __name__=='__main__':main()
