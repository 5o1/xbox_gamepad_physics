"""Inspect installed Python surfaces; never extend the diagnostic adapter."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sapien


def inspect_api():
    p=sapien.physx
    c=p.get_scene_config()
    scene=sapien.Scene([p.PhysxCpuSystem()])
    names={key:[x for x in dir(obj) if not x.startswith('_')] for key,obj in
           [('scene_config',c),('physx_system',scene.physx_system),('system_config',scene.physx_system.config),('physx_module',p)]}
    docs={key:getattr(p,key).__doc__ for key in ('set_scene_config','PhysxSceneConfig','PhysxCpuSystem')}
    package=Path(sapien.__file__).parent
    hits=[]
    for f in sorted(package.rglob('*')):
        if f.suffix not in ('.py','.pyi') or not f.is_file():continue
        for n,line in enumerate(f.read_text(errors='replace').splitlines(),1):
            low=line.lower()
            if 'external' in low and ('force' in low or 'iteration' in low):
                hits.append(dict(file=str(f.relative_to(package)),line=n,text=line.strip()))
    native=package/'include/physx/include/PxSceneDesc.h'
    native_hits=[]
    if native.exists():
        native_hits=[dict(line=n,text=line.strip()) for n,line in enumerate(native.read_text().splitlines(),1)
                     if 'eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS' in line]
    candidates={k:[x for x in val if 'external' in x.lower() or 'force' in x.lower() and 'iteration' in x.lower()] for k,val in names.items()}
    exposed=any(candidates.values()) or any('external' in (d or '').lower() for d in docs.values()) or bool(hits)
    # If a candidate exists, report it for manual inspection rather than claiming it enables the flag.
    return dict(version=importlib.metadata.version('sapien'),python_api_members=names,docstrings=docs,
                python_text_external_force_hits=hits,native_header_flag_hits=native_hits,
                candidate_members=candidates,status='candidate_requires_review' if exposed else 'not exposed',
                pyi_sha256=hashlib.sha256((package/'pysapien/physx.pyi').read_bytes()).hexdigest())

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(inspect_api(),indent=2)+'\n')
