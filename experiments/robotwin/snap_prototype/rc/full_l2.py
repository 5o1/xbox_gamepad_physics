"""Ruling S-3: unchanged full v2 matrix, factorial over authorized fixes."""
import argparse
import hashlib
import importlib.metadata
from pathlib import Path

from experiments.common.snap_prototype import protocol
from ..run_sapien import save_json
from .full_v2 import V2Model,case_run
from .run import Native


GROUPS = {
    'l2_flag': dict(flag=True,cfm0=False,boost=False),
    'l2_flag_cfm0': dict(flag=True,cfm0=True,boost=False),
    'l2_flag_boost': dict(flag=True,cfm0=False,boost=True),
    'l2_flag_cfm0_boost': dict(flag=True,cfm0=True,boost=True),
    'a3_boost_control': dict(flag=False,cfm0=False,boost=True),
}


class FactorModel(V2Model):
    def metadata(self):
        result = super().metadata()
        system = self.scene.physx_system
        flag_getter = getattr(system,'get_enable_external_forces_every_iteration',None)
        flag = bool(flag_getter()) if flag_getter else bool(self.adapter.flags(self.link)&(1<<16))
        cfm_getter = getattr(self.link,'get_cfm_scale',None)
        result.update(factors=GROUPS[self.factor_group],factor_group=self.factor_group,
                      external_force_flag_readback=flag,
                      external_force_flag_readback_path='scene/system binding' if flag_getter else 'read-only existing diagnostic adapter',
                      cfm_scale_binding_readback=float(cfm_getter()) if cfm_getter else None,
                      cfm_scale_property_readback=float(self.link.cfm_scale) if cfm_getter else None,
                      cfm_readback_note=None if cfm_getter else 'a3 lacks public CFM getter; native adapter readback remains in cfm_scale',
                      cfm_setter_path='link binding only' if GROUPS[self.factor_group]['cfm0'] else 'no setter/default',
                      iteration_scope='button articulation only; probe policy unchanged')
        return result


def model_factory(btn,dt,group,a,adapter):
    cfg = GROUPS[group]
    options = {'enable_external_forces_every_iteration':True} if cfg['flag'] else None
    iterations = ((32,1) if dt==.001 else (128,16)) if cfg['boost'] else None
    m = FactorModel(btn,dt,'main',a.urdf,adapter,iterations=iterations,scene_options=options)
    m.factor_group = group
    if cfg['cfm0']:
        m.link.set_cfm_scale(0.)
    return m


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--library',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--groups',nargs='+',choices=GROUPS,required=True)
    p.add_argument('--buttons',nargs='+',choices=protocol.BUTTONS,default=protocol.BUTTONS)
    p.add_argument('--dt',nargs='+',type=float,choices=(.001,.004),default=(.001,.004))
    p.add_argument('--cases',nargs='+')
    a = p.parse_args()
    version = importlib.metadata.version('sapien')
    expected = {'3.0.3+concon.physx5.6.1.a3' if g=='a3_boost_control' else
                '3.0.3+concon.physx5.6.1.a3.l2dev1' for g in a.groups}
    if expected!={version}:
        p.error(f'groups require {expected}; current environment is {version}')
    a.output.mkdir(parents=True,exist_ok=True)
    adapter = Native(a.library)
    cases = protocol.CASES+protocol.PROBE_CASES
    if a.cases:
        unknown=set(a.cases)-set(cases)
        if unknown:p.error(f'unknown cases: {unknown}')
        cases=tuple(c for c in cases if c in a.cases)
    for group in a.groups:
        rows=[]
        for dt in a.dt:
            for name in a.buttons:
                for case in cases:
                    rows.append(case_run(a,adapter,group,name,dt,case,model_factory=model_factory))
                    save_json(a.output/f'{group}_index.json',rows)
    sources=[*Path('experiments/robotwin/snap_prototype').rglob('*.py'),
             *Path('experiments/robotwin/snap_prototype').rglob('*.cpp'),
             *Path('experiments/common/snap_prototype').glob('*')]
    save_json(a.output/f'executed_source_{a.groups[0]}.json',
              {str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources if f.is_file()})


if __name__=='__main__':
    main()
