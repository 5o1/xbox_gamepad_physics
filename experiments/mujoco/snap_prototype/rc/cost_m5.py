"""Frozen report-only relay-update overhead versus fixed affine drive input."""
import argparse
import json
import os
from pathlib import Path
import time
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.protocol import BUTTONS,button
from .affine import build_affine
from .m5 import GROUPS,counted_predictor


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,default=Path('build/experiments/snap_phase2/mujoco/m5'))
    args=ap.parse_args()
    if len(os.sched_getaffinity(0))!=1:raise RuntimeError('Pin the overhead benchmark')
    rows=[]
    for group in GROUPS:
        for name in BUTTONS:
            b=button(name)
            for dt in (.001,.004):
                results={}
                for mode in ('fixed','snap'):
                    m,d,_,_=build_affine(b,dt,click=group=='affine_L3_v2')
                    old=mj.get_mjcb_control()
                    if group=='affine_L3_v2':mj.set_mjcb_control(counted_predictor(m))
                    update=np.empty(12000);whole=np.empty(12000)
                    try:
                        for i in range(13000):
                            start=time.perf_counter_ns()
                            q=float(d.qpos[0])
                            z=int(d.ctrl[0])
                            if mode=='snap':
                                if z==0 and q>=b.q_p:z=1
                                elif z==1 and q<=b.q_r:z=0
                            d.ctrl[0]=z
                            d.qfrc_applied[0]=.6*b.Fp
                            updated=time.perf_counter_ns()
                            mj.mj_step(m,d)
                            end=time.perf_counter_ns()
                            if i>=1000:
                                update[i-1000]=(updated-start)/1000
                                whole[i-1000]=(end-start)/1000
                    finally:mj.set_mjcb_control(old)
                    path=args.output/'overhead'/group/name/f'dt{dt:g}_{mode}.npz'
                    path.parent.mkdir(parents=True,exist_ok=True)
                    np.savez_compressed(path,update_us=update,whole_us=whole)
                    results[mode]=dict(update_us=float(np.median(update)),whole_us=float(np.median(whole)))
                rows.append(dict(group=group,button=name,dt=dt,steps=12000,warmup=1000,core=next(iter(os.sched_getaffinity(0))),
                                 modes=results,additional_update_us=results['snap']['update_us']-results['fixed']['update_us']))
    (args.output/'overhead.json').write_text(json.dumps(rows,indent=2))
    print('Measured 16 fixed/snap overhead pairs, 12000 samples each')


if __name__=='__main__':main()
