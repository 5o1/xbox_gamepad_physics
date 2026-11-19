"""Standalone upstream-issue reproduction: no assets, relay, contact or spring.

python minimal_impact.py --dt .001 --integrator discrete
Use --integrator Euler on upstream builds without the fork's discrete mode.
The first step starts below the stop and ends beyond it with no limit row.
"""
import argparse
import json
import mujoco as mj


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dt', type=float, default=.001)
    ap.add_argument('--integrator', default='discrete')
    ap.add_argument('--hard', action='store_true')
    args = ap.parse_args()
    response = 'solreflimit=".000001 5" solimplimit=".9999 .9999 .001 .5 2"' if args.hard else ''
    xml = f'''<mujoco><option timestep="{args.dt}" integrator="{args.integrator}" gravity="0 0 0">
      <flag refsafe="disable"/></option><worldbody><body>
      <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      <joint type="slide" axis="1 0 0" limited="true" range="0 1" {response}/>
      </body></worldbody></mujoco>'''
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    d.qpos[0], d.qvel[0] = .9, 200.
    result = []
    for i in range(3):
        q0 = float(d.qpos[0])
        mj.mj_step(m, d)
        mask = d.efc_type[:d.nefc] == int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)
        result.append(dict(step=i, q_start=q0, q_end=float(d.qpos[0]),
                           limit_rows=int(mask.sum()), limit_impulse=float(abs(d.efc_force[:d.nefc][mask]).sum()*args.dt)))
    print(json.dumps(dict(version=mj.__version__, dt=args.dt, hard=args.hard, steps=result), indent=2))


if __name__ == '__main__':
    main()
