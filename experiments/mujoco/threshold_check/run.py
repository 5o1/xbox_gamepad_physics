"""CPU-only minimal MuJoCo threshold experiment; never imports project src."""
import argparse
import csv
import hashlib
import importlib.metadata
import itertools
import json
from pathlib import Path
import platform
import sys
import time

import mujoco as mj

from metrics import score

HERE = Path(__file__).resolve().parent


def xml_for(p, mode, dt, solver, limit):
    policy = p['mujoco_sensitivity']
    response = policy['limit_profiles'][limit]
    vec = lambda xs: ' '.join(map(str, xs))
    passive = mode == 'passive_spring'
    damping = p['drive_damping_N_s_m'] if passive else (
        p['legacy_additional_passive_damping_N_s_m'] if mode == 'legacy_actuator' else 0.)
    actuator = '' if passive else f'''<actuator><general name="return" joint="click" gear="1"
      dyntype="none" gaintype="fixed" gainprm="1000" biastype="affine"
      biasprm="0 -1000 -2.8" ctrllimited="false" forcelimited="true"
      forcerange="-{p['force_limit_N']} {p['force_limit_N']}"/></actuator>'''
    return f'''<mujoco model="threshold_{mode}">
  <option timestep="{dt}" gravity="0 0 0" integrator="{policy['integrator']}"
      solver="{solver}" iterations="100" tolerance="1e-8">
    <flag refsafe="disable" diagexact="disable"/>
  </option>
  <worldbody><body name="button">
    <inertial pos="0 0 0" mass="{p['mass_kg']}" diaginertia="1e-7 1e-7 1e-7"/>
    <joint name="click" type="slide" axis="0 0 1" ref="0" limited="true"
      range="0 {p['travel_m']}" stiffness="{p['stiffness_N_m'] if passive else 0}"
      springref="{p['rest_m'] if passive else 0}" damping="{damping}"
      frictionloss="0" armature="0" margin="0"
      solreflimit="{vec(response['solref'])}" solimplimit="{vec(response['solimp'])}"/>
  </body></worldbody>
  {actuator}
</mujoco>'''


def run(p, mode, dt, solver, limit, out):
    name = f'{mode}_{solver}_{limit}_dt{dt:g}'
    xml = xml_for(p, mode, dt, solver, limit)
    (out / f'{name}.xml').write_text(xml)
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    if m.nu:
        d.ctrl[0] = p['rest_m']  # Only write once; MuJoCo retains ctrl.
    for _ in range(round(p['settle_s']/dt)):
        mj.mj_step(m, d)
    settled = float(d.qpos[0])
    rows = [dict(t_s=0., force_N=0., q_m=settled, qvel_m_s=float(d.qvel[0]), signal=settled/p['travel_m'])]
    for i in range(round(7./dt)):
        t = (i+1)*dt
        force = 4.*t if t <= 3. else max(0., 12.-4.*(t-3.))
        # Applied at body COM along the joint/world Z axis; no contact fixture.
        d.xfrc_applied[1, 2] = force
        mj.mj_step(m, d)
        q = float(d.qpos[0])
        rows.append(dict(t_s=t, force_N=force, q_m=q,
                         qvel_m_s=float(d.qvel[0]), signal=q/p['travel_m']))
    with (out / f'{name}.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    result = dict(case=name, mode=mode, dt_s=dt, solver=solver,
                  limit_profile=limit, settled_q_m=settled,
                  ctrl_writes=1 if m.nu else 0,
                  final_ctrl=d.ctrl.tolist(),
                  warning_counts=[int(x.number) for x in d.warning],
                  native=dict(mass_kg=float(m.body_mass[1]),
                              stiffness=m.jnt_stiffness[0].tolist(),
                              damping=float(m.dof_damping[0]),
                              springref_m=float(m.qpos_spring[0]),
                              solref=m.jnt_solref[0].tolist(),
                              solimp=m.jnt_solimp[0].tolist()),
                  metrics=score(rows, p))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=HERE/'results')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    raw = (HERE/'protocol.json').read_bytes()
    p = json.loads(raw)
    env = dict(python=sys.executable, python_version=sys.version,
               platform=platform.platform(), processor=platform.processor(),
               distribution=importlib.metadata.version('mujoco'),
               native_version=mj.mj_versionString(), cpu_only=True,
               protocol_sha256=hashlib.sha256(raw).hexdigest())
    build = Path(mj.__file__).parent/'CONCON_BUILD.json'
    env['build'] = json.loads(build.read_text()) if build.exists() else None
    (args.output/'environment.json').write_text(json.dumps(env, indent=2))
    static = []
    for mode, q, v in itertools.product(
            ['passive_spring', 'matched_actuator', 'legacy_actuator'],
            [0., .0002, .0004], [0., .001]):
        m = mj.MjModel.from_xml_string(xml_for(p, mode, .00025, 'Newton', 'explicit_stiff'))
        d = mj.MjData(m)
        d.qpos[0], d.qvel[0] = q, v
        if m.nu:
            d.ctrl[0] = p['rest_m']
        mj.mj_forward(m, d)
        static.append(dict(mode=mode, q_m=q, qvel_m_s=v,
                           passive_N=float(d.qfrc_passive[0]),
                           actuator_N=float(d.qfrc_actuator[0]),
                           sum_N=float(d.qfrc_passive[0]+d.qfrc_actuator[0])))
    (args.output/'native_force_readback.json').write_text(json.dumps(static, indent=2))
    begin = time.monotonic()
    cases = []
    for mode, dt, solver, limit in itertools.product(
            ['passive_spring', 'matched_actuator', 'legacy_actuator'],
            p['mujoco_sensitivity']['dt_s'], p['mujoco_sensitivity']['solver'],
            p['mujoco_sensitivity']['limit_profiles']):
        r = run(p, mode, dt, solver, limit, args.output)
        cases.append(r)
        print(json.dumps(dict(case=r['case'], **r['metrics'])), flush=True)
    summary = dict(environment=env, elapsed_s=time.monotonic()-begin, cases=cases)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
