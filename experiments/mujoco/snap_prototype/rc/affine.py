"""Per-mjData snap relay expressed by a native affine general actuator.

The host updates ctrl=z exactly once at the accepted step start. Native discrete
actuation supplies the branch stiffness to the metric; damping stays on joint.
"""
import hashlib
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from experiments.common.snap_prototype.protocol import branch_linear
from experiments.mujoco.snap_prototype.run_mujoco import model_xml
from experiments.mujoco.snap_prototype.click_limit import apply


def build_affine(btn, dt, radius=None, click=False):
    xml = model_xml(btn, dt, radius, 'discrete')
    if click:
        xml = apply(xml, btn, 1e-8/(btn.lever_m or 1.))
    root = ET.fromstring(xml)
    root.insert(0, ET.Element('size', nuserdata='6'))
    joint = root.find(".//joint[@name='press']")
    joint.set('stiffness', '0')
    joint.set('springref', '0')
    k0, q0 = branch_linear(btn, 0)
    k1, q1 = branch_linear(btn, 1)
    actuator = ET.SubElement(root, 'actuator')
    ET.SubElement(actuator, 'general', name='snap_branch', joint='press',
                  gear='1', dyntype='none', gaintype='affine', biastype='affine',
                  gainprm=f'{k1*q1-k0*q0} {k0-k1} 0',
                  biasprm=f'{k0*q0} {-k0} 0',
                  ctrllimited='false', forcelimited='false')
    xml = ET.tostring(root, encoding='unicode')
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    d.userdata[:2] = [btn.T, btn.inertia]
    mj.mj_forward(m, d)
    settings = dict(solref=m.jnt_solref[0].tolist(), solimp=m.jnt_solimp[0].tolist(),
                    margin=float(m.jnt_margin[0]), range=m.jnt_range[0].tolist(),
                    damping=float(m.dof_damping[0]), armature=float(m.dof_armature[0]),
                    inertia=float(d.M[0]), integrator=int(m.opt.integrator),
                    solver=int(m.opt.solver), iterations=int(m.opt.iterations),
                    tolerance=float(m.opt.tolerance), disableflags=int(m.opt.disableflags),
                    enableflags=int(m.opt.enableflags), gainprm=m.actuator_gainprm[0].tolist(),
                    biasprm=m.actuator_biasprm[0].tolist(), gear=m.actuator_gear[0].tolist(),
                    forcelimited=bool(m.actuator_forcelimited[0]), joint_stiffness=float(m.jnt_stiffness[0]))
    return m, d, xml, settings


def update_relay(d, btn):
    z = int(d.ctrl[0])
    if z == 0 and d.qpos[0] >= btn.q_p:
        z = 1
    elif z == 1 and d.qpos[0] <= btn.q_r:
        z = 0
    d.ctrl[0] = z
    return z


def model_fingerprint(m):
    fields = ('jnt_stiffness', 'qpos_spring', 'dof_damping', 'dof_armature',
              'jnt_range', 'jnt_margin', 'jnt_solref', 'jnt_solimp',
              'actuator_gainprm', 'actuator_biasprm', 'actuator_gear',
              'actuator_forcelimited')
    return hashlib.sha256(b''.join(np.asarray(getattr(m, k)).tobytes() for k in fields)).hexdigest()
