"""Post-registration limit-only diagnostic authorized by Ruling A-1.

Reads the existing policy as data. Native joint margin shifts the constraint
reference; range, joint ref, spring reference and geometry are not shifted.
"""
import ast
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[3]
LABEL='added after registration, 2026-11-19, after the K5 finding'


def policy():
    tree=ast.parse((ROOT/'src/xbox_gamepad_physics/mujoco/numerics.py').read_text())
    for node in tree.body:
        if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='CLICK_LIMIT_RESPONSE' for t in node.targets):
            return ast.literal_eval(node.value)
    raise ValueError('CLICK_LIMIT_RESPONSE not found in numerical policy')


def apply(xml,btn,dpad_margin_rad=None):
    data=policy();root=ET.fromstring(xml);joint=root.find(".//joint[@name='press']")
    margin=data['margin_m']
    if btn.kind=='revolute':
        if dpad_margin_rad is None:
            raise ValueError('Dpad_up margin units require the reviewer ruling: metres versus native radians')
        margin=dpad_margin_rad
    joint.set('solreflimit',' '.join(map(str,data['solreflimit'])))
    joint.set('solimplimit',' '.join(map(str,data['solimplimit'])))
    joint.set('margin',str(margin))
    root.find('option/flag').set('refsafe','disable')
    return ET.tostring(root,encoding='unicode')


def metadata(btn,settings):
    data=policy();margin=settings['margin']
    return dict(label=LABEL,policy_id=data['policy_id'],policy_source='src/xbox_gamepad_physics/mujoco/numerics.py:12-28',
                builder_source='src/xbox_gamepad_physics/mujoco/builder.py:198-205',
                original_approval_scope=data['scope'],original_approval_timestep_s=.0005,
                applicability='Report-only diagnostic on digital buttons at 1/4 ms; not approved for these joints/timesteps',
                policy_margin_m=data['margin_m'],native_margin=margin,native_margin_unit='rad' if btn.kind=='revolute' else 'm',
                margin_at_load_point_m=margin*(btn.lever_m or 1.),
                hinge_conversion='Reviewer clarification: 1e-8 m / 0.01 m lever = 1e-6 rad; MuJoCo reads hinge margins in radians',
                limit_reference_shift='Native margin only: activation and reference move inward by margin; range [0,T], ref=0 and spring references unchanged',
                refsafe='disabled',diagexact='disabled')
