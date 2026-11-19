"""Registered curves, generalized coordinates and zero-order-held profiles.

All curve values are placeholders, not identified 1708 hardware properties.
"""
from __future__ import annotations
from dataclasses import dataclass
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

BUTTONS = ('A', 'Guide', 'LB', 'Dpad_up')
FREQUENCIES = (2, 5, 10, 20)
CASES = ('C1_ramp', 'C2a_hold_0.9_from_released', 'C2b_hold_1.1_from_released',
         'C2c_hold_mid_from_released', 'C2d_hold_mid_from_pressed',
         'C2e_hold_valley_from_pressed') + tuple(f'{c}@{f}' for c in ('C3p', 'C3v1', 'C3v0', 'C3r') for f in FREQUENCIES) + ('C4_tap',)
PROBE_CASES = ('C5r@r4', 'C5r@r7', 'C5t@r4', 'C5t@r7')

def load():
    return json.loads(Path(__file__).with_name('protocol.json').read_text())

def resource_root():
    if os.environ.get('XGP_RESOURCE_ROOT'):
        return Path(os.environ['XGP_RESOURCE_ROOT'])
    here = Path(__file__).resolve()
    for parent in here.parents:
        for candidate in (parent / 'build/resources', parent / 'xbox_gamepad_physics/build/resources'):
            if (candidate / 'robotwin/full_controls/mobility.urdf').exists():
                return candidate
    raise FileNotFoundError('Set XGP_RESOURCE_ROOT to the built resource directory')

@dataclass(frozen=True)
class Button:
    name: str
    joint: str
    kind: str
    T: float
    inertia: float
    damping: float
    Fp: float
    lever_m: float | None
    q_p: float
    q_v: float
    q_r: float
    q_a: float
    q_m: float
    mass_kg: float
    com: tuple
    inertia_com: tuple
    inertia_evidence: str


def _rpy_rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])

def button(name, urdf_path=None):
    d = load()['buttons'][name]
    joint = d['joint'].split(' ')[0]
    root = ET.parse(urdf_path or resource_root() / 'robotwin/full_controls/mobility.urdf').getroot()
    j = root.find(f"joint[@name='{joint}']")
    link = root.find(f"link[@name='{j.find('child').get('link')}']")
    inertial = link.find('inertial')
    origin = inertial.find('origin')
    com = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    rot = _rpy_rotation(np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
    a = inertial.find('inertia').attrib
    I = np.array([[float(a['ixx']), float(a['ixy']), float(a['ixz'])],
                  [float(a['ixy']), float(a['iyy']), float(a['iyz'])],
                  [float(a['ixz']), float(a['iyz']), float(a['izz'])]])
    I = rot @ I @ rot.T
    mass = float(inertial.find('mass').get('value'))
    axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
    axis /= np.linalg.norm(axis)
    inertia = mass if d['type'] == 'prismatic' else float(axis @ I @ axis + mass * (com@com - (axis@com)**2))
    T = d['T']
    return Button(name, joint, d['type'], T, inertia, d['damping'], d['Fp'],
                  .01 if name == 'Dpad_up' else None, .45*T, .65*T, .30*T, .15*T, .55*T,
                  mass, tuple(com), tuple(map(tuple, I)),
                  'built robotwin/full_controls/mobility.urdf: child COM tensor rotated into link frame; I_axis = a^T I_COM a + m*(|r|^2-(a.r)^2); revolute up reverses axis, invariant inertia')


def branch_linear(btn, z):
    if z == 0:
        k = btn.Fp*.70/(.45*btn.T)
        return k, -.30*btn.Fp/k
    k = btn.Fp*(.15/.35)/btn.T
    return k, .65*btn.T-.50*btn.Fp/k

def _value(value):
    return float(value) if np.ndim(value)==0 else value

def branch_force(btn, z, q):
    # Vector z is supported for scoring full traces.
    k0, s0 = branch_linear(btn, 0)
    k1, s1 = branch_linear(btn, 1)
    return _value(np.where(np.asarray(z) == 0, k0*(np.asarray(q)-s0), k1*(np.asarray(q)-s1)))

def branch_potential(btn, z, q):
    k0, s0 = branch_linear(btn, 0)
    k1, s1 = branch_linear(btn, 1)
    return _value(np.where(np.asarray(z) == 0, .5*k0*(np.asarray(q)-s0)**2, .5*k1*(np.asarray(q)-s1)**2))

def ref_force(btn, m, q):
    u = np.asarray(q)/btn.T
    unload = np.asarray(m) == 'unload'
    a = np.where(unload, .15, .45)
    b = np.where(unload, .30, .65)
    base = np.where(unload, .35, .75)
    amp = np.where(unload, (.30+(.70/.45)*.15-.35)/2, .25)
    mid = np.where(unload, base+amp*(1+np.cos(np.pi*(u-a)/(b-a))), base+amp*np.cos(np.pi*(u-a)/(b-a)))
    return _value(btn.Fp*np.where(u <= a, .30+(.70/.45)*u, np.where(u >= b, .50+(.15/.35)*(u-.65), mid)))

def ref_potential(btn, m, q):
    """Analytic antiderivative, continuous at both joins, U(0)=0."""
    u = np.asarray(q)/btn.T
    unload = np.asarray(m) == 'unload'
    a = np.where(unload, .15, .45)
    b = np.where(unload, .30, .65)
    base = np.where(unload, .35, .75)
    amp = np.where(unload, (.30+(.70/.45)*.15-.35)/2, .25)
    base = np.where(unload, base+amp, base)
    H = lambda x: .30*x+(.70/.45)*x*x/2
    L = lambda x: (.50-(.15/.35)*.65)*x+(.15/.35)*x*x/2
    mid = H(a)+base*(u-a)+amp*(b-a)/np.pi*np.sin(np.pi*(u-a)/(b-a))
    end = H(a)+base*(b-a)
    return _value(btn.Fp*btn.T*np.where(u <= a, H(u), np.where(u >= b, end+L(u)-L(b), mid)))

class Relay:
    def __init__(self, btn, z0=0):
        self.btn, self.z = btn, z0
    def update(self, q):
        if self.z == 0 and q >= self.btn.q_p:
            self.z = 1
        elif self.z == 1 and q <= self.btn.q_r:
            self.z = 0
        return self.z

class RefMemory:
    def __init__(self, btn, m0='load'):
        self.btn, self.m = btn, m0
    def update(self, q):
        if self.m == 'load' and q >= self.btn.q_v:
            self.m = 'unload'
        elif self.m == 'unload' and q <= self.btn.q_a:
            self.m = 'load'
        return self.m

@dataclass
class LoadProfile:
    t: np.ndarray
    P: np.ndarray
    n_steps: int
    phases: dict
    expected: dict

@dataclass
class ProbeProfile:
    t: np.ndarray
    s: np.ndarray
    radius_m: float
    gap0: float
    phases: dict
    expected: dict
    @property
    def n_steps(self):
        return len(self.t)


def case_definition(case_id):
    """Return knots in Fp units, phases, and optional sinusoid parameters."""
    phases, wave = {}, None
    expected = {}
    if case_id == 'C1_ramp':
        knots = [(0,0),(3,2),(6,0),(6.5,0)]
        phases = {'loading': (0,3), 'unloading': (3,6)}
    elif case_id.startswith('C2'):
        label = case_id[:3]
        peak = {'C2a':.9, 'C2b':1.1, 'C2c':.75, 'C2d':.75, 'C2e':.5}[label]
        if label in ('C2d','C2e'):
            knots = [(0,0),(1,2),(2,peak),(12,peak),(13,0),(13.5,0)]
            phases['hold'] = (2,12)
        else:
            knots = [(0,0),(1,peak),(11,peak),(12,0),(12.5,0)]
            phases['hold'] = (1,11)
        expected['hold_state'] = 'up' if label in ('C2a','C2c') else 'down'
    elif case_id.startswith('C3'):
        label, freq = case_id.split('@'); freq = float(freq)
        base = 1. if label == 'C3p' else .35 if label == 'C3r' else .5
        start = 1 if label in ('C3p','C3v0') else 2
        knots = [(0,0),(1,base)] if start == 1 else [(0,0),(1,2),(2,base)]
        knots += [(start+2,base),(start+3,0),(start+3.5,0)]
        phases['disturb'] = (start,start+2)
        wave = (start,base,freq)
        expected = {'switches': 0 if label == 'C3v0' else 2,
                    'crossings': 0 if label == 'C3v0' else 2}
        if label == 'C3v1':
            expected.update(disturb_switches=0, disturb_crossings=0)
    elif case_id == 'C4_tap':
        # Duplicate knot implements the specified step to zero at 0.3 s.
        knots = [(0,0),(.1,2),(.3,2),(.3,0),(.8,0)]
    else:
        raise ValueError(case_id)
    return knots, phases, expected, wave


def load_profile(case_id, btn, dt):
    knots, phases, expected, wave = case_definition(case_id)
    t = np.arange(round(knots[-1][0]/dt), dtype=float)*dt
    P = np.interp(t, *np.array(knots).T)
    if wave:
        start, base, freq = wave
        mask = (t >= start)&(t < start+2)
        P[mask] = base*(1+.05*np.sin(2*np.pi*freq*(t[mask]-start)))
    return LoadProfile(t, P*btn.Fp, len(t), phases, expected)


def probe_profile(case_id, btn, dt):
    ramp = case_id.startswith('C5r')
    if case_id not in PROBE_CASES:
        raise ValueError(case_id)
    gap = .0001/(btn.lever_m or 1.)
    knots = [(0,-gap),(3,btn.T),(6,-gap),(6.5,-gap)] if ramp else [(0,-gap),(.1,btn.T),(.3,btn.T),(.4,-gap),(.9,-gap)]
    t = np.arange(round(knots[-1][0]/dt), dtype=float)*dt
    s = np.interp(t, *np.array(knots).T)
    phases = {'loading': (0,3), 'unloading': (3,6)} if ramp else {'loading':(0,.1),'hold':(.1,.3),'unloading':(.3,.4)}
    return ProbeProfile(t,s,.004 if case_id.endswith('r4') else .007,gap,phases,{})


def dpad_probe_pose(s, radius_m, lever_m=.01, *, axis=(-1., 0., 0.),
                    pivot=(0., 0., 0.), load_point=(0., .01, 0.),
                    cap_normal=(0., 0., 1.)):
    """Return (center_xyz, rotation_3x3) in the supplied joint frame (v2).

    ``axis`` points in the positive Dpad_up direction (the negative of the
    built dpad_vertical axis). ``s`` is its q-equivalent angle in radians.
    Neutral load-point distance from the axis is ``lever_m``; the sphere
    center is the rotated load point plus radius times the rotated outward
    cap normal. Defaults match the standalone fixture. Backends can supply
    their own joint-frame vectors. Rotation maps neutral vectors to s.
    No simulator imports; scalar and array s are supported.
    """
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    p = np.asarray(pivot, dtype=float)
    r = np.asarray(load_point, dtype=float) - p
    normal = np.asarray(cap_normal, dtype=float)
    normal = normal / np.linalg.norm(normal)
    if radius_m <= 0 or lever_m <= 0 or not np.isclose(
            np.linalg.norm(r - (r @ a)*a), lever_m, rtol=1e-10, atol=1e-12):
        raise ValueError('Positive radii and a load point at lever_m from the axis are required')
    cross = np.array([[0., -a[2], a[1]], [a[2], 0., -a[0]], [-a[1], a[0], 0.]])
    angle = np.asarray(s, dtype=float)[..., None, None]
    rotation = (np.cos(angle)*np.eye(3) + (1-np.cos(angle))*np.outer(a, a)
                + np.sin(angle)*cross)
    center = p + np.einsum('...ij,j->...i', rotation, r + radius_m*normal)
    return center, rotation
