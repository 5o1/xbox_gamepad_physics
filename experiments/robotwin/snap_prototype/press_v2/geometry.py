"""URDF kinematics and collision geometry for the V2 pre-registration figures."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

LEGAL = {
    'thumb': ['thumb_metacarpals', 'thumb_proximal', 'thumb_distal'],
    'index': ['index_metacarpals', 'index_proximal', 'index_middle', 'index_distal'],
    'middle': ['middle_metacarpals', 'middle_proximal', 'middle_middle', 'middle_distal'],
}
HOUSINGS = ['thumb_metacarpals_base1', 'thumb_metacarpals_base2']
URDF_SHA = '51578cb1ece676324983d4076aae6de8d9c623cf437df786f4322134d0c7d305'
WHEEL = '3.0.3+concon.physx5.6.1.a3.l2dev1'


def unit(v):
    return np.asarray(v, dtype=float) / np.linalg.norm(v)


def rotation(axis, angle):
    x, y, z = unit(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle)*k + (1-np.cos(angle))*(k@k)


def urdf(path):
    root = ET.parse(path).getroot()
    joints = []
    for e in root.findall('joint'):
        origin = e.find('origin')
        xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
        r, p, y = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
        T = np.eye(4)
        T[:3, :3] = rotation([0, 0, 1], y) @ rotation([0, 1, 0], p) @ rotation([1, 0, 0], r)
        T[:3, 3] = xyz
        mimic = e.find('mimic')
        joints.append(dict(name=e.get('name'), parent=e.find('parent').get('link'),
            child=e.find('child').get('link'), origin=T,
            axis=unit(np.fromstring(e.find('axis').get('xyz'), sep=' ')),
            upper=float(e.find('limit').get('upper')),
            mimic=None if mimic is None else dict(joint=mimic.get('joint'),
                multiplier=float(mimic.get('multiplier', '1')), offset=float(mimic.get('offset', '0')))))
    return [e.get('name') for e in root.findall('link')], joints


def coordinates(joints, supplied=None):
    q = {j['name']: 0. for j in joints}
    q.update(supplied or {})
    for j in joints:
        if j['mimic']:
            m = j['mimic']
            q[j['name']] = q[m['joint']]*m['multiplier'] + m['offset']
    return q


def fk(joints, supplied=None, apply_mimic=True):
    q = coordinates(joints, supplied) if apply_mimic else supplied
    poses = {'hand_base_link': np.eye(4)}
    pending = list(joints)
    while pending:
        ready = [j for j in pending if j['parent'] in poses]
        if not ready:
            raise ValueError('URDF graph is disconnected or cyclic')
        for j in ready:
            turn = np.eye(4)
            turn[:3, :3] = rotation(j['axis'], q.get(j['name'], 0.))
            poses[j['child']] = poses[j['parent']] @ j['origin'] @ turn
            pending.remove(j)
    return poses


def transform(v, T):
    return np.asarray(v) @ T[:3, :3].T + T[:3, 3]


def outward(v, faces):
    """Orient the read-back triangle normals outward without altering topology."""
    tris = v[faces]
    normals = np.cross(tris[:, 1]-tris[:, 0], tris[:, 2]-tris[:, 0])
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    centers = tris.mean(axis=1)
    flip = np.sum(normals*(centers-v.mean(axis=0)), axis=1) < 0
    normals[flip] *= -1
    return normals, centers, flip


def half_pose(joints, finger):
    return coordinates(joints, {j['name']: .5*j['upper'] for j in joints
        if j['child'] in LEGAL[finger] and j['child'] not in
        ['index_metacarpals', 'middle_metacarpals'] and not j['mimic']})
