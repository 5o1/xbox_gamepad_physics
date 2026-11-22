"""Q1: implement the reviewer's collision-only definitions, without dynamics."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import numpy as np
from .geometry import LEGAL, HOUSINGS, fk, half_pose, outward, rotation, transform, unit, urdf


def contact_quantities(link, x_link, normal_link, poses, quantities):
    """Return link, phi (degrees), and Euclidean world-frame d_pad (mm).

    x_link and normal_link describe the same surface contact in the link frame.
    At a polyhedral edge, the caller must supply the actual contact normal.
    """
    finger = next(f for f, links in LEGAL.items() if link in links)
    distal = finger+'_distal'
    c_world = transform(quantities[distal]['c_pad_m'], poses[distal])
    x_world = transform(x_link, poses[link])
    n_world = poses[link][:3, :3] @ quantities[link]['n']
    normal_world = unit(poses[link][:3, :3] @ normal_link)
    return dict(link=link, phi_deg=float(np.degrees(np.arccos(np.clip(normal_world@n_world, -1, 1)))),
        d_pad_mm=float(np.linalg.norm(x_world-c_world)*1000), x_world_m=x_world.tolist(),
        c_pad_world_m=c_world.tolist())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--g20', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    out = args.output
    raw = np.load(out/'hulls_q0.npz')
    arrays = {k: raw[k] for k in raw.files}
    q0 = json.loads((out/'q0_summary.json').read_text())
    names, joints = urdf(args.g20/'linkerhand_g20_left.urdf')
    poses = fk(joints)
    parent = {j['child']: j for j in joints}
    definitions = {}
    for finger, links in LEGAL.items():
        for name in links:
            if name.endswith('_metacarpals') and finger != 'thumb':
                continue
            j = parent[name]
            a = j['axis']
            child = [k for k in joints if k['parent']==name]
            v = arrays[name+'__shape0__link_vertices']
            item = dict(finger=finger, status='proposed legal; owner to confirm', joint=j['name'],
                a=a.tolist(), o_m=[0., 0., 0.], t_m=None, m_m=None, c_pad_m=None,
                distal_only_reason='t, m, and c_pad are defined only for distal links')
            if child:
                # Each legal non-distal flexion link has one flexion child.
                u = child[0]['origin'][:3, 3]
                l = unit(u-(u@a)*a)
                item['long_axis_source'] = 'projected child joint origin: '+child[0]['name']
            else:
                projected = v-np.outer(v@a, a)
                radii = np.linalg.norm(projected, axis=1)
                ti = int(np.argmax(radii))
                t = v[ti]
                l = unit(projected[ti])
                item.update(t_m=t.tolist(), m_m=(t/2).tolist(), tip_vertex_index=ti,
                    tip_max_projected_radius_m=float(radii[ti]),
                    tip_exact_maximizer_indices=np.flatnonzero(radii==radii[ti]).tolist(),
                    long_axis_source='read-back hull vertex with maximum projected radius',
                    distal_only_reason=None)
            n = unit(np.cross(a, l))
            item.update(l=l.tolist(), n=n.tolist())
            normals, centers, flip = outward(v, arrays[name+'__shape0__triangles'])
            phi = np.degrees(np.arccos(np.clip(normals@n, -1, 1)))
            item['normal_orientation_flips'] = int(flip.sum())
            if item['t_m'] is not None:
                m = np.array(item['m_m'])
                residuals = np.sum(normals*(m-centers), axis=1)
                denom = normals@n
                exits = -residuals[denom>1e-12]/denom[denom>1e-12]
                s = float(exits.min())
                item.update(ray_origin_max_halfspace_residual_m=float(residuals.max()),
                    ray_exit_s_m=s, c_pad_m=(m+s*n).tolist(),
                    ray_exit_max_halfspace_residual_m=float(np.max(np.sum(normals*(m+s*n-centers), axis=1))))
                if residuals.max()>1e-9 or s<=0:
                    (out/'q1_stop.json').write_text(json.dumps(item, indent=2)+'\n')
                    raise RuntimeError('Specified ray does not start inside and exit at positive s; stop for review')
            definitions[name] = item
            arrays[name+'__outward_normals'] = normals
            arrays[name+'__phi_deg'] = phi
    for name, target in [('index_metacarpals', 'index_proximal'),
                         ('middle_metacarpals', 'middle_proximal')]+[(h, 'thumb_metacarpals') for h in HOUSINGS]:
        R = poses[name][:3, :3].T @ poses[target][:3, :3]
        definitions[name] = dict(finger=name.split('_')[0],
            status='thumb CMC housing: owner to confirm' if name in HOUSINGS else 'proposed legal; owner to confirm',
            joint=parent[name]['name'], a=parent[name]['axis'].tolist(),
            l=(R@definitions[target]['l']).tolist(), n=(R@definitions[target]['n']).tolist(),
            o_m=[0., 0., 0.], t_m=None, m_m=None, c_pad_m=None,
            distal_only_reason='t, m, and c_pad are defined only for distal links',
            long_axis_source='q=0 frame transform from '+target)
        v = arrays[name+'__shape0__link_vertices']
        normals, centers, flip = outward(v, arrays[name+'__shape0__triangles'])
        arrays[name+'__outward_normals'] = normals
        arrays[name+'__phi_deg'] = np.degrees(np.arccos(np.clip(normals@definitions[name]['n'], -1, 1)))
        definitions[name]['normal_orientation_flips'] = int(flip.sum())

    # Independent reference for the palm-facing side in the hand_base_link frame:
    # both index and middle positive flexion cross-products point nearly +X.
    palm = unit(sum(poses[f+'_proximal'][:3, :3]@definitions[f+'_proximal']['n'] for f in ('index', 'middle')))
    base = arrays['hand_base_link__shape0__link_vertices']
    support = float(np.max(base@palm))
    sign_checks = []
    for finger, links in LEGAL.items():
        t = np.array(definitions[finger+'_distal']['t_m'])
        tip0 = transform(t, poses[finger+'_distal'])
        for name in links:
            if name in ('index_metacarpals', 'middle_metacarpals'):
                continue
            item = definitions[name]
            j = parent[name]
            eps = 1e-6
            dl = rotation(j['axis'], eps)@item['l']-item['l']
            supplied = {j['name']: .5*j['upper']}
            if j['mimic']:
                m = j['mimic']
                supplied = {m['joint']: (.5*j['upper']-m['offset'])/m['multiplier']}
            posed = fk(joints, supplied)
            tip = transform(t, posed[finger+'_distal'])
            delta = tip-tip0
            nw = poses[name][:3, :3]@item['n']
            sign_checks.append(dict(link=name, joint=j['name'], epsilon_rad=eps,
                local_unit_l_motion_dot_n_per_rad=float(dl@item['n']/eps),
                local_motion_alignment=float(unit(dl)@item['n']),
                half_upper_rad=.5*j['upper'], driver_q_rad=supplied,
                tip_q0_base_mm=(tip0*1000).tolist(), tip_half_base_mm=(tip*1000).tolist(),
                tip_delta_base_mm=(delta*1000).tolist(),
                tip_delta_dot_q0_n_mm=float(delta@nw*1000),
                palm_support_plane_q0_signed_distance_mm=float((tip0@palm-support)*1000),
                palm_support_plane_half_signed_distance_mm=float((tip@palm-support)*1000),
                distance_to_palm_support_plane_change_mm=float((abs(tip@palm-support)-abs(tip0@palm-support))*1000)))
    contacts = []
    for finger, links in LEGAL.items():
        posed = fk(joints, half_pose(joints, finger))
        for name in links:
            faces = arrays[name+'__shape0__triangles']
            v = arrays[name+'__shape0__link_vertices']
            normals = arrays[name+'__outward_normals']
            k = int(np.argmin(arrays[name+'__phi_deg']))
            result = contact_quantities(name, v[faces[k]].mean(axis=0), normals[k], posed, definitions)
            result.update(face_index=k, posture='half upper flexion, mimic applied', synthetic_example=True)
            contacts.append(result)
    for name, item in definitions.items():
        for key in ('a', 'l', 'n', 'o_m', 't_m', 'm_m', 'c_pad_m'):
            if item[key] is not None:
                arrays[name+'__'+key] = np.asarray(item[key])
    summary = dict(q0=q0, definitions=definitions, sign_checks=sign_checks,
        palm_check=dict(direction_base=palm.tolist(),
            source='normalized mean of index/middle proximal n at q=0, expressed in hand_base_link',
            support_plane_offset_mm=support*1000,
            limitation='Kinematic reference plane only; anatomical interpretation awaits reviewer confirmation'),
        half_postures={f: half_pose(joints, f) for f in LEGAL}, synthetic_contact_examples=contacts,
        q1_launch=dict(time_utc=datetime.now(timezone.utc).isoformat(), affinity=sorted(os.sched_getaffinity(0)),
            nice=os.getpriority(os.PRIO_PROCESS, 0), loadavg=os.getloadavg(), CUDA_VISIBLE_DEVICES=os.environ.get('CUDA_VISIBLE_DEVICES')),
        units=dict(hull_vertices='m before scale and shape pose', link_vertices='m',
            q1_points='m', axes='dimensionless unit vectors', phi='deg', contact_distances='mm'),
        unsupported_values='For non-distal links t, m, c_pad are null: only distal pad centers are specified')
    np.savez_compressed(out/'hulls_and_definitions.npz', **arrays)
    summary['data_sha256'] = hashlib.sha256((out/'hulls_and_definitions.npz').read_bytes()).hexdigest()
    (out/'hulls_and_definitions.json').write_text(json.dumps(summary, indent=2)+'\n')
    for row in sign_checks:
        print(json.dumps(row), flush=True)
    print('palm_check', json.dumps(summary['palm_check']), flush=True)
    print('distal', json.dumps({f: definitions[f+'_distal'] for f in LEGAL}), flush=True)


if __name__ == '__main__':
    main()
