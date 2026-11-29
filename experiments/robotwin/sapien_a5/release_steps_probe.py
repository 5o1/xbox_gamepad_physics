"""Releasing staircase diagnostics (owner 2026-11-30, "修"): checkout-only, report-only.

    python release_steps_probe.py --part analytic|conditioning|sweep|windows|position \
        --output OUT.json [--dt 0.001 0.004] [--urdf URDF --library NATIVE_V4]

analytic      per family: plateau travel ranges and levels, boundary steps, the force
              window in which each plateau is a stable rest (plateau stiffness x width)
              for several stiffness fractions, the press drop and the aborted-press jump.
conditioning  real pad (CPU, no renderer): A (prismatic) and D-pad (revolute) joints in
              scripted mode carry one plateau drive; two loads half a window apart give
              the equilibrium shift dq, compared with dP / k, for stiffness fractions
              1e-1 .. 1e-5 at each dt.
sweep         real pad with the production relay: joint force 0 -> 1.2 Fp (1 s), hold
              0.2 s, 1.2 Fp -> 0 (4 s) on A, LB and D-pad up. Records relay states,
              contact flips, time spent releasing, any rest inside (u_a, u_r) (|du| below
              1e-4 per step for 20 ms) and any rest within 0.01 of r_on.
windows       real pad, A: after a release, a constant load at each plateau's level for
              0.5 s; records where the key rests and in which state.
position      1-DOF fingertip fixture of protocol v4.1 (sphere presser, implicit position
              drive): a full press and release (C5r-like) and an aborted press to 0.5 T,
              recording the largest per-step rise and drop of the presser load.
"""
import argparse
import ctypes
import json
import math
from pathlib import Path
import time
import warnings

FAMILY_JOINTS = {"rubber_dome_v1": "a_press", "tact_switch_v1": "left_shoulder_press",
                 "dpad_metal_dome_v1": "dpad_vertical"}


def record():
    from xbox_gamepad_physics.robotwin.snap import packaged_snap_record
    return packaged_snap_record()


def family_values(rec, family):
    spec = rec["families"][family]
    v = lambda k: float(spec[k]["value"])
    return dict(u_p=v("u_p_peak"), u_v=v("u_v_valley"), u_r=v("u_r_release"), u_a=v("u_a_unload_rejoin"),
                f_v=v("f_valley"), f_rel=v("f_release"), f0=v("f_preload"))


def analytic(args):
    from xbox_gamepad_physics.robotwin.snap import release_plateaus
    rec = record()
    steps = rec["release_unload_steps"]
    max_step = float(steps["max_level_step"]["value"])
    out = {}
    for family in rec["families"]:
        c = family_values(rec, family)
        u_p, u_v, u_r, u_a, f_v, f_rel, f0 = (c[k] for k in ("u_p", "u_v", "u_r", "u_a", "f_v", "f_rel", "f0"))
        r_on = (u_p + u_v) / 2
        s_l = (f_v - f_rel) / (u_v - u_r)
        f_h = lambda u: f0 + (1 - f0) * u / u_p
        f_l = lambda u: f_v + s_l * (u - u_v)
        plateaus = release_plateaus(u_p, u_v, u_r, u_a, f_rel, f0, max_step)
        levels = [level for _, _, level in plateaus]
        bounds = [f_rel] + levels + [f_h(u_a)]
        kappa_per_fraction = (1 - f0) / u_p  # plateau stiffness in Fp per unit travel, per unit fraction
        rows = []
        for j, (lower, upper, level) in enumerate(plateaus):
            row = dict(index=j, u_lower=lower, u_upper=upper, level_Fp=level,
                       spans_r_on=bool(lower < r_on < upper), r_on_is_boundary=bool(math.isclose(lower, r_on) or math.isclose(upper, r_on)))
            for fraction in (1e-1, 1e-2, 1e-3, 1e-4, 1e-5):
                kappa = fraction * kappa_per_fraction
                mid = (lower + upper) / 2
                row[f"rest_window_Fp@{fraction:g}"] = [level + kappa * (lower - mid), level + kappa * (upper - mid)]
            rows.append(row)
        out[family] = dict(
            r_on=r_on, u_a=u_a, u_r=u_r, plateaus=rows,
            boundary_steps_Fp=[b - a for a, b in zip(bounds, bounds[1:])],
            old_release_jump_Fp=f_h(u_r) - f_rel,
            press_drop_Fp=dict(from_H=f_h(u_p), to_L=f_l(u_p), drop=f_h(u_p) - f_l(u_p)),
            aborted_press_jump_Fp=dict(from_L=f_l(u_p), to_H=f_h(u_p), rise=f_h(u_p) - f_l(u_p)),
            note="Rest windows: a constant force inside the window holds the key on that plateau; reachable only if the load rises again after a release (a quasi-static falling load leaves every plateau).")
    return out


def make_pad(dt, flag=True):
    import sapien
    from xbox_gamepad_physics.robotwin import load_into_scene
    sapien.physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=flag)
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    finally:
        sapien.physx.set_scene_config()
    scene.set_timestep(dt)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        pad = load_into_scene(scene, sapien.Pose([0, 0, 0.1]), True, attach_visual=False)
    return scene, pad


def law_of(pad, joint):
    return next(law for law in pad._snap._laws.values() if law.joint == joint)


def conditioning(args):
    import numpy as np
    out = []
    for dt in args.dt:
        for joint in ("a_press", "dpad_vertical"):
            for fraction in (1e-1, 1e-2, 1e-3, 1e-4, 1e-5):
                scene, pad = make_pad(dt)
                art = pad.articulation
                law = law_of(pad, joint)
                fp = float(record()["peak_force"][joint]["value"])
                j = len(law.plateau_lower) // 2  # a middle plateau
                upper = law.q_r if j == 0 else law.plateau_lower[j - 1]
                lower, mid = law.plateau_lower[j], (law.plateau_lower[j] + upper) / 2
                k_s = fraction * law.k_released
                level = law.plateau_k[j] * (mid - law.plateau_target[j]) / fp
                target = mid - level * fp / k_s
                pad.set_joint_target(joint, 0.0)  # scripted: the relay leaves this joint alone
                binding = pad._binding(joint)
                # Gravity on the button (about 1% Fp) would move tiny-stiffness equilibria past
                # the joint limits; the test isolates the drive.
                binding.joint.child_link.disable_gravity = True
                binding.joint.set_drive_properties(k_s, law.damping, force_limit=law.force_limit)
                binding.joint.set_drive_target(target)
                index = binding.qpos_offset
                base = np.asarray(art.get_qf(), dtype=np.float32).copy()
                half = 0.25 * (upper - lower)
                results = []
                for shift in (-half, +half):
                    qf = base.copy()
                    qf[index] += k_s * (mid + shift - target)  # load whose plateau equilibrium is mid + shift
                    art.set_qf(qf)
                    tau = law.damping / k_s
                    # At least 5 s: stiff plateaus are underdamped (decay time 2 m / c, not c / k).
                    n = int(min(30.0, max(5.0, 8 * tau)) / dt)
                    trace = []
                    for i in range(n):
                        scene.step()
                        if i >= n - 200:
                            trace.append(float(art.get_qpos()[index]))
                    results.append((float(np.mean(trace)), float(np.ptp(trace))))
                expected = 2 * half
                measured = results[1][0] - results[0][0]
                out.append(dict(dt=dt, joint=joint, fraction=fraction, k=k_s, target=target,
                                target_over_travel=target / (law.q_v / 0.75),
                                expected_shift=expected, measured_shift=measured,
                                relative_error=(measured - expected) / expected,
                                final_ptp=[results[0][1], results[1][1]], settle_seconds=n * dt))
                print(out[-1], flush=True)
    return out


def sweep(args):
    import numpy as np
    out = []
    rec = record()
    for dt in args.dt:
        for joint, channel, sign in (("a_press", "south", 1.0), ("left_shoulder_press", "left_shoulder", 1.0),
                                     ("dpad_vertical", "dpad_up", -1.0)):
            scene, pad = make_pad(dt)
            art, law = pad.articulation, law_of(pad, joint)
            fp = float(rec["peak_force"][joint]["value"])
            index = pad._binding(joint).qpos_offset
            base = np.asarray(art.get_qf(), dtype=np.float32).copy()
            travel = law.q_v / float(rec["families"][law.family]["u_v_valley"]["value"])
            r_on = law.q_p / travel / 2 + law.q_v / travel / 2
            n1, n2, n3 = int(1.0 / dt), int(0.2 / dt), int(4.0 / dt)
            loads = [1.2 * i / n1 for i in range(n1)] + [1.2] * n2 + [1.2 * (1 - i / n3) for i in range(n3)] + [0.0] * int(0.3 / dt)
            u, states, contact = [], [], []
            for level in loads:
                qf = base.copy()
                qf[index] += sign * level * fp
                art.set_qf(qf)
                scene.step()
                u.append(abs(float(art.get_qpos()[index])) / travel)
                states.append(pad.snap_states()[joint])
                contact.append(pad.gamepad_state().channel(channel))
            u = np.asarray(u)
            releasing = np.asarray([s == "releasing" for s in states])
            window = max(1, int(0.02 / dt))
            still = np.r_[False, np.abs(np.diff(u)) < 1e-4]
            rests_inside, rest_at_r_on = [], False
            i = 0
            while i < len(u):
                if still[i] and law.q_a / travel < u[i] < law.q_r / travel:
                    j = i
                    while j < len(u) and still[j] and law.q_a / travel < u[j] < law.q_r / travel:
                        j += 1
                    if j - i >= window:
                        rests_inside.append(dict(start_s=i * dt, seconds=(j - i) * dt, u=float(np.mean(u[i:j])),
                                                 load_Fp=float(np.mean(loads[i:j])), state=states[i]))
                        rest_at_r_on |= bool(np.any(np.abs(u[i:j] - r_on) < 0.01))
                    i = j
                else:
                    i += 1
            changes = [(k * dt, s) for k, s in enumerate(states) if k == 0 or s != states[k - 1]]
            out.append(dict(dt=dt, joint=joint, r_on=r_on, state_changes=changes,
                            contact_flips=int(np.count_nonzero(np.diff(contact))),
                            releasing_seconds=float(np.count_nonzero(releasing) * dt),
                            release_load_Fp=next((loads[k] for k in range(1, len(states)) if states[k] == "releasing" and states[k - 1] == "pressed"), None),
                            rests_inside_ua_ur=rests_inside, rest_at_r_on=rest_at_r_on,
                            final_state=states[-1], final_contact=contact[-1]))
            print({k: v for k, v in out[-1].items() if k != "state_changes"}, flush=True)
    return out


def windows(args):
    """After a release, hold a constant load at each plateau's level once the key is on it."""
    import numpy as np
    out = []
    rec = record()
    for dt in args.dt:
        joint = "a_press"
        fp = float(rec["peak_force"][joint]["value"])
        for j in range(16):
            scene, pad = make_pad(dt)
            law = law_of(pad, joint)
            if j >= len(law.plateau_lower):
                break
            travel = law.q_v / float(rec["families"][law.family]["u_v_valley"]["value"])
            index = pad._binding(joint).qpos_offset
            art = pad.articulation
            base = np.asarray(art.get_qf(), dtype=np.float32).copy()
            upper = law.q_r if j == 0 else law.plateau_lower[j - 1]
            mid = (law.plateau_lower[j] + upper) / 2
            level = law.plateau_k[j] * (mid - law.plateau_target[j]) / fp
            qf = base.copy()
            phase, n_hold, u, st = "press", 0, [], []
            for i in range(int(3.0 / dt)):
                q = float(art.get_qpos()[index])
                if phase == "press" and i * dt >= 0.3:
                    phase = "release"
                if phase == "release" and pad.snap_states()[joint] == "releasing" and q <= upper:
                    phase = "hold"
                if phase == "hold":
                    n_hold += 1
                    if n_hold * dt >= 0.5:
                        phase = "off"
                load = {"press": 2.0, "release": 0.3, "hold": level, "off": 0.0}[phase]
                qf[index] = base[index] + load * fp
                art.set_qf(qf)
                scene.step()
                if phase == "hold":
                    u.append(float(art.get_qpos()[index]) / travel)
                    st.append(pad.snap_states()[joint])
            tail = u[-int(0.2 / dt):] if u else []
            out.append(dict(dt=dt, plateau=j, level_Fp=level, u_range=[law.plateau_lower[j] / travel, upper / travel],
                            hold_seconds=len(u) * dt, u_last_200ms=[float(min(tail)), float(max(tail))] if tail else None,
                            rested_on_plateau=bool(tail) and law.plateau_lower[j] / travel <= min(tail) and max(tail) <= upper / travel,
                            states_during_hold=sorted(set(st)), final_state=pad.snap_states()[joint]))
            print(out[-1], flush=True)
    return out


def position(args):
    import numpy as np
    from experiments.common.snap_prototype import protocol
    from experiments.robotwin.snap_prototype.rc.run import Native
    from experiments.robotwin.snap_prototype.snap_drive import SnapDrive
    from experiments.robotwin.snap_prototype.v3.presser import FingertipModel
    registered = json.loads((Path(__file__).resolve().parents[2] / "common/snap_prototype/protocol_v4_1.json").read_text())
    protocol.activate_v4(registered["changes"]["curves"], registered["changes"]["release_unload_steps"])
    adapter = Native(args.library)
    out = []
    import sapien
    from unittest.mock import patch
    linktype = sapien.physx.PhysxArticulationLinkComponent
    for dt in args.dt:
        for name in protocol.BUTTONS:
            for label, depth in (("full", 1.0), ("aborted", 0.5)):
                btn = protocol.button(name, args.urdf)
                gap = .0001 / (btn.lever_m or 1.)
                knots = [(0, -gap), (3, depth * btn.T), (6, -gap), (6.5, -gap)]
                t = np.arange(round(knots[-1][0] / dt)) * dt
                s = np.interp(t, *np.array(knots).T)
                getter = adapter.lib.v4_get_cfm_scale
                getter.argtypes, getter.restype = [ctypes.c_size_t, ctypes.POINTER(ctypes.c_float)], ctypes.c_int

                def cfm_scale(link):
                    value = ctypes.c_float()
                    if getter(link._physx_pointer, ctypes.byref(value)) != 1:
                        raise RuntimeError("v4_get_cfm_scale failed")
                    return float(value.value)
                with patch.object(linktype, "get_cfm_scale", cfm_scale, create=True), \
                     patch.object(linktype, "get_solver_position_iterations", lambda link: link.articulation.get_solver_position_iterations(), create=True), \
                     patch.object(linktype, "get_solver_velocity_iterations", lambda link: link.articulation.get_solver_velocity_iterations(), create=True), \
                     patch("experiments.robotwin.snap_prototype.v3.presser.WHEEL", registered["configuration_under_test"]["wheel"]):
                    m = FingertipModel(btn, dt, "baseline", args.urdf, adapter)
                    m.create_probe(.004)
                    relay = protocol.Relay(btn)
                    drive = SnapDrive(m, protocol.branch_linear, relay)
                    P, q, z = [], [], []
                    for value in s:
                        r = drive.step(0.0, float(value))
                        P.append(r["P_meas"]); q.append(r["q"]); z.append(r["z"])
                    m.close()
                jumps = np.diff(np.asarray(P)) / btn.Fp
                half = len(t) // 2
                out.append(dict(dt=dt, button=name, case=label, max_rise_unloading_Fp=float(np.max(jumps[half:])),
                                max_drop_loading_Fp=float(-np.min(jumps[:half])), max_u=float(np.max(q) / btn.T),
                                pressed_switches=int(np.count_nonzero(np.diff(z)))))
                print(out[-1], flush=True)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--part", required=True, choices=("analytic", "conditioning", "sweep", "windows", "position"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--dt", nargs="+", type=float, default=(0.001, 0.004))
    parser.add_argument("--urdf", type=Path)
    parser.add_argument("--library", type=Path)
    args = parser.parse_args()
    started = time.time()
    result = globals()[args.part](args)
    args.output.write_text(json.dumps(dict(part=args.part, seconds=time.time() - started, result=result), indent=1) + "\n")


if __name__ == "__main__":
    main()
