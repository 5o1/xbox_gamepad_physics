"""Snap relay on the real pad (a5): functional press and per-step overhead.

    python relay_bench.py --output OUT.json

CPU PhysX, 1 ms, option on, no renderer. Functional part: a joint-force press on
the A button (0 -> 2 Fp -> 0) and on D-pad up, recording relay states and contact
flips. Benchmark: scene.step() time with the band handles registered vs unregistered for
1, 2 and 8 pads, idle (no branch switch), interleaved step by step in random pair order
so both conditions see the same background load; then one button per pad pressed and
released periodically (switch steps reported separately).
"""
import argparse
import json
import statistics
import time
import warnings

import numpy as np
import sapien

from xbox_gamepad_physics.robotwin import load_into_scene
from xbox_gamepad_physics.robotwin.snap import _SCENE_ATTRIBUTE


def make_scene(pads):
    sapien.physx.set_scene_config(enable_tgs=True, enable_external_forces_every_iteration=True)
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    sapien.physx.set_scene_config()
    scene.set_timestep(0.001)
    handles = []
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        for i in range(pads):
            handles.append(load_into_scene(scene, sapien.Pose([0.3 * i, 0, 0.1]), True, attach_visual=False))
    return scene, handles


def dof(handle, name):
    return handle._binding(name).qpos_offset


def functional():
    scene, (pad,) = make_scene(1)
    relay = getattr(scene, _SCENE_ATTRIBUTE)
    art = pad.articulation
    record = {"automatic": relay.automatic,
              "max_velocity": {j.name: float(j.max_velocity) for j in art.get_active_joints()
                               if j.name in ("a_press", "left_shoulder_press", "dpad_vertical")}}
    for name, channel, sign, fp in (("a_press", "south", 1.0, 0.867), ("dpad_vertical", "dpad_up", -1.0, 0.0144)):
        index = dof(pad, name)
        base = np.asarray(art.get_qf(), dtype=np.float32).copy()  # keeps the stick-click preload
        states, contacts, travel = [], [], []
        n = 4000
        for i in range(n):
            level = 2.0 * (i / 2000 if i < 2000 else (n - i) / 2000)
            qf = base.copy()
            qf[index] += sign * level * fp
            art.set_qf(qf)
            scene.step()
            states.append(pad.snap_states()[name])
            contacts.append(pad.gamepad_state().channel(channel))
            travel.append(pad.travel()[channel])
        flips = int(np.sum(np.abs(np.diff(contacts)) > 0))
        changes = [(i, s) for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
        record[name] = {"state_changes": changes, "contact_flips": flips, "final_state": states[-1],
                        "max_travel": float(max(travel)), "final_contact": contacts[-1]}
        art.set_qf(base)
        for _ in range(200):
            scene.step()
    return record


def timed(fn, n):
    out = []
    for _ in range(n):
        t = time.perf_counter_ns()
        fn()
        out.append(time.perf_counter_ns() - t)
    return np.asarray(out, dtype=float) / 1000.0


def stats(values):
    return {"median_us": float(np.median(values)), "p99_us": float(np.percentile(values, 99)), "n": int(len(values))}


def relay_off(relay, system):
    for handle in relay.band_handles:
        system.unregister_pre_step_callback(handle)
    relay.band_handles.clear()
    registered = list(relay.pads)
    relay.pads.clear()
    return registered


def relay_on(relay, registered, handles):
    for pad, handle in zip(registered, handles):  # re-register exactly as the loader does
        relay.add(pad, handle.articulation)


def bench(pads, pairs=10000, chunks=10, n=4000, seed=0):
    """Idle overhead from per-step interleaving: each pair of consecutive steps times one
    step with the band handles registered and one without, in random order, so both
    conditions sample the same background load. Registration changes happen outside the
    timed region. Overhead = (with - without) / pads, pooled and per chunk of pairs."""
    scene, handles = make_scene(pads)
    relay = getattr(scene, _SCENE_ATTRIBUTE)
    system = scene.physx_system
    for _ in range(300):
        scene.step()
    rng = np.random.default_rng(seed)
    on, off = np.empty(pairs), np.empty(pairs)
    registered = None
    for k in range(pairs):
        for condition in (("on", "off") if rng.random() < 0.5 else ("off", "on")):
            if condition == "off":
                registered = relay_off(relay, system)
            elif registered is not None:
                relay_on(relay, registered, handles)
                registered = None
            t = time.perf_counter_ns()
            scene.step()
            elapsed = (time.perf_counter_ns() - t) / 1000.0
            (on if condition == "on" else off)[k] = elapsed
        if registered is not None:
            relay_on(relay, registered, handles)
            registered = None
    per_chunk = []
    for c_on, c_off in zip(np.array_split(on, chunks), np.array_split(off, chunks)):
        per_chunk.append({"median_us": float((np.median(c_on) - np.median(c_off)) / pads),
                          "p99_us": float((np.percentile(c_on, 99) - np.percentile(c_off, 99)) / pads)})
    body = timed(lambda: [pad.check() for pad in relay.pads], n)  # Python check alone (plain-hook fallback cost)
    # Switching: drive A of every pad with a square-wave joint force (2 Fp / 0) of period 200 steps.
    indices = [(h.articulation, dof(h, "a_press"), np.asarray(h.articulation.get_qf(), dtype=np.float32).copy())
               for h in handles]
    switch_steps, quiet_steps = [], []
    states_prev = [dict(h.snap_states()) for h in handles]
    for i in range(n):
        level = 2.0 if (i // 100) % 2 == 0 else 0.0
        for art, index, base in indices:
            qf = base.copy()
            qf[index] += level * 0.867
            art.set_qf(qf)
        t = time.perf_counter_ns()
        scene.step()
        dt = (time.perf_counter_ns() - t) / 1000.0
        states = [dict(h.snap_states()) for h in handles]
        (switch_steps if states != states_prev else quiet_steps).append(dt)
        states_prev = states
    medians = sorted(x["median_us"] for x in per_chunk)
    p99s = sorted(x["p99_us"] for x in per_chunk)
    paired = (on - off) / pads
    return {"pads": pads, "pairs": pairs, "chunks": chunks,
            "step_with_relay": stats(on), "step_without_relay": stats(off),
            "overhead_per_pad_median_us": float((np.median(on) - np.median(off)) / pads),
            "overhead_per_pad_p99_us": float((np.percentile(on, 99) - np.percentile(off, 99)) / pads),
            "paired_difference_per_pad_median_us": float(np.median(paired)),
            "per_chunk_overhead_per_pad": per_chunk,
            "per_chunk_overhead_per_pad_median_range_us": [medians[0], medians[-1]],
            "per_chunk_overhead_per_pad_p99_range_us": [p99s[0], p99s[-1]],
            "callback_body_idle": stats(body),
            "callback_body_idle_per_pad_median_us": float(np.median(body) / pads),
            "square_wave": {"steps_with_a_switch": stats(np.asarray(switch_steps)),
                            "steps_without_switch": stats(np.asarray(quiet_steps))}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    load = {"before": open("/proc/loadavg").read().split()[:3]}
    result = {"sapien": sapien.__version__ if hasattr(sapien, "__version__") else None,
              "functional": functional(), "bench": [bench(p) for p in (1, 2, 8)]}
    load["after"] = open("/proc/loadavg").read().split()[:3]
    result["loadavg"] = load
    with open(args.output, "w") as handle:
        json.dump(result, handle, indent=1)
    print(json.dumps({"functional": {k: (v if not isinstance(v, dict) or "state_changes" not in v else
                                          {kk: vv for kk, vv in v.items() if kk != "state_changes"})
                                     for k, v in result["functional"].items()},
                      "loadavg": result["loadavg"],
                      "bench": [{k: b[k] for k in ("pads", "overhead_per_pad_median_us", "overhead_per_pad_p99_us",
                                                   "paired_difference_per_pad_median_us",
                                                   "per_chunk_overhead_per_pad_median_range_us",
                                                   "per_chunk_overhead_per_pad_p99_range_us",
                                                   "callback_body_idle_per_pad_median_us")} |
                                {"switch_step_median_us": b["square_wave"]["steps_with_a_switch"]["median_us"],
                                 "quiet_step_median_us": b["square_wave"]["steps_without_switch"]["median_us"]}
                                for b in result["bench"]]}, indent=1))


if __name__ == "__main__":
    main()
