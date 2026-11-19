"""Read-only kinematic-actuator work audit of three prismatic linear controls.

Use the reported impulse and actual native probe translation. This supplies an
independent energy-input audit; it does not replace frozen button-work metrics.
"""
import argparse
from pathlib import Path
from unittest.mock import patch

import numpy as np
from experiments.common.snap_prototype import protocol
from ..run_sapien import save_json
from . import rc4
from .run import Native


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    adapter = Native(a.library)
    original = rc4.contact_readback
    results = []
    for dt,npos,nvel in ((.001,10,1),(.004,10,1),(.004,64,16)):
        poses,velocities = [],[]
        def observed(m):
            value = original(m)
            poses.append(np.asarray(m.probe.entity.pose.p,dtype=float).copy())
            velocities.append(np.asarray(m.probe.linear_velocity,dtype=float).copy())
            return value
        with patch.object(rc4,'contact_readback',observed):
            meta,_ = rc4.run_trace(a,adapter,'A',dt,'C5r@r4','baseline',
                                  control=True,iterations=(npos,nvel))
        tr = dict(np.load(a.output/meta['raw_trace']))
        btn = protocol.button('A',a.urdf)
        k,star = protocol.branch_linear(btn,0)
        x = np.asarray(poses)
        dx = np.diff(np.vstack([x[0],x]),axis=0)
        native_velocity = np.asarray(velocities)
        impulse = tr['P_meas']*dt
        # The sphere's other translation components and angular velocity are
        # zero in this prismatic setup; impulse dot displacement is exact here.
        actuator_work = tr['P_meas']*dx[:,0]
        commanded_x = np.asarray(tr['probe_s']-.004,dtype=np.float32).astype(float)
        dq = np.diff(np.r_[meta['q0'],tr['q']])
        energy = .5*btn.inertia*tr['v']**2+.5*k*(tr['q']-star)**2
        frozen_d = np.cumsum(btn.damping*tr['v']*dq)
        minimum_d = np.cumsum(btn.damping*dq*dq/dt)
        R = energy+frozen_d-np.cumsum(actuator_work)
        Rlower = energy+minimum_d-np.cumsum(actuator_work)
        scale = 100/(btn.Fp*btn.T)
        peak = int(np.argmax(Rlower))
        row = dict(dt=dt,iterations=[npos,nvel],raw_trace=meta['raw_trace'],
                   frozen_K6_percent_FpT=meta['metrics']['K6']['max_energy_residual_pct_FpT'],
                   actual_probe_work_residual_max_percent_FpT=float(max(0,np.max(R))*scale),
                   actual_probe_work_minimum_dissipation_residual_max_percent_FpT=float(max(0,np.max(Rlower))*scale),
                   commanded_vs_native_probe_position_max_m=float(np.max(np.abs(x[:,0]-commanded_x))),
                   native_velocity_vs_position_difference_max_m_s=float(np.max(np.abs(native_velocity-dx/dt))),
                   non_axial_motion_max_m=float(np.max(np.abs(x[:,1:]))),
                   peak_time_s=float(tr['t'][peak]),peak_energy_percent_FpT=float(energy[peak]*scale),
                   peak_cumulative_actuator_work_percent_FpT=float(np.sum(actuator_work[:peak+1])*scale),
                   limit_impulse_max=float(np.max(np.abs(tr['limit_impulse']))),
                   momentum_closure_max_over_Fp_dt=meta['max_momentum_residual_over_Fp_dt'],
                   interpretation='audit only; probe actuator work is not generally identical to work transferred to the button')
        results.append(row)
        np.savez_compressed(a.output/f'work_dt{dt:g}_p{npos}v{nvel}.npz',probe_pose=x,
                            probe_velocity=native_velocity,actuator_work=actuator_work,
                            energy=energy,minimum_dissipation=minimum_d,
                            actuator_work_residual=R,minimum_dissipation_residual=Rlower)
        save_json(a.output/'work_audit.json',results)
        print(row,flush=True)


if __name__ == '__main__':
    main()
