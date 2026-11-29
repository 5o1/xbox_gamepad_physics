"""Per-step relay and native force drive, including the post-registration load diagnostic."""
class SnapDrive:
    def __init__(self, model, branch_linear, relay):
        self.model, self.branch_linear, self.relay = model, branch_linear, relay
        self.readback = {}

    def update(self, load, fixed=False):
        m = self.model
        q = float(m.art.get_qpos()[0])
        z = self.relay.update(q)
        # Protocol v4.1: the production relay names the drive in effect (it may be a
        # releasing plateau); earlier protocols use the two linear branches.
        drive = getattr(self.relay, 'drive', None)
        k, target = drive if drive is not None else self.branch_linear(m.btn, z)
        implicit = m.group.startswith('implicit_load')
        if not fixed:
            m.set_drive(k, target + load/k if implicit else target)
        m.art.set_qf([0.0 if implicit else load])
        return z

    def step(self, load, probe_s=None):
        m = self.model
        z = self.update(load)
        self.readback[z] = m.drive_readback()
        applied = float(m.art.get_qf()[0])
        drive = getattr(self.relay, 'drive', None)
        if m.group.startswith('implicit_load'):
            k, target = drive if drive is not None else self.branch_linear(m.btn, z)
            applied = float(m.joint.stiffness)*(float(m.joint.get_drive_target()[0])-target)
        if probe_s is not None:
            m.move_probe(probe_s)
        m.scene.step()
        native = m.adapter.read(m.link)
        extra = {} if drive is None else dict(drive_k=float(drive[0]), drive_target=float(drive[1]))
        return dict(**extra, q=float(m.art.get_qpos()[0]), v=float(m.art.get_qvel()[0]), z=z,
                    P_meas=applied if probe_s is None else m.probe_generalized_load(),
                    qf_after=float(m.art.get_qf()[0]), drive_force=float(native[4]/m.dt),
                    limit_impulse=float(native[10]+native[11]), cfm_scale=float(native[15]),
                    drive_cap_fraction=abs(float(native[4]/native[5])) if native[5] else 0.)
