"""One read/relay/native-force-drive update at each scene timestep."""

class FrozenRelay:
    """B1-only copy of the frozen relay; B2 consumes protocol.Relay directly."""
    def __init__(self, btn, z0=0):
        self.btn, self.z = btn, z0

    def update(self, q):
        if self.z == 0 and q >= self.btn.q_p:
            self.z = 1
        elif self.z == 1 and q <= self.btn.q_r:
            self.z = 0
        return self.z


class SnapDrive:
    def __init__(self, model, branch_linear, relay):
        self.model, self.branch_linear, self.relay = model, branch_linear, relay
        self.readback = {}

    def update(self, load, fixed=False):
        m = self.model
        q = float(m.art.get_qpos()[0])
        z = self.relay.update(q)
        if not fixed:
            k, target = self.branch_linear(m.btn, z)
            m.set_drive(k, target)
        m.art.set_qf([load])
        return z

    def step(self, load, probe_s=None):
        m = self.model
        z = self.update(load)
        self.readback[z] = m.drive_readback()
        applied = float(m.art.get_qf()[0])
        if probe_s is not None:
            m.move_probe(probe_s)
        m.scene.step()
        native = m.adapter.read(m.link)
        return dict(q=float(m.art.get_qpos()[0]), v=float(m.art.get_qvel()[0]), z=z,
                    P_meas=applied if probe_s is None else m.probe_generalized_load(),
                    qf_after=float(m.art.get_qf()[0]), drive_force=float(native[4]/m.dt),
                    limit_impulse=float(native[10]+native[11]), cfm_scale=float(native[15]),
                    drive_cap_fraction=abs(float(native[4]/native[5])) if native[5] else 0.)
