"""Diagnostic only: Isaac T4 with both click max joint velocities set to 10 m/s at runtime.

Runs tests.acceptance.isaac.stick_click.main() unchanged; after the tracked
reset_case the native max joint velocity of left/right_stick_click is set to
10 m/s with set_dof_max_velocities and read back to <output>/vmax_variant.json.
The authored USD keeps 0.2 m/s. Not an acceptance configuration.
"""
import json
import sys
from pathlib import Path

from tests.acceptance.isaac import executor as _executor
from tests.acceptance.isaac import stick_click

OUTPUT = Path(sys.argv[sys.argv.index('--output') + 1])
VALUE = 10.0
_reset = _executor.IsaacPressExecutor.reset_case


def reset_case(self, suite, case):
    out = _reset(self, suite, case)
    import torch
    art = self.gamepad.articulation
    view = art.root_physx_view
    values = view.get_dof_max_velocities().clone()
    ids = {side: art.joint_names.index(side + '_stick_click') for side in ('left', 'right')}
    before = {side: float(values[0, i]) for side, i in ids.items()}
    for i in ids.values():
        values[:, i] = VALUE
    view.set_dof_max_velocities(values, torch.arange(values.shape[0], dtype=torch.int32, device=values.device))
    after = {side: float(view.get_dof_max_velocities()[0, i]) for side, i in ids.items()}
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / 'vmax_variant.json').write_text(json.dumps({'before_m_s': before, 'after_m_s': after,
                                                          'basis': 'diagnostic runtime override'}) + '\n')
    return out


_executor.IsaacPressExecutor.reset_case = reset_case

if __name__ == '__main__':
    raise SystemExit(stick_click.main())
