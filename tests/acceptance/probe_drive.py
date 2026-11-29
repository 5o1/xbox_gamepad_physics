"""Engine-neutral definition of the ruling20 v2 implicit probe drive.

Backends build the joints and the solver drives. This module defines what they
share, from the registered ``probe_actuation`` record: the anchor, the drive
frame, the per-axis position targets and the drive-law force the shared runner
passes to the unchanged PressStop. That force is bookkeeping only; it is never
applied to a simulation.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


def _unit(v):
    norm = math.sqrt(sum(x*x for x in v))
    return tuple(x/norm for x in v)


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def drive_frame(direction):
    """Return (axis_1, axis_2, axis_3); axis_3 is the unit press direction."""
    axis_3 = _unit(direction)
    index = min(range(3), key=lambda i: (abs(axis_3[i]), i))
    helper = tuple(1. if i == index else 0. for i in range(3))
    along = _dot(helper, axis_3)
    axis_1 = _unit(tuple(h-along*a for h, a in zip(helper, axis_3)))
    return axis_1, _cross(axis_3, axis_1), axis_3


@dataclass(frozen=True)
class ProbeDrive:
    anchor: tuple
    frame: tuple
    stiffness: float
    damping: float
    force_limit: float

    def axis_targets(self, target):
        """Drive position targets: (target - anchor) . axis_i, in metres."""
        offset = tuple(t-a for t, a in zip(target, self.anchor))
        return [_dot(offset, axis) for axis in self.frame]

    def law_force(self, target, position, velocity):
        """Per-axis clipped drive law in world coordinates (PressStop bookkeeping)."""
        offset = tuple(p-a for p, a in zip(position, self.anchor))
        force = [0., 0., 0.]
        for axis, goal in zip(self.frame, self.axis_targets(target)):
            value = self.stiffness*(goal-_dot(offset, axis))-self.damping*_dot(velocity, axis)
            value = max(-self.force_limit, min(self.force_limit, value))
            force = [f+value*a for f, a in zip(force, axis)]
        return tuple(force)


def for_case(suite, case) -> ProbeDrive:
    spec = suite.probe_actuation
    if spec is None:
        raise ValueError("ruling20 v1 has no probe drive")
    drive = spec["drive"]
    direction = case.plan["direction"]
    unit = _unit(direction)
    anchor = tuple(s-.015*d for s, d in zip(case.plan["start_m"], unit))
    return ProbeDrive(anchor, drive_frame(direction), float(drive["stiffness_n_per_m"]),
                      float(drive["damping_n_s_per_m"]), float(drive["force_limit_n"]))


def frame_quaternion_wxyz(frame):
    """Rotation whose columns are axis_1, axis_2, axis_3 (world <- drive frame)."""
    (m00, m10, m20), (m01, m11, m21), (m02, m12, m22) = frame
    trace = m00+m11+m22
    if trace > 0:
        s = .5/math.sqrt(trace+1.)
        q = (.25/s, (m21-m12)*s, (m02-m20)*s, (m10-m01)*s)
    elif m00 > m11 and m00 > m22:
        s = 2.*math.sqrt(1.+m00-m11-m22)
        q = ((m21-m12)/s, .25*s, (m01+m10)/s, (m02+m20)/s)
    elif m11 > m22:
        s = 2.*math.sqrt(1.+m11-m00-m22)
        q = ((m02-m20)/s, (m01+m10)/s, .25*s, (m12+m21)/s)
    else:
        s = 2.*math.sqrt(1.+m22-m00-m11)
        q = ((m10-m01)/s, (m02+m20)/s, (m12+m21)/s, .25*s)
    norm = math.sqrt(sum(x*x for x in q))
    return tuple(x/norm for x in q)
