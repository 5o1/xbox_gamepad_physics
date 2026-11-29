"""Versioned ruling20 data; no backend cooking or contact-point reselection."""
from __future__ import annotations
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Mapping
from xbox_gamepad_physics.backends.common.model import Pose
from xbox_gamepad_physics.backends.common.transforms import point, inverse, rotate


@dataclass(frozen=True)
class PressCase:
    case_id: str
    plan: Mapping[str, object]
    root_pose: Pose
    source_paths: Mapping[str, str]
    timeline: tuple[Mapping[str, object], ...]
    baseline: Mapping[str, object]
    joint_limits: Mapping[str, object]

    def in_root_frame(self):
        transform = inverse(self.root_pose)
        return {**self.plan, **{name:point(transform,self.plan[name]) for name in ("point_m","start_m","pivot_m")},
                "direction":rotate(transform.orientation_wxyz,self.plan["direction"])}

    def at_pose(self, root_pose: Pose):
        if root_pose == self.root_pose:
            return dict(self.plan)
        local = self.in_root_frame()
        return {**local, **{name:point(root_pose,local[name]) for name in ("point_m","start_m","pivot_m")},
                "direction":rotate(root_pose.orientation_wxyz,local["direction"])}

    def replay_steps(self):
        """Replay exact recorded step/phase clocks, including the transition row."""
        for segment in self.timeline:
            for step in range(segment["first_step"],segment["last_step"]+1):
                yield {"step":step,"phase":segment["phase"],
                       "phase_age_s":(step-segment["phase_origin_step"])*.004}


@dataclass(frozen=True)
class PressSuite:
    suite_id: str
    cases: tuple[PressCase, ...]
    settings: Mapping[str, float]
    press_stop: Mapping[str, float]
    fixture: Mapping[str, object]
    criteria: Mapping[str, object]
    evidence: Mapping[str, object]
    # None for ruling20_sdf303_v1 (explicit per-step probe force); the v2 record's
    # implicit joint-drive specification otherwise.
    probe_actuation: Mapping[str, object] | None = None

    def case(self, case_id):
        for case in self.cases:
            if case.case_id == case_id:
                return case
        raise KeyError(case_id)


DATA = Path(__file__).resolve().parent/"data"
V2_PATH = DATA/"ruling20_sdf303_v2.json"


def load_suite(path: Path | None = None) -> PressSuite:
    path=Path(path) if path is not None else DATA/"ruling20_sdf303_v1.json"
    value=json.loads(path.read_text())
    if value["suite_id"] == "ruling20_sdf303_v2":
        return _load_v2(path, value)
    if value["suite_id"] != "ruling20_sdf303_v1":
        raise ValueError("unsupported press suite revision")
    cases=tuple(PressCase(v["case_id"],v["plan"],Pose(tuple(v["root_pose"][:3]),tuple(v["root_pose"][3:])),
                          v["source_paths"],tuple(v["timeline"]),v["baseline"],v["joint_limits"]) for v in value["cases"])
    if len(cases)!=26 or len({c.case_id for c in cases})!=26:
        raise ValueError("ruling20 must contain exactly 26 distinct cases")
    return PressSuite(value["suite_id"],cases,value["settings"],value["press_stop"],value["fixture"],value["criteria"],value["evidence"])


def _load_v2(path: Path, value) -> PressSuite:
    """v2 inherits every v1 field from the pinned v1 file; only probe actuation is added."""
    import hashlib
    base = value["base_suite"]
    base_path = path.parent/base["file"]
    if hashlib.sha256(base_path.read_bytes()).hexdigest() != base["sha256"]:
        raise ValueError("ruling20 v2 requires the pinned, unchanged v1 record")
    v1 = load_suite(base_path)
    if v1.suite_id != base["suite_id"]:
        raise ValueError("ruling20 v2 base suite id mismatch")
    actuation = value["probe_actuation"]
    if actuation.get("schema") != "implicit_joint_drive_v1":
        raise ValueError("unsupported probe actuation schema")
    from dataclasses import replace
    return replace(v1, suite_id=value["suite_id"], probe_actuation=actuation)
