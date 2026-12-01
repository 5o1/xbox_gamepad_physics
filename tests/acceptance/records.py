"""Incremental evidence records that retain actual denominators and nulls."""
from __future__ import annotations
from dataclasses import dataclass
import json
import math
from numbers import Integral, Real
from pathlib import Path


@dataclass(frozen=True)
class ContactObservation:
    env_id: int
    body_id: str
    other_id: str
    time_s: float
    frame: str
    link: str | None = None
    point_m: tuple | None = None
    impulse_ns: tuple | None = None
    force_n: tuple | None = None
    separation_m: float | None = None
    aggregation_window_s: float | None = None
    missing_reason: str | None = None


class ResultSink:
    def __init__(self,path):
        self.path=Path(path)
        self.path.parent.mkdir(parents=True,exist_ok=True)
        self.file=self.path.open("w",encoding="utf-8")

    def write(self,row):
        self.file.write(json.dumps(row)+"\n")
        self.file.flush()

    def close(self):
        self.file.close()


def is_nonfinite(value):
    return isinstance(value, Real) and not isinstance(value, Integral) and not math.isfinite(value)


def nonfinite_fields(value, field=""):
    """Yield paths to non-finite values in a JSON-shaped record."""
    if isinstance(value, dict):
        for key, item in value.items():
            yield from nonfinite_fields(item, f"{field}.{key}" if field else str(key))
    elif isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            yield from nonfinite_fields(item, f"{field}[{index}]")
    elif is_nonfinite(value):
        yield field


def save_result(path, result):
    """Persist strict JSON with nulls and explicit paths for non-finite numbers."""
    fields = []

    def sanitize(value, field=""):
        if isinstance(value, dict):
            return {key: sanitize(item, f"{field}.{key}" if field else str(key))
                    for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [sanitize(item, f"{field}[{index}]") for index, item in enumerate(value)]
        if is_nonfinite(value):
            fields.append(field)
            return None
        return value

    payload = sanitize(result)
    if fields:
        payload["nonfinite_fields"] = fields
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)
    return payload


def summarize(results,*,planned=26):
    allowed={"passed","failed","not_run","execution_error","unsupported","numerical_divergence"}
    counts={key:0 for key in allowed}
    for row in results:
        if row["status"] not in allowed:raise ValueError("unknown case status")
        counts[row["status"]]+=1
    completed=sum(counts[k] for k in ("passed","failed","numerical_divergence"))
    return {"planned":planned,"attempted":completed+counts["execution_error"],
            "completed":completed,"counts":counts}


def combine_presentation(physical,presentation):
    return {**physical,"presentation_passed":presentation.get("passed"),
            "e2e_passed":(bool(physical["physics_passed"] and physical.get("contact_observed") and presentation["passed"])
                          if presentation.get("passed") is not None else None)}
