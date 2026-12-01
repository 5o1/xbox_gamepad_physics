"""Ruling20 physical scoring, separated from presentation/browser evidence."""
from __future__ import annotations

import json
from functools import cache
from pathlib import Path

from .records import nonfinite_fields


@cache
def historical_dpad_suppression():
    record=json.loads((Path(__file__).resolve().parents[2]/"references/full_controls.json").read_text())
    return float(record["signal_policy"]["superseded_dpad_contact_closure"]["threshold"])


def scored_signals(row):
    """Return the quantity the frozen protocol scores: the v1 continuous signal.

    Contract v2 signals are contact states, so the score is rebuilt from the
    recorded travel, including v1's D-pad sub-threshold suppression; the
    result equals the v1 output. Rows recorded before v2 have no travel and
    already carry the v1 signal.
    """
    travel=row.get("travel")
    if travel is None:return row["signals"]
    floor=historical_dpad_suppression()
    return {n:(0. if n.startswith("dpad_") and v<floor else v) for n,v in travel.items()}


def target_value(spec,signals,events):
    if spec["channel"] is None:return events.get("pair_bind_connect",0)
    return (spec["sign"] if spec["kind"]=="stick" else 1)*signals[spec["channel"]]


def threshold(channel,criteria):
    if channel and channel.startswith("dpad_"):return criteria["dpad_threshold"]
    return criteria["analog_threshold"] if channel and channel.endswith(("_x","_y","trigger")) else criteria["digital_threshold"]


def misfires(spec,signals,criteria):
    allowed={spec["channel"]}
    if spec["kind"]=="stick":
        side=spec["channel"].rsplit("_",1)[0]
        allowed|={side+"_x",side+"_y"}
    return {n:v for n,v in signals.items() if n not in allowed and abs(v)>=threshold(n,criteria)}


def score_divergence(case, rows):
    for index, row in enumerate(rows):
        field = next(nonfinite_fields(row), None)
        if field is not None:
            return {"case": case.case_id, "status": "numerical_divergence", "physics_passed": False,
                    "first_nonfinite": {"step": row.get("step", index), "field": field},
                    "presentation_passed": None, "e2e_passed": None}
    return None


def score_case(suite,case,rows):
    divergence = score_divergence(case, rows)
    if divergence is not None:
        return divergence
    spec=case.plan;criteria=suite.criteria
    hold=[r for r in rows if r["probe"]["phase"]=="hold" and r["probe"].get("phase_age_s",0)>=0]
    dt=suite.fixture["dt_s"]
    hold_steps=round(.5/dt)
    stable=hold[-hold_steps:]
    if len(stable)!=hold_steps:
        raise ValueError(f"ruling20 requires {hold_steps} complete hold steps (0.5 s)")
    scored={id(r):scored_signals(r) for r in rows}
    values=[target_value(spec,scored[id(r)],r["probe"]["events"]) for r in stable]
    bad={n:max(abs(scored[id(r)][n]) for r in stable) for n in scored[id(stable[0])]
         if any(n in misfires(spec,scored[id(r)],criteria) for r in stable)}
    observe=[r for r in rows if r["probe"]["phase"]=="observe"]
    neutral=next((r for i,r in enumerate(observe) if all(abs(target_value(spec,scored[id(x)],x["probe"]["events"]))<=criteria["neutral_epsilon"] for x in observe[i:])),None)
    return_time=(neutral["step"]-observe[0]["step"])*dt if neutral is not None else None
    internal=max(r["gamepad_internal_pairs"] for r in rows)
    reached=min(values)>=threshold(spec["channel"],criteria)
    centered=return_time is not None and return_time<=.5
    result={"case":case.case_id,"target_min":min(values),"target_max":max(values),
            "target_threshold":threshold(spec["channel"],criteria),"signal_passed":reached,
            "misfires":bad,"no_misfires":not bad,"return_time_after_withdraw_s":return_time,
            "return_passed":centered,"internal_pairs":internal,"hold_sim_seconds":len(hold)*dt,
            "termination":next((r["probe"]["termination"] for r in rows if r["probe"].get("termination")),None),
            "dpad_bottomed_noncritical":max(values)>=.9 if spec["kind"]=="dpad" else None}
    # Preserve historical scoring. Contact observability is an additional claim,
    # not a fabricated zero or a hidden change to the ruling20 pass expression.
    result["physics_passed"]=reached and not bad and centered and internal==0
    result["presentation_passed"]=None
    result["e2e_passed"]=None
    result["contact_observed"]=any(r.get("contacts") for r in rows) if all("contacts" in r for r in rows) else None
    result["joint_limit_excess"]={name:max(r.get("joint_limit_excess",{}).get(name,0) for r in rows)
                                  for name in {n for r in rows for n in r.get("joint_limit_excess",{})}}
    return result
