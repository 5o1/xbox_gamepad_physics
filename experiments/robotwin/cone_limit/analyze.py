"""Summarize the recorded experiment; never turns an invalid control into a pass."""
import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
results = HERE / "results"
assessment, rows = {}, []
for label in ["cpu", "gpu", "frictionless_cpu", "frictionless_gpu", "isolated_cpu", "isolated_gpu"]:
    source = results / label / "summary.json"
    if not source.exists():
        assessment[label] = {"status": "not_run"}
        continue
    record = json.loads(source.read_text())
    cases = record["cases"]
    valid = cases["control_diagonal"]["control_exceeds_23_1"] and all(
        cases["control_"+axis]["limit_pass"] for axis in ["x", "y"])
    stats = {}
    for name, case in cases.items():
        trace = np.genfromtxt(results/label/(name+".csv"), delimiter=",", names=True)
        stats[name] = {"max_sampled_speed_rad_s": float(max(np.abs(trace["vx_rad_s"]).max(),
                                                         np.abs(trace["vy_rad_s"]).max())),
                       "sample_count": len(trace),
                       "valid_limit_result": bool(valid and case["limit_pass"]),
                       "return_pass": case["return_pass"]}
        rows.append({"family": label, "case": name, "control_valid": valid,
                     **{k: v for k, v in case.items() if k != "constraint"},
                     **stats[name]})
    assessment[label] = {
        "status": "valid_isolated_experiment" if valid else "invalid_control_no_limit_claim",
        "control_valid": valid, "metadata": record["metadata"], "case_statistics": stats,
        "distance_limit_and_return_pass": bool(valid and all(
            cases["distance_"+d]["limit_pass"] and cases["distance_"+d]["return_pass"]
            for d in ["diagonal", "x", "y"])),
        "production_readiness": False,
        "reason": "Original 0.1-friction/10-rad/s conditions have invalid controls; diagnostic policies are not approved for production",
    }
(results/"ASSESSMENT.json").write_text(json.dumps(assessment, indent=2)+"\n")
with (results/"SUMMARY.csv").open("w") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    print("matplotlib unavailable; numeric results remain complete")
else:
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    for row, mode in enumerate(["cpu", "gpu"]):
        label = "isolated_"+mode
        for mechanism, color, style in [("control", "#777777", "-"),
                                         ("stock_d6", "#ce6c20", "--"),
                                         ("distance", "#147c68", "-")]:
            path = results/label/(mechanism+"_diagonal.csv")
            if not path.exists():
                continue
            trace = np.genfromtxt(path, delimiter=",", names=True)
            for col in range(2):
                axes[row, col].plot(trace["t_s"], trace["tilt_deg"], style,
                                    color=color, label=mechanism, linewidth=1.5)
        for col in range(2):
            ax = axes[row, col]
            ax.axhline(23, color="#242424", linewidth=.7)
            ax.axhspan(22.9, 23.1, color="#5275aa", alpha=.15)
            ax.set_xlim((0, .025) if col == 0 else (1, 1.06))
            ax.set_ylim(-1, 34)
            ax.set_title(mode.upper()+ (" / load" if col == 0 else " / release"))
            ax.set_xlabel("Time (s)")
            ax.set_ylabel("Total shaft tilt (deg)")
            ax.grid(alpha=.2)
    axes[0, 0].legend()
    fig.savefig(results/"isolated_cone.png", dpi=170)
    fig.savefig(results/"isolated_cone.svg")
print(json.dumps({k: {"status": v["status"], "distance_pass": v.get("distance_limit_and_return_pass")}
                  for k, v in assessment.items()}, indent=2))
