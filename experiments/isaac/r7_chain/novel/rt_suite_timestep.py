"""Run the frozen RoboTwin T4 suite on a resampled clock (tests.acceptance.robotwin.timestep_protocol).

Usage (from a checkout root): python rt_suite_timestep.py --resources R --output O --timestep 0.001
"""
import argparse
from pathlib import Path

from tests.acceptance.robotwin import run_suite
from tests.acceptance.robotwin.timestep_protocol import resample_suite

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--resources', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--timestep', type=float, required=True)
p.add_argument('--case', action='append', dest='cases')
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
raise SystemExit(run_suite.run(a.resources, a.output, a.cases, None, 0, True, suite=resample_suite(a.timestep)))
