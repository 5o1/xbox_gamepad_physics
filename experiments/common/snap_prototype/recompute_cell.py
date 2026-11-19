"""Recompute one full-resolution per-case row: trace.npz case button dt."""
import sys
from pathlib import Path
if __package__ in (None,''):
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
import json
import numpy as np
from experiments.common.snap_prototype.protocol import button
from experiments.common.snap_prototype.metrics import evaluate

def main():
    path,case,name,dt=sys.argv[1:]
    p=Path(path);meta=json.loads(p.with_suffix('.json').read_text())
    if meta.get('decimation_stride',1)>1:
        # Regenerate from the immutable kernel inputs, then score at full resolution.
        from experiments.common.snap_prototype.reference import simulate
        trace,meta=simulate(button(name),case,float(dt),meta['backend'])
    else:trace=dict(np.load(p))
    print(json.dumps(evaluate(trace,button(name),case,float(dt),meta),indent=2))

if __name__=='__main__':main()
