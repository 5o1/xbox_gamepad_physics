"""Tabulate stop_angle.py runs: python3 stop_table.py OUTPUT/stop_angle [--json FILE]"""
import json
import sys
from pathlib import Path

records = []
for path in sorted(Path(sys.argv[1]).glob('*/stop_angle.json')):
    s = json.loads(path.read_text())['summary']
    s['run'] = path.parent.name
    records.append(s)
    print('{run:36s} {device:7s} dt={dt_s} {scene_config:13s} it={it:8s} {mode:6s} load={load_n_m:<6} cone={cone_enabled!s:5s} click={click_preload!s:5s} '
          'grav={gravity!s:5s} part={gpu_max_num_partitions!s:4s} stop={stop_angle_rad:.4f} gap={gap_to_native_rad:+.4f} '
          'qd_out={reported_outward_qd_median:+8.3f} range={tail_angle_range_rad:.1e}'.format(it=str(s['iterations']), **s))
if '--json' in sys.argv:
    Path(sys.argv[sys.argv.index('--json') + 1]).write_text(json.dumps(records, indent=1))
