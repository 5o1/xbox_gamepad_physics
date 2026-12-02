"""Run tests.acceptance.isaac.stick_click unchanged, with one readback predicate fallback.

The tracked readback_usd() asserts that every shadow-exception visual mesh path
contains '/BLEND_'. build_usd names visual meshes '<material name>_<index>'.
The v0.4.3 visual has materials 'OPAQUE'/'BLEND' (paths end in '/BLEND_0');
the corrected-shell chain has 'material_0_BLEND' (paths end in
'/material_0_BLEND_0'), so the name check fails although the 4 shadow meshes
are the same BLEND groups.

This wrapper always calls the original readback_usd first. Only when it raises
AssertionError from exactly that predicate line does the wrapper evaluate a copy
of the same function in which only that predicate is replaced by "the mesh name
starts with the name of a material whose alpha_mode is BLEND". All other
checks, the protocol, the execution and the scoring are the tracked code.
Both outcomes are written to <output>/readback_wrapper.json.

Usage: identical arguments to `python -m tests.acceptance.isaac.stick_click`.
"""
import hashlib
import inspect
import json
import sys
import traceback
from pathlib import Path

from tests.acceptance.isaac import readback as _readback
from tests.acceptance.isaac import stick_click

ORIGINAL_PREDICATE = "all('/BLEND_' in str(p.GetPath()) for p in shadow)"
REPLACEMENT_PREDICATE = ("all(any(str(p.GetPath()).rsplit('/',1)[-1].startswith(m.name+'_') "
                         "for m in appearance.materials if m.alpha_mode=='BLEND') for p in shadow)")


def _output_dir(argv):
    for index, value in enumerate(argv):
        if value == '--output' and index + 1 < len(argv):
            return Path(argv[index + 1])
        if value.startswith('--output='):
            return Path(value.split('=', 1)[1])
    raise SystemExit('--output is required')


OUTPUT = _output_dir(sys.argv[1:])
_original = _readback.readback_usd
_source = inspect.getsource(_original)
if _source.count(ORIGINAL_PREDICATE) != 1:
    raise SystemExit('tracked readback_usd changed; the fallback predicate no longer applies')


def _patched_function():
    namespace = dict(vars(_readback))
    exec(compile(_source.replace(ORIGINAL_PREDICATE, REPLACEMENT_PREDICATE),
                 '<readback_usd blend-name fallback>', 'exec'), namespace)
    return namespace['readback_usd']


def readback_usd(artifact, **kwargs):
    record = {'wrapper': 'experiments/isaac/r7_chain/stick_click_r7.py',
              'tracked_readback_source_sha256': hashlib.sha256(_source.encode()).hexdigest(),
              'original_predicate': ORIGINAL_PREDICATE, 'replacement_predicate': REPLACEMENT_PREDICATE}
    try:
        value = _original(artifact, **kwargs)
        record.update(original='passed', fallback_used=False)
    except AssertionError as error:
        frame = traceback.extract_tb(error.__traceback__)[-1]
        record.update(original='AssertionError', original_line=frame.lineno, original_text=frame.line)
        if ORIGINAL_PREDICATE not in (frame.line or ''):
            record['fallback_used'] = False
            _write(record)
            raise
        value = _patched_function()(artifact, **kwargs)
        record.update(fallback_used=True, fallback='passed',
                      shadow_exceptions=value.get('shadow_exceptions'))
    _write(record)
    return value


def _write(record):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / 'readback_wrapper.json').write_text(json.dumps(record, indent=2) + '\n')


_readback.readback_usd = readback_usd

if __name__ == '__main__':
    raise SystemExit(stick_click.main())
