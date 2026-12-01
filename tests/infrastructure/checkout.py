"""Locate and run tests that inspect checkout-only inputs."""
from functools import wraps
import os
from pathlib import Path
import subprocess
import sys
import unittest

import xbox_gamepad_physics


ROOT = Path(__file__).resolve().parents[2]


def require_checkout(*paths):
    for relative in paths:
        path = ROOT / relative
        if not path.exists():
            raise unittest.SkipTest(f"checkout-only input missing: {relative}")


def source_checkout_test(*paths):
    """Run source-inventory checks against the checkout's Python modules."""
    def decorate(method):
        @wraps(method)
        def run(self):
            require_checkout("src/xbox_gamepad_physics/__init__.py", *paths)
            source = ROOT / "src"
            if Path(xbox_gamepad_physics.__file__).resolve().is_relative_to(source):
                return method(self)
            env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(source), str(ROOT / "tests"))))
            result = subprocess.run([sys.executable, "-m", "unittest", self.id()], cwd=ROOT,
                                    env=env, capture_output=True, text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return run
    return decorate
