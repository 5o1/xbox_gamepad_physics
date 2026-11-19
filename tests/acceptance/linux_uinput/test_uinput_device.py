"""Native-device checks skip explicitly when local prerequisites are absent."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tests.acceptance.linux_uinput.check import prerequisite_reason


class UinputDeviceTests(unittest.TestCase):
    def test_owned_uinput_device(self):
        reason = prerequisite_reason()
        if reason:
            self.skipTest(reason)
        with tempfile.TemporaryDirectory(prefix="xgp-uinput-check-") as temporary:
            report = Path(temporary) / "result.json"
            completed = subprocess.run(
                [sys.executable, "-m", "tests.acceptance.linux_uinput.check", "--json", str(report)],
                capture_output=True, text=True, timeout=60, env=dict(os.environ),
            )
            self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
            document = json.loads(report.read_text())
            failures = [row for row in document["rows"] if row["status"] == "FAIL"]
            self.assertEqual(failures, [], completed.stdout)
            self.assertGreater(document["summary"]["PASS"], 0, completed.stdout)


if __name__ == "__main__":
    unittest.main()
