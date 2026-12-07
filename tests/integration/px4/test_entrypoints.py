#!/usr/bin/env python3
"""Check the real PX4 shell entry points without installing or starting PX4."""

from pathlib import Path
import subprocess
import unittest

REPO_DIR = Path(__file__).resolve().parents[3]


class CommandTests(unittest.TestCase):
    def test_shell_help_and_invalid_usage(SELF):
        for NAME in ("apps/px4/scripts/setup.sh", "tests/integration/px4/test_core.sh"):
            SCRIPT = str(REPO_DIR / NAME)
            SELF.assertEqual(subprocess.run([SCRIPT, "--help"], capture_output=True).returncode, 0)
            SELF.assertNotEqual(subprocess.run([SCRIPT], capture_output=True).returncode, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
