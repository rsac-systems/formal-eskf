#!/usr/bin/env python3
"""Check PX4 shell commands and, when supplied, the native module test entry point."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

REPO_DIR = Path(__file__).resolve().parents[3]
MODULE_BINARY = None
SCHEDULER_BINARY = None


class CommandTests(unittest.TestCase):
    def test_shell_help_and_invalid_usage(SELF):
        for NAME in ("apps/px4/scripts/setup.sh", "tests/integration/px4/test_core.sh"):
            SCRIPT = str(REPO_DIR / NAME)
            SELF.assertEqual(subprocess.run([SCRIPT, "--help"], capture_output=True).returncode, 0)
            SELF.assertNotEqual(subprocess.run([SCRIPT], capture_output=True).returncode, 0)


class ModuleCommandTests(unittest.TestCase):
    def setUp(SELF):
        if MODULE_BINARY is None:
            SELF.skipTest("supply --module-binary to exercise the real PX4 fixture")

    def run_module(SELF, *ARGS, CWD=None):
        return subprocess.run([str(MODULE_BINARY), *ARGS], cwd=CWD,
                              capture_output=True, text=True, timeout=90)

    def test_discovery_does_not_execute(SELF):
        RESULT = SELF.run_module("--list")
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        SELF.assertEqual(RESULT.stderr, "")
        ENTRIES = [LINE.split() for LINE in RESULT.stdout.splitlines()]
        SELF.assertTrue(ENTRIES)
        SELF.assertTrue(all(len(ENTRY) == 3 and ENTRY[0].startswith("PX4.")
                            and ENTRY[2] in ("default", "explicit", "pending", "not-applicable") for ENTRY in ENTRIES))
        SELF.assertEqual(len({ENTRY[1] for ENTRY in ENTRIES}), 1)
        SELF.assertEqual(len({ENTRY[0] for ENTRY in ENTRIES}), len(ENTRIES))
        SELF.assertEqual(SELF.run_module("--list").stdout, RESULT.stdout)

    def test_profile_allocation(SELF):
        ENTRIES = [LINE.split() for LINE in SELF.run_module("--list").stdout.splitlines()]
        PROFILE = ENTRIES[0][1]
        ALLOCATION = {ENTRY[0]: ENTRY[2] for ENTRY in ENTRIES}
        FEATURE_VARIANT = PROFILE == "direct-250" and ALLOCATION["PX4.direct_rate_profile"] == "not-applicable"
        for NAME in ("PX4.profile_output", "PX4.profile_timing.minimum", "PX4.profile_timing.maximum",
                     "PX4.profile_timing.jitter", "PX4.profile_fault.ingress", "PX4.profile_fault.feedback",
                     "PX4.staged_consumers", "PX4.staged_attachment_failure", "PX4.staged_order.heading_first",
                     "PX4.staged_outage.gnss_and_magnetic"):
            EXPECTED = "not-applicable" if FEATURE_VARIANT and NAME in (
                "PX4.profile_output", "PX4.staged_consumers", "PX4.staged_attachment_failure",
                "PX4.staged_order.heading_first", "PX4.staged_outage.gnss_and_magnetic") else "default"
            SELF.assertEqual(ALLOCATION[NAME], EXPECTED, NAME)
        SELF.assertEqual(ALLOCATION["PX4.profile_aggregate_motion"],
                         "default" if PROFILE == "aggregate-250" else "not-applicable")
        SELF.assertEqual(ALLOCATION["PX4.direct_rate_profile"],
                         "not-applicable" if PROFILE == "aggregate-250" or FEATURE_VARIANT else "default")
        INAPPLICABLE = [ENTRY[0] for ENTRY in ENTRIES if ENTRY[2] == "not-applicable"]
        SELF.assertTrue(INAPPLICABLE)
        RESULT = SELF.run_module("--case", INAPPLICABLE[0], "--profile", PROFILE)
        SELF.assertEqual(RESULT.returncode, 2, RESULT.stdout + RESULT.stderr)
        SELF.assertNotIn("RUN ", RESULT.stdout)

    def test_exact_selection(SELF):
        LISTED = SELF.run_module("--list")
        SELF.assertEqual(LISTED.returncode, 0, LISTED.stderr)
        PROFILE = LISTED.stdout.splitlines()[0].split()[1]
        RESULT = SELF.run_module("--case", "PX4.input_decoding", "--profile", PROFILE)
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        SELF.assertEqual([LINE for LINE in RESULT.stdout.splitlines() if LINE.startswith("RUN ")],
                         [f"RUN PX4.input_decoding {PROFILE}"])
        SELF.assertIn(f"[Pass] PX4.input_decoding ({PROFILE})", RESULT.stdout)
        SELF.assertIn("1 passed, 0 failed", RESULT.stdout)

    def test_invalid_selection_has_no_execution_or_file_effect(SELF):
        PROFILE = SELF.run_module("--list").stdout.splitlines()[0].split()[1]
        INVALID = (("--unknown",), ("--case",),
                   ("--case", "", "--profile", PROFILE),
                   ("--case", "missing", "--profile", PROFILE),
                   ("--case", "PX4.input_decoding", "--profile", "wrong"),
                   ("--case", "PX4.input_decoding", "--case", "PX4.input_decoding"))
        with tempfile.TemporaryDirectory() as TEMP:
            for ARGS in INVALID:
                with SELF.subTest(arguments=ARGS):
                    RESULT = SELF.run_module(*ARGS, CWD=TEMP)
                    SELF.assertEqual(RESULT.returncode, 2, RESULT.stdout + RESULT.stderr)
                    SELF.assertNotIn("RUN ", RESULT.stdout)
                    SELF.assertNotIn("[Pass]", RESULT.stdout)
                    SELF.assertEqual(list(Path(TEMP).iterdir()), [])

    def test_runner_rejects_false_pass_controls(SELF):
        RESULT = SELF.run_module("--check-runner")
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        SELF.assertIn("Runner controls: PASS", RESULT.stdout)
        for NAME in ("failure", "empty", "early_exit", "signal", "timeout"):
            SELF.assertIn(f"isolated case runner.{NAME}", RESULT.stderr)
        SELF.assertNotIn("[Pass] PX4.", RESULT.stdout)


class SchedulingCommandTests(unittest.TestCase):
    def setUp(SELF):
        if SCHEDULER_BINARY is None:
            SELF.skipTest("supply --scheduler-binary to exercise the real scheduling fixture")

    def invoke(SELF, *ARGS, CWD=None):
        return subprocess.run([str(SCHEDULER_BINARY), *ARGS], cwd=CWD,
                              capture_output=True, text=True, timeout=120)

    def test_discovery_and_invalid_selection(SELF):
        RESULT = SELF.invoke("--list")
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        SELF.assertEqual(RESULT.stderr, "")
        ENTRIES = [LINE.split() for LINE in RESULT.stdout.splitlines()]
        SELF.assertTrue(all(len(ENTRY) == 3 for ENTRY in ENTRIES))
        REQUIRED = ("callbacks", "lifecycle", "restart_overlap", "forced_stop", "timer_stop", "resources",
                    "timer", "timer_ordering", "timer_self_cancel", "lockstep_waits", "load")
        SELF.assertCountEqual([NAME for NAME, _, _ in ENTRIES], ["PX4.scheduler." + NAME for NAME in REQUIRED])
        SELF.assertEqual(len({PROFILE for _, PROFILE, _ in ENTRIES}), 1)
        for NAME, PROFILE, ALLOCATION in ENTRIES:
            if NAME == "PX4.scheduler.load":
                # The direct-250 label alone cannot establish all sensor dependencies.
                SELF.assertIn(ALLOCATION, ("default", "not-applicable") if PROFILE == "direct-250"
                              else ("not-applicable",))
            else:
                SELF.assertEqual(ALLOCATION, "default", NAME)
        with tempfile.TemporaryDirectory() as TEMP:
            for ARGS in ((), ("--case",), ("--unknown",), ("--case", "missing"),
                         ("--case", "PX4.scheduler.resources", "extra")):
                RESULT = SELF.invoke(*ARGS, CWD=TEMP)
                SELF.assertEqual(RESULT.returncode, 2, RESULT.stdout + RESULT.stderr)
                SELF.assertNotIn("RUN ", RESULT.stdout)
                SELF.assertEqual(list(Path(TEMP).iterdir()), [])

    def test_selected_real_case(SELF):
        RESULT = SELF.invoke("--case", "PX4.scheduler.resources")
        SELF.assertEqual(RESULT.returncode, 0, RESULT.stdout + RESULT.stderr)
        SELF.assertEqual(sum(LINE.startswith("RUN ") for LINE in RESULT.stdout.splitlines()), 1)
        SELF.assertIn("[Pass] PX4.scheduler.resources", RESULT.stdout)
        SELF.assertNotIn("\033[", RESULT.stdout)


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--module-binary", type=Path, help="Built pinned-PX4 module fixture")
    PARSER.add_argument("--scheduler-binary", type=Path, help="Built real-work-queue PX4 fixture")
    ARGS = PARSER.parse_args()
    MODULE_BINARY = ARGS.module_binary.resolve() if ARGS.module_binary else None
    SCHEDULER_BINARY = ARGS.scheduler_binary.resolve() if ARGS.scheduler_binary else None
    unittest.main(argv=[sys.argv[0]], verbosity=2)
