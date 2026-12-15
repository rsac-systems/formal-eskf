#!/usr/bin/env python3
"""Check PX4 test entry points or run the installed default package on the host."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

REPO_DIR = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_DIR / "scripts"))
from verify_tests import check_ctest_results

MODULE_BINARY = None
SCHEDULER_BINARY = None


# One independently required partition for each I-01..I-17 family. I-18 has
# its own scheduler registry. Preserve the rest of the discovered selection too.
DEFAULT_PARTITIONS = (
    "configuration_restart", "lifecycle_commands", "input_decoding", "delayed_pipeline",
    "staged_order.heading_first", "imu_reset.both", "profile_output", "gnss_controls",
    "barometric_gnss_recovery", "magnetic_projection", "gravity_history", "ground_effect_disabled",
    "output_covariance_blocks", "origin_transaction", "consumer_manual_heading",
    "diagnostic_reset_events", "failure_input.seed.period",
)


def default_cases(BINARY, LOG):
    LISTING = subprocess.check_output([BINARY, "--list"], text=True, timeout=30)
    (LOG / (BINARY.name + ".list")).write_text(LISTING)
    CASES = []
    for LINE in LISTING.splitlines():
        NAME, PROFILE, ALLOCATION = LINE.split()
        if PROFILE != "direct-250" or ALLOCATION not in ("default", "explicit", "not-applicable"):
            raise ValueError(f"unexpected default package allocation: {LINE}")
        if ALLOCATION == "default":
            CASES.append(NAME)
    if not CASES or len(CASES) != len(set(CASES)):
        raise ValueError(f"empty or duplicate selection for {BINARY}")
    return CASES


def check_module_output(OUTPUT, CASES, CONFIG):
    EXPECTED = []
    for NAME in CASES:
        EXPECTED.extend((f"RUN {NAME} direct-250", f"[Pass] {NAME} (direct-250)"))
    EXPECTED.append(f"PX4 cases: {len(CASES)} passed, 0 failed; configuration={CONFIG}")
    # The real fixture logs expected dependency errors between assertion reports.
    ACTUAL = [L for L in OUTPUT.splitlines() if L.startswith(("RUN ", "[Pass]", "[Fail]", "PX4 cases:"))]
    if ACTUAL != EXPECTED:
        raise ValueError("module execution differs from registry or packaged configuration")


def check_scheduler_output(OUTPUT, NAME, CONFIG):
    MARKERS = [L for L in OUTPUT.splitlines() if L.startswith(("RUN ", "[Pass]", "[Fail]"))]
    START = f"RUN {NAME} direct-250 configuration={int(CONFIG, 16):x}"
    FINISH = r"\[Pass\] " + re.escape(NAME) + r" \([1-9][0-9]* assertions\)"
    if len(MARKERS) != 2 or MARKERS[0] != START or not re.fullmatch(FINISH, MARKERS[1]):
        raise ValueError(f"missing or inconsistent scheduling result: {NAME}")


def run_default_suite(ROOT):
    BASE = REPO_DIR / "output/tests"
    BASE.mkdir(parents=True, exist_ok=True)
    LOG = Path(tempfile.mkdtemp(prefix="px4-", dir=BASE))
    print(f"PX4 integration results: {LOG}", flush=True)
    RECEIPT = (ROOT / "src/modules/formal_eskf/package-manifest.json").read_bytes()
    (LOG / "package-manifest.json").write_bytes(RECEIPT)
    CONFIG = json.loads(RECEIPT)["configuration_id"]
    HASHES = {B.name: hashlib.sha256(B.read_bytes()).hexdigest() for B in (MODULE_BINARY, SCHEDULER_BINARY)}
    (LOG / "binaries.json").write_text(json.dumps(HASHES, indent=2) + "\n")

    MODULE = default_cases(MODULE_BINARY, LOG)
    MISSING = {"PX4." + NAME for NAME in DEFAULT_PARTITIONS} - set(MODULE)
    if MISSING:
        raise ValueError(f"missing default integration partitions: {sorted(MISSING)}")
    SCHEDULED = {"formal_eskf." + NAME.removeprefix("PX4."): NAME
                 for NAME in default_cases(SCHEDULER_BINARY, LOG)}
    if "formal_eskf.scheduler.load" not in SCHEDULED:
        raise ValueError("the default deployment must exercise the scheduler load case")

    # CTest truncates passed output at 1024 bytes by default. A truncated
    # report still fails reconciliation, regardless of the process exit code.
    REPORT = LOG / "ctest.xml"
    subprocess.run(["ctest", "--test-dir", MODULE_BINARY.parent / "src/modules/formal_eskf",
                    "--output-on-failure", "--no-tests=error", "--output-junit", REPORT,
                    "--test-output-size-passed", "16777216", "--test-output-size-failed", "16777216"], check=True)
    OUTPUTS = check_ctest_results(REPORT, ["formal_eskf.module", "formal_eskf.module.registry", *SCHEDULED])
    if "Runner controls: PASS" not in OUTPUTS["formal_eskf.module.registry"].splitlines():
        raise ValueError("missing module runner controls")
    check_module_output(OUTPUTS["formal_eskf.module"], MODULE, CONFIG)
    for TARGET, NAME in SCHEDULED.items():
        check_scheduler_output(OUTPUTS[TARGET], NAME, CONFIG)
    print(f"[Pass] {len(MODULE)} module and {len(SCHEDULED)} scheduling cases, configuration={CONFIG}")


class ResultTests(unittest.TestCase):
    def test_missing_duplicate_wrong_profile_and_stale_module_results(SELF):
        LINES = ["RUN PX4.a direct-250", "[Pass] PX4.a (direct-250)",
                 "PX4 cases: 1 passed, 0 failed; configuration=01"]
        check_module_output("\n".join(LINES), ["PX4.a"], "01")
        for WRONG in (LINES[:1], LINES[1:], LINES + LINES, [LINES[0], LINES[1].replace("250", "400"), LINES[2]],
                      LINES[:2] + [LINES[2].replace("01", "02")]):
            with SELF.assertRaises(ValueError):
                check_module_output("\n".join(WRONG), ["PX4.a"], "01")

    def test_scheduler_requires_matching_configuration_and_positive_assertions(SELF):
        TEXT = "RUN PX4.scheduler.a direct-250 configuration=1\n[Pass] PX4.scheduler.a (2 assertions)"
        check_scheduler_output(TEXT, "PX4.scheduler.a", "01")
        for WRONG in (TEXT.replace("=1", "=2"), TEXT.replace("2 assertions", "0 assertions"),
                      TEXT.replace("Pass", "Fail"), TEXT.replace(".a", ".b")):
            with SELF.assertRaises(ValueError):
                check_scheduler_output(WRONG, "PX4.scheduler.a", "01")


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
    PARSER.add_argument("--default-suite", type=Path, metavar="PX4_ROOT",
                        help="Build, run and reconcile both fixtures for an installed default SITL package")
    ARGS = PARSER.parse_args()
    if ARGS.default_suite:
        if ARGS.module_binary or ARGS.scheduler_binary:
            PARSER.error("--default-suite selects its own binaries")
        ROOT = ARGS.default_suite.resolve()
        BUILD = ROOT / "build/px4_sitl_formal_eskf"
        # Check the installed sources before executing any existing binary.
        # Rebuild even when only a test changed and the configuration ID stayed the same.
        subprocess.run([sys.executable, REPO_DIR / "apps/px4/scripts/install.py", "--px4", ROOT, "--check"],
                       check=True)
        subprocess.run([sys.executable, Path(__file__).with_name("test_package.py"), "--px4", ROOT,
                        "--build-dir", BUILD], check=True)
        ARGS.module_binary = BUILD / "formal_eskf_module_test"
        ARGS.scheduler_binary = BUILD / "formal_eskf_scheduling_test"
    MODULE_BINARY = ARGS.module_binary.resolve() if ARGS.module_binary else None
    SCHEDULER_BINARY = ARGS.scheduler_binary.resolve() if ARGS.scheduler_binary else None
    RESULT = unittest.main(argv=[sys.argv[0]], verbosity=2, exit=False).result
    if not RESULT.wasSuccessful():
        sys.exit(1)
    if ARGS.default_suite:
        run_default_suite(ROOT)
