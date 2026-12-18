#!/usr/bin/env python3
"""Verify PX4 test entry points and run the installed host integration profile."""

import argparse
import csv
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


BIAS_PARTITIONS = ("configured_profile", "imu_noise.none", "bias_confidence")
PROFILE_PARTITIONS = {
    "dense": DEFAULT_PARTITIONS,
    "quat-approx": DEFAULT_PARTITIONS,
    "reset-approx": DEFAULT_PARTITIONS,
    "both-approx": DEFAULT_PARTITIONS,
    "aggregate": ("accumulated_profile", "profile_aggregate_motion", "profile_partial.rebase"),
    "400hz": ("direct_rate_profile", "profile_output"),
    "500hz": ("direct_rate_profile", "profile_output"),
    "gravity-off": ("gravity_startup.enabled", "zero_velocity"),
    "zupt-off": ("gravity_history", "zero_velocity"),
    "gravity-zupt-off": ("gravity_startup.disabled", "zero_velocity"),
    "barometer-off": ("barometer_disabled", "ground_effect_disabled"),
    "ground-no-baro": ("barometer_disabled", "ground_effect_disabled"),
    "ground-effect": ("ground_effect_in_run", "ground_effect_producer.with_gnss"),
    "ground-zero": ("ground_effect_residual.negative", "ground_effect_limited"),
    "wmm-off": ("service_failure_composition", "magnetic_missing_model"),
    "wmm-throttle": ("service_failure_composition", "magnetic_adoption.geographic"),
    "magnetic-full": ("service_failure_composition", "magnetic_projection"),
    "accel-bias-off": BIAS_PARTITIONS,
    "gyro-bias-off": BIAS_PARTITIONS,
    "both-bias-off": BIAS_PARTITIONS,
}


# Expected differences from the checked-in deployment defaults. A package
# matching an accidentally edited fixture can still exercise the wrong mode.
PROFILE_CHANGES = {
    "dense": dict(CODEGEN="0"),
    "quat-approx": dict(QUAT_APPROX="1"),
    "reset-approx": dict(RESET_APPROX="1"),
    "both-approx": dict(QUAT_APPROX="1", RESET_APPROX="1"),
    "aggregate": dict(IMU_ACCUMULATION="1", AGG_ACCEL_VARIANCE="0.8", AGG_GYRO_VARIANCE="0.002"),
    "400hz": dict(INPUT_250="0", INPUT_400="1", MODULE_BUDGET_BYTES="131072",
                  ACCEL_VARIANCE="1.6", GYRO_VARIANCE="0.004"),
    "500hz": dict(INPUT_250="0", INPUT_500="1", MODULE_BUDGET_BYTES="131072",
                  ACCEL_VARIANCE="2.0", GYRO_VARIANCE="0.005"),
    "gravity-off": dict(GRAVITY_AIDING="0"),
    "zupt-off": dict(ZUPT="0"),
    "gravity-zupt-off": dict(GRAVITY_AIDING="0", ZUPT="0"),
    "barometer-off": dict(BAROMETER="0"),
    "ground-no-baro": dict(GROUND_EFFECT="1", BAROMETER="0"),
    "ground-effect": dict(GROUND_EFFECT="1"),
    "ground-zero": dict(GROUND_EFFECT="1", GROUND_DEADZONE="0.0"),
    "wmm-off": dict(WMM="0"),
    "wmm-throttle": dict(WMM_INTERVAL_MS="5000"),
    "magnetic-full": dict(MAG_TILT="0", MAG_REQUIRE_WMM="1", MAG_CHECK_INCLINATION="1"),
    "accel-bias-off": dict(ACCEL_BIAS_LEARNING="0"),
    "gyro-bias-off": dict(GYRO_BIAS_LEARNING="0"),
    "both-bias-off": dict(ACCEL_BIAS_LEARNING="0", GYRO_BIAS_LEARNING="0"),
}


def settings(HEADER):
    FIELDS = re.findall(r"^#define ESKF_CFG_(\w+) (\S+)$", HEADER, re.M)
    if not FIELDS or len(FIELDS) != len(dict(FIELDS)):
        raise ValueError("missing or duplicate deployment settings")
    VALUES = dict(FIELDS)
    VALUES.pop("CONFIGURATION_ID", None)  # Checked against the binary output separately.
    return VALUES


def check_profile(NAME, HEADER):
    DEFAULTS = settings((REPO_DIR / "apps/px4/module/DeploymentConfig.hpp").read_text())
    ACTUAL = settings(HEADER)
    if ACTUAL.keys() != DEFAULTS.keys():
        raise ValueError(f"deployment fields differ: {sorted(ACTUAL.keys() ^ DEFAULTS.keys())}")
    CHANGED = {K: V for K, V in ACTUAL.items() if V != DEFAULTS[K]}
    EXPECTED = PROFILE_CHANGES[NAME] if NAME else {}
    if CHANGED != EXPECTED:
        raise ValueError(f"{NAME or 'default'}: expected changes {EXPECTED}, got {CHANGED}")


def design_cases():
    DESIGN = REPO_DIR / "docs/spec/verification/px4-integration-tests.md"
    UNITS = set(re.findall(r"^\| (\d{2}\.\d+) \|", DESIGN.read_text(), re.MULTILINE))
    BINDINGS = {}
    with Path(__file__).with_name("design-cases.tsv").open(newline="") as FILE:
        for ROW in csv.DictReader(FILE, delimiter="\t"):
            UNIT, SUITE, SELECTOR = ROW["unit"], ROW["suite"], ROW["selector"]
            if UNIT not in UNITS or SUITE not in {"package", "scheduler", "default", *PROFILE_PARTITIONS}:
                raise ValueError(f"invalid or duplicate PX4 design binding: {UNIT} {SUITE}")
            if not SELECTOR or SELECTOR != SELECTOR.strip() or None in ROW:
                raise ValueError(f"invalid PX4 selector for {UNIT}")
            BINDINGS.setdefault(SUITE, {})[UNIT] = SELECTOR
            UNITS.remove(UNIT)
    if UNITS:
        raise ValueError(f"unbound PX4 design units: {sorted(UNITS)}")
    return BINDINGS


def require_witnesses(SUITE, SELECTED):
    DESIGN = design_cases()
    REQUIRED = dict(DESIGN.get(SUITE, {}))
    if PROFILE_PARTITIONS.get(SUITE) == DEFAULT_PARTITIONS:
        REQUIRED.update(DESIGN["default"])
    MISSING = {UNIT: NAME for UNIT, NAME in REQUIRED.items() if NAME not in SELECTED}
    if MISSING:
        raise ValueError(f"{SUITE}: missing PX4 design witnesses: {MISSING}")


def default_cases(BINARY, LOG, EXPECTED_PROFILE="direct-250"):
    LISTING = subprocess.check_output([BINARY, "--list"], text=True, timeout=30)
    (LOG / (BINARY.name + ".list")).write_text(LISTING)
    CASES = []
    SEEN = set()
    for LINE in LISTING.splitlines():
        NAME, PROFILE, ALLOCATION = LINE.split()
        if PROFILE != EXPECTED_PROFILE or ALLOCATION not in ("default", "explicit", "not-applicable"):
            raise ValueError(f"unexpected package allocation: {LINE}")
        if NAME in SEEN:
            raise ValueError(f"duplicate allocation: {NAME}")
        SEEN.add(NAME)
        if ALLOCATION == "default":
            CASES.append(NAME)
    if not CASES:
        raise ValueError(f"empty selection for {BINARY}")
    return CASES


def check_module_output(OUTPUT, CASES, CONFIG, PROFILE="direct-250"):
    EXPECTED = []
    for NAME in CASES:
        EXPECTED.extend((f"RUN {NAME} {PROFILE}", f"[Pass] {NAME} ({PROFILE})"))
    EXPECTED.append(f"PX4 cases: {len(CASES)} passed, 0 failed; configuration={CONFIG}")
    # The real fixture logs expected dependency errors between assertion reports.
    ACTUAL = [L for L in OUTPUT.splitlines() if L.startswith(("RUN ", "[Pass]", "[Fail]", "PX4 cases:"))]
    if ACTUAL != EXPECTED:
        raise ValueError("module execution differs from registry or packaged configuration")


def check_scheduler_output(OUTPUT, NAME, CONFIG, PROFILE="direct-250"):
    MARKERS = [L for L in OUTPUT.splitlines() if L.startswith(("RUN ", "[Pass]", "[Fail]"))]
    START = f"RUN {NAME} {PROFILE} configuration={int(CONFIG, 16):x}"
    FINISH = r"\[Pass\] " + re.escape(NAME) + r" \([1-9][0-9]* assertions\)"
    if len(MARKERS) != 2 or MARKERS[0] != START or not re.fullmatch(FINISH, MARKERS[1]):
        raise ValueError(f"missing or inconsistent scheduling result: {NAME}")


def run_module_profile(NAME, MODULE, PROFILE, CONFIG, LOG):
    # Disabled learning deliberately exercises only the named bias cases.
    TARGETED = NAME.endswith("-bias-off")
    GROUPS = [["PX4." + PART] for PART in BIAS_PARTITIONS] if TARGETED else [MODULE]
    require_witnesses(NAME, {C.removeprefix("PX4.") for GROUP in GROUPS for C in GROUP})
    for GROUP in GROUPS:
        COMMAND = [MODULE_BINARY]
        if TARGETED:
            COMMAND.extend(["--case", GROUP[0], "--profile", PROFILE])
        FILE = LOG / ((GROUP[0] if TARGETED else "module") + ".log")
        with FILE.open("w") as STREAM:
            subprocess.run(COMMAND, stdout=STREAM, stderr=subprocess.STDOUT, check=True, timeout=900)
        check_module_output(FILE.read_text(), GROUP, CONFIG, PROFILE)
    COUNT = sum(map(len, GROUPS))
    print(f"[Pass] {NAME}: {COUNT} {'selected ' if TARGETED else ''}module cases, configuration={CONFIG}")


def run_suite(ROOT, NAME):
    BASE = REPO_DIR / "output/tests"
    BASE.mkdir(parents=True, exist_ok=True)
    LOG = Path(tempfile.mkdtemp(prefix="px4-", dir=BASE))
    print(f"PX4 integration results: {LOG}", flush=True)
    RECEIPT = (ROOT / "src/modules/formal_eskf/package-manifest.json").read_bytes()
    (LOG / "package-manifest.json").write_bytes(RECEIPT)
    CONFIG = json.loads(RECEIPT)["configuration_id"]
    HASHES = {B.name: hashlib.sha256(B.read_bytes()).hexdigest() for B in (MODULE_BINARY, SCHEDULER_BINARY)}
    (LOG / "binaries.json").write_text(json.dumps(HASHES, indent=2) + "\n")

    PROFILE = {"aggregate": "aggregate-250", "400hz": "direct-400", "500hz": "direct-500"}.get(NAME, "direct-250")
    MODULE = default_cases(MODULE_BINARY, LOG, PROFILE)
    REQUIRED = PROFILE_PARTITIONS[NAME] if NAME else DEFAULT_PARTITIONS
    MISSING = {"PX4." + PART for PART in REQUIRED} - set(MODULE)
    if MISSING:
        raise ValueError(f"missing integration partitions: {sorted(MISSING)}")
    SCHEDULER = default_cases(SCHEDULER_BINARY, LOG, PROFILE)
    if NAME:
        for CASE in ("PX4.scheduler.resources", "PX4.scheduler.callbacks"):
            if CASE not in SCHEDULER:
                raise ValueError(f"missing scheduling partition: {CASE}")
            FILE = LOG / (CASE + ".log")
            with FILE.open("w") as STREAM:
                subprocess.run([SCHEDULER_BINARY, "--case", CASE], stdout=STREAM,
                               stderr=subprocess.STDOUT, check=True, timeout=90)
            check_scheduler_output(FILE.read_text(), CASE, CONFIG, PROFILE)
        run_module_profile(NAME, MODULE, PROFILE, CONFIG, LOG)
        return

    require_witnesses("default", {C.removeprefix("PX4.") for C in MODULE})
    SCHEDULED = {"formal_eskf." + NAME.removeprefix("PX4."): NAME
                 for NAME in SCHEDULER}
    require_witnesses("scheduler", {C.removeprefix("PX4.") for C in SCHEDULED.values()})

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
    def test_design_witnesses_cannot_disappear_with_their_registration(SELF):
        for SUITE, BINDINGS in design_cases().items():
            CASES = set(BINDINGS.values())
            require_witnesses(SUITE, CASES)
            for CASE in CASES:
                with SELF.subTest(suite=SUITE, case=CASE), SELF.assertRaisesRegex(ValueError, "missing PX4"):
                    require_witnesses(SUITE, CASES - {CASE})

    def test_algorithm_variants_retain_default_witnesses_beyond_partitions(SELF):
        CASES = set(design_cases()["default"].values()) | set(DEFAULT_PARTITIONS)
        for NAME in ("dense", "quat-approx", "reset-approx", "both-approx"):
            require_witnesses(NAME, CASES)
            with SELF.subTest(profile=NAME), SELF.assertRaisesRegex(ValueError, "missing PX4"):
                require_witnesses(NAME, CASES - {"configuration_boundaries"})

    def test_profile_rejects_swapped_or_extra_changes(SELF):
        DEFAULT = (REPO_DIR / "apps/px4/module/DeploymentConfig.hpp").read_text()
        GYRO_OFF = DEFAULT.replace("GYRO_BIAS_LEARNING 1", "GYRO_BIAS_LEARNING 0")
        check_profile("gyro-bias-off", GYRO_OFF)
        for HEADER in (DEFAULT, GYRO_OFF.replace("ACCEL_BIAS_LEARNING 1", "ACCEL_BIAS_LEARNING 0"),
                       GYRO_OFF.replace("GYRO_BIAS_LEARNING", "OTHER"), GYRO_OFF + GYRO_OFF):
            with SELF.assertRaises(ValueError):
                check_profile("gyro-bias-off", HEADER)
        with SELF.assertRaises(ValueError):
            check_profile("accel-bias-off", GYRO_OFF)

    def test_each_profile_has_an_execution_scope(SELF):
        CONFIGS = Path(__file__).parent / "configs"
        SELF.assertCountEqual([P.name for P in CONFIGS.glob("test-*.config")],
                              [f"test-{NAME}.config" for NAME in PROFILE_PARTITIONS])
        SELF.assertEqual(PROFILE_CHANGES.keys(), PROFILE_PARTITIONS.keys())
        for NAME, CASES in PROFILE_PARTITIONS.items():
            SELF.assertTrue(CASES, NAME)
            SELF.assertEqual(CASES == BIAS_PARTITIONS, NAME.endswith("-bias-off"))
        TEXT = "RUN PX4.a direct-400\n[Pass] PX4.a (direct-400)\nPX4 cases: 1 passed, 0 failed; configuration=01"
        check_module_output(TEXT, ["PX4.a"], "01", "direct-400")
        with SELF.assertRaises(ValueError):
            check_module_output(TEXT, ["PX4.a"], "01", "aggregate-250")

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
        AGGREGATE = TEXT.replace("direct-250", "aggregate-250")
        check_scheduler_output(AGGREGATE, "PX4.scheduler.a", "01", "aggregate-250")
        for WRONG in (AGGREGATE, TEXT.replace("=1", "=2"), TEXT.replace("2 assertions", "0 assertions"),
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
        REQUIRED = ("callbacks", "stalled_delivery", "lifecycle", "restart_overlap", "forced_stop", "timer_stop",
                    "resources", "timer", "timer_ordering", "timer_self_cancel", "lockstep_waits", "load")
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
    SUITE = PARSER.add_mutually_exclusive_group()
    SUITE.add_argument("--default-suite", type=Path, metavar="PX4_ROOT",
                       help="Build, run and reconcile both fixtures for an installed default SITL package")
    SUITE.add_argument("--module-profile", nargs=2, metavar=("PX4_ROOT", "NAME"),
                       help="Check the installed test-NAME.config package and its module cases")
    ARGS = PARSER.parse_args()
    NAME = ARGS.module_profile[1] if ARGS.module_profile else None
    if ARGS.default_suite or ARGS.module_profile:
        if ARGS.module_binary or ARGS.scheduler_binary:
            PARSER.error("installed package checks select their own binaries")
        ROOT = (ARGS.default_suite or Path(ARGS.module_profile[0])).resolve()
        OPTIONS = []
        if NAME is not None:
            if NAME not in PROFILE_PARTITIONS:
                PARSER.error("unknown profile, choose from " + ", ".join(PROFILE_PARTITIONS))
            OPTIONS = ["--config", Path(__file__).parent / "configs" / f"test-{NAME}.config"]
        BUILD = ROOT / "build/px4_sitl_formal_eskf"
        # Check the installed sources before executing any existing binary.
        # Rebuild even when only a test changed and the configuration ID stayed the same.
        subprocess.run([sys.executable, REPO_DIR / "apps/px4/scripts/install.py", "--px4", ROOT, "--check", *OPTIONS],
                       check=True)
        check_profile(NAME, (ROOT / "src/modules/formal_eskf/DeploymentConfig.hpp").read_text())
        PACKAGE = subprocess.run([sys.executable, Path(__file__).with_name("test_package.py"), "--px4", ROOT,
                                  "--build-dir", BUILD], text=True, stderr=subprocess.PIPE)
        sys.stderr.write(PACKAGE.stderr)
        PACKAGE.check_returncode()
        PASSED = re.findall(r"^(test_\w+) .* \.\.\. ok$", PACKAGE.stderr, re.MULTILINE)
        require_witnesses("package", PASSED)
        ARGS.module_binary = BUILD / "formal_eskf_module_test"
        ARGS.scheduler_binary = BUILD / "formal_eskf_scheduling_test"
    MODULE_BINARY = ARGS.module_binary.resolve() if ARGS.module_binary else None
    SCHEDULER_BINARY = ARGS.scheduler_binary.resolve() if ARGS.scheduler_binary else None
    RESULT = unittest.main(argv=[sys.argv[0]], verbosity=2, exit=False).result
    if not RESULT.wasSuccessful():
        sys.exit(1)
    if ARGS.default_suite or ARGS.module_profile:
        run_suite(ROOT, NAME)
