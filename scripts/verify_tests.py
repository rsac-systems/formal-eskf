#!/usr/bin/env python3
"""Build and run the requirement-bound core/runtime tests, one case at a time."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

REPO_DIR = Path(__file__).resolve().parents[1]
PLAN_DIR = REPO_DIR / "docs/spec/verification/tests"
CASE_PATTERN = re.compile(r"TC-[A-Za-z0-9_.-]+")
PASS_COLOR = "\033[32;01m"
FAIL_COLOR = "\033[31;01m"
NO_COLOR = "\033[0m"


def read_plan(DIRECTORY, ROOT):
    CASES = {}
    for FILE in sorted(DIRECTORY.rglob("*.md")):
        for LINE in FILE.read_text().splitlines():
            CELLS = [CELL.strip() for CELL in LINE.split("|")]
            if len(CELLS) < 2 or not CASE_PATTERN.fullmatch(CELLS[1]):
                continue
            if len(CELLS) != 8:
                raise ValueError(f"malformed planned case row in {FILE}: {CELLS[1]}")
            ID, NAME, BINDING = CELLS[1], CELLS[2], CELLS[6]
            if not NAME:
                raise ValueError(f"missing case name in {FILE}: {ID}")
            if ID in CASES:
                raise ValueError(f"duplicate planned ID: {ID}")
            KIND = BINDING.split(":", 1)[0]
            SOURCES = []
            # The first clause owns executable bindings. Text after ';' records
            # supplemental acceptance, including separately run integration tests.
            for LINK in re.findall(r"\]\(([^)#]+)(?:#[^)]*)?\)", BINDING.split(";", 1)[0]):
                SOURCE = (FILE.parent / LINK).resolve()
                if SOURCE.is_relative_to(ROOT / "tests"):
                    if not SOURCE.is_file():
                        raise ValueError(f"{ID}: missing bound source {SOURCE}")
                    SOURCES.append(SOURCE.relative_to(ROOT).as_posix())
            if KIND in ("Native", "Partial") and not SOURCES:
                raise ValueError(f"{ID}: {KIND} binding has no test source")
            CASES[ID] = {"name": NAME, "kind": KIND, "sources": SOURCES, "binding": BINDING,
                         "design": FILE.relative_to(ROOT).as_posix()}
    if not CASES:
        raise ValueError("empty test design")

    # Resolve named owners after parsing all families, including forward references.
    # Cross-cutting obligations can instead name an entire family for review.
    for ID, CASE in CASES.items():
        if CASE["kind"] == "Delegated":
            for OWNER in CASE_PATTERN.findall(CASE["binding"]):
                if CASES.get(OWNER.rstrip("."), {}).get("kind") not in ("Native", "Partial"):
                    raise ValueError(f"{ID}: no executable owner for {OWNER}")
    return CASES


def run_command(COMMAND, DIRECTORY, TIMEOUT, ENVIRONMENT=None):
    try:
        with subprocess.Popen(COMMAND, cwd=DIRECTORY, env=ENVIRONMENT, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              start_new_session=os.name == "posix") as PROCESS:
            try:
                OUTPUT, _ = PROCESS.communicate(timeout=TIMEOUT)
                return PROCESS.returncode, OUTPUT
            except subprocess.TimeoutExpired:
                # Stop owned compiler children too; a timed-out Python case may
                # otherwise leave a build consuming memory after a failed result.
                if os.name == "posix":
                    os.killpg(PROCESS.pid, signal.SIGKILL)
                else:
                    PROCESS.kill()
                OUTPUT, _ = PROCESS.communicate()
                return 124, OUTPUT + f"\nERROR: timed out after {TIMEOUT} seconds\n"
    except OSError as ERROR:
        return 127, str(ERROR) + "\n"


def parse_registry(OUTPUT):
    ENTRIES = []
    for LINE in OUTPUT.splitlines():
        if not LINE.strip() or LINE.startswith(("Backend: ", "Compiler: ", "ESKF_")):
            continue
        FIELDS = LINE.split()
        if len(FIELDS) != 2 or not CASE_PATTERN.fullmatch(FIELDS[0]):
            raise ValueError(f"invalid case registry line: {LINE}")
        ENTRY = tuple(FIELDS)
        if ENTRY in ENTRIES:
            raise ValueError(f"duplicate case/profile registration: {LINE}")
        ENTRIES.append(ENTRY)
    if not ENTRIES:
        raise ValueError("empty executable case registry")
    return ENTRIES


def build_options(CACHE):
    OPTIONS = {}
    TRUE = ("1", "ON", "YES", "TRUE", "Y")
    FALSE = ("0", "OFF", "NO", "FALSE", "N")
    for NAME, TYPE, VALUE in re.findall(r"^([^:#\n]+):(BOOL|STRING)=(.*)$", CACHE, re.MULTILINE):
        if TYPE == "BOOL" and NAME.startswith(("ESKF_", "FORMAL_ESKF_")):
            if NAME in OPTIONS or VALUE.upper() not in TRUE + FALSE:
                raise ValueError(f"invalid or duplicate build selection: {NAME}")
        OPTIONS[NAME] = VALUE if TYPE == "STRING" else VALUE.upper() in TRUE
    return OPTIONS


def profile_gaps(TESTS, PLAN, SETTINGS, TABLE, SOURCES=None):
    """Compare every configured target with the independent profile plan."""
    BACKENDS = [NAME for NAME in ("eigen", "px4_matrix", "cmsis_dsp")
                if SETTINGS.get(f"FORMAL_ESKF_BUILD_{NAME.upper()}_BACKEND")]
    MODES = {"any", "approx" if SETTINGS.get("ESKF_QUAT_APPROX") else "exact",
             "release" if SETTINGS.get("CMAKE_BUILD_TYPE", "").lower() == "release" else "short"}
    RULES = {}
    BACKEND_SOURCES = set()
    for LINE in TABLE.read_text().splitlines():
        if not LINE.startswith("| tests/"):
            continue
        SOURCE, TARGET, SCOPE, MODE, IDS, PROFILES = (V.strip() for V in LINE.split("|")[1:-1])
        if SOURCES is not None and SOURCE not in SOURCES:
            continue
        if not IDS or not PROFILES or len(PROFILES.split()) != len(set(PROFILES.split())):
            raise ValueError(f"invalid registration profiles: {LINE}")
        if MODE not in {"any", "exact", "approx", "release", "short"} or SCOPE not in {"host", "backend", "cmsis"}:
            raise ValueError(f"invalid registration rule: {LINE}")
        if MODE not in MODES or (SCOPE == "cmsis" and "cmsis_dsp" not in BACKENDS):
            continue
        TARGETS = [TARGET]
        if SCOPE in ("backend", "cmsis"):
            BACKEND_SOURCES.add(SOURCE)
        if SCOPE == "backend":
            TARGETS = [TARGET if B == "eigen" else TARGET.removesuffix(".eigen") + "." + B for B in BACKENDS]
        for NAME in TARGETS:
            BY_CASE = RULES.setdefault((SOURCE, "formal_eskf." + NAME), {})
            for ID in IDS.split():
                if ID in BY_CASE or (ID != "*" and SOURCE not in PLAN.get(ID, {}).get("sources", [])):
                    raise ValueError(f"invalid or duplicate registration rule: {LINE}")
                BY_CASE[ID] = PROFILES.split()

    EXPECTED = set()
    for (SOURCE, NAME), BY_CASE in RULES.items():
        IDS = [ID for ID, CASE in PLAN.items() if SOURCE in CASE["sources"]]
        if not IDS or "*" not in BY_CASE:
            raise ValueError(f"{SOURCE}: missing source binding or default profile for {NAME}")
        for ID in IDS:
            for PROFILE in BY_CASE.get(ID, BY_CASE["*"]):
                EXPECTED.add((SOURCE, NAME, ID, PROFILE))
    ACTUAL = [(T["source"], T["name"], T["id"], T["profile"]) for T in TESTS]
    FOUND = set(ACTUAL)
    ERRORS = ["duplicate configured registration"] if len(FOUND) != len(ACTUAL) else []
    WRONG_SCOPE = {T["name"] for T in TESTS if bool(T.get("build")) != (T["source"] in BACKEND_SOURCES)}
    ERRORS.extend(f"{NAME}: configured backend scope differs from plan" for NAME in sorted(WRONG_SCOPE))
    for LABEL, ITEMS in (("missing", EXPECTED - FOUND), ("unexpected", FOUND - EXPECTED)):
        ERRORS.extend(f"{LABEL} profile: " + " ".join(ITEM) for ITEM in sorted(ITEMS))
    return ERRORS


def expected_build(NAME, LABELS, SETTINGS):
    LIBRARIES = [LABEL.removeprefix("plan-library:formal_eskf::") for LABEL in LABELS
                 if LABEL.startswith("plan-library:")]
    if not LIBRARIES:
        return []
    if len(LIBRARIES) != 1 or LIBRARIES[0] not in ("linalg", "so3", "geodesy", "core", "runtime"):
        raise ValueError(f"invalid test library: {LIBRARIES}")
    BACKEND = {"px4_matrix": "PX4 matrix", "cmsis_dsp": "CMSIS-DSP"}.get(
        NAME.rsplit(".", 1)[-1], "Eigen (runtime allocation guard enabled)")
    EXPECTED = ["Backend: " + BACKEND]
    if LIBRARIES[0] in ("core", "runtime"):
        OPTIONS = ["ESKF_CODEGEN", "ESKF_QUAT_APPROX", "ESKF_RESET_APPROX", "ESKF_MAG_TILT"]
        if LIBRARIES[0] == "runtime":
            OPTIONS.append("ESKF_ZUPT")
        for KEY in OPTIONS:
            if not isinstance(SETTINGS.get(KEY), bool):
                raise ValueError(f"missing {KEY} build selection")
            EXPECTED.append(f"{KEY}={int(SETTINGS[KEY])}")
    return sorted(EXPECTED)


def build_markers(LINES):
    return sorted(LINE for LINE in LINES if LINE.startswith(("Backend: ", "Compiler: ", "ESKF_")))


def collect_tests(CTEST, PLAN, BUILD_DIR, TIMEOUT, LOG_DIR, *, SCOPE=None, ARCHIVED=False, REGISTRATIONS=None):
    TESTS, ERRORS, NOT_SELECTED = [], [], []
    CACHE_FILE = BUILD_DIR / "CMakeCache.txt"
    SETTINGS = build_options(CACHE_FILE.read_text()) if CACHE_FILE.is_file() else {}
    EXECUTABLE_PLAN = {ID: CASE for ID, CASE in PLAN.items() if CASE["kind"] in ("Native", "Partial")}
    BOUND_SOURCES = {SOURCE for CASE in EXECUTABLE_PLAN.values() for SOURCE in CASE["sources"]}
    if SCOPE is not None:
        # Only the cross-build matrix selects whole sources. Normal --case
        # filtering still reconciles the full plan before selecting executions.
        if not SCOPE or SCOPE - BOUND_SOURCES:
            raise ValueError(f"empty or unbound profile scope: {sorted(SCOPE - BOUND_SOURCES)}")
        BOUND_SOURCES = SCOPE
        EXECUTABLE_PLAN = {ID: CASE for ID, CASE in EXECUTABLE_PLAN.items()
                           if SCOPE.intersection(CASE["sources"])}
        PLAN = EXECUTABLE_PLAN
    CONFIGURED_SOURCES = set()
    for TEST in CTEST.get("tests", []):
        PROPERTIES = {ITEM["name"]: ITEM["value"] for ITEM in TEST.get("properties", [])}
        SOURCES = [LABEL.removeprefix("plan-source:") for LABEL in PROPERTIES.get("LABELS", [])
                   if LABEL.startswith("plan-source:")]
        CONFIGURED_SOURCES.update(SOURCES)
        if not any(SOURCE in BOUND_SOURCES for SOURCE in SOURCES):
            continue
        NAME = TEST["name"]
        if len(SOURCES) != 1 or not TEST.get("command") or PROPERTIES.get("DISABLED"):
            ERRORS.append(f"{NAME}: requires one source label and an enabled executable command")
            continue
        DIRECTORY = Path(PROPERTIES.get("WORKING_DIRECTORY", BUILD_DIR))
        ENVIRONMENT = dict(os.environ)
        for SETTING in PROPERTIES.get("ENVIRONMENT", []):
            KEY, VALUE = SETTING.split("=", 1)
            ENVIRONMENT[KEY] = VALUE
        if not NAME or Path(NAME).name != NAME:
            raise ValueError("invalid CTest name")
        LISTING = LOG_DIR / f"{NAME}.list.log"
        if ARCHIVED:
            # Reconcile the exact original discovery output without executing a retained command.
            CODE, OUTPUT = 0, LISTING.read_text()
        else:
            CODE, OUTPUT = run_command(TEST["command"] + ["--list"], DIRECTORY, TIMEOUT, ENVIRONMENT)
            LISTING.write_text(OUTPUT)
        try:
            if CODE:
                raise ValueError(f"registry command exited {CODE}")
            ENTRIES = parse_registry(OUTPUT)
            BUILD = expected_build(NAME, PROPERTIES["LABELS"], SETTINGS)
            ACTUAL = build_markers(OUTPUT.splitlines())
            if BUILD:
                # The backend fixture prints __VERSION__. Bind that same value to each execution.
                COMPILERS = [LINE for LINE in ACTUAL if LINE.startswith("Compiler: ")]
                if len(COMPILERS) != 1 or not COMPILERS[0].removeprefix("Compiler: ").strip():
                    raise ValueError("expected one compiler identification")
                BUILD = sorted(BUILD + COMPILERS)
            if ACTUAL != BUILD:
                raise ValueError(f"registry build mismatch: expected {BUILD}, got {ACTUAL}")
            EXPECTED = {ID for ID, CASE in EXECUTABLE_PLAN.items() if SOURCES[0] in CASE["sources"]}
            MISSING = EXPECTED - {ID for ID, _ in ENTRIES}
            if MISSING:
                ERRORS.append(f"{NAME}: missing source-bound IDs: {', '.join(sorted(MISSING))}")
            for ID, PROFILE in ENTRIES:
                if ID not in EXPECTED:
                    raise ValueError(f"unbound case {ID} in {SOURCES[0]}")
                TESTS.append({"name": NAME, "id": ID, "profile": PROFILE, "source": SOURCES[0], "build": BUILD,
                              "command": TEST["command"] + ["--case", ID, "--profile", PROFILE],
                              "directory": str(DIRECTORY), "environment": ENVIRONMENT})
        except ValueError as ERROR:
            ERRORS.append(f"{NAME}: {ERROR}")
    CMSIS_DISABLED = SETTINGS.get("FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND") is False
    for SOURCE in sorted(BOUND_SOURCES - CONFIGURED_SOURCES):
        if SOURCE == "tests/unit/math/test_cmsis_dsp_backend.cpp" and CMSIS_DISABLED:
            NOT_SELECTED.append({"source": SOURCE, "reason": "FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND=OFF"})
        else:
            ERRORS.append(f"{SOURCE}: no source-labeled target in the configured build")
    FOUND = {TEST["id"] for TEST in TESTS}
    for ID, CASE in PLAN.items():
        if CASE["kind"] in ("Native", "Partial") and ID not in FOUND:
            ERRORS.append(f"{ID}: no executable registration in the configured build")
        elif CASE["kind"] not in ("Native", "Partial", "Analysis", "Delegated"):
            ERRORS.append(f"{ID}: unresolved binding: {CASE['binding']}")
    if not ERRORS and EXECUTABLE_PLAN:
        ERRORS.extend(profile_gaps(TESTS, EXECUTABLE_PLAN, SETTINGS, REGISTRATIONS or PLAN_DIR / "registrations.md", SCOPE))
    return TESTS, ERRORS, NOT_SELECTED


def case_result(OUTPUT, ID, PROFILE, EXPECTED):
    # A successful process without the selected case's assertion-bearing result
    # is not a pass. The C++ runner independently rejects zero assertions.
    SUFFIX = ID + " " + PROFILE
    LINES = OUTPUT.splitlines()
    MARKERS = [LINE for LINE in LINES if LINE.startswith(("RUN ", "PASS ", "FAIL "))
               and not (EXPECTED == "FAIL" and LINE.startswith(f"FAIL [{PROFILE}]: "))]
    return (MARKERS == ["RUN " + SUFFIX, EXPECTED + " " + SUFFIX] and
            not any(LINE.startswith("ERROR:") for LINE in LINES))


def case_passed(OUTPUT, ID, PROFILE):
    return case_result(OUTPUT, ID, PROFILE, "PASS")


def execute_case(TEST, TIMEOUT, LOG_FILE):
    START = time.monotonic_ns()
    CODE, OUTPUT = run_command(TEST["command"], TEST["directory"], TIMEOUT, TEST["environment"])
    DURATION = time.monotonic_ns() - START
    LOG_FILE.write_text(OUTPUT)
    PASSED = CODE == 0 and case_passed(OUTPUT, TEST["id"], TEST["profile"])
    RESULT = {"id": TEST["id"], "profile": TEST["profile"], "target": TEST["name"],
              "passed": PASSED, "exit_code": CODE, "log": str(LOG_FILE), "elapsed_ns": DURATION}
    if build_markers(OUTPUT.splitlines()) != TEST.get("build", []):
        RESULT["expected_build"] = TEST.get("build", [])
        RESULT["passed"] = False
    return RESULT


def supplemental_gaps(CTEST, BUILD_DIR):
    REQUIRED = {"formal_eskf.test_cases.TC-TOOL-test-cases-selection.host", "formal_eskf.tools.test_plan"}
    SETTINGS = build_options((BUILD_DIR / "CMakeCache.txt").read_text())
    if SETTINGS["FORMAL_ESKF_BUILD_EXAMPLES"]:
        REQUIRED.update(("formal_eskf.replay_geodesy", "formal_eskf.replay_session"))
    NAMES = [TEST["name"] for TEST in CTEST["tests"]]
    ERRORS = ["duplicate CTest target"] if len(NAMES) != len(set(NAMES)) else []
    return ERRORS + [f"missing CTest target: {NAME}" for NAME in sorted(REQUIRED.difference(NAMES))]


def check_ctest_results(FILE, TARGETS):
    # CTest can exit successfully when a selected test was skipped or disabled.
    try:
        SUITE = ET.parse(FILE).getroot()
    except (OSError, ET.ParseError) as ERROR:
        raise ValueError(f"missing or invalid CTest results: {ERROR}") from ERROR
    CASES = SUITE.findall("testcase")
    if SUITE.tag != "testsuite" or sorted(C.get("name", "") for C in CASES) != sorted(TARGETS):
        raise ValueError("CTest results differ from the selected targets")
    for CASE in CASES:
        if CASE.get("status") != "run" or any(CHILD.tag in ("skipped", "failure", "error") for CHILD in CASE):
            raise ValueError(f"CTest did not pass: {CASE.get('name')}")
    return {CASE.get("name"): CASE.findtext("system-out", "") for CASE in CASES}


def run_remaining_tests(CTEST, TESTS, BUILD_DIR, TIMEOUT, LOG_DIR):
    PLANNED_TARGETS = {TEST["name"] for TEST in TESTS}
    TARGETS = sorted({TEST["name"] for TEST in CTEST.get("tests", [])} - PLANNED_TARGETS)
    if not TARGETS:
        print("\nCTest: no additional targets")
        return None
    PATTERN = "^(" + "|".join(re.escape(NAME) for NAME in TARGETS) + ")$"
    JUNIT = LOG_DIR / "ctest.xml"
    COMMAND = ["ctest", "--test-dir", str(BUILD_DIR), "--output-on-failure", "--no-tests=error",
               "--output-junit", str(JUNIT),
               "--timeout", str(TIMEOUT), "-R", PATTERN]
    print(f"\nCTest: {len(TARGETS)} targets outside the case plan", flush=True)
    CODE, OUTPUT = run_command(COMMAND, REPO_DIR, TIMEOUT * len(TARGETS) + 30)
    if CODE == 0:
        try:
            check_ctest_results(JUNIT, TARGETS)
        except ValueError as ERROR:
            OUTPUT += f"\nERROR: {ERROR}\n"
            CODE = 1
    LOG_FILE = LOG_DIR / "ctest.log"
    LOG_FILE.write_text(OUTPUT)
    print(OUTPUT, end="" if OUTPUT.endswith("\n") else "\n", flush=True)
    return {"command": COMMAND, "targets": TARGETS, "exit_code": CODE, "log": str(LOG_FILE)}


def write_report(LOG_DIR, PLAN, RESULTS, ERRORS, ELAPSED, BUILD_DIR, TESTS, BUILD_PERFORMED,
                 NOT_SELECTED, ADDITIONAL_CTEST=None):
    CODE, HEAD = run_command(["git", "rev-parse", "HEAD"], REPO_DIR, 30)
    _, STATUS = run_command(["git", "status", "--short"], REPO_DIR, 30)
    FILES = set(PLAN_DIR.rglob("*.md"))
    FILES.update(REPO_DIR / SOURCE for CASE in PLAN.values() for SOURCE in CASE["sources"])
    FILES.update((REPO_DIR / "include/formal_eskf").rglob("*.hpp"))
    FILES.update(PATH for PATH in (REPO_DIR / "tests/support").rglob("*") if PATH.is_file())
    # The host resource case compiles a separate probe with the session fixtures.
    FILES.update((REPO_DIR / "tests/common").glob("*.cpp"))
    FILES.update((REPO_DIR / "tests/runtime/session").glob("*.hpp"))
    FILES.add(Path(__file__).resolve())
    FILES.update(PATH for PATH in (BUILD_DIR / "CMakeCache.txt", BUILD_DIR / "compile_commands.json")
                 if PATH.is_file())
    FILES.update(Path(TEST["command"][0]) for TEST in TESTS if Path(TEST["command"][0]).is_file())
    HASHES = {str(PATH): hashlib.sha256(PATH.read_bytes()).hexdigest() for PATH in sorted(FILES)}
    REPORT = {"scope": "Configured native core/runtime cases; not proof or target qualification",
              "head": HEAD.strip() if CODE == 0 else None, "working_tree": STATUS,
              "build_dir": str(BUILD_DIR), "build_performed": BUILD_PERFORMED,
              "freshness": "Build executed" if BUILD_PERFORMED else "Existing binaries; source freshness not checked",
              "file_sha256": HASHES, "plan": PLAN,
              "not_selected_sources": NOT_SELECTED,
              "results": RESULTS, "errors": ERRORS, "additional_ctest": ADDITIONAL_CTEST,
              "elapsed_seconds": ELAPSED}
    (LOG_DIR / "report.json").write_text(json.dumps(REPORT, indent=2) + "\n")


def case_label(TEST, PLAN):
    BACKENDS = {"eigen": "Eigen", "px4_matrix": "PX4 matrix", "cmsis_dsp": "CMSIS-DSP", "standard": "StandardMath"}
    BACKEND = BACKENDS.get(TEST["name"].rsplit(".", 1)[-1])
    PROFILE = f"{BACKEND}, {TEST['profile']}" if BACKEND else TEST["profile"]
    return f"{PLAN[TEST['id']]['name']} ({PROFILE})"


def argument_parser():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--build-dir", type=Path, default=REPO_DIR / "build/tests")
    PARSER.add_argument("--no-build", action="store_true", help="use an already configured and built profile")
    PARSER.add_argument("--jobs", type=int, default=2)
    PARSER.add_argument("--timeout", type=float, default=180, help="seconds per case or registry command")
    PARSER.add_argument("--case", action="append", default=[], help="run only these IDs after full registry checks")
    PARSER.add_argument("--list", action="store_true", help="list reconciled case/profile registrations")
    PARSER.add_argument("--ctest", action="store_true", help="also run remaining CTest targets (replay, PX4 and tools)")
    PARSER.add_argument("--retain", metavar="NAME", help="retain a fresh Linux/Ninja run under output/evidence")
    return PARSER


def main():
    PARSER = argument_parser()
    ARGS = PARSER.parse_args()
    if ARGS.jobs < 1 or not math.isfinite(ARGS.timeout) or ARGS.timeout <= 0:
        PARSER.error("jobs and timeout must be positive")
    if ARGS.ctest and (ARGS.case or ARGS.list):
        PARSER.error("--ctest cannot be combined with --case or --list")
    BUILD_DIR = ARGS.build_dir.resolve()
    if ARGS.retain is None:
        OUTPUT_DIR = REPO_DIR / "output/tests"
        OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        LOG_DIR = Path(tempfile.mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=OUTPUT_DIR))
        return run_tests(ARGS, BUILD_DIR, LOG_DIR)

    if ARGS.list or ARGS.no_build or BUILD_DIR.exists():
        PARSER.error("--retain requires execution with a fresh --build-dir")
    import run_evidence
    try:
        LOG_DIR = run_evidence.begin(ARGS.retain, sys.argv)
        STATUS = run_tests(ARGS, BUILD_DIR, LOG_DIR)
        run_evidence.finish(LOG_DIR, STATUS)
        return STATUS
    except (OSError, ValueError, KeyError, TypeError, subprocess.CalledProcessError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 2


def build_commands(ROOT, BUILD, JOBS, RETAIN):
    CONFIGURE = ["cmake", "-S", str(ROOT), "-B", str(BUILD), "-DBUILD_TESTING=ON",
                 "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    if RETAIN:
        CONFIGURE.extend(["-G", "Ninja"])
    return [[CONFIGURE, "configure"], [["cmake", "--build", str(BUILD), "--parallel", str(JOBS)], "build"]]


def run_tests(ARGS, BUILD_DIR, LOG_DIR):
    START = time.monotonic()
    try:
        PLAN = read_plan(PLAN_DIR, REPO_DIR)
        UNKNOWN = set(ARGS.case) - PLAN.keys()
        if UNKNOWN:
            raise ValueError("unknown requested IDs: " + ", ".join(sorted(UNKNOWN)))
        REVIEW_ONLY = sorted(ID for ID in set(ARGS.case) if PLAN[ID]["kind"] in ("Analysis", "Delegated"))
        if REVIEW_ONLY:
            OWNERS = "\n".join(f"{ID}: {PLAN[ID]['binding']}" for ID in REVIEW_ONLY)
            if not ARGS.list:
                raise ValueError(f"requested cases require separate review:\n{OWNERS}")
            print(OWNERS)
        if not ARGS.no_build:
            COMMANDS = build_commands(REPO_DIR, BUILD_DIR, ARGS.jobs, ARGS.retain)
            if ARGS.retain:
                (LOG_DIR / "build.json").write_text(json.dumps(COMMANDS, indent=2))
            for COMMAND, NAME in COMMANDS:
                print(f"{NAME.capitalize()} tests...", flush=True)
                CODE, OUTPUT = run_command(COMMAND, REPO_DIR, 1800)
                (LOG_DIR / f"{NAME}.log").write_text(OUTPUT)
                if CODE:
                    raise ValueError(f"{NAME} failed ({CODE}); see {LOG_DIR / (NAME + '.log')}")
        CODE, OUTPUT = run_command(["ctest", "--test-dir", str(BUILD_DIR), "--show-only=json-v1"], REPO_DIR, 30)
        if CODE:
            raise ValueError(f"CTest inventory failed ({CODE}): {OUTPUT}")
        (LOG_DIR / "ctest.json").write_text(OUTPUT)
        CTEST = json.loads(OUTPUT)
        if ARGS.retain:
            import run_evidence
            run_evidence.bind_native(LOG_DIR, BUILD_DIR, CTEST)
        TESTS, ERRORS, NOT_SELECTED = collect_tests(CTEST, PLAN, BUILD_DIR, ARGS.timeout, LOG_DIR)
        if ARGS.ctest:
            ERRORS.extend(supplemental_gaps(CTEST, BUILD_DIR))
        for ERROR in ERRORS:
            print(f"[Missing] {ERROR}")
        for ITEM in NOT_SELECTED:
            print(f"[Not selected] {ITEM['source']}: {ITEM['reason']}")
        SELECTED = [(I, T) for I, T in enumerate(TESTS) if not ARGS.case or T["id"] in ARGS.case]
        if ARGS.retain:
            run_evidence.write(LOG_DIR / "selection.json", {
                "cases": [[T["name"], T["id"], T["profile"]] for _, T in SELECTED], "ctest": ARGS.ctest})
        RESULTS = []
        for INDEX, TEST in SELECTED:
            LABEL = case_label(TEST, PLAN)
            if ARGS.list:
                print(f"{TEST['id']}: {LABEL}")
                continue
            RESULT = execute_case(TEST, ARGS.timeout, LOG_DIR / f"case-{INDEX:04d}.log")
            if ARGS.retain:
                RESULT["command"] = TEST["command"]
                RESULT["log_sha256"] = run_evidence.digest(Path(RESULT["log"]))
            RESULTS.append(RESULT)
            COLOR = PASS_COLOR if RESULT["passed"] else FAIL_COLOR
            print(f"{COLOR}[{'Pass' if RESULT['passed'] else 'Fail'}]{NO_COLOR} {LABEL}", flush=True)
            if not RESULT["passed"]:
                print(f"  Log: {RESULT['log']}")
        ADDITIONAL_CTEST = run_remaining_tests(CTEST, TESTS, BUILD_DIR, ARGS.timeout, LOG_DIR) if ARGS.ctest else None
        PASS_COUNT = sum(RESULT["passed"] for RESULT in RESULTS)
        FAIL_COUNT = len(RESULTS) - PASS_COUNT
        PARTIAL = sum(CASE["kind"] == "Partial" for CASE in PLAN.values())
        NON_EXECUTABLE = sum(CASE["kind"] in ("Analysis", "Delegated") for CASE in PLAN.values())
        ELAPSED = time.monotonic() - START
        GAP_COLOR = FAIL_COLOR if ERRORS else PASS_COLOR
        print(f"\nExecution: {PASS_COLOR}{PASS_COUNT} passed{NO_COLOR}, "
              f"{FAIL_COLOR}{FAIL_COUNT} failed{NO_COLOR}, "
              f"{GAP_COLOR}{len(ERRORS)} registration gaps{NO_COLOR}")
        print(f"Coverage: {len({T['id'] for T in TESTS})} registered IDs, {len(TESTS)} execution variants")
        print(f"Design: {len(PLAN)} IDs; {PARTIAL} partial acceptance, {NON_EXECUTABLE} analysis/delegated obligations")
        print(f"Total elapsed: {ELAPSED:.1f} s\nReport: {LOG_DIR / 'report.json'}")
        write_report(LOG_DIR, PLAN, RESULTS, ERRORS, ELAPSED, BUILD_DIR, TESTS, not ARGS.no_build,
                     NOT_SELECTED, ADDITIONAL_CTEST)
        CTEST_FAILED = ADDITIONAL_CTEST is not None and ADDITIONAL_CTEST["exit_code"] != 0
        return 2 if ERRORS else int(FAIL_COUNT != 0 or CTEST_FAILED)
    except (ValueError, OSError, KeyError) as ERROR:
        print(f"error: {ERROR}\nLogs: {LOG_DIR}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
