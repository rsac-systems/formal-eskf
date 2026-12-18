"""Optional local run retention. A digest identifies a record, not a proof."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import time

ROOT = Path(__file__).resolve().parents[1]


def digest(FILE):
    HASH = hashlib.sha256()
    with FILE.open("rb") as STREAM:
        for BLOCK in iter(lambda: STREAM.read(1024 * 1024), b""):
            HASH.update(BLOCK)
    return HASH.hexdigest()


def source_files():
    FILES = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT).decode().split("\0")
    return [ROOT / NAME for NAME in FILES if NAME]


def directory(NAME):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", NAME):
        raise ValueError("expected a new run name without path components")
    RUN = ROOT / "output/evidence" / NAME
    if RUN.resolve() != RUN:
        raise ValueError("retained runs must not follow symlinks")
    return RUN


def write(FILE, DATA):
    with FILE.open("x") as STREAM:
        json.dump(DATA, STREAM, indent=2, sort_keys=True)
        STREAM.write("\n")


def host_profile():
    """Coarse runtime identity, without recording user or machine names."""
    KEYS = ("LD_LIBRARY_PATH", "LD_PRELOAD", "LD_AUDIT", "LIBRARY_PATH", "CPATH", "CPLUS_INCLUDE_PATH")
    SEARCH = {K: hashlib.sha256(os.environb[K.encode()]).hexdigest() for K in KEYS if K in os.environ}
    return {"dependency_search": SEARCH, "os": sys.platform, "architecture": platform.machine(), "byte_order": sys.byteorder,
            "libc": list(platform.libc_ver()), "python": sys.version}


def begin(NAME, COMMAND, KIND="native"):
    START = time.monotonic_ns()
    RUN = directory(NAME)
    RUN.mkdir(parents=True, mode=0o700)
    print(f"Retained run: {RUN}", file=sys.stderr)
    write(RUN / "tools.json", selected_tools(KIND))
    FILES = source_files()
    if any(FILE.is_symlink() or not FILE.is_file() for FILE in FILES):
        raise ValueError("incomplete or linked source snapshot")
    HASHES = {str(FILE): digest(FILE) for FILE in FILES}
    with tarfile.open(RUN / "source.tar", "x") as ARCHIVE:
        for FILE in FILES:
            ARCHIVE.add(FILE, arcname=FILE.relative_to(ROOT), recursive=False)
    HEAD = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    SOURCE = {"command": COMMAND, "files": HASHES, "head": HEAD, "kind": KIND,
              "host": host_profile(), "start_monotonic_ns": START}
    if KIND == "review":
        SOURCE["agent"] = {"requested_model": os.getenv("FORMAL_ESKF_REVIEW_MODEL") or None,
                           "reasoning": os.getenv("REASONING_LEVEL") or "high"}
    write(RUN / "source.json", SOURCE)
    return RUN


def selected_tools(KIND):
    """Bind each role to the executable the runner would select on this host."""
    COMMANDS = {"python": sys.executable}
    if KIND == "native":
        COMMANDS.update({NAME: NAME for NAME in ("cmake", "ctest", "ninja", "ldd")})
    elif KIND == "review":
        ELAN = Path(os.getenv("FORMAL_ESKF_ELAN_HOME") or ROOT / "tools/elan")
        COMMANDS["cxx"] = os.getenv("CXX") or "c++"
        PIN = ROOT / "formal/lean/lean-toolchain"
        if PIN.is_file():
            VERSION = PIN.read_text().strip().replace("/", "--").replace(":", "---")
            for TOOL in ("lake", "lean"):
                COMMANDS["pinned_" + TOOL] = str(ELAN / "toolchains" / VERSION / "bin" / TOOL)
        for NAME, VARIABLE, LOCAL in (
                ("esbmc", "FORMAL_ESKF_ESBMC", ROOT / "tools/esbmc-8.4.0/bin/esbmc"),
                ("cppcheck", "FORMAL_ESKF_CPPCHECK", ROOT / "tools/cppcheck-2.21.0/source/cppcheck"),
                ("lake", None, ELAN / "bin/lake"), ("codex", "FORMAL_ESKF_CODEX", None)):
            SELECTED = os.getenv(VARIABLE) if VARIABLE else None
            COMMANDS[NAME] = SELECTED or (str(LOCAL) if LOCAL and os.access(LOCAL, os.X_OK) else NAME)
    else:
        raise ValueError(f"unknown run kind: {KIND}")

    TOOLS = {}
    for NAME, COMMAND in COMMANDS.items():
        FOUND = shutil.which(COMMAND)
        if not FOUND:
            raise ValueError(f"missing {KIND} tool: {NAME}")
        FILE = Path(FOUND).absolute()
        TOOLS[NAME] = {"path": str(FILE), "resolved": str(FILE.resolve(strict=True)), "sha256": digest(FILE)}
    return TOOLS


def configured_tools(CACHE, *, DETACHED=False):
    PROGRAMS = set() if DETACHED else {Path(sys.executable)}
    TEXT = CACHE.read_text()
    for KEY in ("CMAKE_CXX_COMPILER", "CMAKE_MAKE_PROGRAM", "CMAKE_COMMAND", "CMAKE_CTEST_COMMAND"):
        MATCH = re.search(rf"^{KEY}:[^=]+=(.+)$", TEXT, re.MULTILINE)
        if not MATCH:
            raise ValueError(f"missing tool {KEY}")
        TOOL = MATCH[1] if DETACHED else shutil.which(MATCH[1])
        if not TOOL:
            raise ValueError(f"missing tool {MATCH[1]}")
        PROGRAMS.add(Path(TOOL))
    return PROGRAMS


def command_files(INVENTORY):
    PROGRAMS = set()
    for TEST in INVENTORY["tests"]:
        for ARG in TEST["command"]:
            FILE = Path(ARG)
            if FILE.is_absolute() and FILE.is_file():
                PROGRAMS.add(FILE)
    return PROGRAMS


def configuration_files(BUILD):
    return {BUILD / "CMakeCache.txt", BUILD / "compile_commands.json", BUILD / "build.ninja",
            *BUILD.rglob("CTestTestfile.cmake")}


def bind_native(RUN, BUILD, INVENTORY):
    """Bind the configured commands before registry execution, including supplemental binaries."""
    CACHE = BUILD / "CMakeCache.txt"
    FILES = configuration_files(BUILD)
    for FILE in FILES:
        TARGET = RUN / "configuration" / FILE.relative_to(BUILD)
        TARGET.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(FILE, TARGET)
    PROGRAMS = configured_tools(CACHE) | command_files(INVENTORY)
    DEPS = subprocess.check_output(["ninja", "-C", str(BUILD), "-t", "deps"], text=True)
    if "(STALE)" in DEPS or "(VALID)" not in DEPS:
        raise ValueError("missing or stale compiler dependencies")
    FILES.update((BUILD / LINE.strip()).absolute() for LINE in DEPS.splitlines() if LINE.startswith("    "))
    FILES.update(PROGRAMS)
    for PROGRAM in sorted(PROGRAMS):
        if PROGRAM.is_relative_to(BUILD):
            TARGET = RUN / "executables" / PROGRAM.relative_to(BUILD)
            TARGET.parent.mkdir(exist_ok=True, parents=True)
            shutil.copy2(PROGRAM, TARGET)
        with PROGRAM.open("rb") as STREAM:
            if STREAM.read(4) != b"\x7fELF":
                continue
        LIBS = subprocess.check_output(["ldd", str(PROGRAM)], text=True)
        if "not found" in LIBS:
            raise ValueError(f"missing library for {PROGRAM}")
        FILES.update(Path(PATH) for PATH in re.findall(r"(/[^\n]+?) \(0x", LIBS))
    write(RUN / "native.json", {str(FILE): digest(FILE) for FILE in sorted(FILES)})


def check_inputs(RUN):
    SOURCE = json.loads((RUN / "source.json").read_text())
    if SOURCE.get("host") != host_profile():
        raise ValueError("missing or incompatible host profile")
    SOURCES = SOURCE["files"]
    if not SOURCES or set(SOURCES) != set(map(str, source_files())):
        raise ValueError("source inventory changed")
    for NAME, HASH in SOURCES.items():
        if Path(NAME).is_symlink() or digest(Path(NAME)) != HASH:
            raise ValueError(f"source changed: {NAME}")
    if json.loads((RUN / "tools.json").read_text()) != selected_tools(SOURCE["kind"]):
        raise ValueError("selected tool identity changed")
    if SOURCE["kind"] == "native" and (RUN / "native.json").exists():
        INPUTS = json.loads((RUN / "native.json").read_text())
        if not INPUTS:
            raise ValueError("empty input binding: native.json")
        for NAME, HASH in INPUTS.items():
            if digest(Path(NAME)) != HASH:
                raise ValueError(f"input changed: {NAME}")


def outputs(RUN):
    HASHES = {}
    for FILE in sorted(RUN.rglob("*")):
        if FILE.is_symlink():
            raise ValueError(f"linked run artifact: {FILE}")
        if FILE.is_file() and FILE != RUN / "manifest.json":
            HASHES[str(FILE.relative_to(RUN))] = digest(FILE)
    return HASHES


def check_native(RUN, *, SNAPSHOT=None, ORIGINAL=None, STATUS=0):
    """Reconcile raw execution records with the pre-run inventory and build."""
    import verify_tests as native

    DETACHED = SNAPSHOT is not None
    ORIGINAL = ORIGINAL or RUN
    ROOT_DIR = SNAPSHOT or native.REPO_DIR
    PLAN_DIR = ROOT_DIR / "docs/spec/verification/tests" if DETACHED else native.PLAN_DIR
    PLAN = json.loads((RUN / "selection.json").read_text())
    REPORT = json.loads((RUN / "report.json").read_text())
    RESULTS = REPORT["results"]
    EXPECTED = [tuple(ITEM) for ITEM in PLAN["cases"]]
    ACTUAL = [(R["target"], R["id"], R["profile"]) for R in RESULTS]
    if (not EXPECTED or len(set(EXPECTED)) != len(EXPECTED) or ACTUAL != EXPECTED
            or REPORT["errors"] or REPORT["build_performed"] is not True):
        raise ValueError("incomplete or inconsistent native case inventory")
    if len({R["log"] for R in RESULTS}) != len(RESULTS):
        raise ValueError("duplicate native case log")

    INPUTS = json.loads((RUN / "native.json").read_text())
    BUILD = Path(REPORT["build_dir"])
    CACHE = RUN / "configuration/CMakeCache.txt"
    CONFIG = RUN / "configuration"
    for FILE in configuration_files(CONFIG if DETACHED else BUILD):
        NAME = FILE.relative_to(CONFIG if DETACHED else BUILD)
        COPY = CONFIG / NAME
        if not COPY.is_file() or INPUTS.get(str(BUILD / NAME)) != digest(COPY):
            raise ValueError(f"retained configuration differs from build: {NAME}")
    if not set(map(str, configured_tools(CACHE, DETACHED=DETACHED))) <= INPUTS.keys():
        raise ValueError("missing configured tool digest")
    SETTINGS = native.build_options(CACHE.read_text())
    INVENTORY = json.loads((RUN / "ctest.json").read_text())
    if not DETACHED and not set(map(str, command_files(INVENTORY))) <= INPUTS.keys():
        raise ValueError("missing retained executable or script digest")
    TESTS = INVENTORY["tests"]
    TARGETS = {T["name"]: T for T in TESTS}
    if len(TARGETS) != len(TESTS):
        raise ValueError("duplicate CTest target")

    # A result and its selection can agree while both omit an entire profile.
    # Rebuild the selection independently from the archived listings and original request.
    SOURCE = json.loads((RUN / "source.json").read_text())
    if REPORT["head"] != SOURCE["head"]:
        raise ValueError("native report and captured revision differ")
    REQUEST = SOURCE["command"]
    try:
        ARGS = native.argument_parser().parse_args(REQUEST[1:])
    except SystemExit as ERROR:
        raise ValueError("invalid retained test request") from ERROR
    if ARGS.list or ARGS.no_build or (ARGS.case and ARGS.ctest):
        raise ValueError("invalid retained test request")
    DESIGN = native.read_plan(PLAN_DIR, ROOT_DIR)
    REGISTERED, ERRORS, OMITTED = native.collect_tests(
        INVENTORY, DESIGN, CONFIG, None, RUN, ARCHIVED=True, REGISTRATIONS=PLAN_DIR / "registrations.md")
    WANTED = [(T["name"], T["id"], T["profile"]) for T in REGISTERED
              if not ARGS.case or T["id"] in ARGS.case]
    if (ERRORS or WANTED != EXPECTED or ARGS.ctest != PLAN["ctest"]
            or set(ARGS.case) - {T[1] for T in WANTED}
            or REPORT["plan"] != DESIGN or REPORT["not_selected_sources"] != OMITTED):
        raise ValueError("retained selection differs from original request, design or registry")

    BUILDS = {}
    for NAME in {R["target"] for R in RESULTS}:
        if NAME not in TARGETS:
            raise ValueError(f"missing configured target: {NAME}")
        TEST = TARGETS[NAME]
        PROGRAM = Path(TEST["command"][0])
        # Compiled targets have archived copies. A script-driven target
        # uses its recorded host interpreter and the original command.
        BINARY = PROGRAM
        if PROGRAM.is_relative_to(BUILD):
            RELATIVE = PROGRAM.relative_to(BUILD)
            if ".." in RELATIVE.parts:
                raise ValueError("invalid executable path")
            BINARY = RUN / "executables" / RELATIVE
        elif DETACHED:
            BINARY = None
        if str(PROGRAM) not in INPUTS or (BINARY and digest(BINARY) != INPUTS[str(PROGRAM)]):
            raise ValueError(f"retained executable differs from configured target: {NAME}")
        PROPERTIES = {P["name"]: P["value"] for P in TEST["properties"]}
        BUILDS[NAME] = native.expected_build(NAME, PROPERTIES.get("LABELS", []), SETTINGS)

    OUTCOMES = []
    for R in RESULTS:
        NAME, ID, PROFILE = R["target"], R["id"], R["profile"]
        COMMAND = TARGETS[NAME]["command"] + ["--case", ID, "--profile", PROFILE]
        LOG = RUN / Path(R["log"]).name
        if (R["command"] != COMMAND or Path(R["log"]).parent != ORIGINAL
                or digest(LOG) != R["log_sha256"]):
            raise ValueError(f"invalid native result: {ID}")
        OUTPUT = LOG.read_text()
        CODE = R["exit_code"]
        PASSED = (CODE == 0 and native.case_passed(OUTPUT, ID, PROFILE)
                  and native.build_markers(OUTPUT.splitlines()) == BUILDS[NAME])
        if type(CODE) is not int or PASSED is not R["passed"] or (not STATUS and not PASSED):
            raise ValueError(f"native log disagrees with selection or build: {ID}")
        # A process failure or timeout alone does not establish a failed assertion.
        FAILED = (CODE == 1 and native.case_result(OUTPUT, ID, PROFILE, "FAIL")
                  and native.build_markers(OUTPUT.splitlines()) == BUILDS[NAME])
        OUTCOMES.append("pass" if PASSED else "fail" if FAILED else "incomplete")

    EXTRA = REPORT["additional_ctest"]
    if PLAN["ctest"]:
        REMAINING = sorted(TARGETS.keys() - BUILDS.keys())
        if (not REMAINING or not EXTRA or type(EXTRA["exit_code"]) is not int
                or (EXTRA["exit_code"] and not STATUS) or EXTRA["targets"] != REMAINING
                or EXTRA["log"] != str(ORIGINAL / "ctest.log") or not (RUN / "ctest.log").is_file()):
            raise ValueError("inconsistent supplemental CTest selection")
        if not EXTRA["exit_code"]:
            native.check_ctest_results(RUN / "ctest.xml", REMAINING)
    elif EXTRA is not None:
        raise ValueError("unexpected supplemental CTest result")
    return OUTCOMES


def check_review_executions(RUN):
    """Rebuild the expected selection without running the solver."""
    # A shared omission in both TSVs and the log must not shrink the scope.
    COMMAND = [ROOT / "scripts/verify_esbmc.sh", "current", "--list"]
    PLAN = subprocess.check_output(COMMAND, cwd=ROOT).splitlines()
    if not PLAN or len(set(PLAN)) != len(PLAN) or any(
            not re.fullmatch(rb"PLAN\t[^\t]+\t[^\t]+\t[^\t]+", LINE) for LINE in PLAN):
        raise ValueError("invalid ESBMC plan")
    ROWS = sorted(LINE.removeprefix(b"PLAN\t") for LINE in PLAN)
    EXPECTED = b"".join(ROW + b"\n" for ROW in ROWS)
    for NAME in ("expected-executions.tsv", "actual-executions.tsv"):
        if (RUN / NAME).read_bytes() != EXPECTED:
            raise ValueError("inconsistent review inventories")

    # The two TSVs omit exit codes. Recover those from the original records.
    OBSERVED = []
    with (RUN / "esbmc.log").open("rb") as LOG:
        for LINE in LOG:
            FIELDS = LINE.rstrip(b"\r\n").split(b"\t")
            if FIELDS[0] != b"RESULT":
                continue
            if len(FIELDS) != 5 or FIELDS[-1] != b"0":
                raise ValueError("failed or malformed ESBMC result")
            OBSERVED.append(b"\t".join(FIELDS[1:4]))
    if sorted(OBSERVED) != ROWS:
        raise ValueError("ESBMC results differ from the retained execution inventory")


def check_review(RUN, SNAPSHOT=None):
    """Reconcile retained results with the runner-owned scope and original audit."""
    check_review_executions(RUN)
    REVIEW = json.loads((RUN / "review.json").read_text())
    AUDIT = json.loads((RUN / "audit.json").read_text())
    MAP = json.loads(((SNAPSHOT or ROOT) / "formal/agent-review/traceability-map.json").read_text())
    OUTSIDE = MAP["outside_review"]
    IDS = [R["id"] for R in MAP["requirements"]]
    SCOPE = {"canonical": len(IDS) + sum(len(G) for G in OUTSIDE.values()),
             "esbmc_selection": "current", "outside_review": OUTSIDE}
    if not IDS or REVIEW.pop("scope") != SCOPE or [R["id"] for R in REVIEW["requirements"]] != IDS:
        raise ValueError("review scope differs from the traceability map")
    for ITEM in MAP["requirements"]:
        if not all(ITEM["references"].get(LAYER) for LAYER in ("spec", "cpp", "lean", "esbmc")):
            raise ValueError(f"unmapped review layer for {ITEM['id']}")
    TOOLS = REVIEW.pop("tool_results")
    if ([T["tool"] for T in TOOLS] != ["lean", "esbmc", "cppcheck", "asan_ubsan"]
            or any(T["status"] != "pass" or T["exit_code"] != 0 for T in TOOLS)):
        raise ValueError("missing or unsuccessful review tool")
    if REVIEW.pop("overall") != "pass" or any(R["classification"] != "PASS" for R in REVIEW["requirements"]):
        raise ValueError("review did not pass")
    if REVIEW != AUDIT:
        raise ValueError("review differs from the recorded audit")


def require_artifacts(RUN, KIND):
    REQUIRED = {"source.tar", "source.json", "tools.json"}
    if KIND == "native":
        REQUIRED.update(("native.json", "selection.json", "report.json", "ctest.json", "build.json",
                         "configure.log", "build.log", "configuration/CMakeCache.txt"))
    elif KIND == "review":
        REQUIRED.update(("commands.log", "lean.log", "esbmc.log", "cppcheck.log",
                         "sanitizers.log", "expected-executions.tsv", "actual-executions.tsv",
                         "prompt.txt", "codex.log", "audit-schema.json", "audit.json", "review.json"))
    else:
        raise ValueError("unknown retained run kind")
    for NAME in sorted(REQUIRED):
        if not (RUN / NAME).is_file():
            raise ValueError(f"missing required artifact: {NAME}")


def check_result(RUN, KIND):
    """Check completeness before sealing. Each runner owns its semantic verdict."""
    require_artifacts(RUN, KIND)
    if KIND == "native":
        check_native(RUN)
    else:
        check_review(RUN)


def finish(RUN, STATUS):
    SOURCE = json.loads((RUN / "source.json").read_text())
    ELAPSED = time.monotonic_ns() - SOURCE["start_monotonic_ns"]
    if ELAPSED < 0:
        raise ValueError("invalid run duration")
    if not STATUS:
        check_inputs(RUN)
        check_result(RUN, SOURCE["kind"])
    RECORD = RUN / "manifest.json"
    write(RECORD, {"exit_code": STATUS, "elapsed_ns": ELAPSED, "artifacts": outputs(RUN)})
    print(f"Manifest SHA-256: {digest(RECORD)}", file=sys.stderr)


def check(RUN, EXPECTED):
    RECORD = RUN / "manifest.json"
    if digest(RECORD) != EXPECTED:
        raise ValueError("manifest does not match the retained digest")
    DATA = json.loads(RECORD.read_text())
    if DATA["exit_code"] != 0 or outputs(RUN) != DATA["artifacts"]:
        raise ValueError("failed run or changed artifacts")
    check_inputs(RUN)
    check_result(RUN, json.loads((RUN / "source.json").read_text()).get("kind"))


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("operation", choices=("begin", "finish", "check"))
    PARSER.add_argument("name")
    PARSER.add_argument("values", nargs="+")
    ARGS = PARSER.parse_args()
    try:
        if ARGS.operation == "begin":
            RUN = begin(ARGS.name, ARGS.values, "review")
            print(RUN)
        elif ARGS.operation == "finish":
            finish(directory(ARGS.name), int(ARGS.values[0]))
        else:
            check(directory(ARGS.name), ARGS.values[0])
            print("Inputs and artifacts match the supplied digest. Review scope and assumptions separately.")
    except (ValueError, OSError, KeyError, TypeError, subprocess.CalledProcessError) as ERROR:
        sys.exit(f"error: {ERROR}")
