#!/usr/bin/env python3
"""Package one retained run, inspect it offline or compare two independent native runs."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile

import run_evidence as local
import verify_tests as native


def read(FILE):
    return json.loads(FILE.read_text(encoding="utf-8"))


def fingerprint(DATA):
    return hashlib.sha256(json.dumps(DATA, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def require_digest(FILE, EXPECTED):
    if FILE.is_symlink() or not FILE.is_file() or local.digest(FILE) != EXPECTED:
        raise ValueError(f"missing or changed evidence: {FILE.name}")


def snapshot(RUN, SOURCE, DEST):
    """Read regular files only. Never install permissions or execute an archive member."""
    ROOT = Path(os.path.commonpath(list(SOURCE["files"])))
    FILES = {Path(K).relative_to(ROOT).as_posix(): V for K, V in SOURCE["files"].items()}
    if not ROOT.is_absolute() or ".." in ROOT.parts or "scripts/run_evidence.py" not in FILES:
        raise ValueError("invalid source root")
    SEEN = set()
    with tarfile.open(RUN / "source.tar", "r:") as TAR:
        for MEMBER in TAR:
            NAME = MEMBER.name
            RELATIVE = Path(NAME)
            if (not MEMBER.isfile() or NAME not in FILES or NAME in SEEN
                    or RELATIVE.is_absolute() or ".." in RELATIVE.parts or str(RELATIVE) != NAME):
                raise ValueError(f"invalid source member: {NAME}")
            SEEN.add(NAME)
            FILE = DEST / RELATIVE
            FILE.parent.mkdir(parents=True, exist_ok=True)
            with TAR.extractfile(MEMBER) as INPUT, FILE.open("xb") as OUTPUT:
                shutil.copyfileobj(INPUT, OUTPUT)
            require_digest(FILE, FILES[NAME])
    if SEEN != FILES.keys():
        raise ValueError("incomplete source snapshot")
    return ROOT, FILES


def native_profile(RUN, SOURCE, ROOT, SNAPSHOT, STATUS):
    REPORT = read(RUN / "report.json")
    BUILD = Path(REPORT["build_dir"])
    try:
        REQUEST = native.argument_parser().parse_args(SOURCE["command"][1:])
    except SystemExit as ERROR:
        raise ValueError("invalid native request") from ERROR
    if not REQUEST.retain or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", REQUEST.retain):
        raise ValueError("missing retained run identity")
    if (not BUILD.is_absolute() or ".." in BUILD.parts or BUILD == ROOT or
            read(RUN / "build.json") != native.build_commands(ROOT, BUILD, REQUEST.jobs, True)):
        raise ValueError("build commands differ from request")
    ORIGINAL = ROOT / "output/evidence" / REQUEST.retain
    INPUTS = read(RUN / "native.json")
    if REPORT["working_tree"]:
        raise ValueError("release candidate requires a clean source checkout")
    for NAME, HASH in REPORT["file_sha256"].items():
        if HASH != INPUTS.get(NAME, SOURCE["files"].get(NAME)):
            raise ValueError(f"report input does not match captured file: {NAME}")
    for NAME in SOURCE["files"].keys() & INPUTS.keys():
        if INPUTS[NAME] != SOURCE["files"][NAME]:
            raise ValueError(f"compiled source differs from snapshot: {NAME}")
    for FILE in (RUN / "executables").rglob("*"):
        if FILE.is_file():
            require_digest(FILE, INPUTS.get(str(BUILD / FILE.relative_to(RUN / "executables"))))
    for TEST in read(RUN / "ctest.json")["tests"]:
        PROGRAM = Path(TEST["command"][0])
        if PROGRAM.is_relative_to(BUILD):
            REL = PROGRAM.relative_to(BUILD)
            if ".." in REL.parts:
                raise ValueError("invalid target path")
            require_digest(RUN / "executables" / REL, INPUTS.get(str(PROGRAM)))
        elif str(PROGRAM) not in INPUTS:
            raise ValueError("unbound external interpreter")

    OUTCOMES = local.check_native(RUN, SNAPSHOT=SNAPSHOT, ORIGINAL=ORIGINAL, STATUS=STATUS)
    RESULT = "fail" if "fail" in OUTCOMES else "incomplete" if "incomplete" in OUTCOMES else "pass"
    SUPPLEMENT = REPORT["additional_ctest"]
    if SUPPLEMENT and SUPPLEMENT["exit_code"] and RESULT == "pass":
        RESULT = "incomplete"
    if STATUS and RESULT == "pass":
        raise ValueError("failed run cannot have only successful results")

    # Compare rebuilds by inputs and behavior. Paths, timings and binary layout can vary.
    def normalize(TEXT):
        return TEXT.replace(str(BUILD), "<build>").replace(str(ROOT), "<source>")

    EXTERNAL = {NAME: H for NAME, H in INPUTS.items()
                if not Path(NAME).is_relative_to(BUILD) and NAME not in SOURCE["files"]}
    CONFIG = RUN / "configuration"
    SETTINGS = native.build_options((CONFIG / "CMakeCache.txt").read_text())
    OPTIONS = {K: V for K, V in SETTINGS.items() if K.startswith(("ESKF_", "FORMAL_ESKF_"))}
    PROFILE = {"options": OPTIONS, "type": SETTINGS.get("CMAKE_BUILD_TYPE"),
               "commands": fingerprint(normalize((CONFIG / "compile_commands.json").read_text())),
               "dependencies": fingerprint(EXTERNAL), "selection": fingerprint(read(RUN / "selection.json"))}
    if SUPPLEMENT:
        PROFILE["supplement"] = {K: SUPPLEMENT[K] for K in ("targets", "exit_code")}
    return RESULT, PROFILE, OUTCOMES


def review_steps(RUN, STATUS, SNAPSHOT):
    """A tool exit, a semantic classification and a review verdict are distinct."""
    SOURCE = read(RUN / "source.json")
    INFO = {"agent": SOURCE.get("agent"), "stages": []}
    STEPS = RUN / "steps.jsonl"
    if not STEPS.exists():
        if STATUS:
            return INFO
        raise ValueError("no review stage identities")
    STAGES = [json.loads(LINE) for LINE in STEPS.read_text().splitlines()]
    LOGS = ["lean.log", "esbmc.log", "cppcheck.log", "sanitizers.log", "codex.log"]
    if [S["log"] for S in STAGES] != LOGS[:len(STAGES)]:
        raise ValueError("invalid review stage order")
    COMMANDS = [["verify_lean.sh", "--wfail"], ["verify_esbmc.sh", "current"],
                ["verify_cppcheck.sh"], ["verify_asan.sh"]]
    for STEP, REQUIRED in zip(STAGES, COMMANDS):
        CMD = STEP["command"]
        if not CMD or [Path(CMD[0]).name, *CMD[1:]] != REQUIRED:
            raise ValueError("inconsistent verifier command")
    for STEP in STAGES:
        if (type(STEP["exit_code"]) is not int or type(STEP["elapsed_seconds"]) is not int
                or STEP["elapsed_seconds"] < 0
                or not STEP["command"] or not (RUN / STEP["log"]).is_file()):
            raise ValueError("invalid review stage record")
    INFO["stages"] = STAGES
    if len(STAGES) != len(LOGS) or not (RUN / "review.json").is_file():
        if not STATUS:
            raise ValueError("incomplete review")
        return INFO
    REPORT = read(RUN / "review.json")
    AGENT = SOURCE["agent"]
    COMMAND = STAGES[-1]["command"]
    MODEL = COMMAND[COMMAND.index("--model") + 1] if "--model" in COMMAND else None
    if (MODEL != AGENT["requested_model"] or
            f'model_reasoning_effort="{AGENT["reasoning"]}"' not in COMMAND):
        raise ValueError("inconsistent agent request")
    TOOLS = REPORT["tool_results"]
    if ([T["tool"] for T in TOOLS] != ["lean", "esbmc", "cppcheck", "asan_ubsan"]
            or [T["exit_code"] for T in TOOLS] != [S["exit_code"] for S in STAGES[:-1]]):
        raise ValueError("review tool exit mismatch")
    if not STATUS:
        if not MODEL:
            raise ValueError("release review requires an explicit model selection")
        if any(S["exit_code"] for S in STAGES):
            raise ValueError("unsuccessful stage in passing review")
        local.check_review(RUN, SNAPSHOT)
        INFO["result"] = "pass"
    elif REPORT["overall"] == "fail":
        INFO["result"] = "fail"
    return INFO


def describe(RUN, DIGEST, SNAPSHOT):
    require_digest(RUN / "manifest.json", DIGEST)
    MANIFEST = read(RUN / "manifest.json")
    if MANIFEST["artifacts"] != local.outputs(RUN):
        raise ValueError("run artifacts differ from manifest")
    STATUS = MANIFEST["exit_code"]
    if type(STATUS) is not int or type(MANIFEST["elapsed_ns"]) is not int or MANIFEST["elapsed_ns"] < 0:
        raise ValueError("invalid status or duration")
    SOURCE = read(RUN / "source.json")
    ROOT, FILES = snapshot(RUN, SOURCE, SNAPSHOT)
    KIND = SOURCE["kind"]
    TOOLS = read(RUN / "tools.json")
    ROLES = {"native": {"cmake", "ctest", "ninja", "ldd"}, "review": {"lake", "pinned_lake", "pinned_lean", "esbmc", "cppcheck", "codex", "cxx"}}
    if not (ROLES[KIND] | {"python"}).issubset(TOOLS) or any(
            not re.fullmatch("[0-9a-f]{64}", T["sha256"]) for T in TOOLS.values()):
        raise ValueError("missing or invalid tool identities")
    INDEX = {"format": 1, "kind": KIND, "manifest": DIGEST, "exit_code": STATUS,
             "elapsed_ns": MANIFEST["elapsed_ns"], "revision": SOURCE["head"],
             "sources": fingerprint(FILES), "host": SOURCE["host"], "tools": TOOLS,
             "command": SOURCE["command"], "result": "incomplete"}
    if STATUS == 0:
        local.require_artifacts(RUN, KIND)
    if KIND == "native":
        if STATUS == 0 or (STATUS == 1 and (RUN / "report.json").is_file()):
            OUTCOME, PROFILE, CASES = native_profile(RUN, SOURCE, ROOT, SNAPSHOT, STATUS)
            INDEX.update(result=OUTCOME, profile=PROFILE, cases=CASES)
    else:
        INDEX.update(review_steps(RUN, STATUS, SNAPSHOT))
    return INDEX


@contextmanager
def verified(ARCHIVE, EXPECTED):
    """Trust starts with the caller's separate digest, never an archive-supplied checksum."""
    if ARCHIVE.is_symlink() or {F.name for F in ARCHIVE.iterdir()} != {"index.json", "run"}:
        raise ValueError("invalid evidence directory")
    INDEX = ARCHIVE / "index.json"
    RUN = ARCHIVE / "run"
    if RUN.is_symlink():
        raise ValueError("linked evidence directory")
    require_digest(INDEX, EXPECTED)
    DECLARED = read(INDEX)
    with tempfile.TemporaryDirectory() as TEMP:
        SOURCE = Path(TEMP)
        ACTUAL = describe(RUN, DECLARED["manifest"], SOURCE)
        if fingerprint(ACTUAL) != fingerprint(DECLARED):
            raise ValueError("archive summary differs from recorded execution")
        yield ACTUAL, SOURCE


def pack(RUN, DIGEST, DEST):
    require_digest(RUN / "manifest.json", DIGEST)
    if RUN.is_symlink():
        raise ValueError("linked run")
    if local.outputs(RUN) != read(RUN / "manifest.json")["artifacts"]:
        raise ValueError("changed artifacts")
    DEST = DEST.absolute()
    if DEST.resolve().is_relative_to(RUN.resolve()):
        raise ValueError("archive destination inside retained run")
    DEST.parent.mkdir(parents=True, exist_ok=True)
    if DEST.exists() or DEST.is_symlink():
        raise ValueError("archive destination already exists")
    with tempfile.TemporaryDirectory(dir=DEST.parent) as TEMP:
        STAGING = Path(TEMP) / "archive"
        COPY = STAGING / "run"
        shutil.copytree(RUN, COPY, symlinks=True)
        INDEX = describe(COPY, DIGEST, Path(TEMP) / "source")
        local.write(STAGING / "index.json", INDEX)
        STAGING.rename(DEST)
    return local.digest(DEST / "index.json")


def compare(REFERENCE, REPLAY):
    if REFERENCE["kind"] != "native" or REFERENCE["manifest"] == REPLAY["manifest"]:
        raise ValueError("need two distinct native executions")
    for FIELD in ("kind", "revision", "sources", "tools", "host", "profile", "result", "cases"):
        if FIELD not in REFERENCE or REFERENCE[FIELD] != REPLAY.get(FIELD):
            raise ValueError(f"reproduction mismatch: {FIELD}")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    COMMANDS = PARSER.add_subparsers(dest="mode", required=True)
    PACK = COMMANDS.add_parser("pack")
    PACK.add_argument("name")
    PACK.add_argument("manifest_digest")
    PACK.add_argument("destination", type=Path)
    for MODE in ("check", "compare"):
        CMD = COMMANDS.add_parser(MODE)
        CMD.add_argument("archive", type=Path)
        CMD.add_argument("digest")
        if MODE == "compare":
            CMD.add_argument("replay", type=Path)
            CMD.add_argument("replay_digest")
    ARGS = PARSER.parse_args()
    if ARGS.mode == "pack":
        RUN = local.directory(ARGS.name)
        require_digest(RUN / "manifest.json", ARGS.manifest_digest)
        if read(RUN / "manifest.json")["exit_code"] == 0:
            local.check(RUN, ARGS.manifest_digest)
        print(pack(RUN, ARGS.manifest_digest, ARGS.destination))
        return
    with verified(ARGS.archive, ARGS.digest) as (INDEX, _):
        if ARGS.mode == "compare":
            with verified(ARGS.replay, ARGS.replay_digest) as (REPLAY, _):
                compare(INDEX, REPLAY)
                print("Native execution inputs and outcomes match.")
        print(f"Verified archive. Recorded {INDEX['kind']} outcome: {INDEX['result']}")
        if INDEX["result"] != "pass":
            sys.exit(2)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError, tarfile.TarError, subprocess.CalledProcessError) as ERROR:
        sys.exit(f"error: {ERROR}")
