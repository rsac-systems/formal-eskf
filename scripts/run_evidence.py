"""Optional local run retention. A digest identifies a record, not a proof."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile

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


def begin(NAME, COMMAND):
    RUN = directory(NAME)
    RUN.mkdir(parents=True, mode=0o700)
    print(f"Retained run: {RUN}", file=sys.stderr)
    FILES = source_files()
    if any(FILE.is_symlink() or not FILE.is_file() for FILE in FILES):
        raise ValueError("incomplete or linked source snapshot")
    HASHES = {str(FILE): digest(FILE) for FILE in FILES}
    with tarfile.open(RUN / "source.tar", "x") as ARCHIVE:
        for FILE in FILES:
            ARCHIVE.add(FILE, arcname=FILE.relative_to(ROOT), recursive=False)
    HEAD = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    write(RUN / "source.json", {"command": COMMAND, "files": HASHES, "head": HEAD})
    return RUN


def bind_review(RUN):
    """Record the selected host entry points. Bootstrap tools before a retained review."""
    ELAN = Path(os.getenv("FORMAL_ESKF_ELAN_HOME", ROOT / "tools/elan"))
    TOOLS = {}
    for NAME, VARIABLE, LOCAL in (
            ("esbmc", "FORMAL_ESKF_ESBMC", ROOT / "tools/esbmc-8.4.0/bin/esbmc"),
            ("cppcheck", "FORMAL_ESKF_CPPCHECK", ROOT / "tools/cppcheck-2.21.0/source/cppcheck"),
            ("lake", None, ELAN / "bin/lake"), ("codex", "FORMAL_ESKF_CODEX", None)):
        SELECTED = os.getenv(VARIABLE) if VARIABLE else None
        PATH = shutil.which(SELECTED or (str(LOCAL) if LOCAL and os.access(LOCAL, os.X_OK) else NAME))
        if not PATH:
            raise ValueError(f"missing review tool: {NAME}")
        TOOLS[str(Path(PATH).absolute())] = digest(Path(PATH))
    write(RUN / "tools.json", TOOLS)


def bind_native(RUN, BUILD, INVENTORY):
    """Bind the configured commands before registry execution, including supplemental binaries."""
    CACHE = BUILD / "CMakeCache.txt"
    FILES = {CACHE, BUILD / "compile_commands.json", BUILD / "build.ninja",
             *BUILD.rglob("CTestTestfile.cmake")}
    for FILE in FILES:
        TARGET = RUN / "configuration" / FILE.relative_to(BUILD)
        TARGET.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(FILE, TARGET)
    PROGRAMS = {Path(sys.executable)}
    for KEY in ("CMAKE_CXX_COMPILER", "CMAKE_MAKE_PROGRAM", "CMAKE_COMMAND", "CMAKE_CTEST_COMMAND"):
        MATCH = re.search(rf"^{KEY}:[^=]+=(.+)$", CACHE.read_text(), re.MULTILINE)
        if not MATCH:
            raise ValueError(f"missing tool {KEY}")
        TOOL = shutil.which(MATCH[1])
        if not TOOL:
            raise ValueError(f"missing tool {MATCH[1]}")
        PROGRAMS.add(Path(TOOL))
    for TEST in INVENTORY["tests"]:
        for ARG in TEST["command"]:
            FILE = Path(ARG)
            if FILE.is_absolute() and FILE.is_file():
                PROGRAMS.add(FILE)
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
    SOURCES = json.loads((RUN / "source.json").read_text())["files"]
    if set(SOURCES) != set(map(str, source_files())):
        raise ValueError("source inventory changed")
    for NAME, HASH in SOURCES.items():
        if digest(Path(NAME)) != HASH:
            raise ValueError(f"source changed: {NAME}")
    for RECORD in ("native.json", "tools.json"):
        if (RUN / RECORD).exists():
            for NAME, HASH in json.loads((RUN / RECORD).read_text()).items():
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


def finish(RUN, STATUS):
    if not STATUS:
        check_inputs(RUN)
    RECORD = RUN / "manifest.json"
    write(RECORD, {"exit_code": STATUS, "artifacts": outputs(RUN)})
    print(f"Manifest SHA-256: {digest(RECORD)}", file=sys.stderr)


def check(RUN, EXPECTED):
    RECORD = RUN / "manifest.json"
    if digest(RECORD) != EXPECTED:
        raise ValueError("manifest does not match the retained digest")
    DATA = json.loads(RECORD.read_text())
    if DATA["exit_code"] != 0 or outputs(RUN) != DATA["artifacts"]:
        raise ValueError("failed run or changed artifacts")
    check_inputs(RUN)


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("operation", choices=("begin", "finish", "check"))
    PARSER.add_argument("name")
    PARSER.add_argument("values", nargs="+")
    ARGS = PARSER.parse_args()
    try:
        if ARGS.operation == "begin":
            RUN = begin(ARGS.name, ARGS.values)
            bind_review(RUN)
            print(RUN)
        elif ARGS.operation == "finish":
            finish(directory(ARGS.name), int(ARGS.values[0]))
        else:
            check(directory(ARGS.name), ARGS.values[0])
            print("Inputs and artifacts match the supplied digest. Review scope and assumptions separately.")
    except (ValueError, OSError, subprocess.CalledProcessError) as ERROR:
        sys.exit(f"error: {ERROR}")
