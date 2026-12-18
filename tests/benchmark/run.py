"""Freeze or compare the six deterministic InsSession GNSS scenarios."""

import argparse
import hashlib
import json
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

sys.dont_write_bytecode = True

import baseline
import numpy as np
import pyproj
from score import assess, check_peaks, read_output, require
from trajectory import GAPS, LOSS_S, MOTIONS, START_US, inputs, motion

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
MODULE = ROOT / "apps/px4/module"
PROFILE = "ins-gnss-250hz"
TOOLS = [HERE / NAME for NAME in ("run.py", "trajectory.py", "score.py", "ins.cpp")]
TOOLS += [MODULE / NAME for NAME in ("DeploymentProfile.hpp", "DeploymentConfig.hpp")]


def write(FILE, DATA):
    FILE.write_text(json.dumps(DATA, indent=2, sort_keys=True, allow_nan=False) + "\n")


def build(CANDIDATE, PX4, BUILD):
    INCLUDE = CANDIDATE.resolve() / "include"
    FLAGS = [
        "-std=c++20",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fno-fast-math",
        "-ffp-contract=off",
        "-D__PX4_POSIX",
        "-D__PX4_LINUX",
        "-DCONFIG_ARCH_BOARD_PX4_SITL",
    ]
    HEADERS = (
        "platforms/common/include",
        "platforms/posix/include",
        "platforms/posix/src/px4/common/include",
        "src",
        "build/px4_sitl_formal_eskf",
        "src/lib/matrix",
    )
    COMMAND = ["g++-11", *FLAGS, "-I", MODULE, "-I", INCLUDE]
    for NAME in HEADERS:
        COMMAND.extend(["-isystem", PX4 / NAME])
    DEPS = BUILD / "ins.d"
    PROGRAM = BUILD / "ins"
    subprocess.run([*COMMAND, "-MD", "-MF", DEPS, HERE / "ins.cpp", "-o", PROGRAM], check=True)

    # Only estimator headers may differ. Keep the evaluator, host dependencies
    # and deployment configuration independent of the candidate checkout.
    HOST = {
        "compiler": subprocess.check_output(["g++-11", "--version"], text=True).splitlines()[0],
        "flags": FLAGS,
        "numpy": np.__version__,
        "pyproj": pyproj.__version__,
        "proj": pyproj.proj_version_str,
        "headers": {},
    }
    ESTIMATOR = {}
    for NAME in shlex.split(DEPS.read_text().replace("\\\n", " "))[1:]:
        FILE = Path(NAME).resolve()
        if FILE.is_relative_to(INCLUDE):
            ESTIMATOR[str(FILE.relative_to(INCLUDE))] = baseline.digest(FILE)
        else:
            KEY = str(FILE)
            for PREFIX, BASE in (("px4", PX4), ("evaluator", ROOT)):
                if FILE.is_relative_to(BASE):
                    KEY = PREFIX + "/" + str(FILE.relative_to(BASE))
                    break
            HOST["headers"][KEY] = baseline.digest(FILE)
    require("formal_eskf/runtime/session/ins_session.hpp" in ESTIMATOR, "Candidate INS headers not used")
    return PROGRAM, {"host": HOST, "estimator": ESTIMATOR, "executable": baseline.digest(PROGRAM)}


def generate(DIRECTORY):
    for NAME in MOTIONS:
        TRUTH, IMU, FIX = motion(NAME)
        np.savez(DIRECTORY / f"{NAME}.npz", **TRUTH)
        for GAP in GAPS:
            np.savetxt(DIRECTORY / f"{NAME}-{GAP}.txt", inputs(IMU, FIX, GAP), fmt="%.17g")


def evaluate(PROGRAM, SOURCE, OUTPUT):
    CASES = {}
    for NAME in MOTIONS:
        with np.load(SOURCE / f"{NAME}.npz", allow_pickle=False) as DATA:
            TRUTH = dict(DATA)
        PREFIX = None
        for GAP in GAPS:
            ID = f"{NAME}-{GAP}"
            TAPE = SOURCE / f"{ID}.txt"
            TRACE = OUTPUT / f"{ID}.out"
            # The estimator receives only sensor values, delivery flags and vehicle context.
            with TAPE.open("rb") as STREAM, TRACE.open("xb") as DEST:
                subprocess.run([PROGRAM], stdin=STREAM, stdout=DEST, cwd=PROGRAM.parent, check=True, timeout=60)
            TIME, GPS = np.loadtxt(TAPE, usecols=(0, 12), unpack=True)
            require(np.array_equal(TIME, TRUTH["time"]), f"Clock mismatch in {ID}")
            RAW = read_output(TRACE.read_bytes())
            CASES[ID] = assess(RAW, TRUTH, TIME[GPS == 1], GAP)
            CASES[ID]["trace_sha256"] = baseline.digest(TRACE)
            # Dropping a future fix cannot affect anything up to the last common one.
            COMMON = RAW[RAW["time"] <= START_US + LOSS_S * 1_000_000]
            CURRENT = hashlib.sha256(COMMON.tobytes()).digest()
            if PREFIX is None:
                PREFIX = CURRENT
            require(CURRENT == PREFIX, f"Different pre-outage trace in {ID}")
            print(f"{ID:12} valid position peak {CASES[ID]['valid_position_m']['peak']:.6f} m")
    return CASES


def compare(REFERENCE, CASES):
    require(REFERENCE.keys() == CASES.keys(), "Scenario inventory changed")
    DELTAS = {}
    for ID, RESULT in CASES.items():
        BEFORE = REFERENCE[ID]
        CHANGE = {"changed": RESULT != BEFORE}
        for PHASE in ("before", "interruption", "recovery", "settled"):
            CHANGE[PHASE] = {
                K: {FIELD: V[FIELD] - BEFORE[PHASE][K][FIELD] for FIELD in ("rmse", "p95", "peak", "end")}
                for K, V in RESULT[PHASE].items()
            }
        DELTAS[ID] = CHANGE
    return DELTAS


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("action", choices=("freeze", "compare"))
    PARSER.add_argument("baseline", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    PARSER.add_argument("--candidate", type=Path, default=ROOT, help="Checkout supplying include/formal_eskf")
    PARSER.add_argument("--sha256")
    PARSER.add_argument("--output", type=Path)
    ARGS = PARSER.parse_args()
    SOURCE = ARGS.baseline.resolve()
    FREEZE = ARGS.action == "freeze"
    if FREEZE:
        if ARGS.output or ARGS.sha256:
            PARSER.error("freeze requires a new baseline directory only")
        DEST = SOURCE
    else:
        if not ARGS.output or not ARGS.sha256:
            PARSER.error("compare requires --output and the independently retained --sha256")
        baseline.verify(SOURCE, ARGS.sha256, PROFILE, TOOLS)
        DEST = ARGS.output.resolve()
        require(not DEST.is_relative_to(SOURCE), "Output cannot be inside the baseline")
    DEST.mkdir(parents=True)
    with tempfile.TemporaryDirectory() as TEMP:
        PROGRAM, BUILD = build(ARGS.candidate, ARGS.px4.resolve(), Path(TEMP))
        write(DEST / "build.json", BUILD)
        if FREEZE:
            generate(SOURCE)
        else:
            require(
                BUILD["host"] == json.loads((SOURCE / "build.json").read_bytes())["host"],
                "Different benchmark toolchain, profile or dependencies",
            )
        RESULTS = evaluate(PROGRAM, SOURCE, DEST)
    write(DEST / "scores.json", RESULTS)
    check_peaks(RESULTS)
    if FREEZE:
        print(baseline.seal(SOURCE, PROFILE, TOOLS))
        return 0
    baseline.verify(SOURCE, ARGS.sha256, PROFILE, TOOLS)
    DELTAS = compare(json.loads((SOURCE / "scores.json").read_bytes()), RESULTS)
    CHANGED = [K for K, V in DELTAS.items() if V["changed"]]
    write(DEST / "comparison.json", {"baseline_sha256": ARGS.sha256, "changed": CHANGED, "deltas": DELTAS})
    print("Comparison SHA-256:", baseline.seal(DEST, PROFILE + "-comparison", TOOLS))
    print("[Review] " + ", ".join(CHANGED) if CHANGED else "[Pass] All six traces and scorecards reproduced")
    return 2 if CHANGED else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (KeyError, OSError, ValueError, subprocess.SubprocessError) as ERROR:
        sys.exit(f"[Fail] {ERROR}")
