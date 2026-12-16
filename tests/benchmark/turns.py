"""Measure INS recovery during alternating turns, with and without gravity aiding."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import baseline
import run
from nees import read_trace
from score import aligned_output, errors, navigation_service, require, statistics, valid_peaks
from trajectory import HZ, START_US, inputs, motion

PROFILE = "ins-turns-250hz"
TOOLS = [*run.TOOLS, Path(__file__), run.HERE / "nees.py", run.HERE / "monte_carlo.py"]
GNSS_LOSS_S = 61
GNSS_END_S = 71
MAG_LOSS_S = 58
MAG_END_S = 78


def disturb(CONTROL, MAG, LOSS):
    TAPE = CONTROL.copy()
    T = np.arange(len(TAPE)) / HZ
    WINDOW = (T > MAG_LOSS_S) & (T <= MAG_END_S)
    if MAG == "absent":
        TAPE[WINDOW, 8:12] = 0
    elif MAG == "strong":
        TAPE[WINDOW, 9:12] *= 4
    elif MAG != "normal":
        raise ValueError("Unknown magnetic condition")
    if LOSS:
        TAPE[(T > GNSS_LOSS_S) & (T <= GNSS_END_S), 12:] = 0
    return TAPE


def check_heading(OUTPUT, MAG):
    HEADING = OUTPUT["heading"]
    if MAG == "normal":
        require(HEADING.all(), "Lost heading with a healthy compass")
        return

    FUSION = OUTPUT["fusion"]
    START = START_US + MAG_LOSS_S * 1_000_000
    END = START_US + MAG_END_S * 1_000_000
    CORRECTED = np.diff(OUTPUT["magnetic"], prepend=OUTPUT["magnetic"][0]) > 0
    require(not CORRECTED[(FUSION > START) & (FUSION <= END)].any(), "Used a missing or disturbed field")
    LOST = np.flatnonzero(HEADING == 0)
    RESUMED = np.flatnonzero(CORRECTED & (FUSION > END))
    require(HEADING[FUSION <= START].all(), "Lost heading before magnetic fault")
    require(LOST.size and START < FUSION[LOST[0]] <= END, "Missing or early heading withdrawal")
    require(RESUMED.size and not HEADING[LOST[0]:RESUMED[0]].any(), "Heading without magnetic recovery")


def measure(RAW, TRUTH, TAPE, MAG, LOSS):
    FIXES = TAPE[TAPE[:, 12] == 1, 0]
    OUTPUT, REF = aligned_output(RAW, TRUTH, FIXES)
    TIME = REF["time"]
    GAP = GNSS_END_S - GNSS_LOSS_S if LOSS else 0
    RESULT = navigation_service(OUTPUT, FIXES, START_US + GNSS_LOSS_S * 1_000_000, GAP)
    check_heading(OUTPUT, MAG)
    require(OUTPUT["heading"][TIME >= TIME[-1] - 5_000_000].all(), "Heading did not recover")

    ERRORS = errors(OUTPUT, REF)
    RESULT["raw"] = {K: statistics(TIME, V) for K, V in ERRORS.items()}
    RESULT.update(valid_peaks(TIME, OUTPUT, ERRORS))
    if LOSS:
        for GROUP, FLAG, KEY in (("position", "hp", "position_m"), ("velocity", "hv", "velocity_m_s")):
            FIRST = RESULT["availability"][FLAG]["first_loss_us"]
            require(FIRST < RESULT["first_fix_after_loss_us"], f"Late {GROUP} withdrawal")
            INDEX = np.flatnonzero((TIME > FIRST) & (OUTPUT[FLAG] == 1))[0]
            RESULT[GROUP]["first_restored_us"] = int(TIME[INDEX])
            RESULT[GROUP]["raw_error_at_restore"] = float(ERRORS[KEY][INDEX])
    return RESULT


def collect(PX4, DEST):
    DEST.mkdir(parents=True)
    TRUTH, IMU, FIX = motion("circles")
    CONTROL = inputs(IMU, FIX, 0)
    np.savez(DEST / "truth.npz", **TRUTH)
    RESULTS = {}
    PREFIX = {}
    with tempfile.TemporaryDirectory() as TEMP:
        PROGRAM, BUILD = run.build(run.ROOT, PX4.resolve(), Path(TEMP))
        run.write(DEST / "build.json", BUILD)
        for MAG in ("normal", "absent", "strong"):
            for LOSS in (False, True):
                CASE = MAG + ("-loss" if LOSS else "-continuous")
                TAPE = disturb(CONTROL, MAG, LOSS)
                STREAM = DEST / f"{CASE}.txt"
                np.savetxt(STREAM, TAPE, fmt="%.17g")
                for MODE, OPTIONS in (("default", []), ("disabled", ["--no-gravity-aiding"])):
                    NAME = f"{CASE}-{MODE}"
                    TRACE = DEST / f"{NAME}.out"
                    with STREAM.open("rb") as SOURCE, TRACE.open("xb") as OUT:
                        subprocess.run([PROGRAM, *OPTIONS], stdin=SOURCE, stdout=OUT, check=True, timeout=60)
                    RAW, _ = read_trace(TRACE.read_bytes())
                    for KEY, END in ((MODE, MAG_LOSS_S), ((MODE, MAG), GNSS_LOSS_S)):
                        COMMON = RAW[RAW["time"] <= START_US + END * 1_000_000].tobytes()
                        require(PREFIX.setdefault(KEY, COMMON) == COMMON, "Inconsistent pre-fault trace")
                    RESULTS[NAME] = measure(RAW, TRUTH, TAPE, MAG, LOSS)
                    print(NAME, "valid position peak (m)", RESULTS[NAME]["valid_position_m"]["peak"], flush=True)
    run.write(DEST / "scores.json", RESULTS)
    print(baseline.seal(DEST, PROFILE, TOOLS))


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    ARGS = PARSER.parse_args()
    collect(ARGS.px4, ARGS.output)
