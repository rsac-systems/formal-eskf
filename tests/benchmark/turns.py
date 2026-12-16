"""Measure INS recovery during alternating turns, with and without gravity aiding."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import baseline
import run
from nees import check_epoch, read_trace, state_error
from score import VECTORS, aligned_output, errors, navigation_service, require, statistics, valid_peaks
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


def check_heading(OUTPUT, MAG, SAMPLES):
    HEADING = OUTPUT["heading"]
    FUSION = OUTPUT["fusion"]
    CORRECTED = np.diff(OUTPUT["magnetic"], prepend=OUTPUT["magnetic"][0]) > 0
    # The 50 Hz compass has zero configured delay on this exact 250 Hz grid.
    require(np.isin(FUSION[CORRECTED], SAMPLES).all(), "Unmatched magnetic correction")
    if MAG == "normal":
        require(HEADING.all(), "Lost heading with a healthy compass")
        return

    START = START_US + MAG_LOSS_S * 1_000_000
    END = START_US + MAG_END_S * 1_000_000
    require(not CORRECTED[(FUSION > START) & (FUSION <= END)].any(), "Used a missing or disturbed field")
    LOST = np.flatnonzero(HEADING == 0)
    RESUMED = np.flatnonzero(CORRECTED & (FUSION > END))
    require(LOST.size and START < FUSION[LOST[0]] <= START + 1_000_000, "Invalid heading withdrawal time")
    require(RESUMED.size and not HEADING[LOST[0]:RESUMED[0]].any(), "Heading without magnetic recovery")


def gravity_activity(OUTPUT, ENABLED, LOSS, RETURN):
    """Count delayed updates before the first returning GNSS fix becomes eligible."""
    require((OUTPUT["gravity_enabled"] == ENABLED).all(), "Gravity setting differs from requested run")
    COUNTS = OUTPUT["gravity_corrected"]
    STEPS = np.diff(COUNTS)
    require(np.isfinite(COUNTS).all() and (COUNTS >= 0).all() and (COUNTS == np.floor(COUNTS)).all()
            and np.isin(STEPS, (0, 1)).all(), "Invalid gravity correction history")
    require(ENABLED or not COUNTS.any(), "Gravity correction while disabled")
    RESULT = {"enabled": ENABLED, "scored_updates": int(COUNTS[-1] - COUNTS[0])}
    if LOSS:
        FUSION = OUTPUT["fusion"][1:]
        ACTIVE = (FUSION > START_US + GNSS_LOSS_S * 1_000_000) & (FUSION < RETURN)
        RESULT["before_return"] = int(STEPS[ACTIVE].sum())
        require(not ENABLED or RESULT["before_return"] > 0, "Gravity control did not exercise an outage update")
    return RESULT


def recovery(TIME, VALID, ERROR, RETURN):
    """Use current output epochs and keep later service interruptions visible."""
    RESTORED = np.flatnonzero((TIME >= RETURN) & VALID)
    require(RESTORED.size, "No 3D recovery")
    START = RESTORED[0]
    LATER = TIME[START] + 1_000_000
    FINAL = TIME[-1] - 5_000_000
    require(LATER <= FINAL, "Insufficient post-recovery time")
    TAIL = TIME > FINAL
    require(VALID[TAIL].all(), "Incomplete final recovery window")
    EARLY = VALID & (TIME >= TIME[START]) & (TIME < LATER)
    STEADY = VALID & (TIME >= LATER)
    return {
        "first_3d_us": int(TIME[START]),
        "first_3d_error": float(ERROR[START]),
        "first_second": statistics(TIME[EARLY], ERROR[EARLY]),
        "after_one_second": statistics(TIME[STEADY], ERROR[STEADY]),
        "final_five_seconds": statistics(TIME[TAIL], ERROR[TAIL]),
        "unavailable_after_restore": int(np.count_nonzero(~VALID[START:])),
    }


def reset_errors(ROWS, OUTPUT, TRUTH, ERRORS):
    """Compare the delayed INS and current published estimate at each scored reset."""
    RESET = np.zeros(len(OUTPUT), dtype=bool)
    for KEY in ("p_resets", "v_resets"):
        RESET[1:] |= np.diff(OUTPUT[KEY]) > 0
    ROWS = ROWS[ROWS["output"] > OUTPUT["time"][0]]
    require(np.array_equal(ROWS["output"], OUTPUT["time"][RESET]), "Unmatched GNSS reset snapshot")

    RESULTS = []
    ZERO_BIAS = np.zeros((len(TRUTH["time"]), 6))
    for ROW, INDEX in zip(ROWS, np.flatnonzero(RESET)):
        FUSION = OUTPUT["fusion"][INDEX]
        check_epoch(ROW, FUSION, OUTPUT)
        I = np.searchsorted(TRUTH["time"], FUSION)
        require(I < len(TRUTH["time"]) and TRUTH["time"][I] == FUSION, "Missing delayed truth")
        ERROR = state_error(ROW, TRUTH, ZERO_BIAS, I)
        require(np.isfinite(ERROR).all(), "Invalid navigation state at reset")
        RESULTS.append({
            "fusion_us": int(FUSION), "output_us": int(ROW["output"]),
            "delayed_position_m": float(np.linalg.norm(ERROR[:3])),
            "delayed_velocity_m_s": float(np.linalg.norm(ERROR[3:6])),
            "output_position_m": float(ERRORS["position_m"][INDEX]),
            "output_velocity_m_s": float(ERRORS["velocity_m_s"][INDEX]),
            "output_tilt_deg": float(ERRORS["tilt_deg"][INDEX]),
        })
    return RESULTS


def measure(RAW, ROWS, TRUTH, TAPE, MAG, LOSS, ENABLED):
    FIXES = TAPE[TAPE[:, 12] == 1, 0]
    OUTPUT, REF = aligned_output(RAW, TRUTH, FIXES)
    TIME = REF["time"]
    GAP = GNSS_END_S - GNSS_LOSS_S if LOSS else 0
    RESULT = navigation_service(OUTPUT, FIXES, START_US + GNSS_LOSS_S * 1_000_000, GAP)
    check_heading(OUTPUT, MAG, TAPE[TAPE[:, 8] == 1, 0])
    RETURN = RESULT["first_fix_after_loss_us"]
    RESULT["gravity"] = gravity_activity(OUTPUT, ENABLED, LOSS, RETURN)
    require(OUTPUT["heading"][TIME >= TIME[-1] - 5_000_000].all(), "Heading did not recover")

    ERRORS = errors(OUTPUT, REF)
    RESULT["reset_errors"] = reset_errors(ROWS, OUTPUT, TRUTH, ERRORS)
    RESULT["raw"] = {K: statistics(TIME, V) for K, V in ERRORS.items()}
    RESULT.update(valid_peaks(TIME, OUTPUT, ERRORS))
    if LOSS:
        for FLAG, VERTICAL, GROUP, KEY in VECTORS:
            FIRST = RESULT["availability"][FLAG]["first_loss_us"]
            INDEX = np.flatnonzero((TIME > FIRST) & (OUTPUT[FLAG] == 1))[0]
            RESULT[GROUP]["first_restored_us"] = int(TIME[INDEX])
            RESULT[GROUP]["raw_error_at_restore"] = float(ERRORS[KEY][INDEX])
            VALID = (OUTPUT[FLAG] == 1) & (OUTPUT[VERTICAL] == 1)
            RESULT[GROUP]["recovery"] = recovery(TIME, VALID, ERRORS[KEY], RETURN)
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
                        subprocess.run([PROGRAM, *OPTIONS, "--gravity-diagnostics"], stdin=SOURCE,
                                       stdout=OUT, check=True, timeout=60)
                    RAW, ROWS = read_trace(TRACE.read_bytes())
                    for KEY, END in ((MODE, MAG_LOSS_S), ((MODE, MAG), GNSS_LOSS_S)):
                        COMMON = RAW[RAW["time"] <= START_US + END * 1_000_000].tobytes()
                        require(PREFIX.setdefault(KEY, COMMON) == COMMON, "Inconsistent pre-fault trace")
                    RESULTS[NAME] = measure(RAW, ROWS, TRUTH, TAPE, MAG, LOSS, MODE == "default")
                    print(NAME, "valid position peak (m)", RESULTS[NAME]["valid_position_m"]["peak"], flush=True)
    run.write(DEST / "scores.json", RESULTS)
    print(baseline.seal(DEST, PROFILE, TOOLS))


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    ARGS = PARSER.parse_args()
    collect(ARGS.px4, ARGS.output)
