"""Observed service over one continuous sample grid or a segmented replay."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from score import availability, require


CHANNELS = ("attitude", "heading", "position", "height", "velocity", "vertical_velocity", "global_position")


def durations(TIME, MAX_STEP_US):
    """A sample owns [time, next time). Do not bridge unobserved intervals."""
    require(TIME.ndim == 1 and TIME.size > 0 and TIME.dtype.kind in "iu", "Expected integer microseconds")
    require(TIME[0] >= 0 and np.all(TIME[1:] > TIME[:-1]), "Invalid or unordered timestamps")
    DT = np.diff(TIME, append=TIME[-1])
    require(MAX_STEP_US > 0 and np.all(DT <= MAX_STEP_US), "Gap inside a continuous segment")
    return DT


def accuracy(TIME, VALID, ERROR, MAX_STEP_US, LIMIT=None):
    """One capability, at truth-matched epochs. Keep end-only failures observable."""
    DT = durations(TIME, MAX_STEP_US)
    require(VALID.shape == ERROR.shape == TIME.shape and np.isin(VALID, (0, 1)).all(), "Invalid service grid")
    USE = VALID == 1
    ABS = np.abs(np.asarray(ERROR, dtype=float)[USE])
    require(np.isfinite(ABS).all(), "Missing error at a usable epoch")
    WEIGHT = DT[USE]
    TOTAL = int(WEIGHT.sum())
    RESULT = {
        "valid_us": TOTAL,
        "valid_samples": len(ABS),
        "peak": float(ABS.max()) if ABS.size else None,
        "rmse": None,
        "p95": None,
    }
    if TOTAL:
        ORDER = np.argsort(ABS)
        # First value covering at least 95% of usable time, with integer rounding up.
        INDEX = np.searchsorted(WEIGHT[ORDER].cumsum(), TOTAL - TOTAL // 20)
        RESULT["p95"] = float(ABS[ORDER[INDEX]])
        RESULT["rmse"] = float(np.sqrt(np.average(ABS**2, weights=WEIGHT)))

    if LIMIT is not None:
        require(np.isfinite(LIMIT) and LIMIT >= 0, "Invalid physical error limit")
        OVER = ABS > LIMIT
        RESULT["valid_over_limit_us"] = int(WEIGHT[OVER].sum())
        RESULT["valid_over_limit_samples"] = int(OVER.sum())
    return RESULT


def paired(TIME, FIRST, SECOND, MAX_STEP_US):
    """Compare one capability against common truth on a declared output grid."""
    DT = durations(TIME, MAX_STEP_US)
    RESULT = {}
    BOTH = np.ones(len(TIME), dtype=bool)
    for NAME, (CLOCK, VALID, ERROR) in (("first", FIRST), ("second", SECOND)):
        require(np.array_equal(CLOCK, TIME), "Missing or misaligned comparison epoch")
        RESULT[NAME] = accuracy(TIME, VALID, ERROR, MAX_STEP_US)
        BOTH &= VALID == 1

    # Keep each side's own score above. A common-only result can hide a
    # large error while the other estimator has withdrawn the service.
    RESULT["neither_us"] = int(DT[(FIRST[1] == 0) & (SECOND[1] == 0)].sum())
    for NAME, (_, VALID, ERROR) in (("first", FIRST), ("second", SECOND)):
        RESULT[NAME + "_common"] = accuracy(TIME, BOTH, ERROR, MAX_STEP_US)
        RESULT[NAME + "_only"] = accuracy(TIME, (VALID == 1) & ~BOTH, ERROR, MAX_STEP_US)
    return RESULT


def replay(STREAM, MAX_STEP_US):
    """Separate status coverage from intervals between independent sessions."""
    READER = csv.DictReader(STREAM)
    FIELDS = ("timestamp_us", "segment", *CHANNELS)
    require(all((READER.fieldnames or []).count(K) == 1 for K in FIELDS), "Missing or duplicate replay column")
    ROWS = np.array([[int(ROW[K]) for K in FIELDS] for ROW in READER], dtype=np.int64)
    require(len(ROWS) > 0, "Empty replay")
    TIME, SEGMENT = ROWS[:, 0], ROWS[:, 1]
    require(np.all(TIME[1:] > TIME[:-1]) and np.all(SEGMENT[1:] >= SEGMENT[:-1]), "Replay order changed")

    BREAKS = np.flatnonzero(np.diff(SEGMENT)) + 1
    RESULT = {"inter_segment_us": int((TIME[BREAKS] - TIME[BREAKS - 1]).sum()), "segments": []}
    for PART in np.split(ROWS, BREAKS):
        T = PART[:, 0]
        DT = durations(T, MAX_STEP_US)
        STATUS = {"segment": int(PART[0, 1]), "samples": len(T), "span_us": int(DT.sum())}
        for I, NAME in enumerate(CHANNELS, 2):
            FLAGS = PART[:, I]
            STATUS[NAME] = availability(T, FLAGS)
            STATUS[NAME]["valid_samples"] = int(FLAGS.sum())
        RESULT["segments"].append(STATUS)
    return RESULT


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("status", type=Path)
    PARSER.add_argument("--max-step-us", type=int, required=True)
    ARGS = PARSER.parse_args()
    with ARGS.status.open(newline="") as FILE:
        print(json.dumps(replay(FILE, ARGS.max_step_us), indent=2))
