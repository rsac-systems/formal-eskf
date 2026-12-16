"""Screen producer records independently of the estimator. No time fitting or sample repair."""

import argparse
import csv
import json
import math
from collections import deque
from pathlib import Path

import numpy as np

from baseline import digest
from score import require

# Direct-rate profile limits, in microseconds. Angular and acceleration periods are distinct.
PERIODS = {250: (3800, 4200), 400: (2375, 2625), 500: (1900, 2100)}
MAX_US = 2**64 - 1


def integer(VALUE, MINIMUM=0):
    require(type(VALUE) is int and MINIMUM <= VALUE <= MAX_US, "Invalid integer time or sample count")
    return VALUE


def imu_timing(RECORDS, HZ):
    """Account for every adjacent interval. Never infer integration durations from endpoint spacing."""
    require(type(HZ) is int and HZ in PERIODS, "Unknown direct IMU rate")
    LOW, HIGH = PERIODS[HZ]
    FIELDS = ("angle_us", "velocity_us", "arrival_us")
    UNKNOWN = {K: 0 for K in FIELDS}
    COUNTS = dict(direct=0, held=0, rejected=0, incomplete=0)
    TOTAL = dict(elapsed_us=0, held_us=0, rejected_us=0, incomplete_us=0, longest_direct_us=0)
    # Count complete rolling spans independently of sample eligibility. One large gap
    # may affect several windows. A real session stops at the first history fault.
    HISTORY = deque(maxlen=1 + (200000 + LOW - 1) // LOW)
    WINDOWS = OUTSIDE_LAG = 0
    PREVIOUS = LAST_ARRIVAL = None
    SPAN = SHORT = LONG = INVALID = 0
    for ROW in RECORDS:
        TIME = integer(ROW["sample_us"], 1)
        for K in FIELDS:
            if ROW.get(K) is None:
                UNKNOWN[K] += 1
            else:
                integer(ROW[K])
        ANGLE, VELOCITY, ARRIVAL = (ROW.get(K) for K in FIELDS)
        if ARRIVAL is not None:
            require(LAST_ARRIVAL is None or ARRIVAL >= LAST_ARRIVAL, "Arrival clock regressed")
            LAST_ARRIVAL = ARRIVAL
        BAD_PERIOD = any(V is not None and not LOW <= V <= HIGH for V in (ANGLE, VELOCITY))
        BAD = BAD_PERIOD or (ARRIVAL is not None and not 0 <= ARRIVAL - TIME <= 100000)
        INVALID += int(BAD)

        if PREVIOUS is not None:
            PRIOR, PREVIOUS_BAD, MISSING = PREVIOUS
            DT = TIME - PRIOR
            require(DT > 0, "Duplicate or reversed IMU clock")
            TOTAL["elapsed_us"] += DT
            SHORT += int(DT < LOW)
            LONG += int(DT > HIGH)
            GAP = None if ANGLE is None else DT - ANGLE
            if BAD or PREVIOUS_BAD or DT < LOW or DT > 50000 or (GAP is not None and GAP < -200):
                STATUS = "rejected"
                TOTAL["rejected_us"] += DT
            elif MISSING or None in (ANGLE, VELOCITY, ARRIVAL):
                STATUS = "incomplete"
                TOTAL["incomplete_us"] += DT
            elif GAP > 200:
                STATUS = "held"
                TOTAL["held_us"] += GAP
            else:
                STATUS = "direct"
            COUNTS[STATUS] += 1
            SPAN = SPAN + DT if STATUS == "direct" else 0
            TOTAL["longest_direct_us"] = max(TOTAL["longest_direct_us"], SPAN)

        HISTORY.append(TIME)
        if len(HISTORY) == HISTORY.maxlen:
            WINDOWS += 1
            OUTSIDE_LAG += int(not 200000 <= TIME - HISTORY[0] <= 300000)
        PREVIOUS = TIME, BAD, None in (ANGLE, VELOCITY, ARRIVAL)

    require(sum(COUNTS.values()) > 0, "At least two sample endpoints required")
    return dict(hz=HZ, intervals=COUNTS, missing=UNKNOWN, invalid_rows=INVALID,
                spacing_below=SHORT, spacing_above=LONG, windows=WINDOWS, outside_lag=OUTSIDE_LAG, **TOTAL)


def reference_support(EPOCHS, REFERENCE, MAX_SPAN):
    """Classify requested epochs against ordered (time, valid) rows in one integer clock."""
    integer(MAX_SPAN)
    TIMES, VALID = [], []
    for T, OK in REFERENCE:
        integer(T)
        require(not TIMES or T > TIMES[-1], "Reference clock must increase")
        require(type(OK) is bool, "Missing reference validity")
        TIMES.append(T)
        VALID.append(OK)

    RESULT = []
    PREVIOUS = -1
    I = 0
    for T in EPOCHS:
        integer(T)
        require(T > PREVIOUS, "Scoring clock must increase")
        PREVIOUS = T
        while I < len(TIMES) and TIMES[I] < T:
            I += 1
        if I < len(TIMES) and TIMES[I] == T:
            STATUS = "exact" if VALID[I] else "masked"
        elif I == 0 or I == len(TIMES):
            STATUS = "outside"
        elif not (VALID[I - 1] and VALID[I]):
            STATUS = "masked"
        elif TIMES[I] - TIMES[I - 1] > MAX_SPAN:
            STATUS = "gap"
        else:
            STATUS = "bracketed"
        RESULT.append(STATUS)
    require(RESULT, "Missing scoring epochs")
    return RESULT


def observation_time(SAMPLE, ARRIVAL, DELAY, PERIOD, SELECTED, FUSION):
    """Check one selected sample using its frozen period. No inference of physical delay from latency."""
    for T in (SAMPLE, ARRIVAL, PERIOD, SELECTED, FUSION):
        integer(T, 1)
    integer(DELAY)
    require(ARRIVAL >= SAMPLE and SAMPLE - DELAY - PERIOD // 2 == SELECTED, "Invalid observation clock binding")
    require(0 <= FUSION - SELECTED < 100000, "Outside observation selection window")
    return {"delivery_us": ARRIVAL - SAMPLE, "selection_age_us": FUSION - SELECTED,
            "alignment_us": FUSION - (SAMPLE - DELAY)}


def timing_uncertainty(ALIGNMENT_US, SYNC_US, RESIDUAL_US, SPEED, ACCELERATION, RATE_DEG_S):
    """Conservative kinematic contributions at a common point, given independent absolute time bounds."""
    require(type(ALIGNMENT_US) is int and abs(ALIGNMENT_US) <= MAX_US, "Invalid sample alignment")
    SECONDS = (abs(ALIGNMENT_US) + integer(SYNC_US) + integer(RESIDUAL_US)) * 1e-6
    VALUES = {}
    for KEY, LIMIT in (("position_m", SPEED), ("velocity_m_s", ACCELERATION), ("rotation_deg", RATE_DEG_S)):
        require(type(LIMIT) in (float, int) and LIMIT >= 0 and math.isfinite(SECONDS * LIMIT), "Invalid motion bound")
        VALUES[KEY] = SECONDS * LIMIT
    return VALUES


def interval_noise(INPUT_VARIANCE, FIR, COUNT, SAMPLE_HZ):
    """Variance of an average of COUNT consecutive FIR outputs driven by independent raw samples."""
    integer(COUNT, 1)
    integer(SAMPLE_HZ, 1)
    require(type(INPUT_VARIANCE) in (int, float) and math.isfinite(INPUT_VARIANCE) and INPUT_VARIANCE >= 0,
            "Invalid raw sample variance")
    TAPS = np.asarray(FIR, dtype=float)
    require(TAPS.ndim == 1 and TAPS.size and np.isfinite(TAPS).all() and
            abs(TAPS.sum() - 1) <= 1e-12, "Expected finite unit-gain FIR taps")
    W = np.convolve(TAPS, np.ones(COUNT) / COUNT)
    VAR = float(INPUT_VARIANCE * (W @ W))
    COV = float(INPUT_VARIANCE * (W[COUNT:] @ W[:-COUNT]))
    INC = VAR * (COUNT / SAMPLE_HZ)**2
    require(all(map(math.isfinite, (VAR, COV, INC))), "Nonfinite noise result")
    return {"mean_variance": VAR, "increment_variance": INC, "next_mean_covariance": COV}


def screen(FILE, HZ):
    """Read an unmodified CSV of integer microseconds. Missing columns stay unknown."""
    def rows(READER):
        for ROW in READER:
            require(None not in ROW and None not in ROW.values(), "Wrong number of columns")
            yield {K: int(V) if V else None for K, V in ROW.items()}

    PIN = digest(FILE)
    with FILE.open(newline="") as SOURCE:
        READER = csv.DictReader(SOURCE)
        KEYS = READER.fieldnames or []
        require("sample_us" in KEYS and len(KEYS) == len(set(KEYS)) and
                set(KEYS) <= {"sample_us", "angle_us", "velocity_us", "arrival_us"}, "Invalid IMU columns")
        RESULT = imu_timing(rows(READER), HZ)
    require(PIN == digest(FILE), "IMU data changed during audit")
    return dict(sha256=PIN, **RESULT)


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("csv", type=Path)
    PARSER.add_argument("--hz", type=int, required=True, choices=PERIODS)
    ARGS = PARSER.parse_args()
    print(json.dumps(screen(ARGS.csv, ARGS.hz), indent=2, allow_nan=False))
