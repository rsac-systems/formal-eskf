"""Collect marginal, pre-gate innovation scores on the direct 250 Hz INS tape."""

import argparse
import hashlib
import io
import math
import subprocess
import sys
import tempfile
from fractions import Fraction
from pathlib import Path
from typing import NamedTuple

import numpy as np

from run import ROOT, build, write
from score import require
from trajectory import END_S, HZ, PERIOD_US, SCORE_S, START_US


class Gate(NamedTuple):
    AXES: int
    SIGMA: int
    DEVICE: int
    PRESENT: int


# Tick counters use this field order. PRESENT indexes the input presence flag.
GATES = {
    "position": Gate(2, 5, 201, 12),
    "velocity": Gate(3, 5, 201, 12),
    "height": Gate(1, 5, 201, 12),
    "magnetic": Gate(3, 3, 301, 8),
}
LAG_US = 212_000


def marginal(RESIDUAL, VARIANCE, RATIO, SIGMA):
    require(all(map(math.isfinite, (RESIDUAL, VARIANCE, RATIO))), "Non-finite gate input")
    require(VARIANCE >= sys.float_info.min, "Invalid gate variance")
    # Reproduce the recorded binary64 gate independently of the exact quotient below.
    SCALE = SIGMA**2 * VARIANCE
    require(math.isfinite(SCALE) and RESIDUAL * RESIDUAL / SCALE == RATIO, "Inconsistent gate ratio")
    VALUE = float(Fraction(RESIDUAL)**2 / Fraction(VARIANCE))
    require(RESIDUAL == 0 or VALUE > 0, "Underflow in marginal score")
    return VALUE


def event(ROW, TAPE):
    require(len(ROW) >= 11 and ROW[1] in GATES, "Unknown gate")
    NAME = ROW[1]
    GATE = GATES[NAME]
    SESSION, FRAME, DEVICE, GENERATION, RAW, FUSION, ORDER = map(int, ROW[2:9])
    require((SESSION, DEVICE, GENERATION) == (1, GATE.DEVICE, 1), "Unexpected source or session")
    INDEX, OFFSET = divmod(RAW - START_US, PERIOD_US)
    require(0 < INDEX < len(TAPE) and OFFSET == 0 and RAW == FUSION, "Stale or unaligned sample")
    require(TAPE[INDEX, GATE.PRESENT] == 1, "No matching sensor sample")
    require(ROW[9] in ("corrected", "rejected", "checked") and ROW[10] == "1", "Incomplete gate")
    require(len(ROW) == 11 + 3 * GATE.AXES, "Incomplete gate axes")
    AXES = [tuple(map(float, ROW[I:I+3])) for I in range(11, len(ROW), 3)]
    VALUES = [marginal(*AXIS, GATE.SIGMA) for AXIS in AXES]
    RATIOS = [RATIO for _, _, RATIO in AXES]
    OVER = any(R > 1 for R in RATIOS)
    if ROW[9] == "rejected":
        require(OVER, "Rejected outcome without a gate crossing")
    elif ROW[9] == "corrected" and OVER:
        # The trace cannot attest vertical health. Only these groups can limit
        # a down-axis residual, with horizontal velocity strictly inside.
        MAY_LIMIT = NAME == "height" or (NAME == "velocity" and max(RATIOS[:2]) < 1)
        require(MAY_LIMIT, "Corrected outcome contradicts the gate")
    return {"group": NAME, "fusion_us": FUSION, "frame": FRAME, "order": ORDER, "outcome": ROW[9], "nis": VALUES}


def score(TAPE, TRACE):
    require(TAPE.shape == (END_S * HZ + 1, 19) and np.isfinite(TAPE).all(), "Invalid sensor tape")
    require(np.array_equal(TAPE[:, 0], START_US + PERIOD_US * np.arange(len(TAPE))), "Invalid input clock")
    require(np.isin(TAPE[:, [1, 8, 12]], (0, 1)).all(), "Invalid rest or sensor flag")
    LINES = iter(TRACE.splitlines())
    require(next(LINES, "") == "gate-trace-v1", "Invalid gate trace")
    TOTALS = {NAME: [0, 0, 0, 0] for NAME in GATES}
    EVENTS = []
    PENDING = {}
    LAST = None
    FRAME = ORDER = 0
    for LINE in LINES:
        ROW = LINE.split()
        if ROW[:1] == ["gate"]:
            ITEM = event(ROW, TAPE)
            NAME = ITEM["group"]
            require(NAME not in PENDING, "Duplicate group")
            PENDING[NAME] = ITEM
            continue

        require(ROW[:1] == ["tick"] and len(ROW) == 8 + 4 * len(GATES), "Invalid tick")
        NOW, FUSION, OUTPUT, COMPLETED, COVARIANCE, SESSION, CURRENT, *COUNTS = map(int, ROW[1:])
        require(NOW == OUTPUT and FUSION == COMPLETED == COVARIANCE, "Mismatched completion clocks")
        require(SESSION == 1 and CURRENT >= FRAME, "Stale session or frame")
        require(NOW == FUSION + LAG_US and FUSION > START_US, "Invalid delayed clock")
        if LAST is None:
            require(NOW <= START_US + SCORE_S * 1_000_000, "Missing scoring window")
        else:
            require(NOW == LAST + PERIOD_US, "Interrupted output")
        LAST = NOW
        # Publication groups are printed in a fixed order, not evaluation order.
        for ITEM in sorted(PENDING.values(), key=lambda E: E["order"]):
            require(ITEM["fusion_us"] == FUSION, "Gate at wrong tick")
            require(FRAME <= ITEM["frame"] <= CURRENT and ITEM["order"] > ORDER, "Stale frame or event")
            FRAME, ORDER = ITEM["frame"], ITEM["order"]
            GROUP = TOTALS[ITEM["group"]]
            GROUP[0] += 1
            GROUP[1] += ITEM["outcome"] == "corrected"
            GROUP[2] += ITEM["outcome"] == "rejected"
            EVENTS.append(ITEM)
        FRAME = CURRENT
        PENDING.clear()
        require(COUNTS == [N for GROUP in TOTALS.values() for N in GROUP], "Gate counters disagree")

    require(not PENDING and LAST == TAPE[-1, 0], "Missing output or unfinished tick")
    require(all(GROUP[0] for GROUP in TOTALS.values()), "Missing observation group")
    return EVENTS


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("tape", type=Path)
    PARSER.add_argument("output", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    ARGS = PARSER.parse_args()
    DATA = ARGS.tape.read_bytes()
    DEST = ARGS.output
    DEST.mkdir(parents=True)
    with tempfile.TemporaryDirectory() as TEMP:
        PROGRAM, BUILD = build(ROOT, ARGS.px4.resolve(), Path(TEMP))
        write(DEST / "build.json", {**BUILD, "input_sha256": hashlib.sha256(DATA).hexdigest()})
        with (DEST / "trace.txt").open("wb") as TRACE:
            subprocess.run([PROGRAM, "--innovations"], input=DATA, stdout=TRACE, check=True, timeout=60)
    EVENTS = score(np.loadtxt(io.BytesIO(DATA)), (DEST / "trace.txt").read_text())
    write(DEST / "marginal-nis.json", EVENTS)
    print(f"Scored {len(EVENTS)} evaluations including {sum(E['outcome'] == 'rejected' for E in EVENTS)} rejected")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, OverflowError, subprocess.SubprocessError) as ERROR:
        sys.exit(f"Incomplete innovation trace: {ERROR}")
