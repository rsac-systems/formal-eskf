"""Score a sealed INS campaign at the delayed fusion epochs, one seed per comparison."""

import argparse
import hashlib
import json
import math
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np
import scipy
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

import baseline
from monte_carlo import COLLECTORS, PROFILE, SCENARIOS, TRIALS, plan, trial_input
from run import write
from score import CAPABILITIES, assess, availability, errors, read_output, require, statistics, trace_integer
from trajectory import AXES, HZ, ORIGIN, SCORE_S, START_US, TO_LLA, inputs, motion, ned_axes

EPOCHS = (30, 36, 41, 55)
GROUPS = ("position", "velocity", "attitude", "accelerometer_bias", "gyroscope_bias", "joint")
COMPARISONS = len(SCENARIOS) * len(EPOCHS) * len(GROUPS)
SNAPSHOT = np.dtype([
    ("fusion", "f8"), ("completed", "f8"), ("covariance", "f8"), ("output", "f8"),
    ("session", "f8"), ("frame", "f8"), ("located", "f8"),
    ("origin", "f8", 3), ("axes", "f8", (3, 3)), ("p", "f8", 3), ("v", "f8", 3),
    ("q", "f8", 4), ("bias", "f8", 6), ("P", "f8", (15, 15)),
])


def read_trace(DATA):
    OUTPUT = read_output(DATA)
    LINES = [LINE[2:] for LINE in DATA.splitlines() if LINE.startswith(b"# ")]
    if not LINES:
        return OUTPUT, np.empty(0, dtype=SNAPSHOT)
    IDENTITIES = dict.fromkeys(range(SNAPSHOT.names.index("origin")), trace_integer)
    ROWS = np.loadtxt(LINES, ndmin=2, converters=IDENTITIES)
    require(ROWS.shape[1] * ROWS.itemsize == SNAPSHOT.itemsize, "Invalid snapshot layout")
    return OUTPUT, ROWS.view(SNAPSHOT).ravel()


def check_epoch(ROW, TIME, OUTPUT):
    require(ROW["fusion"] == ROW["completed"] == ROW["covariance"] == TIME, "Mismatched fusion clocks")
    # Integer fields are parsed as binary64. At 2**53 adjacent generations can alias.
    FRAME = ROW["frame"]
    require(ROW["session"] == 1 and 0 <= FRAME < 2**53 and FRAME.is_integer(), "Invalid session or frame")
    require(ROW["located"] in (0, 1), "Invalid attachment flag")
    INDEX = OUTPUT["fusion"] == TIME
    require(
        INDEX.sum() == 1 and OUTPUT["time"][INDEX][0] == ROW["output"] == TIME + 212000
        and np.count_nonzero(OUTPUT["time"] == ROW["output"]) == 1,
        "No matching current output",
    )


def state_error(ROW, TRUTH, BIAS, INDEX):
    # Additive errors are truth minus nominal. The INS uses a right, body-local rotation error.
    ERROR = np.full(15, np.nan)
    ERROR[9:] = BIAS[INDEX] - ROW["bias"]
    if ROW["located"] != 1:
        return ERROR

    ORIGIN_E, WORKING = ROW["origin"], ROW["axes"]
    LON, LAT, _ = TO_LLA.transform(*ORIGIN_E, errcheck=True)
    require(np.allclose(WORKING, ned_axes(LAT, LON), rtol=0, atol=1e-12), "Inconsistent working NED axes")
    TRUE_E = ORIGIN + AXES.T @ TRUTH["position"][INDEX]
    LON, LAT, _ = TO_LLA.transform(*TRUE_E, errcheck=True)
    FROM_LOCAL = WORKING @ ned_axes(LAT, LON).T
    ERROR[:3] = WORKING @ (TRUE_E - ORIGIN_E) - ROW["p"]
    ERROR[3:6] = FROM_LOCAL @ TRUTH["velocity"][INDEX] - ROW["v"]

    Q = ROW["q"]
    if abs(Q @ Q - 1) <= 1e-10:
        # The snapshot stores the scalar first. SciPy's native order is xyzw.
        ESTIMATE = Rotation.from_quat(Q[[1, 2, 3, 0]])
        TRUE = Rotation.from_matrix(FROM_LOCAL @ TRUTH["rotation"][INDEX])
        ERROR[6:9] = (ESTIMATE.inv() * TRUE).as_rotvec()
    return ERROR


def nees(ERROR, P):
    require(ERROR.ndim == 1 and ERROR.size > 0 and P.shape == (ERROR.size, ERROR.size), "Invalid NEES dimensions")
    require(np.isfinite(ERROR).all(), "Undefined state error")
    require(np.isfinite(P).all() and np.array_equal(P, P.T), "Invalid covariance")

    # Scale the bordered matrix [P, e; e.T, 0] to integers. Each binary
    # denominator divides the largest. Only the upper triangle is needed.
    N = ERROR.size
    RATIOS = [[X.as_integer_ratio() for X in [*ROW, E]] for ROW, E in zip(P.tolist(), ERROR.tolist())]
    SCALE = max(D for ROW in RATIOS for _, D in ROW)
    M = [[X * (SCALE // D) for X, D in ROW] for ROW in RATIOS]
    M.append([0] * (N + 1))

    # Bareiss elimination gives the exact leading minors of the scaled P.
    # Strict positivity is necessary even when e lies in a singular P's range.
    PREVIOUS = 1
    for K in range(N):
        ROW = M[K]
        PIVOT = ROW[K]
        require(PIVOT > 0, "Non-positive-definite covariance")
        for I in range(K + 1, N + 1):
            for J in range(I, N + 1):
                M[I][J] = (PIVOT * M[I][J] - ROW[I] * ROW[J]) // PREVIOUS
        PREVIOUS = PIVOT

    # The final Schur complement is -SCALE * e.T * inv(P) * e.
    try:
        SCORE = -M[N][N] / (PREVIOUS * SCALE)
    except OverflowError as EXC:
        raise ValueError("Non-finite NEES") from EXC
    require(np.isfinite(SCORE), "Non-finite NEES")
    require(SCORE > 0 or not ERROR.any(), "Underflow in NEES")
    return SCORE


def group_scores(ERROR, P):
    require(ERROR.shape == (15,) and P.shape == (15, 15), "Incomplete INS state or covariance")
    SCORES = {}
    for I, GROUP in enumerate(GROUPS):
        BLOCK = slice(None) if GROUP == "joint" else slice(3 * I, 3 * I + 3)
        try:
            SCORES[GROUP] = nees(ERROR[BLOCK], P[BLOCK, BLOCK])
        except ValueError as EXC:
            SCORES[GROUP] = str(EXC)
    return SCORES


def snapshots(ROWS, OUTPUT, TRUTH, BIAS):
    RESULTS = {}
    LAST = None
    for SECOND in EPOCHS:
        TIME = START_US + SECOND * 1000000
        try:
            MATCH = ROWS[ROWS["fusion"] == TIME]
            require(len(MATCH) == 1, "Missing or duplicate snapshot")
            ROW = MATCH[0]
            check_epoch(ROW, TIME, OUTPUT)
            if LAST is not None:
                require(ROW["frame"] >= LAST["frame"], "Reversed frame epoch")
                if ROW["frame"] == LAST["frame"]:
                    require(
                        all(np.array_equal(ROW[K], LAST[K]) for K in ("located", "origin", "axes")),
                        "Frame geometry changed without a new epoch",
                    )
            LAST = ROW
            INDEX = SECOND * HZ
            require(TRUTH["time"][INDEX] == TIME, "Wrong truth epoch")
            ERROR = state_error(ROW, TRUTH, BIAS, INDEX)
            RESULTS[SECOND] = group_scores(ERROR, ROW["P"])
        except ValueError as EXC:
            RESULTS[SECOND] = dict.fromkeys(GROUPS, str(EXC))
    return RESULTS


@lru_cache(maxsize=len(SCENARIOS))
def reference(NAME, GAP):
    TRUTH, IMU, FIX = motion(NAME)
    TAPE = inputs(IMU, FIX, GAP)
    return TRUTH, TAPE[TAPE[:, 12] == 1, 0]


def service(RECORD, OUTPUT, TRUTH, FIXES, GAP):
    # Leave unreferenced epochs visible. Once a frame exists, measure drift
    # through withdrawals regardless of individual capability flags.
    LOCATED = OUTPUT["time"][OUTPUT["geographic"] == 1]
    RECORD["first_geographic_us"] = int(LOCATED[0]) if LOCATED.size else None
    START = SCORE_S * HZ
    WINDOW = OUTPUT[OUTPUT["time"] >= TRUTH["time"][START]]
    require(np.array_equal(WINDOW["time"], TRUTH["time"][START:]), "Incomplete scoring window")
    RECORD["availability"] = {K: availability(WINDOW["time"], WINDOW[K]) for K in CAPABILITIES}
    MASK = WINDOW["geographic"] == 1
    RECORD["unreferenced_samples"] = int((~MASK).sum())
    if MASK.any():
        REF = {K: V[START:][MASK] for K, V in TRUTH.items()}
        RAW = errors(WINDOW[MASK], REF)
        require(all(np.isfinite(V).all() for V in RAW.values()), "Non-finite referenced error")
        RECORD["raw_errors"] = {K: statistics(REF["time"], V) for K, V in RAW.items()}
    require(MASK.all(), "Geographic mapping unavailable in scoring window")
    assess(OUTPUT, TRUTH, FIXES, GAP)


def trial(JOB):
    SOURCE, MODEL, NAME, GAP, INDEX, SEED = JOB
    RECORD = {"seed": SEED}
    FILE = SOURCE / f"{NAME}-{GAP}-{INDEX:03d}.npz"
    if not FILE.is_file():
        return dict(RECORD, failure="Missing trial")
    with np.load(FILE, allow_pickle=False) as DATA:
        require(DATA["model"].item() == MODEL, f"Unexpected sensor model in {FILE.name}")
        require(DATA["seed"].item() == SEED, f"Unexpected seed in {FILE.name}")
        TAPE, BIAS = trial_input(NAME, GAP, SEED, MODEL)
        RECORD["input_sha256"] = str(DATA["input_sha256"])
        require(RECORD["input_sha256"] == hashlib.sha256(TAPE).hexdigest(), f"Wrong input tape in {FILE.name}")
        require(np.array_equal(DATA["bias"], BIAS), f"Wrong bias history in {FILE.name}")
        if DATA["exit_code"]:
            RECORD["failure"] = f"Driver exit {int(DATA['exit_code'])}: {DATA['stderr']}"
        try:
            OUTPUT, ROWS = read_trace(DATA["trace"].tobytes())
        except ValueError as EXC:
            RECORD.setdefault("failure", str(EXC))
            return RECORD

    if not len(OUTPUT):
        RECORD.setdefault("failure", "No INS output")
        return RECORD

    TRUTH, FIXES = reference(NAME, GAP)
    RECORD["scores"] = snapshots(ROWS, OUTPUT, TRUTH, BIAS)
    # Service and calibration are independent. Do not drop NEES after a service failure.
    try:
        service(RECORD, OUTPUT, TRUTH, FIXES, GAP)
    except ValueError as EXC:
        RECORD["service_error"] = str(EXC)
    return RECORD


@lru_cache(maxsize=2)
def interval(DIMENSION):
    DF = TRIALS * DIMENSION
    TAIL = 0.05 / (2 * COMPARISONS)
    return float(chi2.ppf(TAIL, DF) / DF), float(chi2.isf(TAIL, DF) / DF)


def compare(SCORES, DIMENSION):
    MISSING = Counter(X for X in SCORES if isinstance(X, str))
    LOWER, UPPER = interval(DIMENSION)
    RESULT = {"count": len(SCORES) - sum(MISSING.values()), "missing": MISSING, "lower": LOWER, "upper": UPPER}
    if MISSING or len(SCORES) != TRIALS:
        return dict(RESULT, status="incomplete")
    VALUES = np.asarray(SCORES)
    require(VALUES.shape == (TRIALS,) and np.isfinite(VALUES).all() and (VALUES >= 0).all(), "Invalid score")
    try:
        A = math.fsum(VALUES) / (DIMENSION * TRIALS)
    except OverflowError:
        # A high finite score still needs a verdict. Scale by the fixed
        # power-of-two trial count only if the unscaled sum overflows.
        A = math.fsum(VALUES / TRIALS) / DIMENSION
    if LOWER <= A <= UPPER:
        return dict(RESULT, mean_per_dimension=A, status="inside")
    return dict(RESULT, mean_per_dimension=A, status="review", direction="low" if A < LOWER else "high")


def summarize(RECORDS):
    CELLS = {}
    for SECOND in EPOCHS:
        for GROUP in GROUPS:
            VALUES = [R["scores"][SECOND][GROUP] if "scores" in R else R["failure"] for R in RECORDS]
            CELLS[f"{SECOND}/{GROUP}"] = compare(VALUES, 15 if GROUP == "joint" else 3)
    return CELLS


def check_plan(PLAN):
    require(isinstance(PLAN["pilot"], bool), "Invalid campaign mode")
    JOBS = plan(PLAN["pilot"], PLAN.get("model"))
    require(PLAN["trials"] == [list(JOB) for JOB in JOBS], "Missing, duplicate or reordered trial identities")
    return JOBS


def analyze(SOURCE, PIN, DEST, WORKERS):
    baseline.verify(SOURCE, PIN, PROFILE, COLLECTORS)
    PLAN = json.loads((SOURCE / "plan.json").read_text())
    JOBS = check_plan(PLAN)
    require(PLAN["tools"] == {P.name: baseline.digest(P) for P in COLLECTORS}, "Generator identity mismatch")
    FILES = {f"{N}-{G}-{I:03d}.npz" for N, G, I, _ in JOBS}
    require(not {F.name for F in SOURCE.glob("*.npz")} - FILES, "Unexpected trials")
    require(not DEST.is_relative_to(SOURCE), "Keep the report outside the sealed input")
    DEST.mkdir(parents=True)

    REPORT = {
        "manifest_sha256": PIN,
        "model": PLAN["model"],
        "pilot": PLAN["pilot"],
        "scipy": scipy.__version__,
        "numpy": np.__version__,
        "scorer_sha256": baseline.digest(Path(__file__)),
        "scenarios": {},
    }
    CASES = {(N, G): [] for N, G in SCENARIOS}
    INPUTS = set()
    with ProcessPoolExecutor(max_workers=WORKERS) as POOL:
        RESULTS = POOL.map(trial, ((SOURCE, PLAN["model"], *J) for J in JOBS))
        for (NAME, GAP, _, _), RECORD in zip(JOBS, RESULTS, strict=True):
            if "input_sha256" in RECORD:
                require(RECORD["input_sha256"] not in INPUTS, "Repeated input tape")
                INPUTS.add(RECORD["input_sha256"])
            CASES[NAME, GAP].append(RECORD)

    COUNTS = Counter()
    FAILED = 0
    for (NAME, GAP), RECORDS in CASES.items():
        ID = f"{NAME}-{GAP}"
        CELLS = summarize(RECORDS)
        ERRORS = Counter(R.get("failure") or R.get("service_error") for R in RECORDS)
        ERRORS.pop(None, None)
        FAILED += sum(ERRORS.values())
        FIRST = sorted(R["first_geographic_us"] for R in RECORDS if R.get("first_geographic_us") is not None)
        REPORT["scenarios"][ID] = {
            "errors": ERRORS,
            "trials": len(RECORDS),
            "trials_with_geographic_output": len(FIRST),
            "earliest_geographic_us": FIRST[0] if FIRST else None,
            "comparisons": CELLS,
        }
        COUNTS.update(C["status"] for C in CELLS.values())
        write(DEST / f"{ID}.json", RECORDS)
        print(f"{ID}: {len(RECORDS)} trials, {sum(ERRORS.values())} execution or service failures")

    REPORT.update(comparisons=COUNTS, failed_trials=FAILED)
    require(sum(COUNTS.values()) == COMPARISONS, "Incomplete comparison inventory")
    write(DEST / "report.json", REPORT)
    print(f"NEES ({PLAN['model']}): {COUNTS['inside']} inside, {COUNTS['review']} review, {COUNTS['incomplete']} incomplete")
    if COUNTS["review"]:
        for GROUP in GROUPS:
            CELLS = (C["comparisons"][f"{T}/{GROUP}"] for C in REPORT["scenarios"].values() for T in EPOCHS)
            EXCURSIONS = Counter(C["direction"] for C in CELLS if C["status"] == "review")
            print(f"  {GROUP}: {EXCURSIONS['low']} low, {EXCURSIONS['high']} high")
    if FAILED or COUNTS["incomplete"]:
        return 1
    return 2 if COUNTS["review"] else 0


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("source", type=Path)
    PARSER.add_argument("--sha256", required=True)
    PARSER.add_argument("--output", type=Path, required=True)
    PARSER.add_argument("--jobs", type=int, default=1)
    ARGS = PARSER.parse_args()
    return analyze(ARGS.source.resolve(), ARGS.sha256, ARGS.output.resolve(), ARGS.jobs)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (KeyError, OSError, ValueError) as ERROR:
        sys.exit(f"[Fail] {ERROR}")
