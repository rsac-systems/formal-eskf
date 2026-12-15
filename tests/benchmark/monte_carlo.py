"""Collect reproducible stochastic INS traces. No truth is sent to the session."""

import argparse
import hashlib
import io
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import NamedTuple

import numpy as np

import baseline
from run import HERE, ROOT, TOOLS, build, write
from score import require
from trajectory import AXES, GAPS, HZ, MOTIONS, ORIGIN, START_US, TO_LLA, inputs, motion

PROFILE = "ins-gnss-250hz-monte-carlo"
COLLECTORS = [*TOOLS, HERE / "monte_carlo.py"]
SCENARIOS = [(NAME, GAP) for NAME in MOTIONS for GAP in GAPS]
TRIALS = 256
POSITION_STD_M = np.array([0.7, 0.7, 1.0])
# Short-window development estimates. See the navigation benchmark specification.
STEP_RMS_M = np.array([0.02016, 0.02075, 0.03729])
STEP_PERIOD_S = 0.2


class SensorNoise(NamedTuple):
    INITIAL_BIAS: tuple
    MAGNETIC: tuple = (5.0, 5.0, 5.0)
    VELOCITY: tuple = (0.3, 0.3, 0.45)


POSITION_CONTROL = "independent-after-ramp"
LOG_SCALED = SensorNoise((0.023, 0.00266), (0.230, 0.189, 0.456), (0.0314, 0.0286, 0.0590))
MODELS = {
    "stress": SensorNoise((0.2, 0.1)),
    "correlated": SensorNoise((0.023, 0.00266)),
    "log-scaled": LOG_SCALED,
    POSITION_CONTROL: LOG_SCALED,
}


def plan(PILOT, MODEL="stress"):
    # Each pair shares innovations. Pilots and the other pair use disjoint streams.
    require(MODEL in MODELS, "Unknown sensor model")
    SERIES = (2 if MODEL in ("log-scaled", POSITION_CONTROL) else 0) + int(PILOT)
    COUNT = 1 if PILOT else TRIALS
    return [
        (NAME, GAP, INDEX, (SERIES * len(SCENARIOS) + CASE) * TRIALS + INDEX)
        for INDEX in range(COUNT)
        for CASE, (NAME, GAP) in enumerate(SCENARIOS)
    ]


def position_error(TIME_US, DRAWS, MODEL):
    """GNSS errors at delivered fixes, including time elapsed during outages."""
    require(MODEL in MODELS, "Unknown sensor model")
    ERROR = DRAWS * POSITION_STD_M
    if MODEL == "stress":
        return ERROR

    # Var(x(t+h) - x(t)) = 2 sigma^2 (1 - rho(h)). The first draw is
    # already stationary. Propagate over actual time, not a count of fixes.
    DT = np.diff(TIME_US.astype(np.float64)) * 1e-6
    require(np.all(DT > 0) and len(TIME_US) == len(ERROR), "Invalid GNSS epochs")
    RHO = 1 - 0.5 * (STEP_RMS_M / POSITION_STD_M) ** 2
    A = RHO ** (DT[:, None] / STEP_PERIOD_S)
    if MODEL == POSITION_CONTROL:
        # Preserve startup and acceleration. Subsequent fixes have the same
        # marginal variance but no memory of the previous position error.
        A[TIME_US[1:] > START_US + 26_000_000] = 0.0
    ERROR[1:] *= np.sqrt(1 - A * A)
    for I, DECAY in enumerate(A, start=1):
        ERROR[I] += DECAY * ERROR[I - 1]
    return ERROR


def noisy_inputs(NAME, GAP, SEED, MODEL="stress"):
    TRUTH, IMU, FIX = motion(NAME)
    NOISE = MODELS[MODEL]
    RNG = np.random.Generator(np.random.PCG64(SEED))
    COUNT = len(IMU)

    # State at tick k includes the walk over (k-1, k]. Each increment uses
    # the bias at the start of its integration interval.
    BIAS = np.empty((COUNT, 6))
    BIAS[0] = RNG.normal(size=6) * np.repeat(NOISE.INITIAL_BIAS, 3)
    DENSITY = np.repeat([1e-6, 1e-8], 3)
    WALK = RNG.normal(size=(COUNT - 1, 6)) * np.sqrt(DENSITY / HZ)
    BIAS[1:] = BIAS[0] + np.cumsum(WALK, axis=0)
    RATE = RNG.normal(size=BIAS.shape) * np.repeat([1.0, 0.05], 3)
    RATE[0] += BIAS[0]
    RATE[1:] += BIAS[:-1]
    IMU[:, 2:8] += RATE / HZ
    MAG = IMU[:, 8] == 1
    IMU[MAG, 9:12] += RNG.normal(size=(MAG.sum(), 3)) * NOISE.MAGNETIC

    TAPE = inputs(IMU, FIX, GAP)
    GPS = TAPE[:, 12] == 1
    DRAWS = RNG.normal(size=(GPS.sum(), 3))
    POSITION = TRUTH["position"][GPS] + position_error(TAPE[GPS, 0], DRAWS, MODEL)
    LON, LAT, ALT = TO_LLA.transform(*(ORIGIN + POSITION @ AXES).T)
    TAPE[GPS, 13:16] = np.column_stack((LAT, LON, ALT))
    TAPE[GPS, 16:19] += RNG.normal(size=(GPS.sum(), 3)) * NOISE.VELOCITY
    return TAPE, BIAS


def trial_input(NAME, GAP, SEED, MODEL):
    TAPE, BIAS = noisy_inputs(NAME, GAP, SEED, MODEL)
    INPUT = io.BytesIO()
    np.savetxt(INPUT, TAPE, fmt="%.17g")
    return INPUT.getvalue(), BIAS


def collect(JOB):
    PROGRAM, DEST, MODEL, (NAME, GAP, INDEX, SEED) = JOB
    KEY = f"{NAME}-{GAP}-{INDEX:03d}"
    DATA, BIAS = trial_input(NAME, GAP, SEED, MODEL)
    try:
        RESULT = subprocess.run([PROGRAM, "--snapshots"], input=DATA, capture_output=True, cwd=PROGRAM.parent, timeout=60)
        TRACE, CODE, ERROR = RESULT.stdout, RESULT.returncode, RESULT.stderr.decode(errors="replace")
    except subprocess.TimeoutExpired as TIMEOUT:
        TRACE, CODE, ERROR = TIMEOUT.stdout or b"", 124, str(TIMEOUT)

    # Preserve failed attempts too. The raw text includes every current output
    # and delayed snapshots, including samples without geographic attachment.
    np.savez_compressed(
        DEST / f"{KEY}.npz",
        model=MODEL,
        seed=SEED,
        input_sha256=hashlib.sha256(DATA).hexdigest(),
        bias=BIAS,
        trace=np.frombuffer(TRACE, dtype=np.uint8),
        exit_code=CODE,
        stderr=ERROR,
    )
    return KEY, CODE


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    PARSER.add_argument("--candidate", type=Path, default=ROOT)
    PARSER.add_argument("--model", choices=MODELS, default="stress", help="Synthetic sensor distribution")
    PARSER.add_argument("--jobs", type=int, default=1)
    PARSER.add_argument("--pilot", action="store_true", help="One separate smoke trial per scenario")
    ARGS = PARSER.parse_args()
    require(ARGS.jobs > 0, "Expected a positive number of workers")
    DEST = ARGS.output.resolve()
    DEST.mkdir(parents=True)

    JOBS = plan(ARGS.pilot, ARGS.model)
    TOOLS_BEFORE = {P.name: baseline.digest(P) for P in COLLECTORS}
    write(DEST / "plan.json", {"model": ARGS.model, "pilot": ARGS.pilot, "trials": JOBS, "tools": TOOLS_BEFORE})
    FAILED = []
    with tempfile.TemporaryDirectory() as TEMP:
        PROGRAM, BUILD = build(ARGS.candidate, ARGS.px4.resolve(), Path(TEMP))
        write(DEST / "build.json", BUILD)
        with ProcessPoolExecutor(max_workers=ARGS.jobs) as POOL:
            RESULTS = POOL.map(collect, ((PROGRAM, DEST, ARGS.model, JOB) for JOB in JOBS))
            for N, (KEY, CODE) in enumerate(RESULTS, 1):
                if CODE:
                    FAILED.append(KEY)
                if N % 48 == 0 or N == len(JOBS):
                    print(f"{N}/{len(JOBS)} trials, {len(FAILED)} driver failures", flush=True)

    require(TOOLS_BEFORE == {P.name: baseline.digest(P) for P in COLLECTORS}, "Collector changed during campaign")
    print(baseline.seal(DEST, PROFILE, COLLECTORS))
    return int(bool(FAILED))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, subprocess.SubprocessError) as ERROR:
        sys.exit(f"[Fail] {ERROR}")
