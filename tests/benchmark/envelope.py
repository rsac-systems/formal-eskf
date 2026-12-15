"""Measure geographic and inertial-model sensitivity on matched synthetic INS inputs."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import baseline
import run
from nees import check_epoch, read_trace
from score import CAPABILITIES, attitude_errors, availability, require, statistics
from trajectory import END_S, GAPS, HZ, LOSS_S, PERIOD_US, SCORE_S, START_US, TO_ECEF, inputs

A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
OMEGA = 7.292115e-5
G = 9.80665
# Latitude, ellipsoid height, signed east speed and yaw rate during a half-second pulse.
ROUTES = {
    "equator": (0, 0, 50, 0),
    "south": (-60, -500, -50, 0),
    "north": (60, 5000, 50, 0),
    "spin": (60, 5000, 50, 180),
    "interior": (84, 9900, 95, 360),
    "latitude-limit": (85, 9900, 95, 360),
    "height-limit": (84, 10000, 95, 360),
    "speed-limit": (84, 9900, 100, 360),
    "south-stress": (-85, -1000, -100, -360),
    "north-stress": (85, 10000, 100, 360),
}
MODELS = ("transport", "gravity", "gyro", "coriolis", "combined")
PROFILE = "ins-parallel-250hz"
TOOLS = [*run.TOOLS, Path(__file__), run.HERE / "nees.py", run.HERE / "monte_carlo.py"]


def gravity(LAT, HEIGHT):
    """WGS84 normal gravity with a second-order ellipsoidal height correction."""
    SIN2 = np.sin(np.deg2rad(LAT)) ** 2
    SURFACE = 9.7803253359 * (1 + 0.00193185265241 * SIN2) / np.sqrt(1 - E2 * SIN2)
    M = OMEGA**2 * A**3 * (1 - F) / 3.986004418e14
    return SURFACE * (1 - 2 * HEIGHT / A * (1 + F + M - 2 * F * SIN2) + 3 * (HEIGHT / A) ** 2)


def parallel(ROUTE, MODEL):
    """Constant latitude and height. Endpoints own truth, IMU increments cover the preceding interval."""
    require(MODEL in MODELS, "Unknown reference model")
    LAT, HEIGHT, SPEED, SPIN = ROUTES[ROUTE]
    S, C = np.sin(np.deg2rad(LAT)), np.cos(np.deg2rad(LAT))
    RHO = (A / np.sqrt(1 - E2 * S**2) + HEIGHT) * C
    TICK = np.arange(END_S * HZ + 1)
    T = TICK / HZ
    ELAPSED = np.maximum(T - 18, 0)
    # Linear speed ramp on sample boundaries, followed by constant-speed east or west travel.
    RAMP = np.minimum(ELAPSED, 2.5)
    V = SPEED * RAMP / 2.5
    ARC = V * RAMP / 2 + SPEED * (ELAPSED - RAMP)
    LON = (np.sign(SPEED) * 179.999 + np.rad2deg(ARC / RHO) + 180) % 360 - 180
    FIX = np.column_stack((np.full_like(T, LAT), LON, np.full_like(T, HEIGHT), T * 0, V, T * 0))

    # The gyro sees transport even when Earth spin is omitted. In NED the parallel's
    # inward normal is [sin(latitude), 0, cos(latitude)].
    PREVIOUS = np.r_[0, V[:-1]]
    MEAN = (PREVIOUS + V) / 2
    INWARD = (PREVIOUS**2 + PREVIOUS * V + V**2) / (3 * RHO)
    if MODEL in ("coriolis", "combined"):
        INWARD += 2 * OMEGA * MEAN
    RATE = MEAN / RHO
    if MODEL in ("gyro", "combined"):
        RATE += OMEGA
    DOWN = gravity(LAT, HEIGHT) if MODEL in ("gravity", "combined") else G

    # Average the rotating horizontal basis exactly. The pulse never overlaps the ramp.
    YAW = np.deg2rad(SPIN) * np.clip(T - LOSS_S, 0, 0.5)
    ANGLE = np.diff(YAW, prepend=0.)
    SCALE = np.sinc(ANGLE / (2 * np.pi))
    X = SCALE * np.cos(YAW - ANGLE / 2)
    Y = SCALE * np.sin(YAW - ANGLE / 2)
    DV = np.column_stack((S * INWARD * X, -S * INWARD * Y, C * INWARD - DOWN)) / HZ
    DV[:, 1] += V - PREVIOUS
    DA = np.column_stack((C * RATE * X, -C * RATE * Y, -S * RATE)) / HZ
    DA[:, 2] += ANGLE
    MAG = TICK % (HZ // 50) == 0
    FIELD = np.column_stack((20 * np.cos(YAW), -20 * np.sin(YAW), np.full_like(T, 40)))
    IMU = np.column_stack((START_US + TICK * PERIOD_US, T < 18, DV, DA, MAG, FIELD * MAG[:, None]))
    return IMU, FIX, YAW


def geographic_errors(NOW, REF, YAW):
    """All inputs must refer to the current local NED, never to fallback axes."""
    TIME = NOW["time"]
    ECEF = np.column_stack(TO_ECEF.transform(NOW["lon"], NOW["lat"], NOW["height"], errcheck=True))
    TARGET = np.column_stack(TO_ECEF.transform(REF[:, 1], REF[:, 0], REF[:, 2], errcheck=True))
    POSITION = np.linalg.norm(ECEF - TARGET, axis=1)
    V = np.column_stack([NOW[K] for K in ("vn", "ve", "vd")])
    VELOCITY = np.linalg.norm(V - REF[:, 3:], axis=1)
    Q = np.column_stack([NOW[f"q{I}"] for I in range(4)])
    C, S = np.cos(YAW), np.sin(YAW)
    R = np.zeros((len(TIME), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = C, -S, S, C, 1
    TILT, HEADING = attitude_errors(Q, R)
    RESULT = {}
    for NAME, ERROR, KEYS in (("position_m", POSITION, ("hp", "vp")), ("velocity_m_s", VELOCITY, ("hv", "vv")),
                              ("tilt_deg", TILT, ("tilt",)), ("heading_deg", HEADING, ("heading",))):
        VALID = np.logical_and.reduce([NOW[K] == 1 for K in KEYS])
        RESULT[NAME] = statistics(TIME, ERROR)
        RESULT["valid_" + NAME] = statistics(TIME[VALID], ERROR[VALID]) if VALID.any() else None

    for SECOND in (31, 36, 41):
        AT = TIME == START_US + SECOND * 1_000_000
        RESULT[f"position_{SECOND}s_m"] = float(POSITION[AT][0]) if AT.any() else None
        RESULT[f"position_{SECOND}s_valid"] = bool((AT & (NOW["hp"] == 1) & (NOW["vp"] == 1)).any())
    return RESULT


def measure(DATA, TAPE, FIX, YAW):
    OUTPUT, ROWS = read_trace(DATA)
    START = SCORE_S * HZ
    NOW = OUTPUT[OUTPUT["time"] >= TAPE[START, 0]]
    TIME = NOW["time"]
    require(np.array_equal(TIME, TAPE[START:, 0]), "Missing or shifted output")
    require(np.all(NOW["fusion"] == TIME - 212000), "Changed delayed horizon")
    # The startup callback precedes receipt of the first deliverable GNSS event.
    FIXES = TAPE[TAPE[:, 12] == 1, 0][1:]
    for FIELD, CLOCK in (("accepted", TIME), ("selected", NOW["fusion"])):
        require(np.array_equal(NOW[FIELD], np.searchsorted(FIXES, CLOCK, side="right")), f"Bad {FIELD} count")

    require(np.isin(NOW["geographic"], [0, 1]).all(), "Invalid geographic status")
    MASK = NOW["geographic"] == 1
    require(not np.any(~MASK & (NOW["global"] == 1)), "Global output without a geographic point")
    RESULT = {"service": {K: availability(TIME, NOW[K]) for K in CAPABILITIES}}
    RESULT["missing_geographic"] = int((~MASK).sum())
    if MASK.any():
        RESULT.update(geographic_errors(NOW[MASK], FIX[START:][MASK], YAW[START:][MASK]))

    SAMPLES = ROWS[ROWS["fusion"] >= TIME[0]]
    require(np.array_equal(SAMPLES["fusion"], TIME[:-1:HZ]), "Missing fusion snapshots")
    for ROW in SAMPLES:
        check_epoch(ROW, ROW["fusion"], NOW)
    require(np.all(np.diff(SAMPLES["frame"]) >= 0), "Frame generation regressed")
    RESULT["frame_changes"] = int(SAMPLES["frame"][-1] - SAMPLES["frame"][0])
    # True biases are zero. Retain the delayed epochs separately from current output.
    for NAME, PART in (("bias_m_s2", slice(3)), ("bias_rad_s", slice(3, 6))):
        RESULT[NAME] = statistics(SAMPLES["fusion"], np.linalg.norm(SAMPLES["bias"][:, PART], axis=1))
    COMMON = NOW[TIME <= START_US + LOSS_S * 1_000_000]
    return RESULT, COMMON.tobytes()


def collect(PX4, DEST):
    DEST.mkdir(parents=True)
    with tempfile.TemporaryDirectory() as TEMP:
        PROGRAM, BUILD = run.build(run.ROOT, PX4.resolve(), Path(TEMP))
        run.write(DEST / "build.json", BUILD)
        RESULTS = {}
        for ROUTE in ROUTES:
            # Vary one geographic admission boundary at a time with full physical inputs.
            CONTROLS = ROUTE == "interior" or ROUTE.endswith("-limit")
            for MODEL in (("combined",) if CONTROLS else MODELS):
                IMU, FIX, YAW = parallel(ROUTE, MODEL)
                PREFIX = None
                for GAP in GAPS:
                    NAME = f"{ROUTE}-{MODEL}-{GAP}"
                    TAPE = inputs(IMU, FIX, GAP)
                    STREAM = DEST / f"{NAME}.txt"
                    TRACE = DEST / f"{NAME}.out"
                    np.savetxt(STREAM, TAPE, fmt="%.17g")
                    with STREAM.open("rb") as SOURCE, TRACE.open("xb") as OUT:
                        subprocess.run([PROGRAM, "--snapshots"], stdin=SOURCE, stdout=OUT, check=True, timeout=60)
                    RESULTS[NAME], COMMON = measure(TRACE.read_bytes(), TAPE, FIX, YAW)
                    require(PREFIX is None or COMMON == PREFIX, "Inconsistent common prefix")
                    PREFIX = COMMON
                print(ROUTE, MODEL, flush=True)
        run.write(DEST / "scores.json", RESULTS)
    print(baseline.seal(DEST, PROFILE, TOOLS))


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output", type=Path)
    PARSER.add_argument("--px4", type=Path, required=True)
    ARGS = PARSER.parse_args()
    collect(ARGS.px4, ARGS.output)
