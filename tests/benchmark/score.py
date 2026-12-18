"""Compare current INS outputs with analytic truth at the same sample epochs."""

import io

import numpy as np
from trajectory import (
    AXES,
    END_S,
    HZ,
    LOSS_S,
    ORIGIN,
    PERIOD_US,
    SCORE_S,
    START_US,
    TO_ECEF,
)

CAPABILITIES = ("tilt", "heading", "hp", "vp", "hv", "vv", "global")
VECTORS = (("hp", "vp", "position", "position_m"), ("hv", "vv", "velocity", "velocity_m_s"))
PEAK_LIMITS = {"valid_position_m": 0.048, "valid_velocity_m_s": 0.0151}


def require(CONDITION, MESSAGE):
    if not CONDITION:
        raise ValueError(MESSAGE)


def trace_integer(TOKEN):
    # The driver writes unsigned decimal identities. Parsing as float first
    # could turn a fractional timestamp or flag into a valid match.
    require(TOKEN.isdigit(), "Invalid trace identity")
    VALUE = int(TOKEN)
    require(VALUE < 2**53, "Indistinguishable trace identity")
    return VALUE


def read_output(DATA):
    HEADER, _, BODY = DATA.partition(b"\n")
    FIELDS = HEADER.decode().split()
    require(FIELDS[:2] == ["time", "fusion"], "Missing trace header")
    DTYPE = np.dtype([(FIELD, "f8") for FIELD in FIELDS])
    if not BODY.strip():
        return np.empty(0, dtype=DTYPE)

    CONTINUOUS = {"lat", "lon", "height", "vn", "ve", "vd", "q0", "q1", "q2", "q3"}
    ORDINALS = {I: trace_integer for I, FIELD in enumerate(FIELDS) if FIELD not in CONTINUOUS}
    return np.loadtxt(io.BytesIO(BODY), dtype=DTYPE, ndmin=1, converters=ORDINALS)


def check_peaks(CASES):
    """Apply absolute bounds only to the six noiseless traces, before sealing or comparing."""
    FAILURES = []
    for NAME, RESULT in CASES.items():
        for FIELD, LIMIT in PEAK_LIMITS.items():
            SCORE = RESULT[FIELD]
            if not 0 <= SCORE["peak"] <= LIMIT:
                FAILURES.append(f"{NAME} {FIELD} at {SCORE['peak_us']} us: {SCORE['peak']} outside [0, {LIMIT}]")
    require(not FAILURES, "\n".join(FAILURES))


def attitude_errors(Q, REF):
    require(np.all(np.abs(np.sum(Q * Q, axis=1) - 1.0) <= 1e-10), "Non-unit attitude")
    W, X, Y, Z = (Q / np.linalg.norm(Q, axis=1)[:, None]).T
    DOWN = np.column_stack((2 * (X * Z - W * Y), 2 * (Y * Z + W * X), 1 - 2 * (X * X + Y * Y)))
    TILT = 2 * np.arcsin(np.minimum(1.0, np.linalg.norm(DOWN - REF[:, 2], axis=1) / 2))
    YAW = np.arctan2(2 * (X * Y + W * Z), 1 - 2 * (Y * Y + Z * Z))
    DY = YAW - np.arctan2(REF[:, 1, 0], REF[:, 0, 0])
    return np.rad2deg(TILT), np.rad2deg(np.arctan2(np.sin(DY), np.cos(DY)))


def errors(OUTPUT, TRUTH):
    # Score positions in the fixed initial tangent frame, velocity and attitude
    # in the local NED axes at the prescribed geographic point.
    XYZ = np.column_stack(TO_ECEF.transform(OUTPUT["lon"], OUTPUT["lat"], OUTPUT["height"], errcheck=True))
    POSITION = (XYZ - ORIGIN) @ AXES.T - TRUTH["position"]
    VELOCITY = np.column_stack([OUTPUT[K] for K in ("vn", "ve", "vd")]) - TRUTH["velocity"]
    Q = np.column_stack([OUTPUT[f"q{I}"] for I in range(4)])
    TILT, YAW = attitude_errors(Q, TRUTH["rotation"])
    RESULT = {"tilt_deg": TILT, "yaw_deg": YAW}
    for NAME, V, UNIT in (("position", POSITION, "m"), ("velocity", VELOCITY, "m_s")):
        RESULT[f"{NAME}_{UNIT}"] = np.linalg.norm(V, axis=1)
        RESULT[f"{NAME}_horizontal_{UNIT}"] = np.linalg.norm(V[:, :2], axis=1)
        RESULT[f"{NAME}_down_{UNIT}"] = V[:, 2]
    return RESULT


def statistics(TIME, ERROR):
    require(len(TIME) > 0 and len(TIME) == len(ERROR) and np.isfinite(ERROR).all(), "Invalid error series")
    ABS = np.abs(ERROR)
    I = np.argmax(ABS)
    return {
        "rmse": float(np.sqrt(np.mean(ERROR**2))),
        "p95": float(np.quantile(ABS, 0.95, method="inverted_cdf")),
        "peak": float(ABS[I]),
        "peak_us": int(TIME[I]),
        "end": float(ERROR[-1]),
    }


def availability(TIME, FLAGS):
    require(np.isin(FLAGS, (0, 1)).all(), "Invalid capability")
    # A final sample has no following interval. Keep even an end-only loss visible.
    CHANGES = np.diff(np.r_[False, FLAGS == 0, False].astype(int))
    START = np.flatnonzero(CHANGES == 1)
    STOP = np.flatnonzero(CHANGES == -1)
    GAPS = np.r_[TIME, TIME[-1]][STOP] - TIME[START]
    return {
        "unavailable_us": int(GAPS.sum()),
        "longest_gap_us": int(GAPS.max(initial=0)),
        "first_loss_us": int(TIME[START[0]]) if START.size else None,
        "restored_us": int(TIME[STOP[-1]]) if STOP.size and STOP[-1] < len(TIME) else None,
    }


def corrections(OUTPUT, FIXES, GROUP, RETURN, LOSS=START_US + LOSS_S * 1_000_000):
    TIME = OUTPUT["time"]
    require(
        not OUTPUT[f"{GROUP}_failed"].any() and not OUTPUT[f"{GROUP}_reset_failures"].any(),
        "GNSS correction or reset failure",
    )
    EVENTS = {}
    CORRECTED = np.diff(OUTPUT[f"{GROUP}_corrected"]) > 0
    REJECTED = np.diff(OUTPUT[f"{GROUP}_rejected"]) > 0
    require(not (CORRECTED & REJECTED).any(), "Same GNSS group both corrected and rejected")
    # These tapes retain one GNSS source. Even without a new correction,
    # the cited evaluation and reset must refer to fixes already seen by fusion.
    for FIELD in ("sample", "reset_sample"):
        STAMP = OUTPUT[f"{GROUP}_{FIELD}"]
        require(
            ((STAMP == 0) | np.isin(STAMP, FIXES)).all() and (STAMP <= OUTPUT["fusion"]).all(),
            f"Invalid retained {GROUP} {FIELD}",
        )
    for NAME, EVENT in (("corrected", "correction"), ("resets", "reset"), ("rejected", "rejection")):
        COUNT = OUTPUT[f"{GROUP}_{NAME}"]
        require(((COUNT >= 0) & (COUNT == np.floor(COUNT))).all(), f"Invalid {GROUP} {NAME} counter")
        CHANGE = np.diff(COUNT, prepend=COUNT[0])
        require(np.isin(CHANGE, (0, 1)).all(), f"Invalid {GROUP} {NAME} count")
        ACTIVE = CHANGE > 0
        SAMPLE = OUTPUT[f"{GROUP}_reset_sample" if NAME == "resets" else f"{GROUP}_sample"]
        SAMPLES = SAMPLE[ACTIVE]
        require(
            np.isin(SAMPLES, FIXES).all()
            and (np.diff(SAMPLES) > 0).all()
            # This tape uses exact multiples of the 4 ms grid and zero GNSS delay.
            and np.array_equal(SAMPLES, OUTPUT["fusion"][ACTIVE]),
            f"Unmatched {GROUP} {NAME}",
        )
        if NAME == "corrected":
            require(
                (SAMPLES < LOSS).any() and (SAMPLES >= TIME[-1] - 5_000_000).any(),
                f"Missing {GROUP} correction progress",
            )
        EVENTS[NAME] = int(ACTIVE.sum())
        AFTER = np.flatnonzero(ACTIVE & (SAMPLE >= RETURN))
        EVENTS[f"first_{EVENT}_us"] = int(TIME[AFTER[0]]) if AFTER.size else None
        EVENTS[f"first_{EVENT}_sample_us"] = int(SAMPLE[AFTER[0]]) if AFTER.size else None
    return EVENTS


def mapping_mask(OUTPUT):
    require(np.isin(OUTPUT["geographic"], (0, 1)).all(), "Invalid geographic status")
    MAPPED = OUTPUT["geographic"] == 1
    require((OUTPUT["global"] <= MAPPED).all(), "Global output without a geographic point")
    require((OUTPUT["global"] <= OUTPUT["hp"]).all(), "Global position without horizontal position")
    return MAPPED


def aligned_output(RAW, TRUTH, FIXES):
    TIME = RAW["time"]
    require(np.all(np.diff(TIME) == PERIOD_US), "Missing, duplicated or shifted output")
    OUTPUT = RAW[TIME >= START_US + SCORE_S * 1_000_000]
    REF = {K: V[SCORE_S * HZ :] for K, V in TRUTH.items()}
    TIME = REF["time"]
    require(np.array_equal(OUTPUT["time"], TIME), "Output does not cover the scoring grid")
    require(all(np.isfinite(OUTPUT[K]).all() for K in OUTPUT.dtype.names), "Non-finite navigation output")
    require(mapping_mask(OUTPUT).all(), "Missing geographic mapping")
    # The pinned SIH 250 Hz profile has a 53-interval lag on a jitter-free input.
    require(np.array_equal(OUTPUT["fusion"], TIME - 212_000), "Invalid delayed fusion time")
    require(not OUTPUT["rejected"].any(), "GNSS admission rejection")

    # At t=0 the session is still uninitialized. Every subsequent delivered fix
    # must reach admission. The delayed selector can still hold recent samples.
    for FIELD, CLOCK in (("accepted", TIME), ("selected", OUTPUT["fusion"])):
        EXPECTED = np.searchsorted(FIXES[1:], CLOCK, side="right")
        require(np.array_equal(OUTPUT[FIELD], EXPECTED), f"Unexpected GNSS {FIELD} sequence")
    MAG = OUTPUT["magnetic"]
    require(
        ((MAG >= 0) & (MAG == np.floor(MAG))).all() and np.isin(np.diff(MAG), (0, 1)).all() and MAG[-1] > MAG[0],
        "Invalid magnetic correction progress",
    )
    return OUTPUT, REF


def navigation_service(OUTPUT, FIXES, LOSS, GAP):
    """Check GNSS service on a 10 Hz tape with a single scheduled gap in seconds."""
    TIME = OUTPUT["time"]
    PLAN = np.arange(START_US, TIME[-1] + 1, 100_000)
    PLAN = PLAN[(PLAN <= LOSS) | (PLAN > LOSS + GAP * 1_000_000)]
    require(np.array_equal(FIXES, PLAN), "Incorrect GNSS delivery schedule")
    RETURN = FIXES[FIXES > LOSS][0]
    SUPPORT = {K: availability(TIME, OUTPUT[K]) for K in CAPABILITIES}
    REQUIRED = (TIME <= LOSS) | (TIME >= TIME[-1] - 5_000_000)
    # No other position, height or velocity source exists on these tapes.
    FUSION = OUTPUT["fusion"]
    EXPIRED = (FUSION >= LOSS + 5_000_000) & (FUSION < RETURN)
    for K in ("hp", "vp", "hv", "vv", "global"):
        require((OUTPUT[K][REQUIRED] if GAP else OUTPUT[K]).all(), f"Unavailable {K} in a required phase")
        require(not OUTPUT[K][EXPIRED].any(), f"Expired {K} during GNSS loss")
    require(OUTPUT["tilt"].all(), "Lost tilt")
    RESULT = {
        "samples": len(TIME),
        "availability": SUPPORT,
        "first_fix_after_loss_us": int(RETURN),
        "position": corrections(OUTPUT, FIXES, "p", RETURN, LOSS),
        "velocity": corrections(OUTPUT, FIXES, "v", RETURN, LOSS),
    }
    if GAP:
        for FLAG, GROUP in (("hp", "position"), ("hv", "velocity")):
            WITHDRAWAL = SUPPORT[FLAG]["first_loss_us"]
            require(WITHDRAWAL is not None, f"Missing {GROUP} withdrawal")
            ACTION = min(
                T for T in (RESULT[GROUP]["first_correction_us"], RESULT[GROUP]["first_reset_us"]) if T is not None
            )
            require(
                WITHDRAWAL < ACTION and not OUTPUT[FLAG][(TIME >= WITHDRAWAL) & (TIME < ACTION)].any(),
                f"Premature {GROUP} recovery",
            )
    return RESULT


def assess(RAW, TRUTH, FIXES, GAP):
    OUTPUT, REF = aligned_output(RAW, TRUTH, FIXES)
    TIME = REF["time"]
    RESULT = navigation_service(OUTPUT, FIXES, START_US + LOSS_S * 1_000_000, GAP)
    require(OUTPUT["heading"].all(), "Lost heading")
    RETURN = RESULT["first_fix_after_loss_us"]
    ERRORS = errors(OUTPUT, REF)
    # Fixed windows include the diagnostic trajectory while navigation is unavailable.
    for PHASE, A, B in (
        ("before", SCORE_S, LOSS_S),
        ("interruption", LOSS_S, LOSS_S + 10),
        ("recovery", LOSS_S + 10, END_S - 5),
        ("settled", END_S - 5, END_S),
    ):
        MASK = (TIME >= START_US + A * 1_000_000) if A == SCORE_S else (TIME > START_US + A * 1_000_000)
        MASK &= TIME <= START_US + B * 1_000_000
        RESULT[PHASE] = {K: statistics(TIME[MASK], V[MASK]) for K, V in ERRORS.items()}
    RESULT.update(valid_peaks(TIME, OUTPUT, ERRORS))
    RESULT["valid_components"] = {
        FLAG: statistics(TIME[OUTPUT[FLAG] == 1], ERRORS[KEY][OUTPUT[FLAG] == 1])
        for FLAG, KEY in (("tilt", "tilt_deg"), ("heading", "yaw_deg"),
                          ("hp", "position_horizontal_m"), ("vp", "position_down_m"),
                          ("hv", "velocity_horizontal_m_s"), ("vv", "velocity_down_m_s"))
    }
    if GAP:
        for H, V, GROUP, KEY in VECTORS:
            VALID = (OUTPUT[H] == 1) & (OUTPUT[V] == 1)
            RESULT[GROUP]["outage"] = outage(TIME, VALID, ERRORS[KEY], RETURN, PEAK_LIMITS["valid_" + KEY])
    return RESULT


def outage(TIME, VALID, ERROR, RETURN, LIMIT):
    """Measure current-output service independently of delayed correction and reset events."""
    LOSS = START_US + LOSS_S * 1_000_000
    DURATIONS = np.diff(TIME, append=TIME[-1])
    EXCEEDED = ERROR > LIMIT
    UNAVAILABLE = np.flatnonzero(~VALID & (TIME > LOSS))
    require(UNAVAILABLE.size > 0, "Missing withdrawal")
    RECOVERED = np.flatnonzero(VALID & (TIME >= RETURN) & (TIME > TIME[UNAVAILABLE[0]]))
    # Report the observed suffix only. This makes no additional dwell-time assumption.
    BAD = np.flatnonzero((~VALID | EXCEEDED) & (TIME >= RETURN))
    START = BAD[-1] + 1 if BAD.size else np.searchsorted(TIME, RETURN)
    BREACH = np.flatnonzero(EXCEEDED & (TIME > LOSS) & (TIME < RETURN))
    return {
        "last_pre_return_error": float(ERROR[np.searchsorted(TIME, RETURN) - 1]),
        "first_limit_exceeded_us": int(TIME[BREACH[0]]) if BREACH.size else None,
        "valid_over_limit_us": int(DURATIONS[VALID & EXCEEDED].sum()),
        "valid_over_limit_samples": int((VALID & EXCEEDED).sum()),
        "first_valid_delay_us": int(TIME[RECOVERED[0]] - RETURN) if RECOVERED.size else None,
        "valid_within_limit_through_end_us": int(TIME[START]) if START < len(TIME) else None,
    }


def valid_peaks(TIME, OUTPUT, ERRORS):
    RESULT = {}
    for H, V, _, CHANNEL in VECTORS:
        VALID = (OUTPUT[H] == 1) & (OUTPUT[V] == 1)
        RESULT[f"valid_{CHANNEL}"] = statistics(TIME[VALID], ERRORS[CHANNEL][VALID])
    return RESULT
