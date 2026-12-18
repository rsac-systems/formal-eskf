# SPDX-License-Identifier: BSD-3-Clause
"""Independent high-precision SO(3) and WGS84 evaluations on native operands."""

import math
from fractions import Fraction as Q
from itertools import chain, product, repeat

from ins.verify import require
from ins.verify.numerical import round_ieee
from mpmath import mp

UNIT = mp.mpf(2) ** -53
BASE_ANGLES = (
    -180.0,
    -135.0,
    -90.0,
    -85.0,
    -60.0,
    -45.0,
    -1.0,
    -0.0,
    0.0,
    1.0,
    45.0,
    60.0,
    85.0,
    90.0,
    135.0,
    180.0,
)


DEGREES = [
    A
    for X in BASE_ANGLES
    for A in (math.nextafter(X, -math.inf), X, math.nextafter(X, math.inf))
    if abs(A) <= 180
]


def grid():
    HEIGHTS = (
        -12000.0,
        math.nextafter(-12000.0, 0.0),
        -11999.0,
        -1000.0,
        0.0,
        10000.0,
        99999.0,
        math.nextafter(100000.0, 0.0),
        100000.0,
    )
    return product((A for A in DEGREES if abs(A) <= 90), DEGREES, HEIGHTS)


def rounded(STORED, EXACT):
    require(abs(STORED - EXACT) <= abs(STORED) / 2**52 + Q(1, 10**30), "primitive rounding")


def squared_dot(X, EXPECTED):
    ACC = Q(0)
    for VALUE in X:
        TERM = round_ieee(VALUE**2, 64)
        rounded(TERM, VALUE**2)
        TOTAL = round_ieee(ACC + TERM, 64)
        rounded(TOTAL, ACC + TERM)
        require(0 <= TERM <= TOTAL <= EXPECTED, "nonnegative prefix")
        ACC = TOTAL
    require(ACC == EXPECTED, "dot order")


def normalization(READ):
    X = list(map(Q, READ("input", 4)))
    Y = list(map(Q, READ("normalized", 4)))
    FIRST, ROOT, LAST = map(Q, READ("norm", 3))
    squared_dot(X, FIRST)
    squared_dot(Y, LAST)
    # Enclose the mathematical root using exact integer comparisons.
    ERROR = ROOT / 2**52 + Q(1, 10**30)
    require(ROOT >= Q(1, 10**7) and (ROOT - ERROR) ** 2 <= FIRST <= (ROOT + ERROR) ** 2, "sqrt")
    for VALUE, RESULT in zip(X, Y):
        rounded(RESULT, VALUE / ROOT)
    require(
        abs(sum(V**2 for V in Y) - 1) <= Q(3, 10**14) and abs(LAST - 1) <= Q(4, 10**14), "unit quaternion"
    )
    return abs(LAST - 1)


def rotation(READ):
    X, Y, Z = V = mp.matrix(READ("rotation", 3))
    W, A, B, C = READ("exp", 4)
    LOG = mp.matrix(READ("log", 3))
    J = READ("jacobian", 9)
    T = mp.norm(V)
    VECTOR = mp.matrix([A, B, C])
    L = mp.norm(VECTOR)
    require(
        abs(W - mp.cos(T / 2)) <= 64 * UNIT
        and mp.norm(VECTOR - V * mp.sinc(T / 2) / 2, mp.inf) <= 64 * UNIT,
        "Exp",
    )

    # Log takes the supplied quaternion, including its principal branch.
    ANGLE = 2 * mp.atan2(L, abs(W))
    EXPECTED = VECTOR * ((-ANGLE if W < 0 else ANGLE) / L) if L else VECTOR
    require(mp.norm(LOG - EXPECTED, mp.inf) <= 128 * UNIT * max(1, ANGLE), "Log")

    HAT = mp.matrix([[0, -Z, Y], [Z, 0, -X], [-Y, X, 0]])
    # At tiny angles the omitted term is bounded by T²/120.
    SCALE = (T - mp.sin(T)) / T**3 if T > mp.mpf("1e-30") else mp.mpf(1) / 6
    EXACT = mp.eye(3) - HAT * (mp.sinc(T / 2) ** 2 / 2) + HAT**2 * SCALE
    require(
        all(abs(J[I * 3 + K] - EXACT[I, K]) <= 128 * UNIT for I in range(3) for K in range(3)),
        "right Jacobian",
    )


def verify_attitude(READ):
    with mp.workdps(100):
        PEAK = Q(0)
        for _ in range(1133):
            rotation(READ)
            PEAK = max(PEAK, normalization(READ))
        for _ in range(10):
            PEAK = max(PEAK, normalization(READ))
        return float(PEAK)


def forward(LAT, LON, H, E2):
    PHI, LAMBDA = mp.radians(LAT), mp.radians(LON)
    N = 6378137 / mp.sqrt(1 - E2 * mp.sin(PHI) ** 2)
    RHO = (N + H) * mp.cos(PHI)
    return mp.matrix([RHO * mp.cos(LAMBDA), RHO * mp.sin(LAMBDA), (N * (1 - E2) + H) * mp.sin(PHI)])


def inverse(P, Z, E2):
    # Solve the ellipsoid normal equation by Newton iteration, independent
    # of the eight fixed-point steps in the library.
    PHI = mp.atan2(Z, P)
    for _ in range(45):
        S, C = mp.sin(PHI), mp.cos(PHI)
        D = 1 - E2 * S * S
        N = 6378137 / mp.sqrt(D)
        RESIDUAL = P * S - Z * C - E2 * N * S * C
        DERIVATIVE = P * C + Z * S - E2 * N * (C * C - S * S + E2 * S * S * C * C / D)
        STEP = RESIDUAL / DERIVATIVE
        PHI -= STEP
        if abs(STEP) < mp.mpf("1e-70"):
            return PHI, P * mp.cos(PHI) + Z * mp.sin(PHI) - 6378137 * mp.sqrt(1 - E2 * mp.sin(PHI) ** 2)
    raise ValueError("reference inverse did not converge")


def verify_geography(READ):
    # Exact dyadics used by FormalESKF.Geodesy.Binary64.
    EXPECTED = (
        6378137,
        966381879065637 / 2**58,
        482380915665231 / 2**56,
        4473450820141419 / 2**52,
        426594426538365 / 2**26,
        884279719003555 / 2**48,
        5030569068109113 / 2**58,
        1007958012753983 / 2**44,
    )
    require(tuple(READ("constants", 8)) == EXPECTED, "geodetic constants")
    with mp.workdps(100):
        F = mp.mpf(10**9) / 298257223563
        E2 = F * (2 - F)
        for A in DEGREES:
            S, C = READ("angular", 2)
            require(
                abs(S - mp.sin(mp.radians(A))) <= 1e-15 and abs(C - mp.cos(mp.radians(A))) <= 1e-15,
                "degree conversion",
            )

        PEAK = MAX_DISAGREEMENT = REJECTED = INSIDE = OUTSIDE = 0
        for POINT in chain(grid(), repeat(None, 20)):
            VECTOR = mp.matrix(READ("ecef" if POINT else "polar", 3))
            if POINT:
                require(mp.norm(VECTOR - forward(*POINT, E2)) <= 1e-7, "forward ECEF")
            X, Y, Z = VECTOR
            P = mp.hypot(X, Y)
            PHI, H = inverse(P, Z, E2)
            EXCESS = max(-12000 - H, H - 100000)
            RESULT = READ("inverse", 3, allow_rejection=POINT is not None)
            if RESULT is None:
                require(abs(EXCESS) <= 2e-7, "interior height rejected")
                REJECTED += 1
                if EXCESS < -mp.mpf("1e-60"):
                    INSIDE += 1
                    MAX_DISAGREEMENT = max(MAX_DISAGREEMENT, -EXCESS)
                continue
            if EXCESS > mp.mpf("1e-60"):
                OUTSIDE += 1
                MAX_DISAGREEMENT = max(MAX_DISAGREEMENT, EXCESS)
            LAT, LON, HEIGHT = RESULT
            require(-12000 <= HEIGHT <= 100000 and abs(HEIGHT - H) <= 2e-7, "height")
            require(abs(mp.radians(LAT) - PHI) <= 7e-15, "latitude")
            if P:
                require(
                    abs(mp.sin(mp.radians(LON)) - Y / P) <= 1e-15
                    and abs(mp.cos(mp.radians(LON)) - X / P) <= 1e-15,
                    "longitude",
                )
            require(-90 <= LAT <= 90 and -180 <= LON < 180 and (P or LON == 0), "inverse angles")
            PEAK = max(PEAK, mp.norm(VECTOR - forward(*RESULT, E2)))
        require(PEAK <= 1e-6, "Cartesian reconstruction")
        return {
            "peak_m": float(PEAK),
            "boundary_rejections": REJECTED,
            "peak_disagreement_distance_m": float(MAX_DISAGREEMENT),
            "inside_rejected": INSIDE,
            "outside_admitted": OUTSIDE,
        }
