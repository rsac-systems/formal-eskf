# SPDX-License-Identifier: BSD-3-Clause
"""Finite-trace covariance certificates. Matrix arithmetic below is rational."""

import math
import struct
from fractions import Fraction as Q
from pathlib import Path

import numpy as np
from ins.verify import require
from ins.verify.cpp import parse
from ins.verify.numerical import check_record, round_ieee

UNIT = Q(1, 2**53)
KERNEL = Path(__file__).resolve().parents[3] / "include/formal_eskf/eskf/generated/ins_covariance.hpp"


def identity(N):
    return np.eye(N, dtype=int).astype(object)


def positive_definite(X):
    """Sylvester criterion via fraction-free elimination on scaled dyadics."""
    require((X == X.T).all(), "asymmetric matrix")
    SCALE = max(V.denominator for V in X.flat)
    require(all(SCALE % V.denominator == 0 for V in X.flat), "expected dyadics")
    A = [[int(V * SCALE) for V in ROW] for ROW in X]
    PREVIOUS = 1
    for K in range(len(A)):
        PIVOT = A[K][K]
        require(PIVOT > 0, f"nonpositive leading minor {K + 1}")
        for I in range(K + 1, len(A)):
            for J in range(K + 1, I + 1):
                VALUE, REMAINDER = divmod(A[I][J] * PIVOT - A[I][K] * A[K][J], PREVIOUS)
                require(REMAINDER == 0, "inexact elimination")
                A[I][J] = A[J][I] = VALUE
        PREVIOUS = PIVOT


def singular_control(P):
    # Same exact binary64 witness as NumericalCovariance.lean. No next call
    # consumes this result: its exact PSD caller premise no longer holds.
    EXPECTED = np.zeros_like(P)
    EXPECTED[0, 0] = Q(4612334536773729, 2**52)
    EXPECTED[0, 3] = EXPECTED[3, 0] = Q(6836464234348413, 2**51)
    EXPECTED[3, 3] = 9
    require((P == EXPECTED).all(), "review changed rank-one witness")
    require(P[0, 0] * P[3, 3] < P[0, 3] ** 2, "missing negative direction")


def residual(NAME, ACTUAL, EXACT, SCALE):
    ERRORS = abs(ACTUAL - EXACT)
    require((ERRORS <= 128 * UNIT * np.maximum(SCALE, 1)).all(), f"{NAME} residual")
    return ERRORS.max()


def update(NAME, ACTUAL, A, P, B, W, DEFICIT):
    EXACT = A @ P @ A.T + B @ W @ B.T
    SCALE = abs(A) @ abs(P) @ abs(A.T) + abs(B) @ abs(W) @ abs(B.T)
    E = residual(NAME, ACTUAL, EXACT, SCALE)
    # Independently discharge both the strict caller premise and the
    # alternative finite-horizon bound. Do not reset the latter to zero.
    positive_definite(EXACT - identity(15) * (15 * E))
    positive_definite(ACTUAL)
    GRAM = A @ A.T
    G = max(sum(abs(V) for V in ROW) for ROW in GRAM)
    # Outward rounding keeps denominators bounded over repeated updates.
    NEXT = Q(math.ceil((G * DEFICIT + 15 * E) * 2**90), 2**90)
    require(NEXT < Q(1, 16), f"{NAME} cumulative deficit")
    return NEXT


def pivots(S, L, DIAGONAL):
    for I in range(3):
        PREFIX = L[: I + 1, :I]
        FACTORED = PREFIX @ PREFIX.T
        FACTORED[I, I] += DIAGONAL[I]
        E = abs(FACTORED - S[: I + 1, : I + 1]).max()
        require((I + 1) * E < Q(1, 8), "pivot budget")
        # Witness perpendicular to the preceding columns, with final entry 1.
        X = np.array([Q(0)] * I + [Q(1)], dtype=object)
        for J in reversed(range(I)):
            X[J] = -sum(PREFIX[K, J] * X[K] for K in range(J + 1, I + 1)) / PREFIX[J, J]
        require((PREFIX.T @ X == 0).all() and DIAGONAL[I] > 0, "pivot certificate")
        require(L[I, I] > 0 and abs(L[I, I] ** 2 - DIAGONAL[I]) <= 4 * UNIT * DIAGONAL[I], "root residual")


def solve(P, H, V, PHt, S, K, DEFICIT):
    require((PHt == P @ H.T).all(), "velocity cross covariance")
    E = residual("innovation", S, H @ P @ H.T + V, H @ abs(P) @ H.T + abs(V))
    # H selects three axes (squared amplification 1). V exceeds 3I/16.
    require(DEFICIT + 3 * E < Q(1, 16), "insufficient innovation margin")
    positive_definite(S - identity(3) * Q(1, 8))
    positive_definite(identity(3) - S)
    residual("solve", K @ S, PHt, abs(K) @ abs(S) + abs(PHt))
    # The 1-norm bounds each transposed residual column's 2-norm.
    return 8 * max(sum(abs(V) for V in ROW) for ROW in K @ S - PHt)


def verify(READ):
    def matrix(NAME, N, M=None):
        VALUES = READ(NAME, N * (M or N))
        return np.array(list(map(Q, VALUES)), dtype=object).reshape(N, M or N)

    def prior(NAME):
        VALUES = READ(NAME, 4)
        require(abs(sum(Q(V) ** 2 for V in VALUES) - 1) <= Q(3, 10**14), NAME)
        DOT = Q(0)
        for V in VALUES:
            DOT = round_ieee(DOT + round_ieee(Q(V) ** 2, 64), 64)
        require(abs(DOT - 1) <= Q(4, 10**14), f"{NAME} prior")

    singular_control(matrix("singular", 15))
    NOISE = matrix("noise", 12)
    V = matrix("V", 3)
    P = matrix("initial", 15)
    DT = Q(0.004)
    EXPECTED = [round_ieee(round_ieee(Q(V) * DT, 64) * DT, 64) for V in (1.0, 0.0025)] + [
        round_ieee(Q(V) * DT, 64) for V in (1e-6, 1e-8)
    ]
    require((NOISE == np.diag(np.repeat(EXPECTED, 3))).all(), "unexpected discrete noise")
    positive_definite(NOISE)
    require((V * 32 == np.array([[8, 1, 0], [1, 8, -1], [0, -1, 8]])).all(), "measurement noise")
    positive_definite(V - identity(3) * Q(3, 16))
    require((P == identity(15) * Q(1, 4)).all(), "prior")
    H = identity(15)[3:6]
    PROGRAM = parse(KERNEL.read_text())
    DEFICIT = MAX_DEFICIT = MAX_SOLVE = Q(0)
    MAX_RATIO = 0.0
    for STEP in range(1, 251):
        R = matrix("R", 3)
        F = matrix("F", 15)
        # Preserve signed zeros for the generated mirror-bit check.
        OUTPUT = READ("prediction", 15 * 15)
        require(F[0, 3] == DT and F[6, 12] == -DT, "transition interval")
        RECORD = {"bits": 64}
        for NAME, VALUES in (
            ("P", P.flat),
            ("F", F.flat),
            ("R", R.flat),
            ("Q_i", NOISE.flat),
            ("output", OUTPUT),
        ):
            RECORD[NAME] = [struct.unpack("<Q", struct.pack("<d", V))[0] for V in VALUES]
        MAX_RATIO = max(MAX_RATIO, check_record(RECORD, PROGRAM)["max_error_to_bound"])
        PRED = np.array(list(map(Q, OUTPUT)), dtype=object).reshape(15, 15)
        B = identity(15)[:, 3:]
        B[3:6, :3] = R
        DEFICIT = update("prediction", PRED, F, P, B, NOISE, DEFICIT)
        MAX_DEFICIT = max(MAX_DEFICIT, DEFICIT)
        P = PRED
        prior("predicted")
        if STEP % 10:
            continue

        L = matrix("L", 3)
        D = matrix("pivots", 3, 1)[:, 0]
        PHt = matrix("PHt", 15, 3)
        S = matrix("S", 3)
        K = matrix("K", 15, 3)
        MAX_SOLVE = max(MAX_SOLVE, solve(P, H, V, PHt, S, K, DEFICIT))
        pivots(S, L, D)
        C = matrix("joseph", 15)
        DEFICIT = update("Joseph", C, identity(15) - K @ H, P, K, V, DEFICIT)
        MAX_DEFICIT = max(MAX_DEFICIT, DEFICIT)
        T = identity(15)
        T[6:9, 6:9] = matrix("G", 3)
        P = matrix("reset", 15)
        DEFICIT = update("reset", P, T, C, identity(15), identity(15) * 0, DEFICIT)
        MAX_DEFICIT = max(MAX_DEFICIT, DEFICIT)
        prior("corrected")
    return {
        "peak_deficit_bound": math.nextafter(float(MAX_DEFICIT), math.inf),
        "peak_solve_bound": math.nextafter(float(MAX_SOLVE), math.inf),
        "peak_prediction_ratio": MAX_RATIO,
    }
