"""Analytic NED motion and sensor-only inputs for the 250 Hz INS benchmark."""

import numpy as np
from pyproj import Transformer

HZ = 250
PERIOD_US = 1_000_000 // HZ
START_US = 1_000_000
SCORE_S = 17
LOSS_S = 31
END_S = 56
MOTIONS = ("straight", "turn")
GAPS = (0, 5, 10)
SPEED = 12.0
CIRCLES_S = 6 * 20
LAT, LON = 25.0, 120.0
TO_ECEF = Transformer.from_crs(4979, 4978, always_xy=True)
TO_LLA = Transformer.from_crs(4978, 4979, always_xy=True)


def ned_axes(LATITUDE, LONGITUDE):
    """Rows of the ECEF to local NED rotation."""
    PHI, LAMBDA = np.deg2rad(LATITUDE), np.deg2rad(LONGITUDE)
    S, C, SL, CL = np.sin(PHI), np.cos(PHI), np.sin(LAMBDA), np.cos(LAMBDA)
    return np.stack((-S * CL, -S * SL, C, -SL, CL, np.zeros_like(S), -C * CL, -C * SL, -S), axis=-1).reshape(
        PHI.shape + (3, 3)
    )


ORIGIN = np.array(TO_ECEF.transform(LON, LAT, 0.0))
AXES = ned_axes(LAT, LON)


def motion(NAME):
    if NAME not in (*MOTIONS, "circles"):
        raise ValueError("Unknown trajectory")
    END = LOSS_S + CIRCLES_S + 30 if NAME == "circles" else END_S
    TICK = np.arange(END * HZ + 1)
    T = TICK / HZ
    # Half-cosine speed ramp from 18 to 26 s and its exact integral.
    RAMP = np.clip(T - 18.0, 0.0, 8.0)
    SPEED_N = SPEED * (1.0 - np.cos(np.pi * RAMP / 8.0)) / 2.0
    NORTH = SPEED * ((RAMP - 8.0 / np.pi * np.sin(np.pi * RAMP / 8.0)) / 2.0 + np.maximum(T - 26.0, 0.0))
    EAST = np.zeros_like(T)
    YAW = np.zeros_like(T)
    RATE = np.pi / 10.0
    RADIUS = SPEED / RATE
    ELAPSED = T - LOSS_S
    if NAME == "turn":
        YAW = RATE * np.clip(ELAPSED, 0.0, 5.0)
        NORTH = np.minimum(NORTH, NORTH[LOSS_S * HZ]) + RADIUS * np.sin(YAW)
        EAST = RADIUS * (1.0 - np.cos(YAW)) + SPEED * np.maximum(ELAPSED - 5.0, 0.0)
    elif NAME == "circles":
        # Each 40 s figure eight returns to the entry point with continuous yaw.
        PHASE = np.clip(ELAPSED, 0.0, CIRCLES_S) % 40.0
        SIDE = np.where(PHASE <= 20.0, 1.0, -1.0)
        YAW = RATE * np.minimum(PHASE, 40.0 - PHASE)
        NORTH = np.minimum(NORTH, NORTH[LOSS_S * HZ]) + SIDE * RADIUS * np.sin(YAW)
        NORTH += SPEED * np.maximum(ELAPSED - CIRCLES_S, 0.0)
        EAST = SIDE * RADIUS * (1.0 - np.cos(YAW))
    C, S = np.cos(YAW), np.sin(YAW)
    ZERO = np.zeros_like(T)
    POSITION = np.column_stack((NORTH, EAST, ZERO))
    VELOCITY = np.column_stack((SPEED_N * C, SPEED_N * S, ZERO))
    ROTATION = np.column_stack((C, -S, ZERO, S, C, ZERO, ZERO, ZERO, ZERO + 1.0)).reshape(-1, 3, 3)

    # Integrals in instantaneous body axes. The level turn has f_y = speed * yaw rate.
    ANGLE = np.diff(YAW, prepend=0.0)
    DV = np.column_stack((np.diff(SPEED_N, prepend=0.0), SPEED * ANGLE, ZERO - 9.80665 / HZ))
    DA = np.column_stack((ZERO, ZERO, ANGLE))
    LON_D, LAT_D, HEIGHT = TO_LLA.transform(*(ORIGIN + POSITION @ AXES).T)
    ROTATE = ned_axes(LAT_D, LON_D) @ AXES.T
    LOCAL_V = np.einsum("nij,nj->ni", ROTATE, VELOCITY)
    LOCAL_R = ROTATE @ ROTATION
    FIELD = LOCAL_R.transpose(0, 2, 1) @ np.array([20.0, 0.0, 40.0])
    TRUTH = {"time": START_US + TICK * PERIOD_US, "position": POSITION, "velocity": LOCAL_V, "rotation": LOCAL_R}
    FIX = np.column_stack((LAT_D, LON_D, HEIGHT, LOCAL_V))
    MAG = TICK % (HZ // 50) == 0
    IMU = np.column_stack((TRUTH["time"], T < 18.0, DV, DA, MAG, np.where(MAG[:, None], FIELD, 0.0)))
    return TRUTH, IMU, FIX


def inputs(IMU, FIX, GAP):
    if GAP not in GAPS:
        raise ValueError("Unknown interruption")
    TICK = np.arange(len(IMU))
    LOST = (TICK > LOSS_S * HZ) & (TICK <= (LOSS_S + GAP) * HZ)
    DELIVERED = (TICK % (HZ // 10) == 0) & ~LOST
    # Withheld rows carry neither position nor velocity values.
    return np.column_stack((IMU, DELIVERED, np.where(DELIVERED[:, None], FIX, 0.0)))
