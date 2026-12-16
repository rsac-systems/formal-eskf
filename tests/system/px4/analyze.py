#!/usr/bin/env python3
"""Independently check logged SIH truth against estimator and flight state."""
import argparse
import json
import hashlib
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog


# Pinned msg/versioned/VehicleStatus.msg; uORB states, not MAVLink modes.
NAV_ALTCTL = 1
NAV_DESCEND = 12
NAV_OFFBOARD = 14
NAV_LAND = 18
ARMED = 2

# Commander publishes on change and at 500 ms; this scenario logs at 20 ms.
# This is an observation allowance, not a target scheduling/WCET guarantee.
COMMANDER_RESPONSE_US = 500_000 + 20_000


def columns(DATA, NAMES):
    return np.column_stack([DATA[NAME] for NAME in NAMES])


def interpolate(SOURCE, NAMES, TIMESTAMPS):
    if not covered(SOURCE, int(TIMESTAMPS[0]), int(TIMESTAMPS[-1])):
        raise ValueError("Truth does not bracket the estimates without gaps")
    return np.column_stack([np.interp(TIMESTAMPS, clock(SOURCE), SOURCE[NAME]) for NAME in NAMES])


def rms(VECTOR):
    return float(np.sqrt(np.mean(np.sum(VECTOR**2, axis=1))))


@dataclass
class Comparison:
    """Time-aligned estimates and independent truth for scoring and plots."""
    start_us: int
    position_time: np.ndarray
    true_position: np.ndarray
    estimated_position: np.ndarray
    position_error: np.ndarray
    velocity_error: np.ndarray
    origin_offset: np.ndarray
    attitude_time: np.ndarray
    attitude_error_deg: np.ndarray
    quaternion_norm_error: np.ndarray


def plot_comparison(DIRECTORY, REPORT, COMPARISON):
    FIG, AXES = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    AXES[0, 0].plot(COMPARISON.true_position[:, 1], COMPARISON.true_position[:, 0], label="SIH truth")
    AXES[0, 0].plot(COMPARISON.estimated_position[:, 1], COMPARISON.estimated_position[:, 0], label="formal-eskf", alpha=.8)
    AXES[0, 0].set(xlabel="East (m)", ylabel="North (m)", title="Closed-loop square flight", aspect="equal")
    AXES[0, 0].legend()
    SECONDS = (COMPARISON.position_time - COMPARISON.start_us) * 1e-6
    AXES[0, 1].plot(SECONDS, -COMPARISON.true_position[:, 2], label="SIH truth")
    AXES[0, 1].plot(SECONDS, -COMPARISON.estimated_position[:, 2], label="formal-eskf", alpha=.8)
    AXES[0, 1].set(xlabel="Airborne time (s)", ylabel="Height (m)", title="Takeoff, hover, auto-land")
    AXES[0, 1].legend()
    for AXIS, NAME in enumerate(["North", "East", "Down"]):
        AXES[1, 0].plot(SECONDS, COMPARISON.position_error[:, AXIS], label=NAME)
    AXES[1, 0].set(xlabel="Airborne time (s)", ylabel="Estimate - truth (m)", title="Position estimation error")
    AXES[1, 0].legend()
    AXES[1, 1].plot((COMPARISON.attitude_time - COMPARISON.start_us) * 1e-6, COMPARISON.attitude_error_deg)
    AXES[1, 1].set(xlabel="Airborne time (s)", ylabel="Quaternion angle error (deg)", title="Attitude estimation error")
    for AX in AXES.flat:
        AX.grid(alpha=.3)
    FIG.suptitle(f"formal-eskf replaces EKF2 | PX4 SIH | {REPORT['result'].upper()}")
    FIG.savefig(DIRECTORY / "flight.png", dpi=160)
    plt.close(FIG)


def acceptance_checks(FLIGHT, LOG, VALUES, FINITE, COVARIANCE_DIAGONALS, FAULT_FLAGS, FAILSAFE):
    """Fixed SIH acceptance criteria; do not tune them to make a run pass."""
    return {
        "normal_arm_and_all_waypoints": len(FLIGHT["phases"]) == 5 and FLIGHT["normal_arming"],
        "no_ekf2_output": not any(DATASET.name in ("ekf2_timestamps", "estimator_selector_status") for DATASET in LOG.data_list),
        "finite_state": FINITE,
        "finite_nonnegative_published_variances": bool(COVARIANCE_DIAGONALS.size > 0 and np.isfinite(COVARIANCE_DIAGONALS).all() and (COVARIANCE_DIAGONALS >= 0).all()),
        "airborne_at_least_50_s": VALUES["airborne_duration_s"] >= 50.,
        "reached_5_m": 4. <= VALUES["max_truth_height_m"] <= 7.,
        "flew_north_and_east": VALUES["truth_north_span_m"] >= 6. and VALUES["truth_east_span_m"] >= 6.,
        "position_rmse_below_1_5_m": VALUES["position_3d_rmse_m"] < 1.5,
        "velocity_rmse_below_0_5_m_s": VALUES["velocity_3d_rmse_m_s"] < 0.5,
        "attitude_rmse_below_5_deg": VALUES["attitude_rmse_deg"] < 5.,
        "attitude_max_below_15_deg": VALUES["attitude_max_error_deg"] < 15.,
        "unit_quaternion": VALUES["quaternion_max_norm_error"] < 1e-5,
        "valid_estimate_through_flight": VALUES["valid_estimate_fraction"] > 0.99,
        "no_numerical_fault_flags": bool((FAULT_FLAGS == 0).all()),
        "no_failsafe_in_air": bool((FAILSAFE == 0).all()),
        "landed_near_ground": abs(VALUES["final_truth_height_m"]) < 0.5,
        "auto_disarmed": any("automatically disarmed" in EVENT["event"] for EVENT in FLIGHT["events"]),
        "ulog_dropout_below_1_percent": VALUES["ulog_dropout_total_s"] < 0.01 * VALUES["airborne_duration_s"],
    }


def flight_variances(ODOMETRY, START, END):
    if ODOMETRY is None:
        return np.array([])
    # Normal-flight acceptance starts airborne. Before staged initialization,
    # unavailable navigation variances are NaN by contract.
    return columns(ODOMETRY, [f"{GROUP}_variance[{AXIS}]"
                              for GROUP in ("position", "orientation", "velocity") for AXIS in range(3)])[
                                  window(ODOMETRY, START, END)]


def load_flight(DIRECTORY):
    FLIGHT = json.loads((DIRECTORY / "flight.json").read_text())
    if FLIGHT["result"] != "flight_pass_pending_ulog_analysis":
        raise RuntimeError("Live flight checks did not pass")
    PATHS = [DIRECTORY / PATH for PATH in FLIGHT["ulogs"]]
    if len(PATHS) != 1:
        raise RuntimeError(f"Expected one ULog, found {len(PATHS)}")
    PATH = PATHS[0].resolve()
    if not PATH.is_relative_to(DIRECTORY.resolve()):
        raise ValueError("ULog path leaves the evidence directory")
    if hashlib.sha256(PATH.read_bytes()).hexdigest() != FLIGHT.get("ulog_sha256", {}).get(FLIGHT["ulogs"][0]):
        raise ValueError("ULog content does not match the recorded flight")
    PROVENANCE = (DIRECTORY / "provenance.json").read_bytes()
    if hashlib.sha256(PROVENANCE).hexdigest() != FLIGHT.get("provenance_sha256"):
        raise ValueError("Provenance content does not match the recorded flight")
    RECORD = json.loads(PROVENANCE)
    if RECORD["scenario_id"] != FLIGHT["scenario_id"]:
        raise ValueError("Scenario identity differs between flight and provenance")
    LOG = ULog(str(PATH))
    return FLIGHT, LOG, PATHS[0]


def assess_square(FLIGHT, LOG):
    LOCAL = LOG.get_dataset("vehicle_local_position").data
    TRUTH = LOG.get_dataset("vehicle_local_position_groundtruth").data
    ATTITUDE = LOG.get_dataset("vehicle_attitude").data
    TRUE_ATTITUDE = LOG.get_dataset("vehicle_attitude_groundtruth").data
    STATUS = LOG.get_dataset("vehicle_status").data
    LAND = LOG.get_dataset("vehicle_land_detected").data
    ESTIMATOR = LOG.get_dataset("estimator_status").data
    ODOMETRY = next((D.data for D in LOG.data_list if D.name == "vehicle_odometry"), None)
    AIRBORNE_TIMES = LAND["timestamp"][LAND["landed"] == 0]
    if len(AIRBORNE_TIMES) == 0:
        raise RuntimeError("Land detector never reported airborne")
    START, END = AIRBORNE_TIMES[0], AIRBORNE_TIMES[-1]
    for DATA in (LOCAL, ATTITUDE, TRUTH, TRUE_ATTITUDE):
        if not covered(DATA, START, END):
            raise ValueError("Missing, frozen or gapped flight output/truth")
    for DATA in (STATUS, ESTIMATOR, LAND):
        if not covered(DATA, START, END, MAX_GAP_US=2_000_000, ALLOW_DUPLICATES=True):
            raise ValueError("Missing flight status coverage")

    if ODOMETRY is None or not covered(ODOMETRY, START, END):
        raise ValueError("Missing, frozen or gapped flight odometry")
    COMPARISON = compare_truth(LOCAL, TRUTH, ATTITUDE, TRUE_ATTITUDE, START, END)
    LOCAL_WINDOW = require_window(LOCAL, START, END)
    STATUS_WINDOW = require_window(STATUS, START, END)
    ESTIMATOR_WINDOW = require_window(ESTIMATOR, START, END)
    FINITE = finite_errors(COMPARISON)
    VALID = np.logical_and.reduce([LOCAL[NAME][LOCAL_WINDOW] for NAME in
                                   ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid", "heading_good_for_control")])
    COVARIANCE_DIAGONALS = flight_variances(ODOMETRY, START, END)
    VALUES = {
        "airborne_duration_s": float((END - START) * 1e-6),
        "max_truth_height_m": float(-np.min(COMPARISON.true_position[:, 2])),
        "truth_north_span_m": float(np.ptp(COMPARISON.true_position[:, 0])),
        "truth_east_span_m": float(np.ptp(COMPARISON.true_position[:, 1])),
        "position_3d_rmse_m": rms(COMPARISON.position_error),
        "position_3d_max_error_m": float(np.max(np.linalg.norm(COMPARISON.position_error, axis=1))),
        "velocity_3d_rmse_m_s": rms(COMPARISON.velocity_error),
        "attitude_rmse_deg": float(np.sqrt(np.mean(COMPARISON.attitude_error_deg**2))),
        "attitude_max_error_deg": float(np.max(COMPARISON.attitude_error_deg)),
        "quaternion_max_norm_error": float(np.max(COMPARISON.quaternion_norm_error)),
        "valid_estimate_fraction": float(np.mean(VALID)),
        "final_truth_height_m": float(-TRUTH["z"][-1]),
        "ulog_dropout_count": len(LOG.dropouts),
        "ulog_dropout_total_s": sum(DROP.duration for DROP in LOG.dropouts) * 1e-3,
        "origin_translation_to_truth_ned_m": COMPARISON.origin_offset.tolist(),
        "logged_topics": sorted({DATASET.name for DATASET in LOG.data_list}),
    }
    CHECKS = acceptance_checks(FLIGHT, LOG, VALUES, FINITE, COVARIANCE_DIAGONALS,
                               ESTIMATOR["filter_fault_flags"][ESTIMATOR_WINDOW], STATUS["failsafe"][STATUS_WINDOW])
    CHECKS.update(square_phase_checks(FLIGHT, LOCAL, STATUS, LOG.get_dataset("trajectory_setpoint").data))
    CHECKS["logged_automatic_landing"] = bool(LAND["landed"][-1] and STATUS["arming_state"][-1] != ARMED
                                             and clock(LAND)[-1] >= END and clock(STATUS)[-1] >= END)
    for NAME, SOURCE in (("local_position", LOCAL), ("attitude", ATTITUDE), ("odometry", ODOMETRY)):
        MASK = window(SOURCE, START, END)
        AGE = SOURCE["timestamp"][MASK].astype(np.int64) - clock(SOURCE)[MASK]
        CHECKS[f"sample_age_{NAME}"] = bool(((AGE >= 0) & (AGE <= 100000)).all())
    return CHECKS, VALUES, COMPARISON


def analyze_square(DIRECTORY):
    FLIGHT, LOG, LOG_PATH = load_flight(DIRECTORY)
    CHECKS, VALUES, COMPARISON = assess_square(FLIGHT, LOG)
    REPORT = {"result": "pass" if all(CHECKS.values()) else "fail", "scenario": "square", "scenario_id": "S-01",
              "checks": CHECKS, "metrics": VALUES,
              "ulog_sha256": hashlib.sha256(LOG_PATH.read_bytes()).hexdigest(),
              "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "ulog": str(LOG_PATH.relative_to(DIRECTORY)),
              "scope": "PX4 v1.16.2 SIH quadx, default simulated sensor noise, single IMU/GNSS/magnetometer/barometer. No hardware or fault-tolerance qualification."}
    (DIRECTORY / "analysis.json").write_text(json.dumps(REPORT, indent=2, allow_nan=False))
    plot_comparison(DIRECTORY, REPORT, COMPARISON)
    show_checks(CHECKS)
    print(json.dumps({"result": REPORT["result"], "checks": CHECKS,
                      "metrics": {KEY: VALUE for KEY, VALUE in VALUES.items() if KEY != "logged_topics"}}, indent=2))
    return all(CHECKS.values())


def square_phase_checks(FLIGHT, LOCAL, STATUS, COMMANDS):
    """Independent expected mission and logged command/control observations."""
    EXPECTED = (("takeoff_hover", (0., 0., -5., 0.), 18),
                ("north", (8., 0., -5., 0.), 12),
                ("east_yaw", (8., 8., -5., np.pi / 4), 12),
                ("south", (0., 8., -5., np.pi / 4), 12),
                ("return_hover", (0., 0., -5., 0.), 12))
    if len(FLIGHT["phases"]) != len(EXPECTED):
        raise ValueError("Missing or extra square-flight phase")
    CHECKS = {}
    PREVIOUS = 0
    for PHASE, (NAME, POINT, DURATION) in zip(FLIGHT["phases"], EXPECTED):
        BEGIN, END = PHASE["start_us"], PHASE["end_us"]
        if (not isinstance(BEGIN, int) or not isinstance(END, int) or BEGIN < PREVIOUS
                or END - BEGIN < DURATION * 1_000_000):
            raise ValueError("Invalid square-flight phase timing")
        PREVIOUS = END
        CHECKS[f"mission_{NAME}"] = bool(PHASE["phase"] == NAME and PHASE["duration_s"] == DURATION
                                          and np.allclose(PHASE["setpoint"], POINT, atol=1e-6, rtol=0))
        FINISH = END - 3_000_000
        if not covered(COMMANDS, FINISH, END) or not covered(LOCAL, FINISH, END):
            raise ValueError("Missing logged command or position during phase")
        CMASK = require_window(COMMANDS, FINISH, END)
        SENT = columns(COMMANDS, ["position[0]", "position[1]", "position[2]", "yaw"])[CMASK]
        CHECKS[f"received_command_{NAME}"] = bool(np.isfinite(SENT).all()
                                                  and np.allclose(SENT, POINT, atol=1e-6, rtol=0))
        LMASK = require_window(LOCAL, FINISH, END)
        # The existing 1 m settled tracking bound is rechecked from ULog.
        ERROR = columns(LOCAL, ["x", "y", "z"])[LMASK] - np.array(POINT[:3])
        CHECKS[f"settled_tracking_{NAME}"] = rms(ERROR) <= 1.
        SMASK = require_window(STATUS, BEGIN, END)
        CHECKS[f"armed_offboard_{NAME}"] = bool((STATUS["arming_state"][SMASK] == ARMED).all()
                                                 and (STATUS["nav_state"][SMASK] == NAV_OFFBOARD).all())
    return CHECKS


def clock(DATA, FIELD="timestamp_sample"):
    VALUES = np.asarray(DATA.get(FIELD, DATA["timestamp"]))
    if VALUES.ndim != 1 or not np.isfinite(VALUES).all() or (VALUES < 0).any():
        raise ValueError("Invalid sample clock")
    return VALUES.astype(np.int64)


def window(DATA, START, END, FIELD="timestamp_sample"):
    T = clock(DATA, FIELD)
    return (T >= START) & (T <= END)


def covered(DATA, START, END, MAX_GAP_US=500000, ALLOW_DUPLICATES=False, FIELD="timestamp_sample"):
    """Require real coverage, not interpolated/extrapolated replacements."""
    T = clock(DATA, FIELD)
    T = T[(T >= START - MAX_GAP_US) & (T <= END + MAX_GAP_US)]
    ORDERED = (np.diff(T) >= 0).all() if ALLOW_DUPLICATES else (np.diff(T) > 0).all()
    return bool(len(T) >= 2 and T[0] <= START and T[-1] >= END
                and ORDERED and np.max(np.diff(T)) <= MAX_GAP_US)


def require_window(DATA, START, END, MIN_SAMPLES=2, FIELD="timestamp_sample"):
    MASK = window(DATA, START, END, FIELD)
    if np.count_nonzero(MASK) < MIN_SAMPLES:
        raise ValueError("Insufficient samples in required assessment window")
    return MASK


def compare_truth(LOCAL, TRUTH, ATTITUDE, TRUE_ATTITUDE, START, END):
    MASK = require_window(LOCAL, START, END)
    T = clock(LOCAL)[MASK]
    P_EST = columns(LOCAL, ["x", "y", "z"])[MASK]
    V_EST = columns(LOCAL, ["vx", "vy", "vz"])[MASK]
    TRUE_STATE = interpolate(TRUTH, ["x", "y", "z", "vx", "vy", "vz"], T)
    P_TRUE, V_TRUE = TRUE_STATE[:, :3], TRUE_STATE[:, 3:]
    REFS = []
    for DATA in (LOCAL, TRUTH):
        INDEX = np.flatnonzero((DATA["ref_timestamp"] > 0) & DATA["xy_global"] & DATA["z_global"]
                              & (clock(DATA) <= START))
        if not INDEX.size:
            raise ValueError("No initialized geographic reference before assessment")
        I = INDEX[-1]
        REFS.append(np.array([DATA["ref_lat"][I], DATA["ref_lon"][I], DATA["ref_alt"][I]]))
        if any(not np.all(DATA[NAME][window(DATA, START, END)] == DATA[NAME][I])
               for NAME in ("ref_lat", "ref_lon", "ref_alt")):
            raise ValueError("Unexpected publication-origin change during assessment")
    LOCAL_REF, TRUTH_REF = REFS
    OFFSET = np.array([np.deg2rad(LOCAL_REF[0] - TRUTH_REF[0]) * 6371000.,
                       np.deg2rad(LOCAL_REF[1] - TRUTH_REF[1]) * 6371000. * np.cos(np.deg2rad(TRUTH_REF[0])),
                       TRUTH_REF[2] - LOCAL_REF[2]])

    QMASK = require_window(ATTITUDE, START, END)
    QT = clock(ATTITUDE)[QMASK]
    if not covered(TRUE_ATTITUDE, int(QT[0]), int(QT[-1])):
        raise ValueError("Attitude truth does not bracket the estimates")
    Q_EST = columns(ATTITUDE, [f"q[{I}]" for I in range(4)])[QMASK]
    Q_SOURCE = columns(TRUE_ATTITUDE, [f"q[{I}]" for I in range(4)]).copy()
    # q and -q describe the same rotation. Keep interpolation on one hemisphere.
    SIGNS = np.ones(len(Q_SOURCE))
    SIGNS[1:] = np.where(np.sum(Q_SOURCE[1:] * Q_SOURCE[:-1], axis=1) < 0., -1., 1.)
    Q_SOURCE *= np.cumprod(SIGNS)[:, None]
    Q_TRUE = np.column_stack([np.interp(QT, clock(TRUE_ATTITUDE), Q_SOURCE[:, I]) for I in range(4)])
    NORMS = np.linalg.norm(Q_EST, axis=1)
    Q_TRUE /= np.linalg.norm(Q_TRUE, axis=1)[:, None]
    Q_UNIT = Q_EST / NORMS[:, None]
    ANGLES = np.rad2deg(2. * np.arccos(np.clip(np.abs(np.sum(Q_UNIT * Q_TRUE, axis=1)), 0., 1.)))
    return Comparison(
        start_us=START, position_time=T, true_position=P_TRUE, estimated_position=P_EST + OFFSET,
        position_error=P_EST + OFFSET - P_TRUE, velocity_error=V_EST - V_TRUE, origin_offset=OFFSET,
        attitude_time=QT, attitude_error_deg=ANGLES, quaternion_norm_error=np.abs(NORMS - 1.),
    )


def finite_errors(COMPARISON):
    return all(np.isfinite(VALUES).all() for VALUES in
               (COMPARISON.position_error, COMPARISON.velocity_error,
                COMPARISON.attitude_error_deg, COMPARISON.quaternion_norm_error))


def binary32_bounds(VALUES):
    """Enclose nonnegative values that round to a given PX4 float, including ties."""
    X = np.asarray(VALUES, dtype=np.float32)
    LOWER = np.nextafter(X, np.float32(-np.inf)).astype(np.float64)
    # At the largest finite float, extrapolate the last bin instead of using infinity.
    with np.errstate(over="ignore"):
        UPPER = np.nextafter(X, np.float32(np.inf)).astype(np.float64)
    X = X.astype(np.float64)
    UPPER = np.where(np.isinf(UPPER), X + (X - LOWER), UPPER)
    return np.maximum(0., (LOWER + X) / 2.), (X + UPPER) / 2.


def uncertainty_matches(ERROR, VARIANCES):
    """The squared local accuracy and sum of odometry variances must overlap."""
    if not all(np.isfinite(V).all() and (V >= 0).all() for V in (ERROR, VARIANCES)):
        return False
    LOW, HIGH = binary32_bounds(ERROR)
    MINIMUM, MAXIMUM = binary32_bounds(VARIANCES)
    return bool(((LOW**2 <= MAXIMUM.sum(axis=1)) & (HIGH**2 >= MINIMUM.sum(axis=1))).all())


def odometry_checks(LOCAL, ODOMETRY, START, END):
    """S-02 logs both NED outputs at full rate from the same publisher."""
    LMASK, MASK = require_window(LOCAL, START, END), require_window(ODOMETRY, START, END)
    if not np.array_equal(clock(LOCAL)[LMASK], clock(ODOMETRY)[MASK]):
        raise ValueError("Missing or shifted local-position/odometry sample")
    POSITION = columns(LOCAL, ["xy_valid", "xy_valid", "z_valid"])[LMASK].astype(bool)
    VELOCITY = columns(LOCAL, ["v_xy_valid", "v_xy_valid", "v_z_valid"])[LMASK].astype(bool)
    CHECKS = odometry_value_checks(ODOMETRY, MASK, POSITION, VELOCITY)
    CHECKS["odometry_ned_frames"] = bool((ODOMETRY["pose_frame"][MASK] == 1).all()
                                         and (ODOMETRY["velocity_frame"][MASK] == 1).all())
    for GROUP, VALID, FIELDS, H, V in (("position", POSITION, ("x", "y", "z"), "eph", "epv"),
                                      ("velocity", VELOCITY, ("vx", "vy", "vz"), "evh", "evv")):
        VALUES = columns(ODOMETRY, [f"{GROUP}[{I}]" for I in range(3)])[MASK]
        EXPECTED = columns(LOCAL, FIELDS)[LMASK]
        CHECKS[f"odometry_{GROUP}_matches_local"] = np.array_equal(VALUES[VALID], EXPECTED[VALID])
        VAR = columns(ODOMETRY, [f"{GROUP}_variance[{I}]" for I in range(3)])[MASK]
        XY, Z = VALID[:, 0], VALID[:, 2]
        CHECKS[f"odometry_{GROUP}_uncertainty_matches_local"] = (
            uncertainty_matches(LOCAL[H][LMASK][XY], VAR[XY, :2])
            and uncertainty_matches(LOCAL[V][LMASK][Z], VAR[Z, 2:]))
    return CHECKS


def odometry_value_checks(ODOMETRY, MASK, POSITION_VALID, VELOCITY_VALID):
    VALID_VARIANCES, UNKNOWN = True, True
    for GROUP, AVAILABLE in (("position", POSITION_VALID), ("velocity", VELOCITY_VALID)):
        VALUE = columns(ODOMETRY, [f"{GROUP}[{I}]" for I in range(3)])[MASK]
        VARIANCE = columns(ODOMETRY, [f"{GROUP}_variance[{I}]" for I in range(3)])[MASK]
        VALID_VARIANCES &= bool(np.isfinite(VALUE[AVAILABLE]).all()
                                and np.isfinite(VARIANCE[AVAILABLE]).all() and (VARIANCE[AVAILABLE] >= 0).all())
        UNKNOWN &= bool(np.isnan(VALUE[~AVAILABLE]).all() and np.isnan(VARIANCE[~AVAILABLE]).all())
    ORIENTATION = columns(ODOMETRY, [f"orientation_variance[{I}]" for I in range(3)])[MASK]
    VALID_VARIANCES &= bool(np.isfinite(ORIENTATION).all() and (ORIENTATION >= 0).all())
    return {"available_odometry_finite_nonnegative_variances": VALID_VARIANCES,
            "unavailable_odometry_explicitly_unknown": UNKNOWN}


def reset_checks(LOCAL, ESTIMATOR, MARKS):
    START, STOP = MARKS["baseline_start"], MARKS["stop_completed"]
    RESTART_REQUESTED, END = MARKS["restart_requested"], MARKS["observation_end"]
    BASELINE = require_window(LOCAL, START, MARKS["stop_requested"])
    RECOVERY = require_window(LOCAL, END - 5_000_000, END)
    ASSESSMENT = require_window(LOCAL, START, END)
    CHECKS = {}
    # Compare the final stable snapshots; estimator_status carries delayed epochs.
    ESTIMATOR_RECOVERY = require_window(ESTIMATOR, END - 5_000_000, END)
    for COUNTER, STATUS_COUNTER in (("xy_reset_counter", "reset_count_pos_ne"),
                                    ("vxy_reset_counter", "reset_count_vel_ne")):
        BEFORE = int(LOCAL[COUNTER][BASELINE][-1])
        AFTER = int(LOCAL[COUNTER][RECOVERY][-1])
        # Several real reset operations can be coalesced into one publication.
        # Verify the observed notification and net delta, not "one sensor = +1".
        COUNTS = LOCAL[COUNTER].astype(np.int64)
        CHANGES = np.flatnonzero((np.diff(COUNTS) % 256) != 0) + 1
        CHANGES = CHANGES[(clock(LOCAL)[CHANGES] >= STOP) & (clock(LOCAL)[CHANGES] <= END)]
        CHECKS[f"recovery_event_{COUNTER}"] = bool((AFTER - BEFORE) % 256 > 0 and len(CHANGES) == 1
                                                  and clock(LOCAL)[CHANGES[0]] >= RESTART_REQUESTED)
        CHECKS[f"coherent_{COUNTER}"] = bool((LOCAL[COUNTER][RECOVERY] == AFTER).all()
                                            and (ESTIMATOR[STATUS_COUNTER][ESTIMATOR_RECOVERY] == AFTER).all())
        if len(CHANGES) == 1:
            I = CHANGES[0]
            DT = (clock(LOCAL)[I] - clock(LOCAL)[I - 1]) * 1e-6
            IS_POSITION = COUNTER == "xy_reset_counter"
            FIELDS = ("x", "y") if IS_POSITION else ("vx", "vy")
            PREFIX = "delta_xy" if IS_POSITION else "delta_vxy"
            VALUES_BEFORE = np.array([LOCAL[NAME][I - 1] for NAME in FIELDS])
            VALUES_AFTER = np.array([LOCAL[NAME][I] for NAME in FIELDS])
            PROPAGATION = np.array([LOCAL[NAME][I - 1] for NAME in ("vx", "vy")]) * DT if IS_POSITION else 0.
            DELTA = np.array([LOCAL[f"{PREFIX}[{AXIS}]"][I] for AXIS in range(2)])
            CHECKS[f"net_delta_{COUNTER}"] = bool(0. < DT <= .05 and np.linalg.norm(
                VALUES_AFTER - VALUES_BEFORE - PROPAGATION - DELTA) < .1)
        else:
            CHECKS[f"net_delta_{COUNTER}"] = False
    CHECKS["finite_reset_deltas"] = bool(np.isfinite(columns(LOCAL, ["delta_xy[0]", "delta_xy[1]",
                                                                 "delta_vxy[0]", "delta_vxy[1]"])[ASSESSMENT]).all())
    return CHECKS


def recovery_data(LOG, START, END):
    CONTINUOUS = ("vehicle_local_position", "vehicle_attitude", "vehicle_local_position_groundtruth",
                  "vehicle_attitude_groundtruth", "estimator_status_flags", "estimator_status",
                  "estimator_sensor_bias", "vehicle_odometry", "offboard_control_mode", "vehicle_imu",
                  "vehicle_magnetometer", "vehicle_air_data")
    PERIODIC = ("vehicle_status", "failsafe_flags", "vehicle_land_detected")
    TOPICS = CONTINUOUS + PERIODIC + ("sensor_gps", "vehicle_gps_position")
    DATA = {}
    for NAME in TOPICS:
        try:
            DATASET = LOG.get_dataset(NAME)
        except (IndexError, KeyError, ValueError) as ERROR:
            raise ValueError(f"Missing ULog topic: {NAME}") from ERROR
        DATA[NAME] = DATASET.data

    for NAME in ("vehicle_local_position", "vehicle_odometry", "vehicle_attitude",
                 "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth"):
        if "timestamp_sample" not in DATA[NAME]:
            raise ValueError(f"Missing sample clock for {NAME}")
    CHECKS = {}
    for NAME in CONTINUOUS:
        CHECKS[f"coverage_{NAME}"] = covered(DATA[NAME], START, END)
    for NAME in PERIODIC:
        CHECKS[f"coverage_{NAME}"] = covered(DATA[NAME], START, END, MAX_GAP_US=2_000_000, ALLOW_DUPLICATES=True)
    GAPS = [NAME for NAME in CONTINUOUS + PERIODIC if not CHECKS[f"coverage_{NAME}"]]
    if GAPS:
        raise ValueError(f"Missing, frozen or gapped timeline: {', '.join(GAPS)}")

    return DATA, CHECKS


def bias_delivery_checks(DATA, START, END):
    """S-02 has one IMU, both bias estimators enabled and no source handover."""
    BIAS, IMU = DATA["estimator_sensor_bias"], DATA["vehicle_imu"]
    MASK = require_window(BIAS, START, END)
    IMU_MASK = require_window(IMU, START, END)
    SAMPLE = BIAS["timestamp_sample"][MASK]
    PUBLISHED = BIAS["timestamp"][MASK]
    CHECKS = {"bias_publication_clock": bool((SAMPLE <= PUBLISHED).all() and (PUBLISHED[1:] > PUBLISHED[:-1]).all()),
              "no_magnetic_bias_claim": not bool(BIAS["mag_bias_valid"][MASK].any())}
    STATUS = DATA["estimator_status"]
    STATUS_MASK = require_window(STATUS, START, END)
    FLAGS = DATA["estimator_status_flags"]
    for NAME, PEER, WINDOW in (("status", STATUS, STATUS_MASK), ("flags", FLAGS, require_window(FLAGS, START, END))):
        CHECKS["bias_epochs_" + NAME] = bool(np.array_equal(SAMPLE, PEER["timestamp_sample"][WINDOW])
                                               and np.array_equal(PUBLISHED, PEER["timestamp"][WINDOW]))

    for SENSOR in ("accel", "gyro"):
        KEY = SENSOR + "_device_id"
        DEVICE = BIAS[KEY][MASK]
        CHECKS[SENSOR + "_bias_source"] = bool(DEVICE[0] != 0 and (IMU[KEY][IMU_MASK] == DEVICE[0]).all()
                                                 and (DEVICE == DEVICE[0]).all()
                                                 and np.array_equal(DEVICE, STATUS[KEY][STATUS_MASK]))
        VALUE = columns(BIAS, [f"{SENSOR}_bias[{I}]" for I in range(3)])[MASK]
        VAR = columns(BIAS, [f"{SENSOR}_bias_variance[{I}]" for I in range(3)])[MASK]
        CHECKS[SENSOR + "_bias_payload"] = bool((BIAS[SENSOR + "_bias_valid"][MASK] == 1).all()
                                                  and np.isfinite(VALUE).all() and np.isfinite(VAR).all()
                                                  and (VAR >= 0).all())
    return CHECKS


def recovery_phase_checks(DATA, MARKS):
    START, END = MARKS["baseline_start"], MARKS["observation_end"]
    STOP_REQUESTED, STOP = MARKS["stop_requested"], MARKS["stop_completed"]
    RESTART_REQUESTED, RESTART = MARKS["restart_requested"], MARKS["restart_completed"]
    LOCAL, FLAGS = DATA["vehicle_local_position"], DATA["estimator_status_flags"]
    ESTIMATOR, GPS = DATA["estimator_status"], DATA["sensor_gps"]
    STATUS, FAILSAFE, LAND = DATA["vehicle_status"], DATA["failsafe_flags"], DATA["vehicle_land_detected"]
    ESTIMATOR_WINDOW = require_window(ESTIMATOR, START, END)
    BASELINE = require_window(LOCAL, START, STOP_REQUESTED)
    RECOVERY = require_window(LOCAL, END - 5_000_000, END)
    FAILSAFE_WINDOW = require_window(FAILSAFE, START, END)
    WITHDRAWN = require_window(LOCAL, STOP + 6_000_000, STOP + 9_000_000)
    STOPPED = require_window(FLAGS, STOP + 8_000_000, STOP + 9_000_000)
    RECOVERED = require_window(FLAGS, END - 5_000_000, END)
    PRE_LAND = require_window(LAND, STOP_REQUESTED - 2_000_000, STOP_REQUESTED, MIN_SAMPLES=1)
    PRE_STATUS = require_window(STATUS, STOP_REQUESTED - 1_000_000, STOP_REQUESTED, MIN_SAMPLES=1)
    FAILURE_WINDOW = require_window(FAILSAFE, STOP + 6_000_000, STOP + 9_000_000)
    RECOVERY_WINDOW = require_window(FAILSAFE, END - 5_000_000, END)
    return {
        "fault_started_airborne_offboard": bool((LAND["landed"][PRE_LAND] == 0).all()
                                                  and (STATUS["nav_state"][PRE_STATUS] == NAV_OFFBOARD).all()),
        "baseline_horizontal_valid": bool(LOCAL["xy_valid"][BASELINE].all() and LOCAL["v_xy_valid"][BASELINE].all()),
        "gnss_stopped": not bool(((GPS["timestamp"] > STOP + 500000)
                                   & (GPS["timestamp"] < RESTART_REQUESTED - 500000)).any()),
        "gnss_before_and_after": bool(window(GPS, STOP_REQUESTED - 1_000_000, STOP_REQUESTED).any()
                                       and window(GPS, RESTART, RESTART + 1_000_000).any()),
        "horizontal_validity_withdrawn": bool((LOCAL["xy_valid"][WITHDRAWN] == 0).all()
                                               and (LOCAL["v_xy_valid"][WITHDRAWN] == 0).all()),
        "gnss_fusion_stopped": bool((FLAGS["cs_gnss_pos"][STOPPED] == 0).all()
                                     and (FLAGS["cs_gnss_vel"][STOPPED] == 0).all()),
        "horizontal_validity_recovered": bool(LOCAL["xy_valid"][RECOVERY].all() and LOCAL["v_xy_valid"][RECOVERY].all()),
        "commander_detected_position_loss": bool(FAILSAFE["local_position_invalid"][FAILURE_WINDOW].all()),
        "commander_position_eligibility_recovered": bool((FAILSAFE["local_position_invalid"][RECOVERY_WINDOW] == 0).all()),
        "gnss_fusion_recovered": bool(FLAGS["cs_gnss_pos"][RECOVERED].all() and FLAGS["cs_gnss_vel"][RECOVERED].all()),
        "attitude_remained_available": bool((FAILSAFE["attitude_invalid"][FAILSAFE_WINDOW] == 0).all()),
        "offboard_commands_received": bool(DATA["offboard_control_mode"]["position"][
            require_window(DATA["offboard_control_mode"], START, END)].all()),
        "no_numerical_fault": bool((ESTIMATOR["filter_fault_flags"][ESTIMATOR_WINDOW] == 0).all()),
    }


def commander_checks(STATUS, FAILSAFE, START, STOP, RESTART_REQUESTED, END):
    """Check discrete published states; never interpolate mode or health flags."""
    STATUS_TIME = clock(STATUS, "timestamp")
    FLAGS_TIME = clock(FAILSAFE, "timestamp")
    for TIMES in (STATUS_TIME, FLAGS_TIME):
        if (np.diff(TIMES) < 0).any() or TIMES[0] > START or TIMES[-1] < END:
            raise ValueError("Commander publication timeline does not cover assessment")

    # Include both owners' transitions and the response deadlines, so a stale
    # held mode cannot pass merely because no status was published at a deadline.
    LOSS_STARTS = FLAGS_TIME[np.r_[False, np.diff(FAILSAFE["local_position_invalid"].astype(int)) == 1]]
    TIMES = np.unique(np.concatenate((STATUS_TIME, FLAGS_TIME, LOSS_STARTS + COMMANDER_RESPONSE_US, [START, END])))
    TIMES = TIMES[(TIMES >= START) & (TIMES <= END)]
    STATUS_INDEX = np.searchsorted(STATUS_TIME, TIMES, side="right") - 1
    FLAGS_INDEX = np.searchsorted(FLAGS_TIME, TIMES, side="right") - 1
    MODES = STATUS["nav_state"][STATUS_INDEX]
    IS_ARMED = STATUS["arming_state"][STATUS_INDEX] == ARMED
    IS_FAILSAFE = STATUS["failsafe"][STATUS_INDEX].astype(bool)
    INVALID = FAILSAFE["local_position_invalid"][FLAGS_INDEX].astype(bool)
    OFFBOARD_LOST = FAILSAFE["offboard_control_signal_lost"][FLAGS_INDEX].astype(bool)

    HELD_FALLBACK = True
    NO_EARLY_RETURN = True
    LOSS_START = None
    FALLBACK_SEEN = False
    for INDEX, TIME in enumerate(TIMES):
        if not INVALID[INDEX]:
            LOSS_START = None
        elif LOSS_START is None:
            LOSS_START = TIME

        # Once the fallback has happened, returning to position Offboard must
        # await cleared Commander prerequisites, even before the first deadline.
        if FALLBACK_SEEN and IS_ARMED[INDEX] and MODES[INDEX] == NAV_OFFBOARD:
            NO_EARLY_RETURN &= not (INVALID[INDEX] or OFFBOARD_LOST[INDEX])
        if INVALID[INDEX] and IS_ARMED[INDEX] and MODES[INDEX] == NAV_ALTCTL and IS_FAILSAFE[INDEX]:
            FALLBACK_SEEN = True
        if LOSS_START is not None and TIME >= LOSS_START + COMMANDER_RESPONSE_US and IS_ARMED[INDEX]:
            HELD_FALLBACK &= bool(MODES[INDEX] in (NAV_ALTCTL, NAV_DESCEND, NAV_LAND) and IS_FAILSAFE[INDEX])

    OUTAGE = (TIMES >= STOP) & (TIMES <= RESTART_REQUESTED)
    return {
        "commander_altitude_fallback_on_navigation_loss": bool(np.any(
            OUTAGE & INVALID & IS_ARMED & IS_FAILSAFE & (MODES == NAV_ALTCTL))),
        "commander_fallback_maintained_while_position_invalid": bool(HELD_FALLBACK),
        "commander_no_premature_offboard_return": bool(NO_EARLY_RETURN),
    }


def gnss_correction_progress(FLIGHT):
    """Check actual applied corrections separately from fusion flags and resets."""
    MARKS = FLIGHT["milestones_us"]
    WINDOWS = {"baseline": (MARKS["baseline_start"], MARKS["stop_requested"]),
               "outage": (MARKS["stop_completed"] + 6_000_000, MARKS["restart_requested"]),
               "recovery": (MARKS["restart_completed"] + 35_000_000, MARKS["observation_end"])}
    if not WINDOWS.keys() <= FLIGHT.get("status_stages", {}).keys():
        raise ValueError("S-02 needs recorded GNSS correction snapshots. Run the updated flight scenario.")
    STAGES = sequence_intervals(FLIGHT, WINDOWS)
    SESSION = status_value(FLIGHT, "baseline", "before", "session")
    CHECKS, COUNTS, PREVIOUS = {}, {}, {}
    TIMES = ("before", "after")
    for STAGE, (START, END) in STAGES.items():
        LOWER, UPPER = WINDOWS[STAGE]
        FIRST, LAST = (status_value(FLIGHT, STAGE, T, "snapshot_us") for T in TIMES)
        if not LOWER <= START <= FIRST < LAST <= END <= UPPER:
            raise ValueError(f"GNSS correction snapshots outside {STAGE}")
        if any(status_value(FLIGHT, STAGE, T, "session") != SESSION for T in TIMES):
            raise ValueError("GNSS correction counts span multiple sessions")
        for GROUP in ("position", "velocity"):
            BEFORE, AFTER = (status_value(FLIGHT, STAGE, T, "corrected", f"GNSS {GROUP}:") for T in TIMES)
            KEY = f"gnss_{GROUP}_corrections_{STAGE}"
            COUNTS[KEY] = AFTER - BEFORE
            EXPECTED = AFTER == BEFORE if STAGE == "outage" else AFTER > BEFORE
            CHECKS[KEY] = BEFORE >= PREVIOUS.get(GROUP, 0) and EXPECTED
            PREVIOUS[GROUP] = AFTER
    return CHECKS, COUNTS


def assess_gnss_recovery(FLIGHT, LOG):
    """Independent observations; runner milestones identify commands, not verdicts."""
    MARKS = FLIGHT["milestones_us"]
    NAMES = ("baseline_start", "stop_requested", "stop_completed", "restart_requested",
             "restart_completed", "observation_end")
    TIMES = [MARKS[NAME] for NAME in NAMES]
    if not all(isinstance(T, int) and T > 0 for T in TIMES) or not all(A < B for A, B in zip(TIMES, TIMES[1:])):
        raise ValueError("Missing, invalid or unordered scenario milestones")
    START, STOP_REQUESTED, STOP, RESTART_REQUESTED, RESTART, END = TIMES
    if STOP_REQUESTED - START < 5e6 or RESTART_REQUESTED - STOP < 10e6 or END - RESTART < 40e6:
        raise ValueError("Scenario did not complete the required observation durations")

    DATA, CHECKS = recovery_data(LOG, START, END)
    CHECKS.update({
        "runner_completed": FLIGHT["result"] == "flight_pass_pending_ulog_analysis",
        "normal_arming": bool(FLIGHT["normal_arming"]),
        "no_ekf2_output": not any(D.name in ("ekf2_timestamps", "estimator_selector_status") for D in LOG.data_list),
    })
    CHECKS.update(recovery_phase_checks(DATA, MARKS))
    CHECKS.update(bias_delivery_checks(DATA, START, END))
    CHECKS.update(commander_checks(DATA["vehicle_status"], DATA["failsafe_flags"], START, STOP, RESTART_REQUESTED, END))
    EXPECTED_PARAMETERS = {"COM_OBL_RC_ACT": 0, "COM_POSCTL_NAVL": 0, "COM_OF_LOSS_T": 1.,
                           "COM_FAIL_ACT_T": 5., "COM_RC_IN_MODE": 4}
    CHECKS["default_failsafe_parameters"] = all(LOG.initial_parameters.get(NAME) == VALUE
                                               for NAME, VALUE in EXPECTED_PARAMETERS.items())

    LOCAL = DATA["vehicle_local_position"]
    ESTIMATOR = DATA["estimator_status"]
    CHECKS.update(odometry_checks(LOCAL, DATA["vehicle_odometry"], START, END))
    for NAME in ("sensor_gps", "vehicle_gps_position"):
        SOURCE = DATA[NAME]
        CHECKS[f"ordered_{NAME}"] = bool((np.diff(clock(SOURCE)) > 0).all())
        CHECKS[f"outage_{NAME}"] = not bool(((SOURCE["timestamp"] > STOP + 500000)
                                              & (SOURCE["timestamp"] < RESTART_REQUESTED - 500000)).any())
        CHECKS[f"before_after_{NAME}"] = bool(window(SOURCE, STOP_REQUESTED - 1_000_000, STOP_REQUESTED).any()
                                               and window(SOURCE, RESTART, RESTART + 1_000_000).any())
    for NAME in ("vehicle_local_position", "vehicle_attitude", "vehicle_odometry"):
        SOURCE = DATA[NAME]
        AGE = SOURCE["timestamp"][window(SOURCE, START, END)].astype(np.int64) - clock(SOURCE)[window(SOURCE, START, END)]
        CHECKS[f"sample_age_{NAME}"] = bool(((AGE >= 0) & (AGE <= 100000)).all())

    CHECKS.update(reset_checks(LOCAL, ESTIMATOR, MARKS))
    COMPARISON = compare_truth(LOCAL, DATA["vehicle_local_position_groundtruth"], DATA["vehicle_attitude"],
                               DATA["vehicle_attitude_groundtruth"], START, END)
    PROGRESS, COUNTS = gnss_correction_progress(FLIGHT)
    CHECKS.update(PROGRESS)
    NUMERICAL_CHECKS, VALUES = recovery_accuracy(COMPARISON, DATA, MARKS, LOG.dropouts)
    CHECKS.update(NUMERICAL_CHECKS)
    VALUES.update(COUNTS)
    for NAME, MASK in (("withdrawal", (LOCAL["xy_valid"] == 0) & window(LOCAL, STOP, RESTART_REQUESTED)),
                       ("recovery", LOCAL["xy_valid"] & window(LOCAL, RESTART, END))):
        INDICES = np.flatnonzero(MASK)
        EVENT = STOP if NAME == "withdrawal" else RESTART
        VALUES[f"{NAME}_after_event_s"] = float((clock(LOCAL)[INDICES[0]] - EVENT) * 1e-6) if INDICES.size else None
    return CHECKS, VALUES, COMPARISON


def navigation_metrics(COMPARISON, DATA, MARKS):
    """Fixed truth windows are independent of the estimator's validity decisions."""
    LOCAL = DATA["vehicle_local_position"]
    GPS = clock(DATA["vehicle_gps_position"], "timestamp")
    START, END = MARKS["baseline_start"], MARKS["observation_end"]
    TIMES = COMPARISON.position_time
    SETTLED = {"baseline": TIMES <= MARKS["stop_requested"], "recovery": TIMES >= END - 5_000_000}
    OUTAGE = (TIMES >= MARKS["stop_completed"]) & (TIMES <= MARKS["restart_completed"])
    # Hold each validity flag to the next sample, clipping both edge intervals.
    DURATION = np.diff(np.clip(clock(LOCAL), START, END))
    ROWS = np.flatnonzero(window(LOCAL, START, END))
    VALUES = {"navigation_samples": len(ROWS)}
    for FIELD, VALID in (("eph", "xy_valid"), ("epv", "z_valid"), ("evh", "v_xy_valid"), ("evv", "v_z_valid")):
        AVAILABLE = LOCAL[FIELD][ROWS][LOCAL[VALID][ROWS] != 0]
        VALUES[f"max_valid_{FIELD}"] = float(AVAILABLE.max()) if AVAILABLE.size else None
    for GROUP, ERRORS, UNIT, H, V, RESET in (
            ("position", COMPARISON.position_error, "m", "xy_valid", "z_valid", "xy_reset_counter"),
            ("velocity", COMPARISON.velocity_error, "m_s", "v_xy_valid", "v_z_valid", "vxy_reset_counter")):
        VALID = (LOCAL[H] != 0) & (LOCAL[V] != 0)
        VALUES[f"{GROUP}_unavailable_us"] = int(DURATION[~VALID[:-1]].sum())
        VALUES[f"valid_{GROUP}_samples"] = int(VALID[ROWS].sum())
        NORMS = np.linalg.norm(ERRORS, axis=1)
        for PHASE, MASK in {**SETTLED, "outage": OUTAGE, "valid": VALID[ROWS]}.items():
            if PHASE in SETTLED:
                VALUES[f"{PHASE}_{GROUP}_rmse_{UNIT}"] = rms(ERRORS[MASK])
            INDICES = np.flatnonzero(MASK)
            PEAK = INDICES[np.argmax(NORMS[INDICES])] if INDICES.size else None
            KEY = f"{PHASE}_max_{GROUP}_error"
            VALUES[f"{KEY}_{UNIT}"] = float(NORMS[PEAK]) if PEAK is not None else None
            VALUES[f"{KEY}_sample_us"] = int(TIMES[PEAK]) if PEAK is not None else None
            if PHASE == "valid" and PEAK is not None:
                I = ROWS[PEAK]
                VALUES[f"{KEY}_at_horizontal_reset"] = bool(LOCAL[RESET][I] != LOCAL[RESET][I - 1]) if I else None
                DELIVERED = GPS[GPS <= TIMES[PEAK]]
                VALUES[f"{KEY}_last_gnss_delivery_us"] = int(DELIVERED.max()) if DELIVERED.size else None
    return VALUES


def recovery_accuracy(COMPARISON, DATA, MARKS, DROPOUTS):
    START, END = MARKS["baseline_start"], MARKS["observation_end"]
    STOP = MARKS["stop_completed"]
    CHECKS = {"finite_estimation_errors": finite_errors(COMPARISON)}
    VALUES = {
        "attitude_rmse_deg": float(np.sqrt(np.mean(COMPARISON.attitude_error_deg**2))),
        "attitude_max_error_deg": float(np.max(COMPARISON.attitude_error_deg)),
        "quaternion_max_norm_error": float(np.max(COMPARISON.quaternion_norm_error)),
        "outage_duration_s": (MARKS["restart_requested"] - STOP) * 1e-6,
        "ulog_dropout_total_s": sum(D.duration for D in DROPOUTS) * 1e-3,
    }
    VALUES.update(navigation_metrics(COMPARISON, DATA, MARKS))
    for PHASE in ("baseline", "recovery"):
        CHECKS[f"{PHASE}_position_rmse_below_1_5_m"] = VALUES[f"{PHASE}_position_rmse_m"] < 1.5
        CHECKS[f"{PHASE}_velocity_rmse_below_0_5_m_s"] = VALUES[f"{PHASE}_velocity_rmse_m_s"] < 0.5
    CHECKS.update({
        "attitude_rmse_below_5_deg": VALUES["attitude_rmse_deg"] < 5.,
        "attitude_max_below_15_deg": VALUES["attitude_max_error_deg"] < 15.,
        "unit_quaternion": VALUES["quaternion_max_norm_error"] < 1e-5,
        "ulog_dropout_below_1_percent": VALUES["ulog_dropout_total_s"] < .01 * (END - START) * 1e-6,
    })
    return CHECKS, VALUES


def plot_gnss_recovery(DIRECTORY, MARKS, COMPARISON, LOG):
    LOCAL = LOG.get_dataset("vehicle_local_position").data
    FLAGS = LOG.get_dataset("estimator_status_flags").data
    STATUS = LOG.get_dataset("vehicle_status").data
    START, END = MARKS["baseline_start"], MARKS["observation_end"]
    FIG, AXES = plt.subplots(4, 1, figsize=(11, 10), sharex=True, constrained_layout=True)
    for AXIS, NAME in enumerate(("North", "East", "Down")):
        AXES[0].plot((COMPARISON.position_time - START) * 1e-6, COMPARISON.position_error[:, AXIS], label=NAME)
        AXES[1].plot((COMPARISON.position_time - START) * 1e-6, COMPARISON.velocity_error[:, AXIS], label=NAME)
    AXES[0].set_ylabel("Position error (m)")
    AXES[1].set_ylabel("Velocity error (m/s)")
    AXES[2].plot((COMPARISON.attitude_time - START) * 1e-6, COMPARISON.attitude_error_deg, label="Attitude error")
    AXES[2].set_ylabel("Angle error (deg)")
    for DATA, FIELD, LABEL in ((LOCAL, "xy_valid", "Horizontal valid"), (FLAGS, "cs_gnss_pos", "GNSS position fusion"),
                               (STATUS, "failsafe", "Commander failsafe")):
        MASK = window(DATA, START, END)
        AXES[3].step((clock(DATA)[MASK] - START) * 1e-6, DATA[FIELD][MASK], where="post", label=LABEL)
    AXES[3].set(xlabel="Time since baseline (s)", ylabel="Status", yticks=[0, 1])
    for AX in AXES:
        for NAME, LABEL in (("stop_completed", "GNSS off"), ("restart_completed", "GNSS on")):
            AX.axvline((MARKS[NAME] - START) * 1e-6, color="black", linestyle="--", alpha=.5)
        AX.grid(alpha=.3)
        AX.legend(loc="upper right")
    FIG.suptitle("SIH: GNSS interruption and recovery (dashed lines: off / on)")
    FIG.savefig(DIRECTORY / "flight.png", dpi=160)
    plt.close(FIG)


def analyze_gnss_recovery(DIRECTORY):
    FLIGHT, LOG, LOG_PATH = load_flight(DIRECTORY)
    if FLIGHT["scenario_id"] != "S-02" or FLIGHT["scenario"] != "gnss-recovery":
        raise ValueError("Expected S-02 GNSS recovery evidence")
    RECORDED = json.loads((DIRECTORY / "provenance.json").read_text())["test_files"]["analyze.py"]
    CHECKS, VALUES, COMPARISON = assess_gnss_recovery(FLIGHT, LOG)
    REPORT = {"result": "pass" if all(CHECKS.values()) else "fail", "scenario": "gnss-recovery", "scenario_id": "S-02",
              "checks": CHECKS, "metrics": VALUES, "ulog": str(LOG_PATH.relative_to(DIRECTORY)),
              "ulog_sha256": hashlib.sha256(LOG_PATH.read_bytes()).hexdigest(),
              "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "recorded_analyzer_sha256": RECORDED,
              "flight_sha256": hashlib.sha256((DIRECTORY / "flight.json").read_bytes()).hexdigest(),
              "provenance_sha256": FLIGHT["provenance_sha256"],
              "position_velocity_peaks": "Diagnostic only. No peak acceptance limits are defined.",
              "scope": "Pinned PX4 SIH; one airborne GNSS outage/recovery. Landing/contact, hardware and broad accuracy qualification excluded."}
    (DIRECTORY / "analysis.json").write_text(json.dumps(REPORT, indent=2, allow_nan=False))
    if RECORDED != REPORT["analyzer_sha256"]:
        print("Reassessment uses a different scorer from the one recorded at flight time.")
    plot_gnss_recovery(DIRECTORY, FLIGHT["milestones_us"], COMPARISON, LOG)
    show_checks(CHECKS)
    print(json.dumps(VALUES, indent=2, allow_nan=False))
    return all(CHECKS.values())


def held_values(DATA, FIELD, START, END):
    """Event-only reports keep their last published value until a real change."""
    T = clock(DATA, "timestamp")
    if not len(T) or (np.diff(T) < 0).any():
        raise ValueError("Invalid event-report timeline")
    FIRST = np.searchsorted(T, START, side="right") - 1
    LAST = np.searchsorted(T, END, side="right")
    if FIRST < 0 or LAST <= FIRST:
        raise ValueError("No event report before the required phase")
    return DATA[FIELD][FIRST:LAST]


def staged_phase_checks(DATA, NAME, BEGIN, FINISH):
    LOCAL, HEALTH, STATUS = (DATA[K] for K in ("vehicle_local_position", "health_report", "vehicle_status"))
    LMASK = require_window(LOCAL, BEGIN, FINISH)
    # Stable stage premises are independent of local-Z's height/velocity OR.
    # In particular, barometric height alone does not admit vertical velocity.
    NAVIGATION = NAME in ("navigation_ready", "position_mode", "offboard_mode")
    OMASK = require_window(DATA["vehicle_odometry"], BEGIN, FINISH)
    SHAPE = (np.count_nonzero(OMASK), 3)
    POSITION_VALID = np.broadcast_to([NAVIGATION, NAVIGATION, NAVIGATION or NAME == "relative_height"], SHAPE)
    VELOCITY_VALID = np.full(SHAPE, NAVIGATION)
    CHECKS = {f"{K}_{NAME}": V for K, V in odometry_value_checks(DATA["vehicle_odometry"], OMASK,
                                                              POSITION_VALID, VELOCITY_VALID).items()}
    LAND = DATA["vehicle_land_detected"]
    LANDED = NAME not in ("position_mode", "offboard_mode")
    CHECKS[f"ground_or_airborne_{NAME}"] = bool((LAND["landed"][require_window(LAND, BEGIN, FINISH)] == LANDED).all())
    if NAME == "withdrawn":
        CHECKS["disarmed_after_landing"] = bool((STATUS["arming_state"][require_window(STATUS, BEGIN, FINISH)] != ARMED).all())
    if NAME in ("tilt", "relative_height", "withdrawn"):
        CHECKS[f"no_horizontal_navigation_{NAME}"] = bool((LOCAL["xy_valid"][LMASK] == 0).all()
                                                           and (LOCAL["v_xy_valid"][LMASK] == 0).all())
    if NAME in ("tilt", "relative_height"):
        CHECKS[f"no_absolute_heading_{NAME}"] = bool((LOCAL["heading_good_for_control"][LMASK] == 0).all())
        CAN_ARM = held_values(HEALTH, "can_arm_mode_flags", BEGIN, FINISH).astype(np.uint64)
        CHECKS[f"missing_equipment_blocks_arming_{NAME}"] = bool(((CAN_ARM & np.uint64(1 << 15)) == 0).all())
        CHECKS[f"remains_disarmed_{NAME}"] = bool((STATUS["arming_state"][require_window(STATUS, BEGIN, FINISH)] != ARMED).all())
    if NAME in ("tilt", "withdrawn"):
        CHECKS[f"no_altitude_source_{NAME}"] = bool((LOCAL["z_valid"][LMASK] == 0).all())
    if NAME == "relative_height":
        CHECKS["relative_altitude_without_global_datum"] = bool(LOCAL["z_valid"][LMASK].all()
                                                                and (LOCAL["z_global"][LMASK] == 0).all())
    if NAME in ("navigation_ready", "position_mode", "offboard_mode"):
        CHECKS[f"full_navigation_{NAME}"] = bool(all(LOCAL[FIELD][LMASK].all() for FIELD in
            ("xy_valid", "v_xy_valid", "z_valid", "v_z_valid", "heading_good_for_control", "xy_global", "z_global")))
    if NAME in ("tilt", "relative_height", "position_mode", "offboard_mode"):
        CAN_RUN = held_values(HEALTH, "can_run_mode_flags", BEGIN, FINISH).astype(np.uint64)
        # Pinned VehicleStatus.msg: Stabilized, Altitude, Position, Offboard.
        EXPECTED = {"tilt": 15, "relative_height": 1, "position_mode": 2, "offboard_mode": 14}[NAME]
        CHECKS[f"commander_eligibility_{NAME}"] = bool(((CAN_RUN & np.uint64(1 << EXPECTED)) != 0).all())
        SMASK = require_window(STATUS, BEGIN, FINISH)
        CHECKS[f"actual_mode_{NAME}"] = bool((STATUS["nav_state"][SMASK] == EXPECTED).all())
        if NAME in ("tilt", "relative_height"):
            CHECKS[f"position_unavailable_{NAME}"] = bool(((CAN_RUN & np.uint64(1 << 2)) == 0).all())
        else:
            CHECKS[f"armed_{NAME}"] = bool((STATUS["arming_state"][SMASK] == ARMED).all())
    return CHECKS


def staged_source_checks(DATA, MARKS, END):
    CHECKS = {}
    for TOPIC, MODULE in (("sensor_gps", "sensor_gps_sim"), ("vehicle_gps_position", "sensor_gps_sim"),
                           ("vehicle_magnetometer", "sensor_mag_sim"), ("vehicle_air_data", "sensor_baro_sim")):
        SOURCE = DATA[TOPIC]
        REQUEST, READY, STOP_REQUEST, STOP = (MARKS[f"{MODULE}_{K}"] for K in
                                             ("start_requested", "start_completed", "stop_requested", "stop_completed"))
        if not 0 < REQUEST < READY < STOP_REQUEST < STOP < MARKS["withdrawn_start"]:
            raise ValueError("Invalid sensor action timeline")
        T = clock(SOURCE, "timestamp")
        CHECKS[f"cold_absence_{TOPIC}"] = not bool(((T > 0) & (T < REQUEST)).any())
        QUALIFIED = MARKS["relative_height_start" if MODULE == "sensor_baro_sim" else "navigation_ready_start"]
        if not READY < QUALIFIED < STOP_REQUEST:
            raise ValueError("Sensor qualification does not follow its start")
        CHECKS[f"attachment_{TOPIC}"] = covered(SOURCE, QUALIFIED, STOP_REQUEST - 500000)
        CHECKS[f"withdrawal_{TOPIC}"] = not bool(((T > STOP + 500000) & (T <= END)).any())
    FLAGS = DATA["estimator_status_flags"]
    FMASK = require_window(FLAGS, MARKS["withdrawn_start"], END)
    CHECKS["aiding_withdrawn"] = bool(all((FLAGS[FIELD][FMASK] == 0).all() for FIELD in
                                            ("cs_gnss_pos", "cs_gnss_vel", "cs_mag", "cs_baro_hgt")))
    return CHECKS


def staged_consumer_checks(DATA, MARKS):
    COMMANDS, ACKS = DATA["vehicle_command"], DATA["vehicle_command_ack"]
    ARM = window(COMMANDS, MARKS["tilt_arm_requested"], MARKS["tilt_end"]) & (COMMANDS["command"] == 400) & (COMMANDS["param1"] == 1)
    ACK = window(ACKS, MARKS["tilt_arm_requested"], MARKS["tilt_end"]) & (ACKS["command"] == 400)
    ALL_ARMS = (COMMANDS["command"] == 400) & (COMMANDS["param1"] == 1)
    CHECKS = {"ordinary_tilt_arm_request": bool(ARM.any()),
              "no_force_arming": bool(ALL_ARMS.any() and (COMMANDS["param2"][ALL_ARMS] == 0).all()),
              "missing_equipment_arm_rejected": bool(ACK.any() and np.isin(ACKS["result"][ACK], [1, 2]).all())}
    LATER = window(ACKS, MARKS["navigation_ready_end"], MARKS["position_mode_start"]) & (ACKS["command"] == 400)
    CHECKS["normal_navigation_arm_accepted"] = bool(LATER.any() and (ACKS["result"][LATER] == 0).all())
    BEGIN, FINISH = MARKS["manual_response_start"] + 500000, MARKS["manual_response_end"]
    MANUAL, RATES = DATA["manual_control_setpoint"], DATA["vehicle_rates_setpoint"]
    MMASK, RMASK = require_window(MANUAL, BEGIN, FINISH), require_window(RATES, BEGIN, FINISH)
    BASELINE = require_window(RATES, MARKS["tilt_start"], MARKS["tilt_end"])
    BASE_PITCH = RATES["pitch"][BASELINE]
    RESPONSE_PITCH = RATES["pitch"][RMASK]
    CHECKS["manual_stick_reaches_controller"] = bool(covered(RATES, MARKS["tilt_start"], FINISH)
        and np.allclose(MANUAL["pitch"][MMASK], .1, atol=1e-6, rtol=0)
        and np.isfinite(columns(RATES, ["roll", "pitch", "yaw"])[RMASK]).all()
        and np.ptp(np.concatenate((BASE_PITCH, RESPONSE_PITCH))) > 0.
        and np.mean(RESPONSE_PITCH) < min(0., np.mean(BASE_PITCH)))

    LOCAL, ESTIMATOR, ATTITUDE = (DATA[K] for K in ("vehicle_local_position", "estimator_status", "vehicle_attitude"))
    for STAGE in ("navigation_ready", "withdrawn"):
        END = MARKS[f"{STAGE}_end"]
        LMASK, EMASK, AMASK = (require_window(D, END - 1_000_000, END) for D in (LOCAL, ESTIMATOR, ATTITUDE))
        for COUNTER, STATUS_COUNTER in (("heading_reset_counter", "reset_count_quat"), ("xy_reset_counter", "reset_count_pos_ne"),
                                        ("z_reset_counter", "reset_count_pod_d"), ("vxy_reset_counter", "reset_count_vel_ne"),
                                        ("vz_reset_counter", "reset_count_vel_d")):
            COUNT = LOCAL[COUNTER][LMASK][-1]
            CHECKS[f"coherent_{COUNTER}_{STAGE}"] = bool((LOCAL[COUNTER][LMASK] == COUNT).all()
                                                        and (ESTIMATOR[STATUS_COUNTER][EMASK] == COUNT).all())
        COUNT = LOCAL["heading_reset_counter"][LMASK][-1]
        CHECKS[f"coherent_attitude_reset_{STAGE}"] = bool((ATTITUDE["quat_reset_counter"][AMASK] == COUNT).all())
    BEFORE = LOCAL["heading_reset_counter"][require_window(LOCAL, MARKS["tilt_start"], MARKS["tilt_end"])][-1]
    AFTER = LOCAL["heading_reset_counter"][require_window(LOCAL, MARKS["navigation_ready_start"], MARKS["navigation_ready_end"])][-1]
    CHECKS["heading_acquisition_notified"] = (int(AFTER) - int(BEFORE)) % 256 > 0
    return CHECKS


def assess_staged_startup(FLIGHT, LOG):
    MARKS = FLIGHT["milestones_us"]
    STAGES = ("tilt", "manual_response", "relative_height", "navigation_ready", "position_mode", "offboard_mode", "withdrawn")
    INTERVALS = [(MARKS[f"{NAME}_start"], MARKS[f"{NAME}_end"]) for NAME in STAGES]
    PREVIOUS = 0
    for NAME, (BEGIN, FINISH) in zip(STAGES, INTERVALS):
        DURATION = 2 if NAME == "manual_response" else 5
        if (not isinstance(BEGIN, int) or not isinstance(FINISH, int) or BEGIN <= PREVIOUS
                or FINISH - BEGIN < DURATION * 1_000_000):
            raise ValueError("Invalid or incomplete staged-startup timeline")
        PREVIOUS = FINISH
    START, END = INTERVALS[0][0], INTERVALS[-1][1]
    CONTINUOUS = ("vehicle_local_position", "vehicle_attitude", "vehicle_odometry", "vehicle_imu",
                  "vehicle_angular_velocity", "manual_control_setpoint", "estimator_status_flags", "estimator_status")
    PERIODIC = ("vehicle_status", "failsafe_flags", "vehicle_control_mode", "vehicle_land_detected")
    TOPICS = CONTINUOUS + PERIODIC + ("health_report", "vehicle_rates_setpoint", "sensor_gps", "vehicle_gps_position",
                                     "vehicle_magnetometer", "vehicle_air_data", "vehicle_command", "vehicle_command_ack",
                                     "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth")
    DATA = {NAME: LOG.get_dataset(NAME).data for NAME in TOPICS}
    CHECKS = {"runner_completed": FLIGHT["result"] == "flight_pass_pending_ulog_analysis",
              "no_ekf2_output": not any(D.name in ("ekf2_timestamps", "estimator_selector_status") for D in LOG.data_list)}
    for NAME in CONTINUOUS + PERIODIC:
        GAP = 2_000_000 if NAME in PERIODIC else 500000
        if not covered(DATA[NAME], START, END, MAX_GAP_US=GAP, ALLOW_DUPLICATES=NAME in PERIODIC):
            raise ValueError(f"Missing, frozen or gapped staged evidence: {NAME}")
    LOCAL, FAILSAFE = DATA["vehicle_local_position"], DATA["failsafe_flags"]
    for NAME in ("vehicle_local_position", "vehicle_attitude", "vehicle_odometry"):
        SOURCE = DATA[NAME]
        MASK = require_window(SOURCE, START, END)
        AGE = SOURCE["timestamp"][MASK].astype(np.int64) - clock(SOURCE)[MASK]
        CHECKS[f"sample_age_{NAME}"] = bool(((AGE >= 0) & (AGE <= 100000)).all())
    Q = columns(DATA["vehicle_attitude"], [f"q[{I}]" for I in range(4)])[require_window(DATA["vehicle_attitude"], START, END)]
    CHECKS["usable_attitude_finite_unit_quaternion"] = bool(np.isfinite(Q).all()
        and (np.abs(np.linalg.norm(Q, axis=1) - 1.) < 1e-5).all())
    CHECKS["supported_attitude_remains_available"] = bool((FAILSAFE["attitude_invalid"][require_window(FAILSAFE, START, END)] == 0).all())
    ESTIMATOR = DATA["estimator_status"]
    CHECKS["no_numerical_fault"] = bool((ESTIMATOR["filter_fault_flags"][require_window(ESTIMATOR, START, END)] == 0).all())
    MANUAL = DATA["manual_control_setpoint"]
    CHECKS["real_manual_input"] = bool(MANUAL["valid"][require_window(MANUAL, START, END)].all())
    PARAMETERS = {"COM_RC_IN_MODE": 1, "SYS_HAS_MAG": 1, "SYS_HAS_BARO": 1,
                  "SENS_EN_GPSSIM": 0, "SENS_EN_MAGSIM": 0, "SENS_EN_BAROSIM": 0}
    CHECKS["declared_input_configuration"] = all(LOG.initial_parameters.get(K) == V for K, V in PARAMETERS.items())
    CHECKS["equipment_configuration_preserved"] = all(K not in PARAMETERS or V == PARAMETERS[K]
                                                       for _, K, V in LOG.changed_parameters)
    for NAME, (BEGIN, FINISH) in zip(STAGES, INTERVALS):
        CHECKS.update(staged_phase_checks(DATA, NAME, BEGIN, FINISH))
    CHECKS.update(staged_consumer_checks(DATA, MARKS))
    CHECKS.update(staged_source_checks(DATA, MARKS, END))

    COMPARISON = compare_truth(LOCAL, DATA["vehicle_local_position_groundtruth"], DATA["vehicle_attitude"],
                               DATA["vehicle_attitude_groundtruth"], MARKS["navigation_ready_start"], MARKS["offboard_mode_end"])
    CHECKS["finite_navigation_truth_comparison"] = finite_errors(COMPARISON)
    VALUES = {"tilt_arm_result": FLIGHT["tilt_arm_result"],
              "equipment_parameters": {KEY: LOG.initial_parameters.get(KEY) for KEY in ("SYS_HAS_MAG", "SYS_HAS_BARO")},
              "navigation_position_rmse_m": rms(COMPARISON.position_error),
              "navigation_velocity_rmse_m_s": rms(COMPARISON.velocity_error),
              "navigation_attitude_rmse_deg": float(np.sqrt(np.mean(COMPARISON.attitude_error_deg**2))),
              "duration_s": (END - START) * 1e-6,
              "ulog_dropout_total_s": sum(D.duration for D in LOG.dropouts) * 1e-3}
    CHECKS["ulog_dropout_below_1_percent"] = VALUES["ulog_dropout_total_s"] < .01 * VALUES["duration_s"]
    return CHECKS, VALUES


def analyze_staged_startup(DIRECTORY):
    FLIGHT, LOG, LOG_PATH = load_flight(DIRECTORY)
    CHECKS, VALUES = assess_staged_startup(FLIGHT, LOG)
    REPORT = {"result": "pass" if all(CHECKS.values()) else "fail", "scenario": "staged-startup", "scenario_id": "S-03",
              "checks": CHECKS, "metrics": VALUES, "ulog": str(LOG_PATH.relative_to(DIRECTORY)),
              "ulog_sha256": hashlib.sha256(LOG_PATH.read_bytes()).hexdigest(),
              "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "scope": "Staged ground initialization and real consumer/mode operation, followed by navigation flight and ground withdrawal. Physical partial-flight accuracy is not qualified."}
    (DIRECTORY / "analysis.json").write_text(json.dumps(REPORT, indent=2, allow_nan=False))
    show_checks(CHECKS)
    print(json.dumps(VALUES, indent=2, allow_nan=False))
    return all(CHECKS.values())


def sequence_intervals(FLIGHT, NAMES):
    MARKS, PREVIOUS, RESULT = FLIGHT["milestones_us"], 0, {}
    for NAME in NAMES:
        BEGIN, END = MARKS[f"{NAME}_start"], MARKS[f"{NAME}_end"]
        MINIMUM = 2_000_000 if NAME == "manual_response" else 3_000_000
        if not isinstance(BEGIN, int) or not isinstance(END, int) or BEGIN <= PREVIOUS or END - BEGIN < MINIMUM:
            raise ValueError(f"Invalid sequence phase: {NAME}")
        RESULT[NAME] = (BEGIN, END)
        PREVIOUS = END
    return RESULT


def status_value(FLIGHT, STAGE, WHEN, FIELD, LINE=None):
    RESPONSE = FLIGHT["status_stages"][STAGE][WHEN]
    OUTPUT = RESPONSE["output"]
    if LINE is not None:
        OUTPUT = "\n".join(L for L in OUTPUT.splitlines() if LINE in L)
    MATCHES = re.findall(rf"\b{FIELD}=(\d+)(?=[;\s]|$)", OUTPUT)
    if RESPONSE["returncode"] != 0 or len(MATCHES) != 1:
        raise ValueError(f"Missing or ambiguous {FIELD} progress snapshot")
    return int(MATCHES[0])


def healthy_sequence(FLIGHT, LOG, START, END):
    """Continuous IMU/attitude is a premise of sensor-aiding fault scenarios."""
    NAMES = ("vehicle_local_position", "vehicle_attitude", "vehicle_imu", "estimator_status", "estimator_status_flags",
             "vehicle_status", "failsafe_flags", "vehicle_land_detected", "vehicle_rates_setpoint",
             "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth")
    DATA = {N: LOG.get_dataset(N).data for N in NAMES}
    for NAME in NAMES:
        GAP = 2_000_000 if NAME in ("vehicle_status", "failsafe_flags", "vehicle_land_detected") else 500000
        if not covered(DATA[NAME], START, END, MAX_GAP_US=GAP, ALLOW_DUPLICATES=GAP == 2_000_000):
            raise ValueError(f"Missing, frozen or gapped sequence evidence: {NAME}")
    ATT, STATUS, FAILSAFE = (DATA[N] for N in ("vehicle_attitude", "estimator_status", "failsafe_flags"))
    Q = columns(ATT, [f"q[{I}]" for I in range(4)])[require_window(ATT, START, END)]
    CHECKS = {"runner_completed": FLIGHT["result"] == "flight_pass_pending_ulog_analysis",
              "no_ekf2_output": not any(D.name in ("ekf2_timestamps", "estimator_selector_status") for D in LOG.data_list),
              "attitude_remains_usable": bool((FAILSAFE["attitude_invalid"][require_window(FAILSAFE, START, END)] == 0).all()),
              "finite_unit_attitude": bool(np.isfinite(Q).all() and (np.abs(np.linalg.norm(Q, axis=1) - 1.) < 1e-5).all()),
              "no_numerical_fault": bool((STATUS["filter_fault_flags"][require_window(STATUS, START, END)] == 0).all()),
              "logging_complete": sum(D.duration for D in LOG.dropouts) * 1000 < .01 * (END - START)}
    for NAME in ("vehicle_local_position", "vehicle_attitude"):
        D = DATA[NAME]
        AGE = D["timestamp"].astype(np.int64) - clock(D)
        CHECKS[f"fresh_{NAME}"] = bool(((AGE[window(D, START, END)] >= 0) & (AGE[window(D, START, END)] <= 100000)).all())
    C = compare_truth(DATA["vehicle_local_position"], DATA["vehicle_local_position_groundtruth"],
                      ATT, DATA["vehicle_attitude_groundtruth"], START, END)
    CHECKS["finite_truth_comparison"] = finite_errors(C)
    VALUES = {"position_rmse_m": rms(C.position_error), "velocity_rmse_m_s": rms(C.velocity_error),
              "attitude_rmse_deg": float(np.sqrt(np.mean(C.attitude_error_deg**2))), "duration_s": (END - START) * 1e-6}
    return DATA, CHECKS, VALUES


def magnetic_counter_checks(DATA, BASE, FINAL, EXPECTED_DELTA):
    LOCAL, ATT, STATUS = (DATA[N] for N in ("vehicle_local_position", "vehicle_attitude", "estimator_status"))
    BEFORE = LOCAL["heading_reset_counter"][require_window(LOCAL, *BASE)][-1]
    COUNTERS = []
    for D, K in ((LOCAL, "heading_reset_counter"), (ATT, "quat_reset_counter"), (STATUS, "reset_count_quat")):
        V = D[K][require_window(D, *FINAL)]
        COUNTERS.append(bool((V == V[-1]).all() and (int(V[-1]) - int(BEFORE)) % 256 == EXPECTED_DELTA))
    return all(COUNTERS)


def assess_magnetic_sequence(FLIGHT, LOG):
    FIELD_CASE = FLIGHT["scenario"] == "magnetic-disturbance"
    NAMES = (("field_baseline", "field_disturbed", "field_recovery") if FIELD_CASE else
             ("aided_baseline", "aided_outage", "aided_recovery", "unaided_baseline", "unaided_outage", "unaided_recovery", "manual_response"))
    INTERVALS = sequence_intervals(FLIGHT, NAMES)
    START, END = INTERVALS[NAMES[0]][0], INTERVALS[NAMES[-1]][1]
    DATA, CHECKS, VALUES = healthy_sequence(FLIGHT, LOG, START, END)
    for N in ("sensor_mag", "vehicle_magnetometer", "sensor_gps", "vehicle_gps_position", "vehicle_air_data", "manual_control_setpoint"):
        DATA[N] = LOG.get_dataset(N).data
    if not covered(DATA["vehicle_air_data"], START, END):
        raise ValueError("Barometric input was lost during magnetic test")
    FLAGS, LOCAL = DATA["estimator_status_flags"], DATA["vehicle_local_position"]
    CHECKS["manual_profile"] = LOG.initial_parameters.get("COM_RC_IN_MODE") == 1
    for NAME, (BEGIN, FINISH) in INTERVALS.items():
        FMASK, LMASK = require_window(FLAGS, BEGIN, FINISH), require_window(LOCAL, BEGIN, FINISH)
        BAD = NAME in ("aided_outage", "unaided_outage", "field_disturbed")
        ALIGNED = NAME != "unaided_outage"
        AIDED = not NAME.startswith("unaided") and NAME != "manual_response"
        EXPECTED = {"cs_mag": not NAME.endswith("outage"), "cs_mag_hdg": not BAD, "cs_yaw_align": ALIGNED, "cs_mag_3d": False,
                    "cs_mag_field_disturbed": NAME == "field_disturbed", "cs_gnss_pos": AIDED, "cs_gnss_vel": AIDED}
        for KEY, VALUE in EXPECTED.items():
            CHECKS[f"{NAME}_{KEY}"] = bool((FLAGS[KEY][FMASK] == VALUE).all())
        CHECKS[f"{NAME}_heading_usability"] = bool((LOCAL["heading_good_for_control"][LMASK] == (not BAD)).all())
        if NAME != "manual_response":
            BEFORE, AFTER = (status_value(FLIGHT, NAME, WHEN, "mag") for WHEN in ("before", "after"))
            CHECKS[f"{NAME}_actual_correction_progress"] = AFTER == BEFORE if BAD else AFTER > BEFORE
        for TOPIC in ("sensor_mag", "vehicle_magnetometer"):
            D = DATA[TOPIC]
            CHECKS[f"{NAME}_{TOPIC}_delivery"] = (not window(D, BEGIN, FINISH).any() if NAME.endswith("outage")
                                                  else covered(D, BEGIN, FINISH))
        for TOPIC in ("sensor_gps", "vehicle_gps_position"):
            D = DATA[TOPIC]
            CHECKS[f"{NAME}_{TOPIC}_delivery"] = covered(D, BEGIN, FINISH) if AIDED else not window(D, BEGIN, FINISH).any()
        STATUS, LAND = DATA["vehicle_status"], DATA["vehicle_land_detected"]
        AIR = NAME.startswith("aided_")
        CHECKS[f"{NAME}_actual_flight_state"] = bool((LAND["landed"][require_window(LAND, BEGIN, FINISH)] == (not AIR)).all()
            and (STATUS["arming_state"][require_window(STATUS, BEGIN, FINISH)] == (ARMED if AIR else 1)).all())
        CHECKS[f"{NAME}_actual_controller_mode"] = bool((STATUS["nav_state"][require_window(STATUS, BEGIN, FINISH)] == (14 if AIR else 15)).all())
        RATES = DATA["vehicle_rates_setpoint"]
        CHECKS[f"{NAME}_finite_controller_output"] = bool(np.isfinite(columns(RATES, ["roll", "pitch", "yaw"])[require_window(RATES, BEGIN, FINISH)]).all())

    if FIELD_CASE:
        for NAME, DISTURBED in (("field_baseline", False), ("field_disturbed", True), ("field_recovery", False)):
            D = DATA["vehicle_magnetometer"]
            STRENGTH = np.linalg.norm(columns(D, [f"magnetometer_ga[{I}]" for I in range(3)])[require_window(D, *INTERVALS[NAME])], axis=1)
            CHECKS[f"{NAME}_measured_field"] = bool(np.isfinite(STRENGTH).all() and ((STRENGTH > 1.) if DISTURBED else (STRENGTH < 1.)).all())
        CHECKS["no_spurious_heading_reset"] = magnetic_counter_checks(DATA, INTERVALS["field_baseline"], INTERVALS["field_recovery"], 0)
    else:
        CHECKS["aided_recovery_keeps_alignment"] = magnetic_counter_checks(DATA, INTERVALS["aided_baseline"], INTERVALS["aided_recovery"], 0)
        CHECKS["unaided_recovery_notifies_one_reset"] = magnetic_counter_checks(DATA, INTERVALS["unaided_baseline"], INTERVALS["unaided_recovery"], 1)
        RATES, MANUAL = DATA["vehicle_rates_setpoint"], DATA["manual_control_setpoint"]
        BEGIN, FINISH = INTERVALS["manual_response"]
        RMASK, MMASK = require_window(RATES, BEGIN + 500000, FINISH), require_window(MANUAL, BEGIN + 500000, FINISH)
        BASE = RATES["pitch"][require_window(RATES, *INTERVALS["unaided_recovery"])]
        RESPONSE = RATES["pitch"][RMASK]
        CHECKS["real_manual_controller_response"] = bool(np.allclose(MANUAL["pitch"][MMASK], .1, atol=1e-6, rtol=0)
            and np.ptp(np.concatenate((BASE, RESPONSE))) > 0. and np.mean(RESPONSE) < min(0., np.mean(BASE)))
    return CHECKS, VALUES


def height_reset_checks(DATA, BASE, FINAL, DELTA):
    LOCAL, GLOBAL, STATUS = (DATA[N] for N in ("vehicle_local_position", "vehicle_global_position", "estimator_status"))
    BEFORE = int(LOCAL["z_reset_counter"][require_window(LOCAL, *BASE)][-1])
    for D, KEY in ((LOCAL, "z_reset_counter"), (GLOBAL, "alt_reset_counter"), (STATUS, "reset_count_pod_d")):
        V = D[KEY][require_window(D, *FINAL)]
        if not (V == V[-1]).all() or (int(V[-1]) - BEFORE) % 256 != DELTA:
            return False
    DOWN = LOCAL["delta_z"][require_window(LOCAL, *FINAL)][-1]
    ALT = GLOBAL["delta_alt"][require_window(GLOBAL, *FINAL)]
    return bool(np.isfinite(DOWN) and np.isfinite(ALT).all() and (ALT == -DOWN).all())


def source_delivery(LOG, NAME, BEGIN, END, PRESENT):
    SOURCES = [LOG.get_dataset(NAME, D.multi_id).data for D in LOG.data_list if D.name == NAME]
    if not SOURCES:
        raise ValueError(f"Missing raw source evidence: {NAME}")
    return any(covered(D, BEGIN, END) for D in SOURCES) if PRESENT else all(not window(D, BEGIN, END).any() for D in SOURCES)


def assess_height_sequence(FLIGHT, LOG):
    DISTURBED = FLIGHT["scenario"] == "height-disturbance"
    NAMES = (("pressure_baseline", "pressure_disturbed", "pressure_recovery") if DISTURBED else
             ("height_baseline", "gnss_height_only", "height_restored", "baro_height_only", "no_height", "baro_height_return", "all_height_return"))
    INTERVALS = sequence_intervals(FLIGHT, NAMES)
    START, END = INTERVALS[NAMES[0]][0], INTERVALS[NAMES[-1]][1]
    DATA, CHECKS, VALUES = healthy_sequence(FLIGHT, LOG, START, END)
    for N in ("sensor_baro", "vehicle_air_data", "sensor_gps", "vehicle_gps_position", "vehicle_global_position", "vehicle_odometry"):
        DATA[N] = LOG.get_dataset(N).data
    FLAGS, LOCAL, GLOBAL = (DATA[N] for N in ("estimator_status_flags", "vehicle_local_position", "vehicle_global_position"))
    for NAME, (BEGIN, FINISH) in INTERVALS.items():
        BARO = NAME not in ("gnss_height_only", "no_height")
        GNSS = NAME not in ("baro_height_only", "no_height", "baro_height_return")
        REF = 1 if GNSS else 0 if BARO else 2
        FMASK, LMASK = require_window(FLAGS, BEGIN, FINISH), require_window(LOCAL, BEGIN, FINISH)
        for KEY, VALUE in (("cs_baro_hgt", BARO), ("cs_gps_hgt", GNSS), ("cs_baro_fault", False)):
            CHECKS[f"{NAME}_{KEY}"] = bool((FLAGS[KEY][FMASK] == VALUE).all())
        CHECKS[f"{NAME}_reference"] = all(status_value(FLIGHT, NAME, WHEN, "ref", "height:") == REF for WHEN in ("before", "after"))
        BEFORE, AFTER = (status_value(FLIGHT, NAME, WHEN, "baro", "initialized=") for WHEN in ("before", "after"))
        G0, G1 = (status_value(FLIGHT, NAME, WHEN, "corrected", "GNSS height:") for WHEN in ("before", "after"))
        CHECKS[f"{NAME}_gnss_height_progress"] = G1 > G0 if GNSS else G1 == G0
        if NAME == "pressure_disturbed":
            R0, R1 = (status_value(FLIGHT, NAME, WHEN, "rejected", "barometer:") for WHEN in ("before", "after"))
            CHECKS["pressure_rejected_by_fusion"] = R1 > R0
        GOOD_BARO = BARO and NAME != "pressure_disturbed"
        CHECKS[f"{NAME}_baro_correction_progress"] = AFTER > BEFORE if GOOD_BARO else AFTER == BEFORE
        for TOPIC, PRESENT in (("sensor_baro", BARO), ("vehicle_air_data", BARO), ("sensor_gps", GNSS), ("vehicle_gps_position", GNSS)):
            CHECKS[f"{NAME}_{TOPIC}_delivery"] = source_delivery(LOG, TOPIC, BEGIN, FINISH, PRESENT)
        CHECKS[f"{NAME}_vertical_usability"] = bool((LOCAL["z_valid"][LMASK] == (BARO or GNSS)).all()
            and (GLOBAL["alt_valid"][require_window(GLOBAL, BEGIN, FINISH)] == (BARO or GNSS)).all())
        ODOM = DATA["vehicle_odometry"]
        OMASK = require_window(ODOM, BEGIN, FINISH)
        POSITION = np.tile((GNSS, GNSS, BARO or GNSS), (sum(OMASK), 1))
        VELOCITY = np.tile((GNSS, GNSS, BARO or GNSS), (sum(OMASK), 1))
        CHECKS.update({f"{NAME}_{K}": V for K, V in odometry_value_checks(ODOM, OMASK, POSITION, VELOCITY).items()})
        STATUS, LAND = DATA["vehicle_status"], DATA["vehicle_land_detected"]
        CHECKS[f"{NAME}_ground_stabilized"] = bool((LAND["landed"][require_window(LAND, BEGIN, FINISH)] == 1).all()
            and (STATUS["arming_state"][require_window(STATUS, BEGIN, FINISH)] == 1).all()
            and (STATUS["nav_state"][require_window(STATUS, BEGIN, FINISH)] == 15).all())
        DELTA = 1 if NAME == "all_height_return" else 0
        CHECKS[f"{NAME}_coherent_height_reset"] = height_reset_checks(DATA, INTERVALS[NAMES[0]], (BEGIN, FINISH), DELTA)
    if DISTURBED:
        AIR = DATA["vehicle_air_data"]
        BASE = float(np.median(AIR["baro_alt_meter"][require_window(AIR, *INTERVALS["pressure_baseline"])]))
        for NAME, BAD in (("pressure_disturbed", True), ("pressure_recovery", False)):
            V = AIR["baro_alt_meter"][require_window(AIR, *INTERVALS[NAME])] - BASE
            # 3000 Pa is an intentionally gross input fault, not an accuracy bound.
            CHECKS[f"{NAME}_measured_altitude_change"] = bool(np.isfinite(V).all() and ((V < -100.) if BAD else (np.abs(V) < 10.)).all())
    C = compare_truth(LOCAL, DATA["vehicle_local_position_groundtruth"], DATA["vehicle_attitude"], DATA["vehicle_attitude_groundtruth"], START, END)
    VALUES["height_rmse_m"] = float(np.sqrt(np.mean(C.position_error[:, 2] ** 2)))
    return CHECKS, VALUES



def assess_imu_sequence(FLIGHT, LOG):
    LATCHED = FLIGHT["scenario"] == "imu-history-fault"
    NAMES = (("imu_baseline", "imu_missing", "imu_latched", "imu_recovered") if LATCHED else
             ("imu_baseline", "imu_missing", "imu_recovered"))
    INTERVALS = sequence_intervals(FLIGHT, NAMES)
    START, END = INTERVALS[NAMES[0]][0], INTERVALS[NAMES[-1]][1]
    TOPICS = ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro", "sensor_gps", "vehicle_imu",
              "vehicle_attitude", "vehicle_local_position", "vehicle_global_position", "vehicle_odometry",
              "estimator_status", "estimator_status_flags", "failsafe_flags", "vehicle_status", "vehicle_land_detected",
              "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth")
    DATA = {N: LOG.get_dataset(N).data for N in TOPICS}
    CHECKS, VALUES = {}, {}
    for NAME in ("imu_baseline", "imu_recovered"):
        _, PHASE_CHECKS, MEASUREMENTS = healthy_sequence(FLIGHT, LOG, *INTERVALS[NAME])
        CHECKS.update({f"{NAME}_{K}": V for K, V in PHASE_CHECKS.items()})
        VALUES.update({f"{NAME}_{K}": V for K, V in MEASUREMENTS.items()})
        for WHEN in ("before", "after"):
            CHECKS[f"{NAME}_{WHEN}_healthy_session"] = status_value(FLIGHT, NAME, WHEN, "initialized", "initialized=") == 1 and status_value(FLIGHT, NAME, WHEN, "fault", "initialized=") == 0
        P0, P1 = (status_value(FLIGHT, NAME, WHEN, "predictions", "initialized=") for WHEN in ("before", "after"))
        CHECKS[f"{NAME}_prediction_progress"] = P1 > P0
    for NAME in NAMES[1:-1]:
        BEGIN, FINISH = INTERVALS[NAME]
        for TOPIC in ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro", "sensor_gps",
                      "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth"):
            CHECKS[f"{NAME}_{TOPIC}_continues"] = source_delivery(LOG, TOPIC, BEGIN, FINISH, True)
        CHECKS[f"{NAME}_selected_imu_delivery"] = source_delivery(LOG, "vehicle_imu", BEGIN, FINISH, NAME == "imu_latched")
        for TOPIC in ("vehicle_attitude", "vehicle_local_position", "vehicle_global_position", "vehicle_odometry"):
            # Publication time detects forbidden refreshing of an old sample too.
            CHECKS[f"{NAME}_no_new_{TOPIC}"] = not window(DATA[TOPIC], BEGIN, FINISH, FIELD="timestamp").any()
        for TOPIC in ("estimator_status", "estimator_status_flags", "failsafe_flags", "vehicle_status"):
            if not covered(DATA[TOPIC], BEGIN, FINISH, MAX_GAP_US=2_000_000, FIELD="timestamp"):
                raise ValueError(f"Missing failure-status publication: {TOPIC}")
        STATUS, FAILSAFE = DATA["estimator_status"], DATA["failsafe_flags"]
        SMASK = require_window(STATUS, BEGIN, FINISH, FIELD="timestamp")
        EXPECT_FAULT = NAME == "imu_latched"
        # R-PX4-STATUS: history failure has no generic PX4 sensor-fault bit.
        # Report it through session diagnostics and withdraw solution usability.
        CHECKS[f"{NAME}_no_fabricated_sensor_fault"] = bool((STATUS["filter_fault_flags"][SMASK] == 0).all())
        CHECKS[f"{NAME}_solution_unavailable"] = bool((STATUS["solution_status_flags"][SMASK] & 0x3f == 0).all())
        CHECKS[f"{NAME}_no_fabricated_fusion_epoch"] = bool(np.ptp(STATUS["timestamp_sample"][SMASK]) == 0)
        CHECKS[f"{NAME}_commander_rejects_attitude"] = bool(FAILSAFE["attitude_invalid"][require_window(FAILSAFE, BEGIN, FINISH)].all())
        for FIELD in ("predictions", "gps", "mag", "baro"):
            P0, P1 = (status_value(FLIGHT, NAME, WHEN, FIELD, "initialized=") for WHEN in ("before", "after"))
            CHECKS[f"{NAME}_no_{FIELD}_progress"] = P1 == P0
        CHECKS[f"{NAME}_latched_state"] = all(status_value(FLIGHT, NAME, WHEN, "fault", "initialized=") == int(EXPECT_FAULT) for WHEN in ("before", "after"))
        if EXPECT_FAULT:
            # InsOperation::input: the failure must originate at real admission.
            CHECKS["history_fault_at_input"] = all(status_value(FLIGHT, NAME, WHEN, "failing_operation") == 1 for WHEN in ("before", "after"))
    BASE_SESSION = status_value(FLIGHT, "imu_baseline", "after", "session")
    NEW_SESSION = status_value(FLIGHT, "imu_recovered", "before", "session")
    RESTART = FLIGHT["milestones_us"]["formal_eskf_start_requested"]
    CHECKS["explicit_restart_new_session"] = NEW_SESSION > BASE_SESSION and NEW_SESSION >= RESTART
    for NAME in NAMES[1:-1]:
        CHECKS[f"{NAME}_no_automatic_session_restart"] = all(status_value(FLIGHT, NAME, WHEN, "session") == BASE_SESSION for WHEN in ("before", "after"))
    if LATCHED:
        IMU = DATA["vehicle_imu"]
        T = clock(IMU)[window(IMU, INTERVALS["imu_baseline"][0], INTERVALS["imu_latched"][1])]
        # The pinned direct profile permits at most 50 ms between real samples.
        CHECKS["actual_history_discontinuity"] = bool(len(T) > 2 and np.max(np.diff(T)) > 50000)
    CHECKS["module_stopped_before_restart"] = FLIGHT["stopped_status"]["returncode"] != 0 and "not running" in FLIGHT["stopped_status"]["output"].lower()
    for NAME in NAMES:
        BEGIN, FINISH = INTERVALS[NAME]
        STATUS, LAND = DATA["vehicle_status"], DATA["vehicle_land_detected"]
        CHECKS[f"{NAME}_ground_unarmed"] = bool((STATUS["arming_state"][require_window(STATUS, BEGIN, FINISH)] == 1).all() and LAND["landed"][require_window(LAND, BEGIN, FINISH)].all())
    CHECKS["logging_complete"] = sum(D.duration for D in LOG.dropouts) * 1000 < .01 * (END - START)
    VALUES["duration_s"] = (END - START) * 1e-6
    return CHECKS, VALUES


def analyze_sensor_sequence(DIRECTORY):
    FLIGHT, LOG, LOG_PATH = load_flight(DIRECTORY)
    if FLIGHT["scenario"].startswith("imu-"):
        SCORER = assess_imu_sequence
    elif FLIGHT["scenario"].startswith("height-"):
        SCORER = assess_height_sequence
    else:
        SCORER = assess_magnetic_sequence
    CHECKS, VALUES = SCORER(FLIGHT, LOG)
    REPORT = {"result": "pass" if all(CHECKS.values()) else "fail", "scenario": FLIGHT["scenario"],
              "scenario_id": FLIGHT["scenario_id"], "checks": CHECKS, "metrics": VALUES,
              "ulog": str(LOG_PATH.relative_to(DIRECTORY)), "ulog_sha256": hashlib.sha256(LOG_PATH.read_bytes()).hexdigest(),
              "analyzer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "scope": "Default SIH software sensor-fault sequence; physical disturbance robustness and transient accuracy are not qualified."}
    (DIRECTORY / "analysis.json").write_text(json.dumps(REPORT, indent=2, allow_nan=False))
    show_checks(CHECKS)
    print(json.dumps(VALUES, indent=2, allow_nan=False))
    return all(CHECKS.values())


def show_checks(CHECKS):
    COLOR = sys.stdout.isatty()
    for NAME, PASSED in CHECKS.items():
        PREFIX = ("\033[32;1m" if PASSED else "\033[31;1m") if COLOR else ""
        SUFFIX = "\033[0m" if COLOR else ""
        print(f"{PREFIX}[{'Pass' if PASSED else 'Fail'}]{SUFFIX} {NAME}")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("directory", type=Path)
    ARGS = PARSER.parse_args()
    try:
        FLIGHT = json.loads((ARGS.directory / "flight.json").read_text())
        SCENARIO = FLIGHT.get("scenario", "square")
        if SCENARIO == "gnss-recovery":
            PASSED = analyze_gnss_recovery(ARGS.directory)
        elif SCENARIO == "staged-startup":
            PASSED = analyze_staged_startup(ARGS.directory)
        elif SCENARIO in ("magnetic-recovery", "magnetic-disturbance", "height-recovery", "height-disturbance", "imu-timeout", "imu-history-fault"):
            PASSED = analyze_sensor_sequence(ARGS.directory)
        elif SCENARIO == "square":
            PASSED = analyze_square(ARGS.directory)
        else:
            raise ValueError(f"Unknown scenario: {SCENARIO}")
    except (KeyError, ValueError, RuntimeError, OSError, IndexError) as ERROR:
        (ARGS.directory / "analysis.json").write_text(json.dumps({"result": "fail", "error": str(ERROR)}, indent=2))
        print(f"[Fail] Evidence unavailable or invalid: {ERROR}")
        return 1
    return 0 if PASSED else 1


if __name__ == "__main__":
    raise SystemExit(main())
