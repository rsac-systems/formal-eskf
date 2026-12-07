#!/usr/bin/env python3
"""Unit checks for SITL scoring, fault predicates and mocked flight lifecycle."""

import json
import hashlib
import copy
from pathlib import Path
import subprocess
import signal
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.dont_write_bytecode = True
REPO_DIR = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_DIR / "tests/system/px4"))

import numpy as np
from analyze import acceptance_checks, load_flight, assess_gnss_recovery, flight_variances, compare_truth, square_phase_checks
from run import Flight
import scenarios


class AcceptanceTests(unittest.TestCase):
    def setUp(SELF):
        SELF.FLIGHT = {"normal_arming": True, "phases": [None] * 5,
                       "events": [{"event": "Auto-land completed and automatically disarmed"}]}
        SELF.LOG = SimpleNamespace(data_list=[SimpleNamespace(name="vehicle_local_position")])
        SELF.METRICS = {
            "airborne_duration_s": 60., "max_truth_height_m": 5.,
            "truth_north_span_m": 8., "truth_east_span_m": 8.,
            "position_3d_rmse_m": 0.3, "velocity_3d_rmse_m_s": 0.1,
            "attitude_rmse_deg": 1., "attitude_max_error_deg": 2.,
            "quaternion_max_norm_error": 1e-8, "valid_estimate_fraction": 1.,
            "final_truth_height_m": 0., "ulog_dropout_total_s": 0.,
        }

    def checks(SELF, VARIANCES=None):
        return acceptance_checks(SELF.FLIGHT, SELF.LOG, SELF.METRICS, True,
                                 np.ones(9) if VARIANCES is None else VARIANCES,
                                 np.zeros(4), np.zeros(4))

    def test_nominal_flight_and_landing_failure(SELF):
        SELF.assertTrue(all(SELF.checks().values()))
        SELF.METRICS["final_truth_height_m"] = -2.
        FAILED = [NAME for NAME, PASSED in SELF.checks().items() if not PASSED]
        SELF.assertEqual(FAILED, ["landed_near_ground"])

    def test_accuracy_boundaries_are_not_relaxed(SELF):
        for METRIC, LIMIT, CHECK in (
            ("position_3d_rmse_m", 1.5, "position_rmse_below_1_5_m"),
            ("velocity_3d_rmse_m_s", 0.5, "velocity_rmse_below_0_5_m_s"),
            ("attitude_rmse_deg", 5., "attitude_rmse_below_5_deg"),
        ):
            with SELF.subTest(METRIC=METRIC):
                SELF.METRICS[METRIC] = LIMIT
                SELF.assertFalse(SELF.checks()[CHECK])

    def test_missing_or_invalid_covariance_fails(SELF):
        for VALUES in (np.array([]), np.array([np.nan]), np.array([-0.1])):
            SELF.assertFalse(SELF.checks(VALUES)["finite_nonnegative_published_variances"])

    def test_square_variances_use_the_airborne_window(SELF):
        DATA = {"timestamp": np.array([1, 2, 3]), "timestamp_sample": np.array([1, 2, 3])}
        for GROUP in ("position", "orientation", "velocity"):
            for AXIS in range(3):
                DATA[f"{GROUP}_variance[{AXIS}]"] = np.array([np.nan, .1, .1])
        SELF.assertTrue(SELF.checks(flight_variances(DATA, 2, 3))["finite_nonnegative_published_variances"])
        DATA["position_variance[0]"][1] = np.nan
        SELF.assertFalse(SELF.checks(flight_variances(DATA, 2, 3))["finite_nonnegative_published_variances"])

    def test_ekf2_output_is_not_accepted(SELF):
        SELF.LOG.data_list.append(SimpleNamespace(name="ekf2_timestamps"))
        SELF.assertFalse(SELF.checks()["no_ekf2_output"])

    def test_failed_flight_cannot_enter_analysis(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            ROOT = Path(TEMP)
            (ROOT / "flight.json").write_text(json.dumps({"result": "fail", "ulogs": []}))
            with SELF.assertRaisesRegex(RuntimeError, "Live flight checks"):
                load_flight(ROOT)


class SquareEvidenceTests(unittest.TestCase):
    def fixture(SELF):
        PHASES = []
        TIMES, POSITIONS, YAW = [], [], []
        BEGIN = 1_000_000
        # Independently declared mission observations, no estimator-produced oracle.
        for NAME, POINT, DURATION in (("takeoff_hover", (0, 0, -5, 0), 18),
                                      ("north", (8, 0, -5, 0), 12),
                                      ("east_yaw", (8, 8, -5, np.pi / 4), 12),
                                      ("south", (0, 8, -5, np.pi / 4), 12),
                                      ("return_hover", (0, 0, -5, 0), 12)):
            END = BEGIN + DURATION * 1_000_000
            PHASES.append(dict(phase=NAME, setpoint=POINT, duration_s=DURATION, start_us=BEGIN, end_us=END))
            for TIME in np.arange(BEGIN, END + 1, 20000):
                TIMES.append(TIME)
                POSITIONS.append(POINT[:3])
                YAW.append(POINT[3])
            BEGIN = END + 20000
        T, P = np.array(TIMES), np.array(POSITIONS, dtype=float)
        LOCAL = dict(timestamp=T, x=P[:, 0], y=P[:, 1], z=P[:, 2])
        STATUS = dict(timestamp=T, arming_state=np.full(len(T), 2), nav_state=np.full(len(T), 14))
        COMMANDS = {"timestamp": T, "yaw": np.array(YAW)}
        COMMANDS.update({f"position[{I}]": P[:, I].copy() for I in range(3)})
        return dict(phases=PHASES), LOCAL, STATUS, COMMANDS

    def test_square_logged_phase_contract(SELF):
        SELF.assertTrue(all(square_phase_checks(*SELF.fixture()).values()))
        for TARGET, FIELD, VALUE, EXPECTED in (
            (1, "x", 99., "settled_tracking_north"),
            (2, "nav_state", 1, "armed_offboard_north"),
            (2, "arming_state", 1, "armed_offboard_north"),
            (3, "yaw", 0., "received_command_east_yaw"),
        ):
            ARGS = SELF.fixture()
            ARGS[TARGET][FIELD][:] = VALUE
            SELF.assertFalse(square_phase_checks(*ARGS)[EXPECTED])

    def test_missing_short_or_reordered_mission_fails(SELF):
        for CHANGE in (lambda P: P.pop(), lambda P: P[1].update(end_us=P[1]["start_us"] + 1),
                       lambda P: P[1].update(start_us=1)):
            ARGS = SELF.fixture()
            CHANGE(ARGS[0]["phases"])
            with SELF.assertRaises(ValueError):
                square_phase_checks(*ARGS)

    def test_frozen_command_stream_cannot_pass(SELF):
        ARGS = SELF.fixture()
        ARGS[3]["timestamp"] = np.ones_like(ARGS[3]["timestamp"])
        with SELF.assertRaises(ValueError):
            square_phase_checks(*ARGS)

    def test_load_binds_log_and_provenance(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            ROOT = Path(TEMP)
            PROVENANCE = b'{"scenario_id":"S-01"}'
            (ROOT / "provenance.json").write_bytes(PROVENANCE)
            (ROOT / "flight.ulg").write_bytes(b"test log")
            FLIGHT = dict(result="flight_pass_pending_ulog_analysis", scenario_id="S-01", ulogs=["flight.ulg"],
                          ulog_sha256={"flight.ulg": hashlib.sha256(b"test log").hexdigest()},
                          provenance_sha256=hashlib.sha256(PROVENANCE).hexdigest())
            (ROOT / "flight.json").write_text(json.dumps(FLIGHT))
            with patch("analyze.ULog", return_value=object()):
                load_flight(ROOT)
                (ROOT / "flight.ulg").write_bytes(b"changed")
                with SELF.assertRaisesRegex(ValueError, "ULog content"):
                    load_flight(ROOT)
                (ROOT / "flight.ulg").write_bytes(b"test log")
                (ROOT / "provenance.json").write_bytes(b"changed")
                with SELF.assertRaisesRegex(ValueError, "Provenance content"):
                    load_flight(ROOT)

    def test_discovery_and_invalid_selection_do_not_launch(SELF):
        SCRIPT = REPO_DIR / "tests/system/px4/run.py"
        with tempfile.TemporaryDirectory() as TEMP:
            RESULT = subprocess.run([sys.executable, str(SCRIPT), "--list"], cwd=TEMP, capture_output=True, text=True)
            SELF.assertEqual(RESULT.returncode, 0, RESULT.stderr)
            SELF.assertIn("S-01 square:", RESULT.stdout)
            SELF.assertIn("S-02 gnss-recovery:", RESULT.stdout)
            for ARGS in ([], ["--scenario", "missing"], ["--scenario", "square"]):
                RESULT = subprocess.run([sys.executable, str(SCRIPT), *ARGS], cwd=TEMP, capture_output=True)
                SELF.assertEqual(RESULT.returncode, 2)
            SELF.assertEqual(list(Path(TEMP).iterdir()), [])


def listener(TEXT):
    return {"output": TEXT}


class FaultTests(unittest.TestCase):
    def test_disabled_gravity_must_not_fuse(SELF):
        FLAGS = listener("cs_gravity_vector: False")
        HEIGHT = listener("gravity: enabled=0 tilt=1 active=0 samples=10 fused=0")
        SELF.assertTrue(scenarios.check_gravity("gnss_timeout", HEIGHT, FLAGS, False))
        HEIGHT["output"] = HEIGHT["output"].replace("fused=0", "fused=1")
        SELF.assertFalse(scenarios.check_gravity("gnss_timeout", HEIGHT, FLAGS, False))

    def test_gnss_recovery_counts_wrap_once(SELF):
        LOCAL = listener("xy_reset_counter: 0\nvxy_reset_counter: 0")
        SELF.assertTrue(scenarios.check_gnss("gnss_restart", LOCAL, listener(""), listener(""), 255, 255))
        SELF.assertFalse(scenarios.check_gnss("gnss_restart", LOCAL, listener(""), listener(""), 254, 255))

    def test_magnetic_reset_agrees_across_topics(SELF):
        LOCAL = listener("heading_reset_counter: 1")
        STATUS = listener("reset_count_quat: 1")
        ATTITUDE = listener("quat_reset_counter: 1")
        FLAGS = listener("cs_mag_3d: False\ncs_mag: True\ncs_mag_hdg: True\n"
                         "cs_yaw_align: True\ncs_mag_heading_consistent: True")
        SELF.assertTrue(scenarios.check_magnetic("mag_unaided_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0))
        ATTITUDE["output"] = "quat_reset_counter: 0"
        SELF.assertFalse(scenarios.check_magnetic("mag_unaided_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0))

    def test_height_reset_preserves_ned_altitude_sign(SELF):
        LOCAL = listener("z_reset_counter: 1\ndelta_z: -2.0")
        STATUS = listener("reset_count_pod_d: 1")
        GLOBAL = listener("alt_reset_counter: 1\ndelta_alt: 2.0")
        SELF.assertTrue(scenarios.check_height("gnss_restart", LOCAL, STATUS, GLOBAL, listener(""), 0))
        GLOBAL["output"] = GLOBAL["output"].replace("2.0", "-2.0")
        SELF.assertFalse(scenarios.check_height("gnss_restart", LOCAL, STATUS, GLOBAL, listener(""), 0))


class CommandTests(unittest.TestCase):
    def test_shutdown_reaps_own_process_when_cli_times_out(SELF):
        RUN = object.__new__(Flight)
        RUN.process = Mock(pid=12345)
        RUN.process.poll.return_value = None
        RUN.process.wait.side_effect = [subprocess.TimeoutExpired("px4", 10),
                                       subprocess.TimeoutExpired("px4", 5), 0]
        RUN.cli = Mock(side_effect=subprocess.TimeoutExpired("shutdown", 10))
        RESULT = {}
        with patch("run.os.killpg") as KILL:
            RUN.shutdown(RESULT)
        SELF.assertEqual([CALL.args for CALL in KILL.call_args_list],
                         [(12345, signal.SIGTERM), (12345, signal.SIGKILL)])
        SELF.assertIn("shutdown_error", RESULT)

    def test_shutdown_leaves_finished_process_alone(SELF):
        RUN = object.__new__(Flight)
        RUN.process = Mock()
        RUN.process.poll.return_value = 0
        RUN.cli = Mock()
        RUN.shutdown({})
        RUN.cli.assert_not_called()
        RUN.process.wait.assert_not_called()

    def test_preparation_failure_still_saves_failed_result(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            ARGS = SimpleNamespace(output=Path(TEMP) / "run", px4=Path(TEMP), instance=1, scenario="gnss-recovery")
            RUN = Flight(ARGS)
            RUN.prepare = Mock(side_effect=RuntimeError("package mismatch"))
            with SELF.assertRaisesRegex(RuntimeError, "package mismatch"):
                RUN.run()
            RESULT = json.loads((RUN.output / "flight.json").read_text())
            SELF.assertEqual(RESULT["result"], "fail")
            SELF.assertEqual(RESULT["error"], "package mismatch")
            SELF.assertEqual(RESULT["ulogs"], [])

    def test_diagnostic_timeout_preserves_original_failure(SELF):
        RUN = object.__new__(Flight)
        RUN.process = Mock()
        RUN.process.poll.return_value = None
        RUN.cli = Mock(side_effect=subprocess.TimeoutExpired("listener", 10))
        RUN.armed = Mock(return_value=False)
        RUN.event = Mock()
        RESULT = {}
        RUN.record_failure(RuntimeError("flight failed"), RESULT)
        SELF.assertEqual(RESULT["error"], "flight failed")
        SELF.assertTrue(all("error" in ITEM for ITEM in RESULT["failure_status"]))


def recovery_fixture():
    """A declared sensor-loss trace; not captured output from the estimator."""
    T = np.arange(1_000_000, 60_000_001, 40000, dtype=np.int64)
    COUNT = len(T)
    LOST = (T >= 12_500_000) & (T < 19_000_000)
    INACTIVE = (T >= 14_500_000) & (T < 19_000_000)
    FALLBACK = (T >= 12_600_000) & (T < 19_500_000)
    RETURNED = T >= 19_000_000

    def series(**FIELDS):
        RESULT = {"timestamp": T.copy(), "timestamp_sample": T.copy()}
        for NAME, VALUE in FIELDS.items():
            RESULT[NAME] = np.full(COUNT, VALUE) if np.isscalar(VALUE) else np.asarray(VALUE).copy()
        return RESULT

    POSITION = series(x=0., y=0., z=-5., vx=0., vy=0., vz=0., ref_timestamp=1,
                      ref_lat=47., ref_lon=8., ref_alt=500., xy_global=True, z_global=True)
    LOCAL = copy.deepcopy(POSITION)
    LOCAL.update(xy_valid=~LOST, v_xy_valid=~LOST, z_valid=np.ones(COUNT, dtype=bool), v_z_valid=np.ones(COUNT, dtype=bool),
                 xy_reset_counter=RETURNED.astype(int), vxy_reset_counter=2 * RETURNED.astype(int))
    for NAME in ("delta_xy[0]", "delta_xy[1]", "delta_vxy[0]", "delta_vxy[1]"):
        LOCAL[NAME] = np.zeros(COUNT)
    LOCAL["x"][RETURNED] = .02
    LOCAL["vx"][RETURNED] = .03
    LOCAL["delta_xy[0]"][RETURNED] = .02
    LOCAL["delta_vxy[0]"][RETURNED] = .03
    ATTITUDE = series(**{"q[0]": 1., "q[1]": 0., "q[2]": 0., "q[3]": 0.})
    GPS_MASK = (T <= 7_300_000) | (T >= 17_700_000)
    TOPICS = {
        "vehicle_local_position": LOCAL, "vehicle_local_position_groundtruth": POSITION,
        "vehicle_attitude": ATTITUDE, "vehicle_attitude_groundtruth": copy.deepcopy(ATTITUDE),
        "estimator_status_flags": series(cs_gnss_pos=~INACTIVE, cs_gnss_vel=~INACTIVE),
        "estimator_status": series(filter_fault_flags=0, reset_count_pos_ne=RETURNED.astype(int),
                                   reset_count_vel_ne=2 * RETURNED.astype(int)),
        "vehicle_status": series(nav_state=np.where(FALLBACK, 1, 14), failsafe=FALLBACK, arming_state=2),
        "failsafe_flags": series(attitude_invalid=False, offboard_control_signal_lost=FALLBACK,
                                  local_position_invalid=FALLBACK),
        "vehicle_land_detected": series(landed=False),
        "sensor_gps": {"timestamp": T[GPS_MASK], "timestamp_sample": T[GPS_MASK]},
        "vehicle_gps_position": {"timestamp": T[GPS_MASK], "timestamp_sample": T[GPS_MASK]},
        "vehicle_imu": series(), "vehicle_magnetometer": series(), "vehicle_air_data": series(),
        "offboard_control_mode": series(position=True),
        "vehicle_odometry": series(**{f"{GROUP}_variance[{AXIS}]": .1
                                       for GROUP in ("position", "orientation", "velocity") for AXIS in range(3)}),
    }
    for GROUP in ("position", "velocity"):
        for AXIS in range(3):
            TOPICS["vehicle_odometry"][f"{GROUP}[{AXIS}]"] = np.zeros(COUNT)
            if AXIS < 2:
                TOPICS["vehicle_odometry"][f"{GROUP}[{AXIS}]"][LOST] = np.nan
                TOPICS["vehicle_odometry"][f"{GROUP}_variance[{AXIS}]"][LOST] = np.nan
    LOG = SimpleNamespace(data_list=[SimpleNamespace(name=NAME) for NAME in TOPICS], dropouts=[],
                          initial_parameters={"COM_OBL_RC_ACT": 0, "COM_POSCTL_NAVL": 0, "COM_OF_LOSS_T": 1.,
                                              "COM_FAIL_ACT_T": 5., "COM_RC_IN_MODE": 4})
    LOG.get_dataset = lambda NAME: SimpleNamespace(data=TOPICS[NAME])
    FLIGHT = {"result": "flight_pass_pending_ulog_analysis", "normal_arming": True,
              "milestones_us": dict(zip(("baseline_start", "stop_requested", "stop_completed", "restart_requested",
                                         "restart_completed", "observation_end"),
                                        (2_000_000, 7_100_000, 7_300_000, 17_500_000, 17_700_000, 57_900_000)))}
    return FLIGHT, LOG, TOPICS


class RecoveryTests(unittest.TestCase):
    def test_loss_must_reach_selected_gnss_without_removing_other_sensors(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        TOPICS["vehicle_gps_position"] = copy.deepcopy(TOPICS["vehicle_imu"])
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["outage_vehicle_gps_position"])
        for NAME in ("vehicle_imu", "vehicle_magnetometer", "vehicle_air_data"):
            FLIGHT, LOG, TOPICS = recovery_fixture()
            MASK = (TOPICS[NAME]["timestamp"] < 8_000_000) | (TOPICS[NAME]["timestamp"] > 15_000_000)
            TOPICS[NAME] = {FIELD: VALUE[MASK] for FIELD, VALUE in TOPICS[NAME].items()}
            with SELF.assertRaisesRegex(ValueError, "Missing, frozen or gapped"):
                assess_gnss_recovery(FLIGHT, LOG)

    def test_periodic_same_tick_events_and_current_output_age(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        STATUS = TOPICS["vehicle_status"]
        for NAME, VALUE in STATUS.items():
            STATUS[NAME] = np.insert(VALUE, 100, VALUE[100])
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(all(CHECKS.values()))
        TOPICS["vehicle_attitude"]["timestamp"] += 200000
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["sample_age_vehicle_attitude"])

    def test_declared_recovery_and_batched_reset_notification(SELF):
        FLIGHT, LOG, _ = recovery_fixture()
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(all(CHECKS.values()), [NAME for NAME, VALUE in CHECKS.items() if not VALUE])

    def test_brief_fallback_cannot_hide_premature_offboard_return(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        STATUS = TOPICS["vehicle_status"]
        STATUS["nav_state"][:] = 14
        STATUS["failsafe"][:] = False
        INDEX = np.flatnonzero(STATUS["timestamp"] >= 14_300_000)[0]
        STATUS["nav_state"][INDEX] = 1
        STATUS["failsafe"][INDEX] = True
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertFalse(all(CHECKS.values()))
        SELF.assertFalse(CHECKS["commander_no_premature_offboard_return"])
        SELF.assertFalse(CHECKS["commander_fallback_maintained_while_position_invalid"])

    def test_commander_transition_allowance_has_a_boundary(SELF):
        # Health loss at 12.6 s. A complete 500 ms status-publication interval
        # plus this scenario's 20 ms logger interval ends at 13.12 s.
        for FALLBACK_START, EXPECTED in ((13_120_000, True), (13_160_000, False)):
            with SELF.subTest(FALLBACK_START=FALLBACK_START):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                STATUS = TOPICS["vehicle_status"]
                DELAY = STATUS["timestamp"] < FALLBACK_START
                STATUS["nav_state"][DELAY] = 14
                STATUS["failsafe"][DELAY] = False
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertEqual(CHECKS["commander_fallback_maintained_while_position_invalid"], EXPECTED)
                SELF.assertEqual(all(CHECKS.values()), EXPECTED)

    def test_return_waits_for_commander_not_only_estimator_recovery(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        STATUS = TOPICS["vehicle_status"]
        # Local XY is valid at 19 s; Commander is not eligible until 19.5 s.
        EARLY = STATUS["timestamp"] >= 19_100_000
        STATUS["nav_state"][EARLY] = 14
        STATUS["failsafe"][EARLY] = False
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["commander_no_premature_offboard_return"])

    def test_loss_of_failsafe_or_wrong_mode_cannot_hide_in_a_long_fallback(SELF):
        for FIELD, VALUE in (("failsafe", False), ("nav_state", 2)):
            with SELF.subTest(FIELD=FIELD):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                STATUS = TOPICS["vehicle_status"]
                INDEX = np.flatnonzero(STATUS["timestamp"] >= 15_000_000)[0]
                STATUS[FIELD][INDEX] = VALUE
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertFalse(CHECKS["commander_fallback_maintained_while_position_invalid"])

    def test_recovery_does_not_require_automatic_offboard_return(SELF):
        for MODE, ARMING in ((1, 2), (12, 2), (18, 2), (18, 1)):
            with SELF.subTest(MODE=MODE, ARMING=ARMING):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                STATUS = TOPICS["vehicle_status"]
                LATER = STATUS["timestamp"] >= 16_000_000
                STATUS["nav_state"][LATER] = MODE
                STATUS["arming_state"][LATER] = ARMING
                STATUS["failsafe"][LATER] = ARMING == 2
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertTrue(all(CHECKS.values()), [K for K, V in CHECKS.items() if not V])

    def test_shared_truth_comparison_rejects_extrapolation_and_origin_changes(SELF):
        for FAULT in ("late_truth", "moved_origin", "missing_origin"):
            with SELF.subTest(FAULT=FAULT):
                _, _, TOPICS = recovery_fixture()
                LOCAL = TOPICS["vehicle_local_position"]
                TRUTH = TOPICS["vehicle_local_position_groundtruth"]
                if FAULT == "late_truth":
                    TRUTH = {NAME: VALUES[50:] for NAME, VALUES in TRUTH.items()}
                elif FAULT == "moved_origin":
                    LOCAL["ref_lon"][100:] += .01
                else:
                    LOCAL["ref_timestamp"][:] = 0
                with SELF.assertRaises(ValueError):
                    compare_truth(LOCAL, TRUTH, TOPICS["vehicle_attitude"],
                                  TOPICS["vehicle_attitude_groundtruth"], 2_000_000, 58_000_000)

    def test_missing_frozen_gapped_and_truncated_evidence(SELF):
        for FAULT in ("missing", "invalid_clock", "frozen", "gap", "truncated"):
            with SELF.subTest(FAULT=FAULT):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                if FAULT == "missing":
                    del TOPICS["vehicle_attitude"]
                else:
                    DATA = TOPICS["vehicle_local_position_groundtruth"]
                    if FAULT == "invalid_clock":
                        DATA["timestamp_sample"] = DATA["timestamp_sample"].astype(float)
                        DATA["timestamp_sample"][100] = np.nan
                    elif FAULT == "frozen":
                        DATA["timestamp_sample"][:] = 1_000_000
                    else:
                        T = DATA["timestamp_sample"]
                        MASK = ((T < 20_000_000) | (T > 22_000_000)) if FAULT == "gap" else T < 50_000_000
                        TOPICS["vehicle_local_position_groundtruth"] = {NAME: VALUE[MASK] for NAME, VALUE in DATA.items()}
                with SELF.assertRaises((KeyError, ValueError)):
                    assess_gnss_recovery(FLIGHT, LOG)

    def test_negative_controls_do_not_pass(SELF):
        CASES = (
            ("vehicle_local_position", "xy_valid", True, "horizontal_validity_withdrawn"),
            ("vehicle_local_position", "xy_valid", False, "horizontal_validity_recovered"),
            ("estimator_status_flags", "cs_gnss_pos", True, "gnss_fusion_stopped"),
            ("estimator_status_flags", "cs_gnss_vel", False, "gnss_fusion_recovered"),
            ("failsafe_flags", "attitude_invalid", True, "attitude_remained_available"),
            ("offboard_control_mode", "position", False, "offboard_commands_received"),
            ("vehicle_status", "nav_state", 14, "commander_altitude_fallback_on_navigation_loss"),
            ("failsafe_flags", "local_position_invalid", True, "commander_position_eligibility_recovered"),
            ("estimator_status", "filter_fault_flags", 1, "no_numerical_fault"),
            ("estimator_status", "reset_count_vel_ne", 4, "coherent_vxy_reset_counter"),
            ("vehicle_local_position", "delta_vxy[0]", 10., "net_delta_vxy_reset_counter"),
            ("vehicle_local_position", "x", 10., "recovery_position_rmse_below_1_5_m"),
            ("vehicle_local_position", "vx", 10., "recovery_velocity_rmse_below_0_5_m_s"),
            ("vehicle_odometry", "position_variance[0]", -1., "available_odometry_finite_nonnegative_variances"),
            ("vehicle_odometry", "position[0]", 0., "unavailable_odometry_explicitly_unknown"),
        )
        for TOPIC, FIELD, BAD, EXPECTED in CASES:
            with SELF.subTest(EXPECTED=EXPECTED):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                TOPICS[TOPIC][FIELD][:] = BAD
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertFalse(CHECKS[EXPECTED])
                SELF.assertFalse(all(CHECKS.values()))

    def test_unsuccessful_injection_and_wrong_profile(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        TOPICS["sensor_gps"] = copy.deepcopy(TOPICS["vehicle_local_position"])
        LOG.initial_parameters["COM_OBL_RC_ACT"] = 4
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["gnss_stopped"])
        SELF.assertFalse(CHECKS["default_failsafe_parameters"])

    def test_short_observation_is_not_accepted(SELF):
        FLIGHT, LOG, _ = recovery_fixture()
        FLIGHT["milestones_us"]["observation_end"] -= 1_000_000
        with SELF.assertRaises(ValueError):
            assess_gnss_recovery(FLIGHT, LOG)

    def test_quaternion_sign_does_not_change_truth(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        TOPICS["vehicle_attitude_groundtruth"]["q[0]"][::2] *= -1
        CHECKS, VALUES, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(all(CHECKS.values()))
        SELF.assertEqual(VALUES["attitude_max_error_deg"], 0.)


if __name__ == "__main__":
    unittest.main(verbosity=2)
