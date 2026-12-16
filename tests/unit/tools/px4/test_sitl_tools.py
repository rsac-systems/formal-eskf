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
from analyze import (acceptance_checks, analyze_gnss_recovery, assess_gnss_recovery, assess_height_sequence,
                     assess_imu_sequence, assess_magnetic_sequence, assess_staged_startup, compare_truth,
                     flight_variances, load_flight, square_phase_checks)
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
            SELF.assertIn("S-03 staged-startup:", RESULT.stdout)
            for ID, NAME in (("S-04.1", "magnetic-recovery"), ("S-04.2", "magnetic-disturbance"),
                             ("S-05.1", "height-recovery"), ("S-05.2", "height-disturbance"),
                             ("S-06.1", "imu-timeout"), ("S-06.2", "imu-history-fault")):
                SELF.assertIn(f"{ID} {NAME}:", RESULT.stdout)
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

    def test_source_reset_diagnostics_are_required(SELF):
        TEXT = "GNSS position: corrected=10 resets=2\nGNSS velocity: corrected=8 resets=3\nmagnetic: corrected=30 resets=1"
        SELF.assertEqual(scenarios.source_reset_counts(TEXT),
                         {"GNSS position": 2, "GNSS velocity": 3, "magnetic": 1})
        with SELF.assertRaisesRegex(RuntimeError, "Missing source reset"):
            scenarios.source_reset_counts(TEXT.replace("magnetic:", "other:"))

    def test_gnss_recovery_counts_source_resets_and_mapped_notifications(SELF):
        LOCAL = listener("xy_reset_counter: 0\nvxy_reset_counter: 1")
        STATUS = listener("reset_count_pos_ne: 0\nreset_count_vel_ne: 1")
        RESETS = {"GNSS position": 1, "GNSS velocity": 1, "magnetic": 0}
        # One physical reset, but two mapped velocity notifications, across rollover.
        SELF.assertTrue(scenarios.check_gnss("gnss_restart", LOCAL, STATUS, listener(""), 255, 255, RESETS))
        for GROUP in ("GNSS position", "GNSS velocity"):
            for COUNT in (0, 2):
                SELF.assertFalse(scenarios.check_gnss("gnss_restart", LOCAL, STATUS, listener(""),
                                                    255, 255, {**RESETS, GROUP: COUNT}))
        SELF.assertFalse(scenarios.check_gnss("gnss_restart", LOCAL, STATUS, listener(""), 0, 255, RESETS))
        STATUS["output"] = "reset_count_pos_ne: 0\nreset_count_vel_ne: 0"
        SELF.assertFalse(scenarios.check_gnss("gnss_restart", LOCAL, STATUS, listener(""), 255, 255, RESETS))

    def test_magnetic_reset_agrees_across_topics(SELF):
        LOCAL = listener("heading_reset_counter: 1")
        STATUS = listener("reset_count_quat: 1")
        ATTITUDE = listener("quat_reset_counter: 1")
        FLAGS = listener("cs_mag_3d: False\ncs_mag: True\ncs_mag_hdg: True\n"
                         "cs_yaw_align: True\ncs_mag_heading_consistent: True")
        RESETS = {"magnetic": 1}
        SELF.assertTrue(scenarios.check_magnetic("mag_unaided_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0, RESETS))
        # GNSS mapping may rotate output axes without a physical magnetic reset.
        SELF.assertTrue(scenarios.check_magnetic("gnss_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0, {"magnetic": 0}))
        SELF.assertFalse(scenarios.check_magnetic("gnss_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0, RESETS))
        SELF.assertFalse(scenarios.check_magnetic("mag_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0, {"magnetic": 0}))
        ATTITUDE["output"] = "quat_reset_counter: 0"
        SELF.assertFalse(scenarios.check_magnetic("mag_unaided_restart", LOCAL, STATUS, FLAGS, ATTITUDE, 0, RESETS))

    def test_height_reset_preserves_ned_altitude_sign(SELF):
        LOCAL = listener("z_reset_counter: 1\ndelta_z: -2.0")
        STATUS = listener("reset_count_pod_d: 1")
        GLOBAL = listener("alt_reset_counter: 1\ndelta_alt: 2.0")
        SELF.assertTrue(scenarios.check_height("gnss_restart", LOCAL, STATUS, GLOBAL, listener(""), 0))
        GLOBAL["output"] = GLOBAL["output"].replace("2.0", "-2.0")
        SELF.assertFalse(scenarios.check_height("gnss_restart", LOCAL, STATUS, GLOBAL, listener(""), 0))


class CommandTests(unittest.TestCase):
    def test_cli_keeps_link_alive_and_returns_real_result(SELF):
        RUN = object.__new__(Flight)
        RUN.build, RUN.args, RUN.connection = Path("/build"), SimpleNamespace(instance=1), object()
        RUN.pump = Mock()
        PROCESS = Mock(returncode=0)
        PROCESS.communicate.side_effect = [subprocess.TimeoutExpired("listener", .05), ("report", "")]
        PROCESS.poll.return_value = 0
        with patch("run.subprocess.Popen") as OPEN:
            OPEN.return_value.__enter__.return_value = PROCESS
            RESULT = RUN.cli("listener", "vehicle_status", "-n", "1")
        RUN.pump.assert_called_once_with(.05)
        SELF.assertEqual(RESULT["output"], "report")
        SELF.assertEqual(RESULT["returncode"], 0)
        PROCESS.kill.assert_not_called()

    def test_cli_timeout_reaps_child(SELF):
        RUN = object.__new__(Flight)
        RUN.build, RUN.args, RUN.connection = Path("/build"), SimpleNamespace(instance=1), object()
        RUN.pump = Mock()
        PROCESS = Mock()
        PROCESS.communicate.side_effect = [subprocess.TimeoutExpired("listener", .05), ("", "")]
        PROCESS.poll.return_value = None
        with patch("run.subprocess.Popen") as OPEN, patch("run.time.monotonic", side_effect=[0., 11.]):
            OPEN.return_value.__enter__.return_value = PROCESS
            with SELF.assertRaises(subprocess.TimeoutExpired):
                RUN.cli("listener", "vehicle_status", "-n", "1")
        PROCESS.kill.assert_called_once()
        SELF.assertEqual(PROCESS.communicate.call_count, 2)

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

    def test_diagnostic_failure_preserves_original_failure(SELF):
        for ERROR in (subprocess.TimeoutExpired("listener", 10), RuntimeError("PX4 exited during diagnostic")):
            RUN = object.__new__(Flight)
            RUN.process = Mock()
            RUN.process.poll.return_value = None
            RUN.cli = Mock(side_effect=ERROR)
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
    for NAME, VAR in (("eph", .2), ("epv", .1), ("evh", .2), ("evv", .1)):
        LOCAL[NAME] = np.full(COUNT, np.sqrt(VAR), dtype=np.float32)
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
        "vehicle_odometry": series(pose_frame=1, velocity_frame=1, **{f"{GROUP}_variance[{AXIS}]": .1
                                       for GROUP in ("position", "orientation", "velocity") for AXIS in range(3)}),
    }
    BIAS = TOPICS["estimator_sensor_bias"] = series(mag_bias_valid=False)
    for SENSOR, DEVICE in (("accel", 17), ("gyro", 31)):
        for NAME in ("vehicle_imu", "estimator_status", "estimator_sensor_bias"):
            TOPICS[NAME][SENSOR + "_device_id"] = np.full(COUNT, DEVICE)
        BIAS[SENSOR + "_bias_valid"] = np.ones(COUNT, dtype=bool)
        for I in range(3):
            BIAS[f"{SENSOR}_bias[{I}]"] = np.zeros(COUNT)
            BIAS[f"{SENSOR}_bias_variance[{I}]"] = np.zeros(COUNT)
    for GROUP, FIELDS in (("position", ("x", "y", "z")), ("velocity", ("vx", "vy", "vz"))):
        for AXIS, FIELD in enumerate(FIELDS):
            TOPICS["vehicle_odometry"][f"{GROUP}[{AXIS}]"] = LOCAL[FIELD].copy()
            if AXIS < 2:
                TOPICS["vehicle_odometry"][f"{GROUP}[{AXIS}]"][LOST] = np.nan
                TOPICS["vehicle_odometry"][f"{GROUP}_variance[{AXIS}]"][LOST] = np.nan
    LOG = SimpleNamespace(data_list=[SimpleNamespace(name=NAME) for NAME in TOPICS], dropouts=[],
                          initial_parameters={"COM_OBL_RC_ACT": 0, "COM_POSCTL_NAVL": 0, "COM_OF_LOSS_T": 1.,
                                              "COM_FAIL_ACT_T": 5., "COM_RC_IN_MODE": 4})
    LOG.get_dataset = lambda NAME, MULTI_ID=0: SimpleNamespace(data=TOPICS[NAME])
    FLIGHT = {"result": "flight_pass_pending_ulog_analysis", "normal_arming": True,
              "milestones_us": dict(zip(("baseline_start", "stop_requested", "stop_completed", "restart_requested",
                                         "restart_completed", "observation_end"),
                                        (2_000_000, 7_100_000, 7_300_000, 17_500_000, 17_700_000, 57_900_000)))}
    FLIGHT["status_stages"] = {}
    for STAGE, BEGIN, END, BEFORE, AFTER in (("baseline", 2_000_000, 7_000_000, 20, 40),
                                             ("outage", 14_400_000, 17_400_000, 41, 41),
                                             ("recovery", 52_800_000, 57_800_000, 60, 80)):
        FLIGHT["milestones_us"][f"{STAGE}_start"] = BEGIN
        FLIGHT["milestones_us"][f"{STAGE}_end"] = END
        FLIGHT["status_stages"][STAGE] = {}
        for WHEN, TIME, CORRECTIONS in (("before", BEGIN + 10000, BEFORE), ("after", END - 10000, AFTER)):
            OUTPUT = (f"session=1000 diagnostics: snapshot_us={TIME}\n"
                      f"GNSS position: corrected={CORRECTIONS} resets=1\n"
                      f"GNSS velocity: corrected={CORRECTIONS + 1} resets=2")
            FLIGHT["status_stages"][STAGE][WHEN] = {"returncode": 0, "output": OUTPUT}
    return FLIGHT, LOG, TOPICS


class RecoveryTests(unittest.TestCase):
    def test_missing_bias_topic_identifies_unusable_recovery_log(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()

        def get_dataset(NAME):
            if NAME == "estimator_sensor_bias":
                raise ERROR
            return SimpleNamespace(data=TOPICS[NAME])

        LOG.get_dataset = get_dataset
        for ERROR in (IndexError, KeyError, ValueError):
            with SELF.subTest(error=ERROR), SELF.assertRaisesRegex(ValueError, "Missing ULog topic: estimator_sensor_bias"):
                assess_gnss_recovery(FLIGHT, LOG)

    def test_bias_delivery_requires_matching_epochs_source_and_estimate(SELF):
        for TOPIC, FIELD, VALUE, FAILURE in (
            ("estimator_sensor_bias", "timestamp", 4_999_999, "bias_publication_clock"),
            ("estimator_sensor_bias", "timestamp_sample", 4_999_999, "bias_epochs_status"),
            ("estimator_status_flags", "timestamp", 5_000_001, "bias_epochs_flags"),
            ("vehicle_imu", "gyro_device_id", 0, "gyro_bias_source"),
            ("estimator_status", "accel_device_id", 31, "accel_bias_source"),
            ("estimator_sensor_bias", "mag_bias_valid", True, "no_magnetic_bias_claim"),
            ("estimator_sensor_bias", "gyro_bias_valid", False, "gyro_bias_payload"),
            ("estimator_sensor_bias", "gyro_bias[2]", np.nan, "gyro_bias_payload"),
            ("estimator_sensor_bias", "accel_bias_variance[0]", -1., "accel_bias_payload"),
        ):
            with SELF.subTest(field=FIELD):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                TOPICS[TOPIC][FIELD][100] = VALUE
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertFalse(CHECKS[FAILURE])

    def test_single_paired_spike_is_visible_even_when_rmse_passes(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        TOPICS["vehicle_local_position"]["x"][100] = 10.
        TOPICS["vehicle_odometry"]["position[0]"][100] = 10.
        CHECKS, VALUES, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(CHECKS["baseline_position_rmse_below_1_5_m"])
        SELF.assertEqual(VALUES["baseline_max_position_error_m"], 10.)
        SELF.assertEqual(VALUES["valid_max_position_error_sample_us"], 5_000_000)
        SELF.assertEqual(VALUES["valid_max_position_error_m"], 10.)
        SELF.assertEqual(VALUES["valid_max_position_error_last_gnss_delivery_us"], 5_000_000)

    def test_transient_outside_rmse_windows_and_withdrawn_output(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        LOCAL = TOPICS["vehicle_local_position"]
        LOCAL["vx"][350] = 50.  # Horizontal velocity unavailable at 15 s.
        LOCAL["vx"][550] = TOPICS["vehicle_odometry"]["velocity[0]"][550] = 7.
        _, VALUES, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertEqual(VALUES["outage_max_velocity_error_m_s"], 50.)
        SELF.assertEqual(VALUES["valid_max_velocity_error_m_s"], 7.)
        SELF.assertEqual(VALUES["valid_max_velocity_error_sample_us"], 23_000_000)
        SELF.assertEqual(VALUES["velocity_unavailable_us"], 6_480_000)
        SELF.assertFalse(VALUES["valid_max_velocity_error_at_horizontal_reset"])

    def test_motion_controls_against_independent_truth(SELF):
        # A 2 m/s northbound trajectory makes a one-second offset exactly 2 m.
        for FAULT in ("none", "axis", "seconds", "centimetres", "frozen"):
            with SELF.subTest(FAULT=FAULT):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                LOCAL, ODOM = TOPICS["vehicle_local_position"], TOPICS["vehicle_odometry"]
                TRUTH = TOPICS["vehicle_local_position_groundtruth"]
                NORTH = 2. * (TRUTH["timestamp_sample"] - 2_000_000) / 1_000_000
                TRUTH["x"] = NORTH
                TRUTH["vx"][:] = 2.
                LOCAL["x"] += NORTH
                ODOM["position[0]"] += NORTH
                LOCAL["vx"] += 2.
                ODOM["velocity[0]"] += 2.
                BASE = (LOCAL["timestamp_sample"] >= 2_000_000) & (LOCAL["timestamp_sample"] <= 7_100_000)
                XY = np.column_stack((NORTH[BASE], np.zeros(BASE.sum())))
                if FAULT == "axis":
                    XY = XY[:, ::-1]
                elif FAULT == "seconds":
                    XY[:, 0] -= 2.
                elif FAULT == "centimetres":
                    XY *= 100.
                elif FAULT == "frozen":
                    XY[:] = XY[0]
                for AXIS, FIELD in enumerate(("x", "y")):
                    LOCAL[FIELD][BASE] = ODOM[f"position[{AXIS}]"][BASE] = XY[:, AXIS]
                CHECKS, VALUES, _ = assess_gnss_recovery(FLIGHT, LOG)
                EXPECTED = [] if FAULT == "none" else ["baseline_position_rmse_below_1_5_m"]
                SELF.assertEqual([K for K, PASSED in CHECKS.items() if not PASSED], EXPECTED)
                if FAULT == "seconds":
                    SELF.assertAlmostEqual(VALUES["baseline_position_rmse_m"], 2.)

    def test_odom_must_match_every_local_sample_and_ned_component(SELF):
        for FIELD, VALUE, CHECK in (("position[0]", 10., "odometry_position_matches_local"),
                                    ("velocity[2]", -1., "odometry_velocity_matches_local"),
                                    ("pose_frame", 2, "odometry_ned_frames"),
                                    ("velocity_frame", 3, "odometry_ned_frames")):
            with SELF.subTest(FIELD=FIELD):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                TOPICS["vehicle_odometry"][FIELD][100] = VALUE
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertFalse(CHECKS[CHECK])
        for FAULT in ("omit", "shift", "missing_clock"):
            with SELF.subTest(FAULT=FAULT):
                FLIGHT, LOG, TOPICS = recovery_fixture()
                ODOM = TOPICS["vehicle_odometry"]
                if FAULT == "omit":
                    TOPICS["vehicle_odometry"] = {K: np.delete(V, 100) for K, V in ODOM.items()}
                elif FAULT == "shift":
                    ODOM["timestamp_sample"][100] -= 1
                else:
                    del ODOM["timestamp_sample"]
                with SELF.assertRaises(ValueError):
                    assess_gnss_recovery(FLIGHT, LOG)

    def test_uncertainty_agreement_uses_rounded_sum_and_vertical_variance(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        LOCAL, ODOM = TOPICS["vehicle_local_position"], TOPICS["vehicle_odometry"]
        ODOM["position_variance[0]"][100] = .01
        ODOM["position_variance[1]"][100] = .19
        CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(all(CHECKS.values()))
        for FIELD, TOPIC, GROUP in (("position_variance[0]", ODOM, "position"), ("velocity_variance[2]", ODOM, "velocity"),
                                    ("epv", LOCAL, "position"), ("evh", LOCAL, "velocity")):
            for VALUE in (1e8, -1., np.nan):
                with SELF.subTest(FIELD=FIELD, VALUE=VALUE):
                    ORIGINAL = TOPIC[FIELD][100]
                    TOPIC[FIELD][100] = VALUE
                    CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                    SELF.assertFalse(CHECKS[f"odometry_{GROUP}_uncertainty_matches_local"])
                    TOPIC[FIELD][100] = ORIGINAL

    def test_matching_inflation_is_visible_but_not_a_cross_topic_disagreement(SELF):
        FLIGHT, LOG, TOPICS = recovery_fixture()
        TOPICS["vehicle_odometry"]["position_variance[2]"][100] = 1e8
        TOPICS["vehicle_local_position"]["epv"][100] = 10000.
        CHECKS, VALUES, _ = assess_gnss_recovery(FLIGHT, LOG)
        SELF.assertTrue(CHECKS["odometry_position_uncertainty_matches_local"])
        SELF.assertEqual(VALUES["max_valid_epv"], 10000.)

    def test_active_flags_do_not_substitute_for_applied_gnss_corrections(SELF):
        for STAGE, GROUP, BEFORE, AFTER in (("baseline", "position", 40, 20), ("recovery", "position", 80, 60),
                                           ("recovery", "velocity", 81, 61), ("outage", "position", 41, 42)):
            with SELF.subTest(STAGE=STAGE, GROUP=GROUP):
                FLIGHT, LOG, _ = recovery_fixture()
                STATUS = FLIGHT["status_stages"][STAGE]["after"]
                STATUS["output"] = STATUS["output"].replace(f"corrected={BEFORE} ", f"corrected={AFTER} ")
                CHECKS, _, _ = assess_gnss_recovery(FLIGHT, LOG)
                SELF.assertFalse(CHECKS[f"gnss_{GROUP}_corrections_{STAGE}"])

    def test_stale_or_missing_correction_snapshots_cannot_qualify_recovery(SELF):
        for FAULT in ("stale", "missing", "restart", "ambiguous"):
            with SELF.subTest(FAULT=FAULT):
                FLIGHT, LOG, _ = recovery_fixture()
                STAGES = FLIGHT["status_stages"]
                AFTER = STAGES["recovery"]["after"]
                if FAULT == "stale":
                    STAGES["recovery"]["before"] = STAGES["baseline"]["before"]
                elif FAULT == "restart":
                    AFTER["output"] = AFTER["output"].replace("session=1000", "session=2000")
                elif FAULT == "ambiguous":
                    AFTER["output"] += "\nGNSS velocity: corrected=91"
                else:
                    del FLIGHT["status_stages"]
                with SELF.assertRaises((ValueError, KeyError)):
                    assess_gnss_recovery(FLIGHT, LOG)

    def test_report_identifies_scenario_flight_and_scorer(SELF):
        FLIGHT, LOG, _ = recovery_fixture()
        with tempfile.TemporaryDirectory() as TEMP, patch("analyze.ULog", return_value=LOG), \
                patch("analyze.plot_gnss_recovery"), patch("builtins.print"):
            ROOT = Path(TEMP)
            LOG_BYTES = b"fixture log"
            (ROOT / "flight.ulg").write_bytes(LOG_BYTES)
            FLIGHT.update(scenario="gnss-recovery", ulogs=["flight.ulg"],
                          ulog_sha256={"flight.ulg": hashlib.sha256(LOG_BYTES).hexdigest()})
            for ID in ("S-01", "S-02"):
                RECORD = {"scenario_id": ID, "test_files": {"analyze.py": "0" * 64}}
                PROVENANCE = json.dumps(RECORD).encode()
                (ROOT / "provenance.json").write_bytes(PROVENANCE)
                FLIGHT.update(scenario_id=ID, provenance_sha256=hashlib.sha256(PROVENANCE).hexdigest())
                (ROOT / "flight.json").write_text(json.dumps(FLIGHT))
                if ID == "S-01":
                    with SELF.assertRaisesRegex(ValueError, "S-02"):
                        analyze_gnss_recovery(ROOT)
            SELF.assertTrue(analyze_gnss_recovery(ROOT))
            REPORT = json.loads((ROOT / "analysis.json").read_text())
            SELF.assertEqual(REPORT["flight_sha256"], hashlib.sha256((ROOT / "flight.json").read_bytes()).hexdigest())
            SELF.assertEqual(REPORT["provenance_sha256"], FLIGHT["provenance_sha256"])
            SELF.assertEqual(REPORT["recorded_analyzer_sha256"], "0" * 64)
            SELF.assertNotEqual(REPORT["recorded_analyzer_sha256"], REPORT["analyzer_sha256"])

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


def staged_fixture():
    """Declared capability transitions; not recorded estimator output."""
    T = np.arange(100000, 72_000_001, 100000, dtype=np.int64)

    def series(**FIELDS):
        RESULT = dict(timestamp=T.copy(), timestamp_sample=T.copy())
        RESULT.update({K: np.full(len(T), V) if np.isscalar(V) else V.copy() for K, V in FIELDS.items()})
        return RESULT

    NAV = (T >= 30_000_000) & (T < 63_000_000)
    HEIGHT = (T >= 12_000_000) & (T < 63_000_000)
    LOCAL = series(xy_valid=NAV, v_xy_valid=NAV, z_valid=HEIGHT, v_z_valid=HEIGHT,
                   heading_good_for_control=NAV, xy_global=T >= 30_000_000, z_global=T >= 30_000_000,
                   ref_timestamp=np.where(T >= 30_000_000, 30_000_000, 0), ref_lat=0., ref_lon=0., ref_alt=0.,
                   x=0., y=0., z=0., vx=0., vy=0., vz=0.)
    Q = series(**{f"q[{I}]": float(I == 0) for I in range(4)})
    RESET = np.where(T >= 30_000_000, 4, 0)
    for K in ("heading_reset_counter", "xy_reset_counter", "z_reset_counter", "vxy_reset_counter", "vz_reset_counter"):
        LOCAL[K] = RESET.copy()
    Q["quat_reset_counter"] = RESET.copy()
    EST = series(filter_fault_flags=0)
    for K in ("reset_count_quat", "reset_count_pos_ne", "reset_count_pod_d", "reset_count_vel_ne", "reset_count_vel_d"):
        EST[K] = RESET.copy()
    ODOM = series()
    for G, AVAILABLE in (("position", NAV), ("velocity", NAV)):
        for I in range(3):
            VALID = AVAILABLE if G == "velocity" or I < 2 else HEIGHT
            ODOM[f"{G}[{I}]"] = np.where(VALID, 0., np.nan)
            ODOM[f"{G}_variance[{I}]"] = np.where(VALID, .1, np.nan)
            ODOM[f"orientation_variance[{I}]"] = np.full(len(T), .1)
    MODES = np.full(len(T), 15)
    MODES[(T >= 12_000_000) & (T < 19_000_000)] = 1
    MODES[(T >= 42_000_000) & (T <= 47_000_000)] = 2
    MODES[(T >= 48_000_000) & (T <= 53_000_000)] = 14
    TOPICS = {"vehicle_local_position": LOCAL, "vehicle_attitude": Q, "vehicle_odometry": ODOM,
              "vehicle_local_position_groundtruth": series(x=0., y=0., z=0., vx=0., vy=0., vz=0.,
                  xy_global=True, z_global=True, ref_timestamp=1, ref_lat=0., ref_lon=0., ref_alt=0.),
              "vehicle_attitude_groundtruth": copy.deepcopy(Q),
              "vehicle_imu": series(), "vehicle_angular_velocity": series(),
              "manual_control_setpoint": series(valid=True, pitch=np.where((T >= 8_000_000) & (T <= 10_000_000), .1, 0.)),
              "vehicle_rates_setpoint": series(roll=0., pitch=np.where((T >= 8_000_000) & (T <= 10_000_000), -.1, 0.), yaw=0.),
              "estimator_status_flags": series(cs_gnss_pos=NAV, cs_gnss_vel=NAV, cs_mag=NAV, cs_baro_hgt=HEIGHT),
              "estimator_status": EST, "vehicle_status": series(nav_state=MODES, arming_state=np.where((T >= 40_000_000) & (T < 56_000_000), 2, 1)),
              "failsafe_flags": series(attitude_invalid=False), "vehicle_control_mode": series(),
              "vehicle_land_detected": series(landed=(T < 40_000_000) | (T >= 56_000_000)),
              "health_report": dict(timestamp=np.array([1_000_000, 12_000_000, 30_000_000, 63_000_000]),
                  can_run_mode_flags=np.array([1 << 15, (1 << 15) | 2, (1 << 15) | 2 | 4 | (1 << 14), 1 << 15]),
                  can_arm_mode_flags=np.array([0, 0, (1 << 15) | 2 | 4 | (1 << 14), 0])),
              "vehicle_command": dict(timestamp=np.array([1_800_000, 39_000_000]), command=np.array([400, 400]),
                                      param1=np.array([1., 1.]), param2=np.array([0., 0.])),
              "vehicle_command_ack": dict(timestamp=np.array([1_900_000, 39_100_000]), command=np.array([400, 400]), result=np.array([1, 0]))}
    MARKS = {"tilt_arm_requested": 1_700_000}
    for NAME, BEGIN, END in (("tilt", 2, 7), ("manual_response", 8, 10), ("relative_height", 13, 18),
                              ("navigation_ready", 32, 37), ("position_mode", 42, 47), ("offboard_mode", 48, 53), ("withdrawn", 65, 70)):
        MARKS.update({f"{NAME}_start": BEGIN * 1_000_000, f"{NAME}_end": END * 1_000_000})
    for MODULE, TOPIC, BEGIN, END in (("sensor_baro_sim", "vehicle_air_data", 10_500_000, 57_500_000),
                                     ("sensor_mag_sim", "vehicle_magnetometer", 18_500_000, 57_200_000),
                                     ("sensor_gps_sim", "sensor_gps", 19_000_000, 57_000_000)):
        MARKS.update({f"{MODULE}_start_requested": BEGIN, f"{MODULE}_start_completed": BEGIN + 100000,
                      f"{MODULE}_stop_requested": END, f"{MODULE}_stop_completed": END + 100000})
        MASK = (T >= BEGIN + 100000) & (T <= END)
        TOPICS[TOPIC] = dict(timestamp=T[MASK], timestamp_sample=T[MASK])
    TOPICS["vehicle_gps_position"] = copy.deepcopy(TOPICS["sensor_gps"])
    LOG = SimpleNamespace(data_list=[SimpleNamespace(name=N, multi_id=0) for N in TOPICS], dropouts=[], changed_parameters=[],
                          initial_parameters=dict(COM_RC_IN_MODE=1, SYS_HAS_MAG=1, SYS_HAS_BARO=1,
                                                  SENS_EN_GPSSIM=0, SENS_EN_MAGSIM=0, SENS_EN_BAROSIM=0))
    LOG.get_dataset = lambda NAME, MULTI_ID=0: SimpleNamespace(data=TOPICS[NAME])
    return dict(result="flight_pass_pending_ulog_analysis", milestones_us=MARKS, tilt_arm_result=1), LOG, TOPICS


class StagedStartupTests(unittest.TestCase):
    def test_ground_partial_startup_then_normal_navigation(SELF):
        FLIGHT, LOG, _ = staged_fixture()
        CHECKS, _ = assess_staged_startup(FLIGHT, LOG)
        SELF.assertTrue(all(CHECKS.values()), [K for K, V in CHECKS.items() if not V])

    def test_capability_consumer_and_reset_negative_controls(SELF):
        for TOPIC, FIELD, BAD, EXPECTED in (
            ("vehicle_local_position", "xy_valid", True, "no_horizontal_navigation_tilt"),
            ("vehicle_local_position", "z_global", True, "relative_altitude_without_global_datum"),
            ("vehicle_local_position", "heading_good_for_control", True, "no_absolute_heading_tilt"),
            ("vehicle_command", "param2", 21196., "no_force_arming"),
            ("vehicle_command_ack", "result", 0, "missing_equipment_arm_rejected"),
            ("vehicle_status", "arming_state", 2, "remains_disarmed_tilt"),
            ("vehicle_status", "arming_state", 1, "armed_position_mode"),
            ("vehicle_status", "nav_state", 15, "actual_mode_position_mode"),
            ("health_report", "can_run_mode_flags", 0, "commander_eligibility_tilt"),
            ("health_report", "can_arm_mode_flags", 1 << 15, "missing_equipment_blocks_arming_tilt"),
            ("vehicle_rates_setpoint", "pitch", 0., "manual_stick_reaches_controller"),
            ("vehicle_rates_setpoint", "pitch", -.1, "manual_stick_reaches_controller"),
            ("manual_control_setpoint", "pitch", 0., "manual_stick_reaches_controller"),
            ("failsafe_flags", "attitude_invalid", True, "supported_attitude_remains_available"),
            ("estimator_status_flags", "cs_mag", True, "aiding_withdrawn"),
            ("vehicle_attitude", "quat_reset_counter", 0, "coherent_attitude_reset_navigation_ready"),
            ("vehicle_attitude", "q[0]", np.nan, "usable_attitude_finite_unit_quaternion"),
            ("vehicle_land_detected", "landed", True, "ground_or_airborne_position_mode"),
            ("vehicle_odometry", "velocity[2]", 0., "unavailable_odometry_explicitly_unknown_relative_height"),
            ("vehicle_odometry", "position[2]", np.nan, "available_odometry_finite_nonnegative_variances_relative_height"),
        ):
            with SELF.subTest(EXPECTED=EXPECTED):
                FLIGHT, LOG, TOPICS = staged_fixture()
                TOPICS[TOPIC][FIELD][:] = BAD
                CHECKS, _ = assess_staged_startup(FLIGHT, LOG)
                SELF.assertFalse(CHECKS[EXPECTED])

    def test_actual_sensor_presence_and_persistence_are_required(SELF):
        for TOPIC in ("sensor_gps", "vehicle_gps_position", "vehicle_magnetometer", "vehicle_air_data"):
            for FAULT in ("cold_absence", "attachment", "withdrawal"):
                with SELF.subTest(TOPIC=TOPIC, FAULT=FAULT):
                    FLIGHT, LOG, TOPICS = staged_fixture()
                    if FAULT == "attachment":
                        TOPICS[TOPIC] = {K: V[:2] for K, V in TOPICS[TOPIC].items()}
                    else:
                        TOPICS[TOPIC] = copy.deepcopy(TOPICS["vehicle_imu"])
                    CHECKS, _ = assess_staged_startup(FLIGHT, LOG)
                    SELF.assertFalse(CHECKS[f"{FAULT}_{TOPIC}"])

    def test_configuration_cannot_bypass_equipment_checks(SELF):
        FLIGHT, LOG, _ = staged_fixture()
        LOG.initial_parameters["SYS_HAS_MAG"] = 0
        CHECKS, _ = assess_staged_startup(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["declared_input_configuration"])
        LOG.initial_parameters["SYS_HAS_MAG"] = 1
        LOG.changed_parameters = [(5_000_000, "SYS_HAS_MAG", 0), (6_000_000, "SYS_HAS_MAG", 1)]
        CHECKS, _ = assess_staged_startup(FLIGHT, LOG)
        SELF.assertFalse(CHECKS["equipment_configuration_preserved"])

    def test_missing_gapped_and_truncated_evidence_fail(SELF):
        for FAULT in ("imu_gap", "missing_health", "no_tail", "short_stage", "truth_gap"):
            with SELF.subTest(FAULT=FAULT):
                FLIGHT, LOG, TOPICS = staged_fixture()
                if FAULT == "short_stage":
                    FLIGHT["milestones_us"]["tilt_end"] -= 1
                elif FAULT == "missing_health":
                    TOPICS["health_report"] = {K: V[1:] for K, V in TOPICS["health_report"].items()}
                else:
                    NAME = {"imu_gap": "vehicle_imu", "no_tail": "vehicle_local_position", "truth_gap": "vehicle_local_position_groundtruth"}[FAULT]
                    D = TOPICS[NAME]
                    MASK = D["timestamp"] < 69_000_000 if FAULT == "no_tail" else (D["timestamp"] < 35_000_000) | (D["timestamp"] > 37_000_000)
                    TOPICS[NAME] = {K: V[MASK] for K, V in D.items()}
                with SELF.assertRaises(ValueError):
                    assess_staged_startup(FLIGHT, LOG)

    def test_per_run_startup_only_disables_sensor_producers(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            ROOT = Path(TEMP)
            FILE = ROOT / "etc/init.d-posix/airframes/10040_sihsim_quadx"
            FILE.parent.mkdir(parents=True)
            ORIGINAL = "".join(f"param set-default SENS_EN_{N} 1\n" for N in ("GPSSIM", "MAGSIM", "BAROSIM"))
            FILE.write_text(ORIGINAL)
            SELF.assertEqual(scenarios.prepare_staged_startup(ROOT), (str(FILE.relative_to(ROOT)),))
            SELF.assertEqual(FILE.read_text(), ORIGINAL + "".join(f"\nparam set SENS_EN_{N} 0\n" for N in ("GPSSIM", "MAGSIM", "BAROSIM")))
            FILE.write_text("changed startup")
            with SELF.assertRaises(ValueError):
                scenarios.prepare_staged_startup(ROOT)
            scenarios.prepare_logging(ROOT)
            LINES = (ROOT / "etc/logging/logger_topics.txt").read_text().splitlines()
            SELF.assertTrue(all(L.split()[2] == "0" or L in ("sensor_baro 20 1", "sensor_baro 20 2") for L in LINES))
            SELF.assertNotIn("estimator_sensor_bias 0 0", LINES)
            scenarios.prepare_logging(ROOT, BIAS=True)
            SELF.assertIn("estimator_sensor_bias 0 0", (ROOT / "etc/logging/logger_topics.txt").read_text().splitlines())
            SELF.assertIn("sensor_baro 20 2", LINES)
            SELF.assertIn("vehicle_local_position 0 0", LINES)
            SELF.assertIn("vehicle_odometry 0 0", LINES)
            SELF.assertIn("health_report 20 0", LINES)


def magnetic_fixture(FIELD_CASE=False):
    FLIGHT, LOG, TOPICS = staged_fixture()
    FLIGHT['scenario'] = 'magnetic-disturbance' if FIELD_CASE else 'magnetic-recovery'
    T = TOPICS['vehicle_imu']['timestamp']
    LOCAL, STATUS, FLAGS = (TOPICS[N] for N in ('vehicle_local_position', 'vehicle_status', 'estimator_status_flags'))
    for K in ('xy_valid', 'v_xy_valid', 'z_valid', 'v_z_valid', 'heading_good_for_control', 'xy_global', 'z_global'):
        LOCAL[K][:] = True
    LOCAL['ref_timestamp'][:] = 1
    for K in ('heading_reset_counter', 'xy_reset_counter', 'z_reset_counter', 'vxy_reset_counter', 'vz_reset_counter'):
        LOCAL[K][:] = 4
    TOPICS['vehicle_attitude']['quat_reset_counter'][:] = 4
    TOPICS['estimator_status']['reset_count_quat'][:] = 4
    for K in ('cs_mag', 'cs_mag_hdg', 'cs_yaw_align', 'cs_mag_heading_consistent', 'cs_gnss_pos', 'cs_gnss_vel'):
        FLAGS[K] = np.ones(len(T), dtype=bool)
    FLAGS['cs_mag_3d'] = np.zeros(len(T), dtype=bool)
    FLAGS['cs_mag_field_disturbed'] = np.zeros(len(T), dtype=bool)
    STATUS['arming_state'][:] = 1
    STATUS['nav_state'][:] = 15
    TOPICS['vehicle_land_detected']['landed'][:] = True
    TOPICS['vehicle_rates_setpoint']['pitch'][:] = 0.
    TOPICS['manual_control_setpoint']['pitch'][:] = 0.
    FIELD = np.full(len(T), .3)
    MAG_PRESENT, GPS_PRESENT = np.ones(len(T), dtype=bool), np.ones(len(T), dtype=bool)
    if FIELD_CASE:
        STAGES = (('field_baseline', 2, 5), ('field_disturbed', 8, 11), ('field_recovery', 16, 19))
        BAD = (T >= 7_000_000) & (T < 13_000_000)
        FLAGS['cs_mag_field_disturbed'][BAD] = True
        FIELD[BAD] += 2.
    else:
        STAGES = (('aided_baseline', 2, 5), ('aided_outage', 8, 11), ('aided_recovery', 15, 18),
                  ('unaided_baseline', 32, 35), ('unaided_outage', 38, 41), ('unaided_recovery', 45, 48), ('manual_response', 49, 51))
        BAD = ((T >= 7_000_000) & (T < 13_000_000)) | ((T >= 37_000_000) & (T < 43_000_000))
        MAG_PRESENT[BAD] = False
        GPS_PRESENT[T >= 22_000_000] = False
        for K in ('cs_gnss_pos', 'cs_gnss_vel'):
            FLAGS[K][T >= 30_000_000] = False
        FLAGS['cs_yaw_align'][(T >= 37_000_000) & (T < 43_000_000)] = False
        FLAGS['cs_mag'][BAD] = False
        for D, K in ((LOCAL, 'heading_reset_counter'), (TOPICS['vehicle_attitude'], 'quat_reset_counter'), (TOPICS['estimator_status'], 'reset_count_quat')):
            D[K][T >= 43_000_000] = 5
        STATUS['arming_state'][T < 20_000_000] = 2
        STATUS['nav_state'][T < 20_000_000] = 14
        TOPICS['vehicle_land_detected']['landed'][T < 20_000_000] = False
        MANUAL = (T >= 49_000_000) & (T <= 51_000_000)
        TOPICS['vehicle_rates_setpoint']['pitch'][MANUAL] = -.1
        TOPICS['manual_control_setpoint']['pitch'][MANUAL] = .1
    FLAGS['cs_mag_hdg'][BAD] = False
    LOCAL['heading_good_for_control'][BAD] = False
    TOPICS['vehicle_air_data'] = dict(timestamp=T.copy(), timestamp_sample=T.copy())
    for N, PRESENT in (('sensor_gps', GPS_PRESENT), ('vehicle_gps_position', GPS_PRESENT), ('sensor_mag', MAG_PRESENT), ('vehicle_magnetometer', MAG_PRESENT)):
        TOPICS[N] = dict(timestamp=T[PRESENT], timestamp_sample=T[PRESENT])
    for I in range(3):
        TOPICS['vehicle_magnetometer'][f'magnetometer_ga[{I}]'] = FIELD[MAG_PRESENT] if I == 0 else np.zeros(sum(MAG_PRESENT))
    FLIGHT['milestones_us'], FLIGHT['status_stages'] = {}, {}
    for NAME, BEGIN, END in STAGES:
        FLIGHT['milestones_us'].update({f'{NAME}_start': BEGIN * 1_000_000, f'{NAME}_end': END * 1_000_000})
        if NAME != 'manual_response':
            GOOD = not NAME.endswith('outage') and NAME != 'field_disturbed'
            FLIGHT['status_stages'][NAME] = {'before': dict(returncode=0, output='mag=100'),
                                            'after': dict(returncode=0, output=f'mag={101 if GOOD else 100}')}
    LOG.data_list = [SimpleNamespace(name=N, multi_id=0) for N in TOPICS]
    return FLIGHT, LOG, TOPICS


class MagneticSequenceTests(unittest.TestCase):
    def test_aided_unaided_and_field_contracts(SELF):
        for FIELD in (False, True):
            F, L, _ = magnetic_fixture(FIELD)
            CHECKS, _ = assess_magnetic_sequence(F, L)
            SELF.assertTrue(all(CHECKS.values()), [K for K, V in CHECKS.items() if not V])

    def test_failed_injection_and_false_fusion_cannot_pass(SELF):
        for FIELD in (False, True):
            F, L, T = magnetic_fixture(FIELD)
            PHASE = 'field_disturbed' if FIELD else 'aided_outage'
            F['status_stages'][PHASE]['after']['output'] = 'mag=101'
            CHECKS, _ = assess_magnetic_sequence(F, L)
            SELF.assertFalse(CHECKS[f'{PHASE}_actual_correction_progress'])
            F, L, T = magnetic_fixture(FIELD)
            if FIELD:
                T['vehicle_magnetometer']['magnetometer_ga[0]'][:] = .3
                EXPECTED = 'field_disturbed_measured_field'
            else:
                T['sensor_mag'] = copy.deepcopy(T['vehicle_imu'])
                EXPECTED = 'aided_outage_sensor_mag_delivery'
            CHECKS, _ = assess_magnetic_sequence(F, L)
            SELF.assertFalse(CHECKS[EXPECTED])

    def test_reset_alignment_and_actual_flight_negative_controls(SELF):
        for TOPIC, KEY, VALUE, EXPECTED in (
            ('estimator_status_flags', 'cs_yaw_align', True, 'unaided_outage_cs_yaw_align'),
            ('vehicle_attitude', 'quat_reset_counter', 4, 'unaided_recovery_notifies_one_reset'),
            ('vehicle_status', 'arming_state', 1, 'aided_outage_actual_flight_state'),
            ('vehicle_status', 'nav_state', 1, 'aided_outage_actual_controller_mode'),
            ('vehicle_rates_setpoint', 'pitch', 0., 'real_manual_controller_response'),
        ):
            F, L, T = magnetic_fixture()
            T[TOPIC][KEY][:] = VALUE
            CHECKS, _ = assess_magnetic_sequence(F, L)
            SELF.assertFalse(CHECKS[EXPECTED])

    def test_sensor_sequence_rejects_stale_evidence(SELF):
        F, L, T = magnetic_fixture()
        T['vehicle_imu']['timestamp_sample'][:] = 1
        with SELF.assertRaisesRegex(ValueError, 'sequence evidence'):
            assess_magnetic_sequence(F, L)
        F, L, _ = magnetic_fixture()
        F['milestones_us']['aided_outage_end'] = F['milestones_us']['aided_outage_start'] + 1
        with SELF.assertRaisesRegex(ValueError, 'sequence phase'):
            assess_magnetic_sequence(F, L)

    def test_missing_phase_and_unbound_diagnostics_fail(SELF):
        F, L, _ = magnetic_fixture()
        del F['milestones_us']['unaided_outage_end']
        with SELF.assertRaises(KeyError):
            assess_magnetic_sequence(F, L)
        F, L, _ = magnetic_fixture(True)
        F['status_stages']['field_disturbed']['before']['returncode'] = 1
        with SELF.assertRaises(ValueError):
            assess_magnetic_sequence(F, L)



def height_fixture(DISTURBED=False):
    F, L, T = magnetic_fixture(True)
    F["scenario"] = "height-disturbance" if DISTURBED else "height-recovery"
    TIME = T["vehicle_imu"]["timestamp"]
    COUNT = len(TIME)
    LOCAL, FLAGS, ODOM = (T[N] for N in ("vehicle_local_position", "estimator_status_flags", "vehicle_odometry"))
    NAMES = (("pressure_baseline", "pressure_disturbed", "pressure_recovery") if DISTURBED else
             ("height_baseline", "gnss_height_only", "height_restored", "baro_height_only", "no_height", "baro_height_return", "all_height_return"))
    GLOBAL = dict(timestamp=TIME.copy(), timestamp_sample=TIME.copy(), alt_valid=np.ones(COUNT, dtype=bool),
                  alt_reset_counter=np.full(COUNT, 4), delta_alt=np.full(COUNT, -.5))
    T["vehicle_global_position"] = GLOBAL
    LOCAL["delta_z"] = np.full(COUNT, .5)
    LOCAL["z_reset_counter"][:] = 4
    T["estimator_status"]["reset_count_pod_d"][:] = 4
    F["milestones_us"], F["status_stages"] = {}, {}
    for K in ("cs_baro_hgt", "cs_gps_hgt"):
        FLAGS[K] = np.ones(COUNT, dtype=bool)
    FLAGS["cs_baro_fault"] = np.zeros(COUNT, dtype=bool)
    BARO_PRESENT, GPS_PRESENT = np.ones(COUNT, dtype=bool), np.ones(COUNT, dtype=bool)
    ALT = np.full(COUNT, 500.)
    for I, NAME in enumerate(NAMES):
        BEGIN, END = (2 + I * 6) * 1_000_000, (5 + I * 6) * 1_000_000
        F["milestones_us"].update({f"{NAME}_start": BEGIN, f"{NAME}_end": END})
        MASK = (TIME >= BEGIN - 500000) & (TIME <= END + 500000)
        BARO = NAME not in ("gnss_height_only", "no_height")
        GPS = NAME not in ("baro_height_only", "no_height", "baro_height_return")
        BARO_PRESENT[MASK], GPS_PRESENT[MASK] = BARO, GPS
        FLAGS["cs_baro_hgt"][MASK], FLAGS["cs_gps_hgt"][MASK] = BARO, GPS
        LOCAL["z_valid"][MASK] = GLOBAL["alt_valid"][MASK] = BARO or GPS
        REF = 1 if GPS else 0 if BARO else 2
        BAD = NAME == "pressure_disturbed"
        if BAD:
            ALT[MASK] -= 250.
        for GROUP in ("position", "velocity"):
            for AXIS, AVAILABLE in enumerate((GPS, GPS, BARO or GPS)):
                for KEY in (f"{GROUP}[{AXIS}]", f"{GROUP}_variance[{AXIS}]"):
                    ODOM[KEY][MASK] = .1 if AVAILABLE else np.nan
        if NAME == "all_height_return":
            for D, K in ((LOCAL, "z_reset_counter"), (GLOBAL, "alt_reset_counter"), (T["estimator_status"], "reset_count_pod_d")):
                D[K][MASK] = 5
        F["status_stages"][NAME] = {}
        for WHEN, INCREMENT in (("before", 0), ("after", 1)):
            TEXT = (f"initialized=1 baro={100 + INCREMENT * (BARO and not BAD)}\nheight: ref={REF}\n"
                    f"GNSS height: corrected={100 + INCREMENT * GPS}\nbarometer: rejected={INCREMENT * BAD}")
            F["status_stages"][NAME][WHEN] = dict(returncode=0, output=TEXT)
    for N, PRESENT in (("sensor_baro", BARO_PRESENT), ("vehicle_air_data", BARO_PRESENT), ("sensor_gps", GPS_PRESENT), ("vehicle_gps_position", GPS_PRESENT)):
        T[N] = dict(timestamp=TIME[PRESENT], timestamp_sample=TIME[PRESENT])
    T["vehicle_air_data"]["baro_alt_meter"] = ALT[BARO_PRESENT]
    L.data_list = [SimpleNamespace(name=N, multi_id=0) for N in T]
    return F, L, T


class HeightSequenceTests(unittest.TestCase):
    def test_height_recovery_keeps_gps_running_past_the_scored_endpoint(SELF):
        FLIGHT = Mock()
        FLIGHT.cli.return_value = {"returncode": 0}
        TIMES = {}

        def mark(_RESULT, NAME):
            TIMES[NAME] = sum(round(C.args[0] * 1e6) for C in FLIGHT.observe.call_args_list)

        FLIGHT.mark.side_effect = mark
        with patch.object(scenarios, "await_startup"):
            scenarios.height_recovery(FLIGHT, {}, {})
        SELF.assertGreaterEqual(TIMES["sensor_gps_sim_stop_requested"] - TIMES["height_restored_end"], 500000)

    def test_height_recovery_rejects_gps_ending_before_the_last_sample(SELF):
        F, L, T = height_fixture()
        END = F["milestones_us"]["height_restored_end"]
        for NAME in ("sensor_gps", "vehicle_gps_position"):
            CLOCK = T[NAME]["timestamp_sample"]
            KEEP = (CLOCK < END) | (CLOCK > END + 500000)
            T[NAME] = {K: V[KEEP] for K, V in T[NAME].items()}
        CHECKS, _ = assess_height_sequence(F, L)
        for NAME in ("sensor_gps", "vehicle_gps_position"):
            SELF.assertFalse(CHECKS[f"height_restored_{NAME}_delivery"])

    def test_height_source_and_disturbance_contracts(SELF):
        for BAD in (False, True):
            F, L, _ = height_fixture(BAD)
            CHECKS, _ = assess_height_sequence(F, L)
            SELF.assertTrue(all(CHECKS.values()), [K for K, V in CHECKS.items() if not V])

    def test_wrong_availability_reset_and_reference_fail(SELF):
        for TOPIC, KEY, VALUE, EXPECTED in (
            ("vehicle_local_position", "z_valid", True, "no_height_vertical_usability"),
            ("vehicle_global_position", "alt_reset_counter", 4, "all_height_return_coherent_height_reset"),
            ("vehicle_global_position", "delta_alt", .5, "height_baseline_coherent_height_reset"),
            ("vehicle_odometry", "velocity[0]", 0., "no_height_unavailable_odometry_explicitly_unknown"),
        ):
            F, L, T = height_fixture()
            T[TOPIC][KEY][:] = VALUE
            SELF.assertFalse(assess_height_sequence(F, L)[0][EXPECTED])
        F, L, _ = height_fixture()
        F["status_stages"]["baro_height_only"]["after"]["output"] = F["status_stages"]["baro_height_only"]["after"]["output"].replace("ref=0", "ref=1")
        SELF.assertFalse(assess_height_sequence(F, L)[0]["baro_height_only_reference"])

    def test_ineffective_pressure_injection_and_false_progress_fail(SELF):
        F, L, T = height_fixture(True)
        T["vehicle_air_data"]["baro_alt_meter"][:] = 500.
        SELF.assertFalse(assess_height_sequence(F, L)[0]["pressure_disturbed_measured_altitude_change"])
        F, L, _ = height_fixture(True)
        F["status_stages"]["pressure_disturbed"]["after"]["output"] = "initialized=1 baro=101\nheight: ref=1\nGNSS height: corrected=101\nbarometer: rejected=0"
        CHECKS, _ = assess_height_sequence(F, L)
        SELF.assertFalse(CHECKS["pressure_disturbed_baro_correction_progress"])
        SELF.assertFalse(CHECKS["pressure_rejected_by_fusion"])

    def test_missing_raw_source_and_stale_input_fail(SELF):
        F, L, T = height_fixture()
        T["sensor_baro"] = copy.deepcopy(T["vehicle_imu"])
        SELF.assertFalse(assess_height_sequence(F, L)[0]["no_height_sensor_baro_delivery"])
        T["vehicle_imu"]["timestamp_sample"][:] = 1
        with SELF.assertRaises(ValueError):
            assess_height_sequence(F, L)


def imu_fixture(LATCHED=False):
    F, L, T = height_fixture(True)
    F["scenario"] = "imu-history-fault" if LATCHED else "imu-timeout"
    TIME = T["vehicle_imu"]["timestamp"]
    NAMES = [("imu_baseline", 2, 5), ("imu_missing", 8, 11)]
    if LATCHED:
        NAMES.append(("imu_latched", 14, 17))
    NAMES.append(("imu_recovered", 23, 26))
    F["milestones_us"], F["status_stages"] = {"formal_eskf_start_requested": 21_000_000}, {}
    for NAME, BEGIN, END in NAMES:
        F["milestones_us"].update({f"{NAME}_start": BEGIN * 1_000_000, f"{NAME}_end": END * 1_000_000})
        BAD = NAME in ("imu_missing", "imu_latched")
        SESSION = 22_000_000 if NAME == "imu_recovered" else 100000
        F["status_stages"][NAME] = {}
        for WHEN, INCREMENT in (("before", 0), ("after", int(not BAD))):
            TEXT = (f"initialized=1 fault={int(NAME == 'imu_latched')} predictions={100 + INCREMENT} gps={100 + INCREMENT} "
                    f"mag={100 + INCREMENT} baro={100 + INCREMENT}\nsession={SESSION} failing_operation={int(NAME == 'imu_latched')}; GNSS evaluated=1")
            F["status_stages"][NAME][WHEN] = dict(returncode=0, output=TEXT)
    F["stopped_status"] = dict(returncode=1, output="not running")
    BAD = (TIME >= 6_000_000) & (TIME < 22_000_000)
    T["failsafe_flags"]["attitude_invalid"][BAD] = True
    T["estimator_status"]["filter_fault_flags"][:] = 0
    T["estimator_status"]["solution_status_flags"] = np.full(len(TIME), 0x3f)
    T["estimator_status"]["solution_status_flags"][BAD] = 0
    T["estimator_status"]["timestamp_sample"][BAD] = 6_000_000
    for N in ("sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro", "sensor_gps", "vehicle_imu"):
        PRESENT = ~((TIME >= 6_000_000) & (TIME < (12_000_000 if LATCHED else 20_000_000))) if N == "vehicle_imu" else np.ones(len(TIME), dtype=bool)
        T[N] = dict(timestamp=TIME[PRESENT], timestamp_sample=TIME[PRESENT])
    for N in ("vehicle_attitude", "vehicle_local_position", "vehicle_global_position", "vehicle_odometry"):
        T[N] = {K: V[~BAD] for K, V in T[N].items()}
    L.data_list = [SimpleNamespace(name=N, multi_id=0) for N in T]
    return F, L, T


class ImuSequenceTests(unittest.TestCase):
    def test_timeout_and_history_latch_contracts(SELF):
        for LATCH in (False, True):
            F, L, _ = imu_fixture(LATCH)
            CHECKS, _ = assess_imu_sequence(F, L)
            SELF.assertTrue(all(CHECKS.values()), [K for K, V in CHECKS.items() if not V])

    def test_false_clock_refresh_and_prediction_fail(SELF):
        F, L, T = imu_fixture()
        # Refreshed publication time must fail even if the sample epoch is old.
        D = T["vehicle_attitude"]
        for K in D:
            D[K] = np.append(D[K], 9_000_000 if K == "timestamp" else D[K][0])
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_missing_no_new_vehicle_attitude"])
        F, L, T = imu_fixture()
        F["status_stages"]["imu_missing"]["after"]["output"] = F["status_stages"]["imu_missing"]["after"]["output"].replace("predictions=100", "predictions=101")
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_missing_no_predictions_progress"])

    def test_ineffective_loss_and_automatic_fault_recovery_fail(SELF):
        F, L, T = imu_fixture(True)
        T["vehicle_imu"] = copy.deepcopy(T["sensor_gyro"])
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_missing_selected_imu_delivery"])
        F["status_stages"]["imu_latched"]["after"]["output"] = F["status_stages"]["imu_latched"]["after"]["output"].replace("fault=1", "fault=0")
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_latched_latched_state"])
        T["estimator_status"]["solution_status_flags"][:] = 0x3f
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_latched_solution_unavailable"])
        T["failsafe_flags"]["attitude_invalid"][:] = False
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["imu_latched_commander_rejects_attitude"])

    def test_stale_status_or_missing_restart_fail(SELF):
        F, L, T = imu_fixture(True)
        F["stopped_status"]["returncode"] = 0
        SELF.assertFalse(assess_imu_sequence(F, L)[0]["module_stopped_before_restart"])
        F, L, T = imu_fixture(True)
        T["estimator_status"]["timestamp"][:] = 1
        with SELF.assertRaisesRegex(ValueError, "failure-status"):
            assess_imu_sequence(F, L)

    def test_fault_clock_and_logger_are_independent_of_selected_imu(SELF):
        RUN = object.__new__(Flight)
        RUN.clock_message = "SYSTEM_TIME"
        RUN.messages = {"SYSTEM_TIME": (10., SimpleNamespace(time_boot_ms=2000)),
                        "LOCAL_POSITION_NED": (0., SimpleNamespace(time_boot_ms=1))}
        with patch("run.time.monotonic", return_value=10.1):
            SELF.assertEqual(RUN.simulation_time_us(), 2_000_000)
        with patch("run.time.monotonic", return_value=12.):
            with SELF.assertRaisesRegex(RuntimeError, "SYSTEM_TIME"):
                RUN.simulation_time_us()
        with tempfile.TemporaryDirectory() as TEMP:
            ROOT = Path(TEMP)
            FILE = ROOT / "etc/init.d-posix/rcS"
            FILE.parent.mkdir(parents=True)
            FILE.write_text('before\nset LOGGER_ARGS "-p vehicle_imu"\nafter\n')
            SELF.assertEqual(scenarios.prepare_imu_failure(ROOT), ("etc/init.d-posix/rcS",))
            SELF.assertEqual(FILE.read_text(), 'before\nset LOGGER_ARGS "-p sensor_gyro"\nafter\n')
            with SELF.assertRaises(ValueError):
                scenarios.prepare_imu_failure(ROOT)


if __name__ == "__main__":
    unittest.main(verbosity=2)
