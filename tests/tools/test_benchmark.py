"""Negative controls for the independent benchmark evaluator."""

import hashlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmark"))

import admission
import baseline
import envelope
import nees
import nis
import producer
import service
import turns
import numpy as np
from monte_carlo import TRIALS, noisy_inputs, plan, position_error, trial_input
from score import (
    aligned_output, attitude_errors, availability, check_peaks, corrections,
    navigation_service, outage, statistics, valid_peaks,
)
from trajectory import AXES, GAPS, HZ, MOTIONS, ORIGIN, START_US, inputs, motion, ned_axes


class AdmissionTests(unittest.TestCase):
    @staticmethod
    def pin(NAME):
        return hashlib.sha256(NAME.encode()).hexdigest()

    def record(SELF, NAME="trial", SPLIT="validation"):
        def evidence(KEYS):
            return {K: SELF.pin(NAME + K) for K in KEYS}

        return {
            "id": NAME, "revision": "v1", "family": NAME, "split": SPLIT, "exposed": SPLIT != "validation",
            "inputs": {"imu": [SELF.pin(NAME + "raw"), SELF.pin(NAME + "filtered")]},
            "evidence": evidence(("rights", "profile", "calibration", "timing", "frames", "diversity")),
            "claims": {
                C: {"reference": [SELF.pin(NAME + "truth")],
                    "evidence": evidence(("independence", "mask", "uncertainty", "criteria"))}
                for C in ("tilt", "heading")
            },
        }

    def test_frozen_metadata_cannot_be_silently_replaced(SELF):
        DATA = json.dumps([SELF.record()]).encode()
        PIN = hashlib.sha256(DATA).hexdigest()
        SELF.assertFalse(admission.inventory(DATA)["pinned"])
        SELF.assertEqual(admission.inventory(DATA, PIN),
                         {"sha256": PIN, "pinned": True, "gaps_by_recording": {"trial": {}}})
        with SELF.assertRaisesRegex(ValueError, "frozen digest"):
            admission.inventory(DATA + b" ", PIN)
        with SELF.assertRaisesRegex(ValueError, "Duplicate field"):
            admission.inventory(b'[{"split":"validation","split":"development"}]')

    def test_no_promotion_by_renaming_or_deriving_a_signal(SELF):
        VISIBLE = SELF.record("flight", "development")
        for KIND in ("sibling", "derived", "scoring", "truth_as_input"):
            HIDDEN = SELF.record()
            if KIND == "sibling":
                HIDDEN["family"] = VISIBLE["family"]
            elif KIND == "derived":
                HIDDEN["inputs"]["imu"].append(VISIBLE["inputs"]["imu"][0])
            elif KIND == "scoring":
                HIDDEN["claims"]["tilt"]["reference"] = VISIBLE["inputs"]["imu"]
            else:
                HIDDEN["inputs"]["pose"] = VISIBLE["claims"]["heading"]["reference"]
            with SELF.subTest(case=KIND), SELF.assertRaisesRegex(ValueError, "crosses splits"):
                admission.inspect_manifest([VISIBLE, HIDDEN])
        VISIBLE["split"] = "validation"
        with SELF.assertRaisesRegex(ValueError, "Exposed validation"):
            admission.inspect_manifest([VISIBLE])

    def test_reference_and_evidence_gaps_have_distinct_scope(SELF):
        R = SELF.record()
        TILT, HEADING = R["claims"]["tilt"], R["claims"]["heading"]
        HEADING["reference"].append(R["inputs"]["imu"][0])
        HEADING["evidence"]["uncertainty"] = None
        SELF.assertEqual(admission.inspect_manifest([R])["trial"],
                         {"heading": ["uncertainty", "shared input/reference lineage"]})
        R["evidence"]["timing"] = None
        TILT["reference"] = None
        SELF.assertEqual(admission.inspect_manifest([R])["trial"],
                         {"tilt": ["timing", "reference"],
                          "heading": ["timing", "uncertainty", "shared input/reference lineage"]})

    def test_incomplete_declarations_are_invalid(SELF):
        for KEY, VALUE in (("inputs", {}), ("inputs", {"imu": ["unknown"]}), ("claims", {}),
                           ("evidence", {}), ("exposed", 0), ("family", " ")):
            with SELF.subTest(key=KEY), SELF.assertRaises(ValueError):
                admission.inspect_manifest([{**SELF.record(), KEY: VALUE}])
        with SELF.assertRaisesRegex(ValueError, "Duplicate recording"):
            admission.inspect_manifest([SELF.record(), SELF.record()])

    def test_uncertainty_at_strict_and_inclusive_limits(SELF):
        for ERROR, BOUND, INCLUSIVE, STRICT in (
            (0.75, 0.25, "pass", "inconclusive"), (1.25, 0.25, "inconclusive", "fail"),
            (1.0, 0, "pass", "fail"), (1.0, 2**-55, "inconclusive", "inconclusive"),
            (1.5, 0.25, "fail", "fail"), (0.25, 0.5, "pass", "pass"),
        ):
            SELF.assertEqual(admission.peak_decision(ERROR, BOUND, 1, INCLUSIVE=True), INCLUSIVE)
            SELF.assertEqual(admission.peak_decision(ERROR, BOUND, 1, INCLUSIVE=False), STRICT)
        for INDEX in range(3):
            ARGS = [1, 0, 1]
            ARGS[INDEX] = None
            SELF.assertEqual(admission.peak_decision(*ARGS, INCLUSIVE=True), "inconclusive")
            for BAD in (-1, float("inf"), float("nan")):
                ARGS[INDEX] = BAD
                with SELF.assertRaises(ValueError):
                    admission.peak_decision(*ARGS, INCLUSIVE=True)


class ProducerTests(unittest.TestCase):
    @staticmethod
    def endpoint(TIME, ANGLE=4000, VELOCITY=4000, LATENCY=0):
        return dict(sample_us=TIME, arrival_us=TIME + LATENCY, angle_us=ANGLE, velocity_us=VELOCITY)

    def test_reference_support_preserves_invalid_rows_and_limits(SELF):
        START = 10**18
        ROWS = [(START + T, T != 4) for T in (2, 4, 6, 8, 11)]
        EPOCHS = (START + T for T in range(1, 13))
        SELF.assertEqual(producer.reference_support(EPOCHS, ROWS, 2), [
            "outside", "exact", "masked", "masked", "masked", "exact",
            "bracketed", "exact", "gap", "gap", "exact", "outside",
        ])
        SELF.assertEqual(producer.reference_support([2, 3], [], 0), ["outside", "outside"])
        SELF.assertEqual(producer.reference_support([2, 3], [(2, True), (4, True)], 0), ["exact", "gap"])

    def test_reference_support_rejects_ambiguous_clocks_and_masks(SELF):
        for EPOCHS, ROWS, SPAN in (
            ([], [], 0), ([1, 1], [], 0), ([2, 1], [], 0), ([1.5], [], 0),
            ([1], [(3, True), (3, True)], 1), ([1], [(3, True), (2, False)], 1),
            ([1], [(1, None)], 0), ([1], [(1, 1)], 0), ([1], [], -1),
        ):
            with SELF.subTest(EPOCHS=EPOCHS, ROWS=ROWS, SPAN=SPAN), SELF.assertRaises(ValueError):
                producer.reference_support(EPOCHS, ROWS, SPAN)

    def test_endpoint_spacing_does_not_define_either_period(SELF):
        FIRST = SELF.endpoint(100000)
        for DT, ANGLE, VELOCITY, EXPECTED in (
            (3799, 3800, 4000, "rejected"), (3800, 4000, 4200, "direct"), (3800, 4001, 3800, "rejected"),
            (4000, 3800, 4201, "rejected"), (4200, 4000, 3800, "direct"), (4201, 4000, 4200, "held"),
            (50000, 4200, 4000, "held"), (50001, 4200, 4000, "rejected"),
        ):
            REPORT = producer.imu_timing([FIRST, SELF.endpoint(100000 + DT, ANGLE, VELOCITY)], 250)
            SELF.assertEqual(REPORT["intervals"][EXPECTED], 1)
            SELF.assertEqual(REPORT["held_us"], DT - ANGLE if EXPECTED == "held" else 0)
        for RATE, PERIOD in ((250, 4000), (400, 2500), (500, 2000)):
            for AGE in (-1, 100000, 100001):
                ROWS = [SELF.endpoint(1, PERIOD, PERIOD), SELF.endpoint(1 + PERIOD, PERIOD, PERIOD, AGE)]
                REPORT = producer.imu_timing(ROWS, RATE)
                SELF.assertEqual(REPORT["longest_direct_us"], PERIOD if AGE == 100000 else 0)

    def test_admissible_holds_can_exceed_the_retained_lag(SELF):
        for LAST, OUTSIDE in ((300000, 0), (300001, 1)):
            TIMES = [4000 * I for I in range(52)] + [252000, LAST]
            ROWS = [SELF.endpoint(T + 1) for T in TIMES]
            REPORT = producer.imu_timing(ROWS, 250)
            SELF.assertEqual(REPORT["intervals"]["held"], 2)
            SELF.assertEqual(REPORT["windows"], 1)
            SELF.assertEqual(REPORT["outside_lag"], OUTSIDE)

    def test_unknowns_and_bad_rows_break_contiguous_evidence(SELF):
        ROWS = [SELF.endpoint(1 + I * 4000) for I in range(7)]
        del ROWS[2]["velocity_us"]
        ROWS[5]["angle_us"] = 0
        REPORT = producer.imu_timing(ROWS, 250)
        SELF.assertEqual(REPORT["intervals"], dict(direct=2, held=0, incomplete=2, rejected=2))
        SELF.assertEqual(REPORT["elapsed_us"], 24000)
        SELF.assertEqual(REPORT["longest_direct_us"], 4000)
        with SELF.assertRaisesRegex(ValueError, "Arrival"):
            producer.imu_timing([SELF.endpoint(1, LATENCY=5000), SELF.endpoint(4001)], 250)
        for LAST in (1, 1000.5, 2**64, 0, True):
            with SELF.assertRaises(ValueError):
                producer.imu_timing([SELF.endpoint(1), SELF.endpoint(LAST)], 250)

    def test_csv_preserves_missing_periods(SELF):
        with tempfile.TemporaryDirectory() as D:
            FILE = Path(D) / "imu.csv"
            FILE.write_text("sample_us,arrival_us\n1,2\n4001,4010\n")
            REPORT = producer.screen(FILE, 250)
            SELF.assertEqual(REPORT["incomplete_us"], 4000)
            SELF.assertEqual(REPORT["missing"]["angle_us"], 2)
            SELF.assertEqual(REPORT["sha256"], baseline.digest(FILE))
            for CONTENT in ("arrival_us\n1\n", "sample_us,sample_us\n1,2\n", "sample_us\n1\n2,3\n"):
                FILE.write_text(CONTENT)
                with SELF.assertRaises(ValueError):
                    producer.screen(FILE, 250)

    def test_alignment_uses_frozen_center_not_receipt_age(SELF):
        for AGE in (0, 99999):
            RESULT = producer.observation_time(100000, 140000, 10000, 4001, 88000, 88000 + AGE)
            SELF.assertEqual(RESULT, dict(delivery_us=40000, selection_age_us=AGE, alignment_us=AGE - 2000))
        for ARRIVAL, SELECTED, FUSION in ((90000, 88000, 90000), (140000, 88001, 90000),
                                         (140000, 88000, 87999), (140000, 88000, 188000)):
            with SELF.assertRaises(ValueError):
                producer.observation_time(100000, ARRIVAL, 10000, 4000, SELECTED, FUSION)
        BOUND = producer.timing_uncertainty(-2000, 700, 300, 50, 20, 180)
        SELF.assertAlmostEqual(BOUND["position_m"], 0.15)
        SELF.assertAlmostEqual(BOUND["velocity_m_s"], 0.06)
        SELF.assertAlmostEqual(BOUND["rotation_deg"], 0.54)
        with SELF.assertRaises(ValueError):
            producer.timing_uncertainty(0, -1, 0, 50, 20, 180)

    def test_filtered_means_have_memory(SELF):
        for COUNT in (8, 5, 4):
            WHITE = producer.interval_noise(8, [1], COUNT, 2000)
            SELF.assertAlmostEqual(WHITE["mean_variance"], 8 / COUNT)
            SELF.assertAlmostEqual(WHITE["increment_variance"], 8 * COUNT / 2000**2)
            SELF.assertEqual(WHITE["next_mean_covariance"], 0)
        # Two disjoint pairs of means have coefficients (1,2,1)/4 and one shared raw sample.
        FILTERED = producer.interval_noise(16, [0.5, 0.5], 2, 2000)
        SELF.assertEqual(FILTERED["mean_variance"], 6)
        SELF.assertEqual(FILTERED["next_mean_covariance"], 1)
        for TAPS in ([], [2], [float("nan")]):
            with SELF.assertRaises(ValueError):
                producer.interval_noise(1, TAPS, 1, 2000)


class EnvelopeTests(unittest.TestCase):
    def test_equator_dateline_and_integrated_inputs(SELF):
        IMU, FIX, _ = envelope.parallel("equator", "combined")
        XYZ = np.column_stack(envelope.TO_ECEF.transform(FIX[:, 1], FIX[:, 0], FIX[:, 2]))
        SELF.assertEqual(np.count_nonzero(np.diff(FIX[:, 1]) < -180), 1)
        # At the equator east follows a circle of known radius. Finite differences
        # in ECEF must remain continuous even where the longitude label wraps.
        SPEED = np.linalg.norm(np.diff(XYZ[22 * HZ:], axis=0), axis=1) * HZ
        np.testing.assert_allclose(SPEED, 50, rtol=0, atol=1e-5)
        SELF.assertAlmostEqual(IMU[:, 3].sum(), 50)
        SELF.assertAlmostEqual(IMU[0, 4] * HZ, -9.7803253359)
        SELF.assertAlmostEqual(IMU[-1, 5] * HZ, 7.292115e-5 + 50 / 6378137)
        SELF.assertAlmostEqual(envelope.gravity(50, 1000), 9.807617683, places=7)

    def test_isolated_terms_and_opposite_directions(SELF):
        for ROUTE in ("equator", "south", "spin", "south-stress"):
            CONTROL, FIX, YAW = envelope.parallel(ROUTE, "transport")
            DELTAS = {}
            for MODEL in envelope.MODELS[1:]:
                IMU, OTHER, ANGLE = envelope.parallel(ROUTE, MODEL)
                np.testing.assert_array_equal(OTHER, FIX)
                np.testing.assert_array_equal(ANGLE, YAW)
                DELTAS[MODEL] = IMU - CONTROL
            np.testing.assert_allclose(DELTAS["combined"], DELTAS["gyro"] + DELTAS["gravity"] + DELTAS["coriolis"],
                                       rtol=0, atol=3e-17)
            SELF.assertEqual(np.sign(DELTAS["coriolis"][25 * HZ, 4]), np.sign(FIX[-1, 4]))
            SELF.assertAlmostEqual(np.linalg.norm(DELTAS["gyro"][25 * HZ, 5:8]) * HZ, 7.292115e-5, places=12)
            SELF.assertAlmostEqual(np.rad2deg(YAW[-1]), envelope.ROUTES[ROUTE][-1] / 2)
        with SELF.assertRaises(ValueError):
            envelope.parallel("equator", "unknown")

    def test_inconsistent_mapping_and_silent_origin_change_are_rejected(SELF):
        # Two complete delayed snapshots and their matching current outputs.
        IMU, FIX, YAW = envelope.parallel("equator", "transport")
        END = (envelope.SCORE_S + 2) * HZ + 1
        TAPE = inputs(IMU, FIX, 0)[:END]
        START = envelope.SCORE_S * HZ
        TIME = TAPE[START:, 0].astype(int)
        HEADER = ("time fusion geographic lat lon height vn ve vd q0 q1 q2 q3 "
                  "tilt heading hp vp hv vv global accepted selected")

        def snapshot(T, FRAME, DOWN):
            DATA = np.zeros((), dtype=nees.SNAPSHOT)
            DATA["origin"], DATA["axes"] = ORIGIN + DOWN * AXES[2], AXES
            DATA["q"][0], DATA["P"] = 1, np.eye(15)
            PAYLOAD = np.frombuffer(DATA, dtype=float)[7:]
            return f"# {T} {T} {T} {T + 212000} 1 {FRAME} 1 " + " ".join(map(str, PAYLOAD))

        def measure(FRAME, DOWN, LAST_HP=1, MAPPED=1):
            LINES = [HEADER]
            for T in TIME:
                COUNT = (T - START_US) // 100000
                SELECTED = (T - START_US - 212000) // 100000
                HP, GEO = (LAST_HP, MAPPED) if T == TIME[-1] else (1, 1)
                LINES.append(f"{T} {T - 212000} {GEO} 0 0 0 0 0 0 1 0 0 0 1 1 {HP} 1 1 1 {GEO} {COUNT} {SELECTED}")
            LINES.extend([snapshot(TIME[0], 1, 0), snapshot(TIME[HZ], FRAME, DOWN)])
            return envelope.measure("\n".join(LINES).encode(), TAPE, FIX[:END], YAW[:END])[0]

        SELF.assertEqual(measure(2, 1)["frame_changes"], 1)
        with SELF.assertRaisesRegex(ValueError, "Frame geometry"):
            measure(1, 1)
        with SELF.assertRaisesRegex(ValueError, "Global position without horizontal"):
            measure(1, 0, LAST_HP=0)
        LOSS = measure(1, 0, LAST_HP=0, MAPPED=0)
        SELF.assertEqual(LOSS["mapping"]["first_loss_us"], TIME[-1])
        SELF.assertEqual(LOSS["missing_geographic"], 1)

    def test_withdrawn_position_is_not_a_valid_error(SELF):
        FIELDS = "time lon lat height vn ve vd q0 q1 q2 q3 hp vp hv vv tilt heading"
        ROW = np.zeros(2, dtype=[(K, float) for K in FIELDS.split()])
        ROW["time"] = START_US + np.array([41_000_000, 41_004_000])
        ROW["q0"] = ROW["hp"] = 1
        ROW["height"] = 12
        RESULT = envelope.geographic_errors(ROW, np.zeros((2, 6)), np.zeros(2))
        SELF.assertEqual(RESULT["position_41s_m"], 12)
        SELF.assertFalse(RESULT["position_41s_valid"])
        SELF.assertIsNone(RESULT["valid_position_m"])


class BaselineTests(unittest.TestCase):
    def setUp(SELF):
        TEMP = tempfile.TemporaryDirectory()
        SELF.addCleanup(TEMP.cleanup)
        SELF.root = Path(TEMP.name) / "baseline"
        SELF.root.mkdir()
        SELF.tool = Path(TEMP.name) / "score.py"
        SELF.tool.write_text("original")
        for NAME in ("inputs", "mask", "result"):
            (SELF.root / NAME).write_text(NAME)
        SELF.pin = baseline.seal(SELF.root, "profile", [SELF.tool])

    def test_baseline_requires_unchanged_inputs_mask_output_and_evaluator(SELF):
        baseline.verify(SELF.root, SELF.pin, "profile", [SELF.tool])
        for FILE in (*SELF.root.iterdir(), SELF.tool):
            with SELF.subTest(FILE=FILE.name):
                SAVED = FILE.read_bytes()
                FILE.write_bytes(b"changed")
                with SELF.assertRaises(ValueError):
                    baseline.verify(SELF.root, SELF.pin, "profile", [SELF.tool])
                FILE.write_bytes(SAVED)
        with SELF.assertRaises(ValueError):
            baseline.verify(SELF.root, SELF.pin, "other", [SELF.tool])
        (SELF.root / "unlisted").touch()
        with SELF.assertRaises(ValueError):
            baseline.verify(SELF.root, SELF.pin, "profile", [SELF.tool])

    def test_replacing_the_manifest_cannot_redefine_the_external_pin(SELF):
        with SELF.assertRaises(FileExistsError):
            baseline.seal(SELF.root, "profile", [SELF.tool])
        (SELF.root / "mask").write_text("easier")
        (SELF.root / "manifest.json").unlink()
        NEW = baseline.seal(SELF.root, "profile", [SELF.tool])
        SELF.assertNotEqual(SELF.pin, NEW)
        with SELF.assertRaisesRegex(ValueError, "external"):
            baseline.verify(SELF.root, SELF.pin, "profile", [SELF.tool])

    def test_flight_must_be_an_s02_record_with_local_log(SELF):
        for ID, LOG in (("S-01", "flight.ulg"), ("S-02", "../flight.ulg")):
            with SELF.subTest(ID=ID):
                FLIGHT = {"scenario_id": ID, "scenario": "gnss-recovery", "ulogs": [LOG]}
                (SELF.root / "flight.json").write_text(json.dumps(FLIGHT))
                with SELF.assertRaises(ValueError):
                    baseline.assess_s02(SELF.root, SELF.root / "output")


class ServiceTests(unittest.TestCase):
    def test_duration_weighted_errors_and_endpoint_failure(SELF):
        TIME = np.array([0, 95, 100, 110, 111])
        VALID = np.array([1, 1, 0, 0, 1])
        ERROR = np.array([-1., 3., 99., np.nan, 7.])
        R = service.accuracy(TIME, VALID, ERROR, 95, 1.)
        SELF.assertEqual((R["valid_us"], R["valid_samples"]), (100, 3))
        SELF.assertAlmostEqual(R["rmse"], np.sqrt(1.4))
        SELF.assertEqual((R["p95"], R["peak"]), (1., 7.))
        SELF.assertEqual((R["valid_over_limit_us"], R["valid_over_limit_samples"]), (5, 2))

        VALID[:] = 0
        SELF.assertIsNone(service.accuracy(TIME, VALID, ERROR, 95)["peak"])
        VALID[-1] = 1
        SELF.assertIsNone(service.accuracy(TIME, VALID, ERROR, 95)["rmse"])
        VALID[-2] = 1
        with SELF.assertRaises(ValueError):
            service.accuracy(TIME, VALID, ERROR, 95)

    def test_matched_grid_keeps_errors_outside_common_service(SELF):
        TIME = np.array([0, 2, 5, 9, 10])
        A = (TIME, np.array([1, 1, 0, 0, 1]), np.array([1., 9., np.nan, np.nan, 2.]))
        B = (TIME, np.array([1, 0, 1, 0, 0]), np.array([3., np.nan, 6., np.nan, np.nan]))
        R = service.paired(TIME, A, B, 4)
        SELF.assertEqual((R["first"]["peak"], R["second"]["peak"]), (9., 6.))
        SELF.assertEqual((R["first_common"]["peak"], R["second_common"]["peak"]), (1., 3.))
        SELF.assertEqual((R["first_common"]["valid_us"], R["neither_us"]), (2, 1))

        SELF.assertEqual((R["first_only"]["valid_us"], R["second_only"]["valid_us"]), (3, 4))
        SELF.assertEqual((R["first_only"]["rmse"], R["second_only"]["rmse"]), (9., 6.))
        SELF.assertEqual(R["first_only"]["valid_samples"], 2)  # The last sample has zero duration.
        SAME = service.paired(TIME, A, A, 4)
        SELF.assertEqual(SAME["first_only"]["valid_samples"], 0)
        SELF.assertIsNone(SAME["second_only"]["rmse"])

        for CLOCK in (TIME[:-1], TIME + 1):
            with SELF.assertRaises(ValueError):
                service.paired(TIME, A, (CLOCK, *B[1:]), 4)
        with SELF.assertRaises(ValueError):
            service.paired(TIME, (TIME[1:], A[1][1:], A[2][1:]), (TIME[1:], B[1][1:], B[2][1:]), 4)

    def test_replay_excludes_gaps_and_preserves_withdrawal(SELF):
        HEADER = "timestamp_us,segment," + ",".join(service.CHANNELS) + "\n"
        ROWS = "1,2,1,0,0,0,0,0,0\n5,2,0,0,0,0,0,0,0\n105,3,1,0,0,0,0,0,0\n"
        R = service.replay(io.StringIO(HEADER + ROWS), 4)
        SELF.assertEqual(R["inter_segment_us"], 100)
        FIRST, LAST = R["segments"]
        SELF.assertEqual((FIRST["span_us"], LAST["span_us"]), (4, 0))
        SELF.assertEqual(FIRST["attitude"]["first_loss_us"], 5)
        SELF.assertEqual(FIRST["heading"]["unavailable_us"], 4)
        for RECORDS in (ROWS.replace("105,3", "105,2"), ROWS.replace("105,3", "105,1"),
                        ROWS.replace("105,3", "5,3"), ROWS.replace("1,2,1", "1,2,2"), ""):
            with SELF.subTest(records=RECORDS), SELF.assertRaises(ValueError):
                service.replay(io.StringIO(HEADER + RECORDS), 4)


class SyntheticTests(unittest.TestCase):
    def test_limits_are_inclusive_and_one_bad_valid_epoch_fails(SELF):
        CASE = {"valid_position_m": {"peak": 0.048, "peak_us": 4000},
                "valid_velocity_m_s": {"peak": 0.0151, "peak_us": 8000}}
        check_peaks({"turn-5": CASE})
        for FIELD in CASE:
            LIMIT = CASE[FIELD]["peak"]
            CASE[FIELD]["peak"] = np.nextafter(LIMIT, np.inf)
            with SELF.assertRaisesRegex(ValueError, "turn-5.*" + FIELD):
                check_peaks({"turn-5": CASE})
            CASE[FIELD]["peak"] = LIMIT

    def test_partial_service_checks_position_and_velocity_independently(SELF):
        TIME = np.arange(3) * 4000
        FLAGS = {K: np.ones(3) for K in ("hp", "vp", "hv", "vv")}
        FLAGS["vp"][1] = 0
        FLAGS["hv"][2] = 0
        ERRORS = {"position_m": np.array([0.0, 2.0, 0.01]), "velocity_m_s": np.array([0.0, 0.01, 3.0])}
        RESULT = valid_peaks(TIME, FLAGS, ERRORS)
        check_peaks({"straight-10": RESULT})
        SELF.assertEqual(RESULT["valid_position_m"]["peak_us"], 8000)
        SELF.assertEqual(RESULT["valid_velocity_m_s"]["peak_us"], 4000)
        SELF.assertEqual(statistics(TIME, ERRORS["position_m"])["peak"], 2.0)
        SELF.assertEqual(statistics(TIME, ERRORS["velocity_m_s"])["peak"], 3.0)
        ERRORS["velocity_m_s"][1] = 0.02
        with SELF.assertRaisesRegex(ValueError, "valid_velocity_m_s"):
            check_peaks({"straight-10": valid_peaks(TIME, FLAGS, ERRORS)})

    def test_quarter_circle_and_integrated_body_inputs(SELF):
        TRUTH, IMU, FIX = motion("turn")
        START, END = 31 * HZ, 36 * HZ
        # A 12 m/s vehicle travels 60 m through a quarter circle.
        RADIUS = 120.0 / np.pi
        np.testing.assert_allclose(TRUTH["position"][START], [108.0, 0.0, 0.0])
        np.testing.assert_allclose(TRUTH["position"][END], [108.0 + RADIUS, RADIUS, 0.0])
        np.testing.assert_allclose(TRUTH["position"][-1], [108.0 + RADIUS, RADIUS + 240.0, 0.0])
        np.testing.assert_allclose(IMU[START + 1 : END + 1, 7].sum(), np.pi / 2)
        np.testing.assert_allclose(IMU[START + 1 : END + 1, 3].sum(), 6.0 * np.pi)
        np.testing.assert_allclose(IMU[:, 2].sum(), 12.0)
        np.testing.assert_allclose(FIX[0, :3], [25.0, 120.0, 0.0], atol=1e-8)
        np.testing.assert_allclose(ned_axes(0.0, 0.0), [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])

    def test_turn_chords_and_sensor_faults(SELF):
        TRUTH, IMU, FIX = motion("circles")
        POS = TRUTH["position"]
        SELF.assertEqual(len(POS), 181 * HZ + 1)
        # A constant-rate interval travels a chord along its mid-interval bearing.
        ARC = POS[31 * HZ:151 * HZ + 1, :2]
        DA = IMU[31 * HZ + 1:151 * HZ + 1, 7]
        SIGN = np.repeat([1, -1] * 3, 20 * HZ)
        np.testing.assert_allclose(DA, SIGN * np.pi / (10 * HZ), atol=1e-14)
        np.testing.assert_allclose(IMU[31 * HZ + 1:151 * HZ + 1, 3], 12 * DA, atol=1e-14)
        MID = np.cumsum(DA) - DA / 2
        CHORD = 12 / HZ * np.sinc(DA / (2 * np.pi))
        EXPECTED = np.column_stack((CHORD * np.cos(MID), CHORD * np.sin(MID)))
        np.testing.assert_allclose(np.diff(ARC, axis=0), EXPECTED, atol=1e-12, rtol=0)
        np.testing.assert_allclose(ARC[::20 * HZ] - ARC[0], 0, atol=1e-12)

        BASE = inputs(IMU, FIX, 0)
        for MAG in ("normal", "strong", "absent"):
            for LOSS in (False, True):
                CASE = turns.disturb(BASE, MAG, LOSS)
                EXPECTED = BASE.copy()
                if LOSS:
                    EXPECTED[61 * HZ + 1:71 * HZ + 1, 12:] = 0
                if MAG == "absent":
                    EXPECTED[58 * HZ + 1:78 * HZ + 1, 8:12] = 0
                if MAG == "strong":
                    EXPECTED[58 * HZ + 1:78 * HZ + 1, 9:12] *= 4
                np.testing.assert_array_equal(CASE, EXPECTED)

    def test_turn_recovery_excludes_invalid_samples_and_separates_window_edges(SELF):
        TIME = np.arange(19) * 500_000
        VALID = np.ones(len(TIME), dtype=bool)
        VALID[[1, 2, 7]] = False
        ERROR = np.zeros(len(TIME))
        ERROR[[0, 1, 2, 7]] = 99
        ERROR[[3, 4, 5, 8, 9, 18]] = [1, 2, 4, 8, 3, 2]
        RESULT = turns.recovery(TIME, VALID, ERROR, TIME[1])
        SELF.assertEqual(RESULT["first_3d_us"], TIME[3])
        SELF.assertEqual(RESULT["first_3d_error"], 1)
        SELF.assertEqual(RESULT["first_second"]["peak"], 2)
        SELF.assertEqual(RESULT["after_one_second"]["peak"], 8)
        SELF.assertEqual(RESULT["final_five_seconds"]["peak"], 3)
        SELF.assertEqual(RESULT["unavailable_after_restore"], 1)
        # Isolate the exact one-second boundary from the later peak.
        ERROR[8] = 0
        SELF.assertEqual(turns.recovery(TIME, VALID, ERROR, TIME[1])["after_one_second"]["peak_us"], TIME[5])
        for RETURN in (TIME[10], TIME[-1] + 1):
            with SELF.assertRaises(ValueError):
                turns.recovery(TIME, VALID, ERROR, RETURN)
        VALID[-1] = False
        with SELF.assertRaisesRegex(ValueError, "Incomplete final"):
            turns.recovery(TIME, VALID, ERROR, TIME[1])

    def test_turn_reset_tracks_two_clocks_and_deduplicates_simultaneous_resets(SELF):
        TRUTH, _, _ = motion("straight")
        TIME = TRUTH["time"][:3]
        OUTPUT = np.zeros(3, dtype=[(K, "f8") for K in ("fusion", "time", "v_resets", "p_resets")])
        OUTPUT["time"], OUTPUT["fusion"] = TIME + 212_000, TIME
        OUTPUT["v_resets"] = [0, 1, 2]
        OUTPUT["p_resets"] = [0, 1, 1]
        ERRORS = {K: np.array([0., 2., 3.]) for K in ("position_m", "velocity_m_s", "tilt_deg")}
        ROWS = np.zeros(2, dtype=nees.SNAPSHOT)
        ROWS["origin"], ROWS["axes"] = ORIGIN, AXES
        ROWS["located"] = ROWS["session"] = ROWS["q"][:, 0] = 1
        ROWS["output"] = OUTPUT["time"][1:]
        ROWS["completed"] = ROWS["covariance"] = ROWS["fusion"] = TIME[1:]
        ROWS["p"][1] = [3., 4., 0.]
        ROWS["v"][0] = [0., 0., -4.]

        def check(DATA):
            return turns.reset_errors(DATA, OUTPUT, TRUTH, ERRORS)

        A, B = check(ROWS)
        SELF.assertEqual(A["delayed_velocity_m_s"], 4)
        SELF.assertEqual(A["output_position_m"], 2)
        SELF.assertEqual(B["delayed_position_m"], 5)
        SELF.assertEqual(B["output_velocity_m_s"], 3)
        for BAD in (ROWS[:1], ROWS[::-1], ROWS[[0, 0, 1]]):
            with SELF.assertRaisesRegex(ValueError, "Unmatched"):
                check(BAD)
        ROWS["fusion"][0] += 4000
        with SELF.assertRaisesRegex(ValueError, "clocks"):
            check(ROWS)

    def test_gravity_activity_checks_the_actual_control_and_fusion_clock(SELF):
        START = START_US + turns.GNSS_LOSS_S * 1_000_000
        CLOCK = START + np.array([-1, 0, 1, 2, 3, 4]) * 4000
        RETURN = CLOCK[4]

        def check(COUNTS, ENABLED=True, REQUEST=True):
            DATA = {"fusion": CLOCK, "time": CLOCK + 212_000, "gravity_corrected": np.array(COUNTS),
                    "gravity_enabled": np.full(len(CLOCK), ENABLED)}
            return turns.gravity_activity(DATA, REQUEST, True, RETURN)

        SELF.assertEqual(check([2, 3, 4, 4, 5, 6])["before_return"], 1)
        SELF.assertEqual(check([0] * 6, False, False)["scored_updates"], 0)
        for COUNTS in ([2, 3, 3, 3, 4, 5], [2, 3, 4, 0, 0, 0], [2, 3, 5, 5, 5, 5],
                       [0.5, 0.5, 1.5, 1.5, 1.5, 1.5], [-1, 0, 1, 1, 1, 1]):
            with SELF.subTest(counts=COUNTS), SELF.assertRaises(ValueError):
                check(COUNTS)
        with SELF.assertRaisesRegex(ValueError, "setting"):
            check([0] * 6, False, True)
        with SELF.assertRaisesRegex(ValueError, "disabled"):
            check([1] * 6, False, False)

    def test_only_gnss_changes_during_outage(SELF):
        for NAME in MOTIONS:
            _, IMU, FIX = motion(NAME)
            CONTROL = inputs(IMU, FIX, 0)
            for GAP in GAPS:
                WITH_LOSS = inputs(IMU, FIX, GAP)
                OMIT = (CONTROL[:, 12] == 1) & (WITH_LOSS[:, 12] == 0)
                SELF.assertEqual(int(OMIT.sum()), GAP * 10)
                np.testing.assert_array_equal(CONTROL[~OMIT], WITH_LOSS[~OMIT])
                np.testing.assert_array_equal(CONTROL[:, :12], WITH_LOSS[:, :12])
                SELF.assertFalse(WITH_LOSS[WITH_LOSS[:, 12] == 0, 13:].any())
                if GAP:
                    T = WITH_LOSS[OMIT, 0]
                    SELF.assertEqual((T[0], T[-1]), (32_100_000, 32_000_000 + GAP * 1_000_000))

    def test_quaternion_sign_and_independent_yaw_and_tilt(SELF):
        Q = np.array([[1.0, 0.0, 0.0, 1.0], [-1.0, 0.0, 0.0, -1.0], [1.0, 1.0, 0.0, 0.0]]) / np.sqrt(2.0)
        TILT, YAW = attitude_errors(Q, np.tile(np.eye(3), (3, 1, 1)))
        np.testing.assert_allclose(TILT, [0.0, 0.0, 90.0])
        np.testing.assert_allclose(YAW, [90.0, 90.0, 0.0])
        with SELF.assertRaisesRegex(ValueError, "Non-unit"):
            attitude_errors(Q * 2.0, None)

    def test_peak_and_availability_keep_transition_epochs(SELF):
        TIME = np.arange(21) * 4000
        VALUES = np.zeros(21)
        VALUES[10] = -10.0
        REPORT = statistics(TIME, VALUES)
        SELF.assertEqual((REPORT["p95"], REPORT["peak"], REPORT["peak_us"]), (0.0, 10.0, 40000))
        SELF.assertAlmostEqual(REPORT["rmse"], 10.0 / np.sqrt(21.0))
        FLAGS = np.ones(21)
        FLAGS[[0, 1, 10, 20]] = 0.0
        GAPS = availability(TIME, FLAGS)
        SELF.assertEqual((GAPS["unavailable_us"], GAPS["longest_gap_us"]), (12000, 8000))
        SELF.assertIsNone(GAPS["restored_us"])

    def test_outage_keeps_withdrawal_reentry_and_last_sample_distinct(SELF):
        TIME = np.arange(8) * 4000 + 32_000_000
        VALID = np.array([True, True, False, False, True, False, True, True])
        ERROR = np.array([0.0, 2.0, 3.0, 0.0, 1.0, 0.0, 0.5, 0.0])
        RESULT = outage(TIME, VALID, ERROR, TIME[3], 1.0)
        SELF.assertEqual(RESULT["valid_over_limit_us"], 4000)
        SELF.assertEqual(RESULT["first_limit_exceeded_us"], TIME[1])
        SELF.assertEqual(RESULT["last_pre_return_error"], 3.0)
        SELF.assertEqual(RESULT["first_valid_delay_us"], 4000)
        SELF.assertEqual(RESULT["valid_within_limit_through_end_us"], TIME[6])
        ERROR[-1] = 2.0
        RESULT = outage(TIME, VALID, ERROR, TIME[3], 1.0)
        SELF.assertEqual(RESULT["valid_over_limit_samples"], 2)
        SELF.assertEqual(RESULT["valid_over_limit_us"], 4000)
        SELF.assertIsNone(RESULT["valid_within_limit_through_end_us"])
        VALID[3:] = False
        SELF.assertIsNone(outage(TIME, VALID, ERROR, TIME[3], 1.0)["first_valid_delay_us"])

    def test_retained_geography_cannot_grant_global_position(SELF):
        TIME = START_US + np.arange(17 * HZ + 3) * 4000
        FIELDS = "time fusion geographic global hp accepted selected rejected magnetic".split()
        RAW = np.zeros(3, dtype=[(K, "f8") for K in FIELDS])
        RAW["time"] = TIME[-3:]
        RAW["fusion"] = RAW["time"] - 212000
        RAW["geographic"] = 1
        RAW["magnetic"] = [3, 3, 4]
        FIXES = np.array([START_US])
        TRUTH = {"time": TIME}
        aligned_output(RAW, TRUTH, FIXES)
        RAW["global"][1] = 1
        with SELF.assertRaisesRegex(ValueError, "Global position without"):
            aligned_output(RAW, TRUTH, FIXES)

    def test_heading_withdrawal_uses_fusion_time_and_requires_new_aiding(SELF):
        TRACE = {
            "fusion": np.array([59_000_000, 59_996_000, 60_000_000, 60_004_000, 79_000_000, 79_020_000]),
            "heading": np.array([1, 1, 0, 0, 0, 1]),
            "magnetic": np.array([1, 1, 1, 1, 1, 2]),
        }
        SAMPLES = np.array([59_000_000, 79_020_000])
        turns.check_heading(TRACE, "absent", SAMPLES)
        for KEY, INDEX in (("heading", 2), ("heading", 4), ("magnetic", 4)):
            BAD = {K: V.copy() for K, V in TRACE.items()}
            BAD[KEY][INDEX] += 1
            with SELF.subTest(field=KEY, index=INDEX), SELF.assertRaises(ValueError):
                turns.check_heading(BAD, "absent", SAMPLES)

    def test_magnetic_correction_must_match_a_delivered_fusion_epoch(SELF):
        FUSION = START_US + np.arange(7) * 4000
        SAMPLES = FUSION[[0, 5]]
        TRACE = {"fusion": FUSION, "time": FUSION + 212_000, "heading": np.ones(len(FUSION)),
                 "magnetic": np.array([1, 1, 1, 1, 1, 2, 2])}
        turns.check_heading(TRACE, "normal", SAMPLES)
        for WHEN in (4, 6):
            SHIFTED = dict(TRACE, magnetic=1 + (FUSION >= FUSION[WHEN]))
            with SELF.subTest(epoch=WHEN), SELF.assertRaisesRegex(ValueError, "Unmatched magnetic"):
                turns.check_heading(SHIFTED, "normal", SAMPLES)
        with SELF.assertRaisesRegex(ValueError, "Unmatched magnetic"):
            turns.check_heading(TRACE, "normal", SAMPLES[:-1])

    def test_translation_expires_on_fusion_clock_at_five_seconds_without_aiding(SELF):
        # Sparse witnesses around the final successful fix, expiry and recovery.
        FUSION = np.array([30_000_000, 31_000_000, 32_000_000, 36_996_000, 37_000_000, 42_100_000, 56_000_000])
        TRACE = {"fusion": FUSION, "time": FUSION + 212_000, "tilt": np.ones(7), "heading": np.ones(7)}
        FLAGS = ("hp", "vp", "hv", "vv", "global")
        for K in FLAGS:
            TRACE[K] = np.array([1, 1, 1, 1, 0, 1, 1])
        for GROUP in ("p", "v"):
            TRACE[f"{GROUP}_corrected"] = np.array([0, 1, 2, 2, 2, 3, 4])
            TRACE[f"{GROUP}_sample"] = FUSION[[0, 1, 2, 2, 2, 5, 6]]
            for FIELD in ("failed", "rejected", "resets", "reset_sample", "reset_failures"):
                TRACE[f"{GROUP}_{FIELD}"] = np.zeros(7)
        FIXES = np.arange(START_US, int(TRACE["time"][-1]) + 1, 100_000)
        FIXES = FIXES[(FIXES <= 32_000_000) | (FIXES > 42_000_000)]
        navigation_service(TRACE, FIXES, 32_000_000, 10)
        for K in FLAGS:
            with SELF.subTest(field=K), SELF.assertRaisesRegex(ValueError, f"Expired {K}"):
                navigation_service({**TRACE, K: np.ones(7)}, FIXES, 32_000_000, 10)

    def test_reset_cannot_refresh_correction_progress(SELF):
        TIME = np.array([27, 28, 43, 44]) * 1_000_000
        FIXES = TIME - 212000
        OUTPUT = {
            "time": TIME,
            "fusion": FIXES,
            "p_sample": FIXES,
            "p_reset_sample": FIXES,
            "p_failed": np.zeros(4),
            "p_reset_failures": np.zeros(4),
            "p_rejected": np.zeros(4),
            "p_corrected": np.array([0, 1, 1, 2]),
            "p_resets": np.array([0, 0, 1, 1]),
        }
        RESULT = corrections(OUTPUT, FIXES, "p", FIXES[2])
        SELF.assertEqual(RESULT["first_reset_us"], TIME[2])
        SELF.assertEqual(RESULT["first_correction_us"], TIME[3])
        for KEY, BAD in (
            ("p_sample", FIXES[[0, 1, 3, 3]]),  # Future fix on a row with no correction.
            ("p_reset_sample", FIXES[[0, 2, 2, 3]]),
            ("p_sample", FIXES - [0, 0, 1, 0]),  # Missing fix on the delayed grid.
            ("p_reset_sample", FIXES - [0, 1, 0, 0]),
            ("p_reset_sample", FIXES[[0, 1, 1, 3]]),
            ("p_sample", FIXES[[0, 1, 2, 2]]),
            ("p_rejected", np.array([0, 1, 1, 1])),
            ("p_corrected", np.array([0.5, 1.5, 1.5, 2.5])),
        ):
            with SELF.subTest(key=KEY), SELF.assertRaises(ValueError):
                corrections({**OUTPUT, KEY: BAD}, FIXES, "p", FIXES[2])
        # A velocity reset and correction can share a fix. Preserve both.
        BOTH = dict(OUTPUT, p_resets=np.array([0, 0, 0, 1]))
        SELF.assertEqual(corrections(BOTH, FIXES, "p", FIXES[2])["first_reset_us"], TIME[3])
        OUTPUT["p_corrected"][-1] = 1
        with SELF.assertRaisesRegex(ValueError, "correction progress"):
            corrections(OUTPUT, FIXES, "p", FIXES[2])


class InnovationTests(unittest.TestCase):
    @classmethod
    def setUpClass(CLS):
        CLS.TAPE = np.zeros((nis.END_S * HZ + 1, 19))
        CLS.TAPE[:, 0] = START_US + np.arange(len(CLS.TAPE)) * 4000
        CLS.TAPE[1, [8, 12]] = 1
        # Two observations are rejected. Only the first position axis crosses its gate.
        CLS.TRACE = "\n".join([
            "gate-trace-v1",
            "gate position 1 1 201 1 1004000 1004000 2 rejected 1 12 4 1.44 -2 1 0.16",
            "gate velocity 1 1 201 1 1004000 1004000 1 corrected 1 0 1 0 5 1 1 -3 9 0.04",
            "gate height 1 1 201 1 1004000 1004000 3 corrected 1 -4 4 0.16",
            "gate magnetic 1 1 301 1 1004000 1004000 4 rejected 1 6 1 4 0 1 0 3 1 1",
            *(f"tick {T} {T-212000} {T} {T-212000} {T-212000} 1 1 1 0 1 0 1 1 0 0 1 1 0 0 1 0 1 0"
              for T in range(1216000, 57000001, 4000)),
        ])

    def test_marginals_include_both_rejections_and_gate_equality(SELF):
        EVENTS = nis.score(SELF.TAPE, SELF.TRACE)
        SELF.assertEqual([(E["group"], E["outcome"], E["nis"]) for E in EVENTS], [
            ("velocity", "corrected", [0, 25, 1]), ("position", "rejected", [36, 4]),
            ("height", "corrected", [4]), ("magnetic", "rejected", [36, 0, 9]),
        ])

    def test_zero_residual_does_not_excuse_unsafe_variance(SELF):
        with SELF.assertRaisesRegex(ValueError, "variance"):
            nis.marginal(0, sys.float_info.min / 2, 0, 5)

    def test_outcome_must_be_possible_even_if_counters_agree(SELF):
        for BEFORE, AFTER in [
            ("12 4 1.44", "10 4 1"),   # equality alone cannot reject position
            ("6 1 4", "3 1 1"),         # nor magnetic field
            ("0 1 0 5 1 1", "10 1 4 5 1 1"),  # horizontal velocity cannot be limited
            ("-3 9 0.04", "30 9 4"),   # other axis exactly at gate forbids limiting
        ]:
            with SELF.subTest(AFTER=AFTER), SELF.assertRaisesRegex(ValueError, "outcome"):
                nis.score(SELF.TAPE, SELF.TRACE.replace(BEFORE, AFTER, 1))

        # Bad vertical acceleration can permit correction with a limited residual.
        TRACE = SELF.TRACE.replace("-4 4 0.16", "-20 4 4").replace("5 1 1 -3 9 0.04", "0 1 0 30 9 4")
        VELOCITY, _, HEIGHT, _ = nis.score(SELF.TAPE, TRACE)
        SELF.assertEqual(VELOCITY["nis"], [0, 0, 100])
        SELF.assertEqual(HEIGHT["nis"], [100])

    def test_invalid_flags_even_outside_reported_events(SELF):
        for FIELD in (1, 8, 12):
            TAPE = SELF.TAPE.copy()
            TAPE[2, FIELD] = 2
            with SELF.subTest(FIELD=FIELD), SELF.assertRaisesRegex(ValueError, "flag"):
                nis.score(TAPE, SELF.TRACE)

    def test_incomplete_or_inconsistent_evidence_cannot_score(SELF):
        for BEFORE, AFTER in [
            ("position 1 1", "position 1 2"), ("1004000 1216000", "1004000 1200000"),
            ("gate-trace-v1", "unknown"), ("201 1", "201 2"), ("301 1", "201 1"),
            ("1004000 1004000", "1000000 1004000"), ("1004000 1004000", "1008000 1008000"),
            ("2 rejected", "1 rejected"), ("2 rejected", "2 corrected"), ("2 rejected 1", "2 failed 0"),
            ("12 4", "2 4"), ("12 4", "12 0"), ("12 4", "inf 4"), ("1.44", "nan"),
            ("-2 1 0.16", ""), ("tick 1216000", "tick 1216001"), ("1 0 1 0", "1 0 0 0"),
        ]:
            with SELF.subTest(BEFORE=BEFORE, AFTER=AFTER), SELF.assertRaises(ValueError):
                nis.score(SELF.TAPE, SELF.TRACE.replace(BEFORE, AFTER, 1))

    def test_missing_or_duplicate_records_cannot_hide_rejection(SELF):
        LINES = SELF.TRACE.splitlines()
        for RECORDS in (LINES[:1], LINES[:1] + LINES[2:], LINES[:2] + LINES[1:], LINES[:-1]):
            with SELF.assertRaises(ValueError):
                nis.score(SELF.TAPE, "\n".join(RECORDS))
        TAPE = SELF.TAPE.copy()
        TAPE[1, 12] = 0
        with SELF.assertRaisesRegex(ValueError, "sensor sample"):
            nis.score(TAPE, SELF.TRACE)


class CalibrationTests(unittest.TestCase):
    def test_driver_success_without_output_stays_incomplete(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            SOURCE = Path(TEMP)
            TAPE, BIAS = trial_input("straight", 0, 0, "stress")
            np.savez(
                SOURCE / "straight-0-000.npz",
                model="stress",
                seed=0,
                input_sha256=hashlib.sha256(TAPE).hexdigest(),
                trace=np.frombuffer(b"time fusion geographic\n", dtype=np.uint8),
                bias=BIAS,
                exit_code=0,
            )
            RECORD = nees.trial((SOURCE, "stress", "straight", 0, 0, 0))
            SELF.assertEqual(RECORD["failure"], "No INS output")
            SELF.assertEqual(nees.summarize([RECORD])["30/joint"]["status"], "incomplete")
            with SELF.assertRaisesRegex(ValueError, "Unexpected seed"):
                nees.trial((SOURCE, "stress", "straight", 0, 0, 1))
            with SELF.assertRaisesRegex(ValueError, "sensor model"):
                nees.trial((SOURCE, "correlated", "straight", 0, 0, 0))

    def test_trial_identity_requires_the_planned_tape_and_bias_history(SELF):
        # The two models use the same seeds and bias walks. A matching label
        # and seed alone cannot distinguish their position inputs.
        with tempfile.TemporaryDirectory() as TEMP:
            SOURCE = Path(TEMP)
            TAPE, BIAS = trial_input("straight", 0, 3072, "log-scaled")
            OTHER, _ = trial_input("straight", 0, 3072, "independent-after-ramp")
            CHANGED = BIAS.copy()
            CHANGED[-1, 5] += 1e-6
            for INPUT, HISTORY, WHY in ((OTHER, BIAS, "input tape"), (TAPE, CHANGED, "bias history")):
                np.savez(
                    SOURCE / "straight-0-000.npz",
                    model="log-scaled",
                    seed=3072,
                    input_sha256=hashlib.sha256(INPUT).hexdigest(),
                    trace=np.frombuffer(b"time fusion geographic\n", dtype=np.uint8),
                    bias=HISTORY,
                    exit_code=0,
                )
                with SELF.assertRaisesRegex(ValueError, WHY):
                    nees.trial((SOURCE, "log-scaled", "straight", 0, 0, 3072))

    def test_unreferenced_state_preserves_only_defined_bias_scores(SELF):
        ROW = np.zeros((), dtype=nees.SNAPSHOT)
        ROW["bias"] = np.ones(6)
        ERROR = nees.state_error(ROW, {}, np.zeros((1, 6)), 0)
        RESULT = nees.group_scores(ERROR, np.eye(15))
        for GROUP in ("velocity", "position", "attitude", "joint"):
            SELF.assertIn("Undefined", RESULT[GROUP])
        for GROUP in ("gyroscope_bias", "accelerometer_bias"):
            SELF.assertEqual(RESULT[GROUP], 3)

    def test_noise_replays_without_filling_withheld_measurements(SELF):
        A, BIAS = noisy_inputs("turn", 5, 7)
        B, AGAIN = noisy_inputs("turn", 5, 7)
        C, _ = noisy_inputs("turn", 5, 8)
        np.testing.assert_array_equal(A, B)
        np.testing.assert_array_equal(BIAS, AGAIN)
        SELF.assertFalse(np.array_equal(A[:, 2:8], C[:, 2:8]))
        SELF.assertTrue(np.all(BIAS.std(axis=0) > 0))
        SELF.assertFalse(A[A[:, 8] == 0, 9:12].any())
        SELF.assertFalse(A[A[:, 12] == 0, 13:].any())
        SELF.assertFalse(A[31 * HZ + 1:36 * HZ + 1, 12].any())

    def test_correlated_profile_only_changes_initial_bias_and_position_noise(SELF):
        STRESS, B = noisy_inputs("turn", 10, 13)
        TAPE, C = noisy_inputs("turn", 10, 13, "correlated")
        SCALE = np.repeat([0.023 / 0.2, 0.00266 / 0.1], 3)
        np.testing.assert_allclose(C[0], B[0] * SCALE, rtol=1e-14)
        np.testing.assert_allclose(C - C[0], B - B[0], atol=1e-15)
        np.testing.assert_allclose((TAPE[:, 2:8] - STRESS[:, 2:8]) * HZ - (C[0] - B[0]), 0, atol=1e-14)
        for SLICE in (slice(0, 2), slice(8, 13), slice(16, 19)):
            np.testing.assert_array_equal(TAPE[:, SLICE], STRESS[:, SLICE])
        SELF.assertFalse(TAPE[TAPE[:, 12] == 0, 13:].any())
        SELF.assertFalse(np.array_equal(TAPE[:, 13:16], STRESS[:, 13:16]))

    def test_gnss_lag_and_marginal_variance_across_outages(SELF):
        # Independent unit impulses recover the weights of the old error and the new innovation.
        STD = np.array([0.7, 0.7, 1.0])
        STEP = np.array([0.02016, 0.02075, 0.03729])
        for MS in (100, 200, 5100, 10100):
            T = np.array([0, MS * 1000])
            OLD, NEW = [position_error(T, np.repeat(V[:, None], 3, axis=1), "correlated") for V in np.eye(2)]
            np.testing.assert_array_equal(OLD[0], STD)
            np.testing.assert_allclose(OLD[1]**2 + NEW[1]**2, STD**2, rtol=1e-14)
            if MS == 100:
                DECAY = OLD[1] / STD
            if MS == 200:
                np.testing.assert_allclose(np.hypot(OLD[1] - OLD[0], NEW[1]), STEP, rtol=1e-12)
            np.testing.assert_allclose(OLD[1] / STD, DECAY ** (MS // 100), rtol=1e-13)
        with SELF.assertRaisesRegex(ValueError, "GNSS epochs"):
            position_error(np.array([1, 1]), np.ones((2, 3)), "correlated")

    def test_log_scales_only_change_magnetic_and_velocity_noise_for_a_fixed_seed(SELF):
        # A common seed isolates the two changes here. Campaigns use separate seeds.
        _, IMU, FIX = motion("straight")
        CLEAN = inputs(IMU, FIX, 5)
        A, BIAS = noisy_inputs("straight", 5, 3072, "correlated")
        B, OTHER = noisy_inputs("straight", 5, 3072, "log-scaled")
        np.testing.assert_array_equal(BIAS, OTHER)
        np.testing.assert_array_equal(A[:, :9], B[:, :9])
        np.testing.assert_array_equal(A[:, 12:16], B[:, 12:16])
        for COLS, SCALE in (
            (slice(9, 12), np.array([0.230, 0.189, 0.456]) / 5),
            (slice(16, 19), np.array([0.0314, 0.0286, 0.0590]) / [0.3, 0.3, 0.45]),
        ):
            NOISE = A[:, COLS] - CLEAN[:, COLS]
            SELF.assertTrue((NOISE.std(axis=0) > 0).all())
            np.testing.assert_allclose(B[:, COLS] - CLEAN[:, COLS], NOISE * SCALE, rtol=0, atol=1e-14)

    def test_position_control_preserves_startup_and_all_other_channels(SELF):
        CONTROL = "independent-after-ramp"
        for PILOT in (True, False):
            SELF.assertEqual(plan(PILOT, CONTROL), plan(PILOT, "log-scaled"))

        for NAME, GAP, _, SEED in plan(True, CONTROL):
            BASE, BIAS = noisy_inputs(NAME, GAP, SEED, "log-scaled")
            OTHER, AGAIN = noisy_inputs(NAME, GAP, SEED, CONTROL)
            np.testing.assert_array_equal(BIAS, AGAIN)
            CHANGED = (BASE != OTHER).any(axis=1)
            LATE_FIX = (BASE[:, 0] > START_US + 26_000_000) & (BASE[:, 12] == 1)
            np.testing.assert_array_equal(CHANGED, LATE_FIX)
            np.testing.assert_array_equal(BASE[:, :13], OTHER[:, :13])
            np.testing.assert_array_equal(BASE[:, 16:], OTHER[:, 16:])

        # Last ramp fix, first independent fix, and a fix after an outage.
        TIME = START_US + np.array([25_900_000, 26_000_000, 26_100_000, 36_200_000])
        DRAWS = np.arange(12).reshape(4, 3) - 5.0
        ERRORS = position_error(TIME, DRAWS, CONTROL)
        np.testing.assert_array_equal(ERRORS[:2], position_error(TIME, DRAWS, "log-scaled")[:2])
        np.testing.assert_array_equal(ERRORS[2:], DRAWS[2:] * [0.7, 0.7, 1.0])

    def test_full_covariance_and_selective_failure(SELF):
        ERROR = np.zeros(15)
        ERROR[[0, 3]] = 1
        P = np.eye(15)
        P[0, 3] = P[3, 0] = 0.5
        RESULT = nees.group_scores(ERROR, P)
        SELF.assertEqual(RESULT["position"], 1)
        SELF.assertEqual(RESULT["velocity"], 1)
        SELF.assertAlmostEqual(RESULT["joint"], 4 / 3)

        P[0, 3] = P[3, 0] = 1
        RESULT = nees.group_scores(ERROR, P)
        SELF.assertIn("positive-definite", RESULT["joint"])
        SELF.assertEqual(RESULT["velocity"], 1)
        P[0, 3] = 0
        SELF.assertIn("Invalid covariance", nees.group_scores(ERROR, P)["joint"])
        ERROR[0] = np.nan
        SELF.assertIn("Undefined", nees.group_scores(ERROR, P)["position"])

    def test_singular_covariance_cannot_gain_a_positive_pivot_from_rounding(SELF):
        # Cholesky in binary64 can round 2 - (2 / sqrt(2))**2 to a positive value.
        ERROR = np.ones(2)
        P = np.full((2, 2), 2.)
        for LAST in (2., np.nextafter(2., 0.)):
            P[1, 1] = LAST
            with SELF.subTest(last=LAST), SELF.assertRaisesRegex(ValueError, "positive-definite"):
                nees.nees(ERROR, P)
        P[1, 1] = np.nextafter(2., np.inf)
        # The first column is twice ERROR. The exact solution is [1/2, 0].
        SELF.assertEqual(nees.nees(ERROR, P), .5)
        SELF.assertEqual(nees.nees(np.array([0., 1.]), P), 2.**51)

        # The same defect across position and velocity leaves both marginals usable.
        ERROR = np.zeros(15)
        ERROR[[0, 3]] = 1
        P = 2 * np.eye(15)
        P[0, 3] = P[3, 0] = 2
        RESULT = nees.group_scores(ERROR, P)
        SELF.assertIn("positive-definite", RESULT["joint"])
        SELF.assertEqual((RESULT["position"], RESULT["velocity"]), (.5, .5))

    def test_each_error_block_uses_its_own_three_coordinates(SELF):
        ERROR = np.repeat(np.arange(1., 6.), 3)
        SCORES = nees.group_scores(ERROR, np.eye(15))
        SELF.assertEqual(SCORES, {"position": 3, "velocity": 12, "attitude": 27, "accelerometer_bias": 48,
                                  "gyroscope_bias": 75, "joint": 165})
        with SELF.assertRaisesRegex(ValueError, "Incomplete"):
            nees.group_scores(ERROR[:-1], np.eye(14))
        with SELF.assertRaisesRegex(ValueError, "dimensions"):
            nees.nees(np.zeros(0), np.zeros((0, 0)))

    def test_final_record_without_trailing_newline_is_still_an_output(SELF):
        OUTPUT, _ = nees.read_trace(b"time fusion\n1216000 1004000")
        SELF.assertEqual(OUTPUT["fusion"].tolist(), [1004000])

    def test_trace_identity_is_checked_before_float_rounding(SELF):
        HEADER = b"time fusion\n"
        OUTPUT = b"31212000 31000000\n"
        FIELDS = [b"31000000"] * 3 + [b"31212000", b"1", b"3", b"1"]
        DATA = [b"0"] * (nees.SNAPSHOT.itemsize // 8 - len(FIELDS))

        def trace(IDENTITY):
            return HEADER + OUTPUT + b"# " + b" ".join(IDENTITY + DATA)

        NOW, ROWS = nees.read_trace(trace(FIELDS))
        nees.check_epoch(ROWS[0], 31000000, NOW)
        for I, VALUE in enumerate(FIELDS):
            # Each changed token rounds to the original value in binary64.
            BAD = VALUE + b".00000000000000001"
            with SELF.subTest(field=I), SELF.assertRaises(ValueError):
                nees.read_trace(trace(FIELDS[:I] + [BAD] + FIELDS[I + 1:]))
        for VALUE in OUTPUT.split():
            with SELF.subTest(clock=VALUE), SELF.assertRaises(ValueError):
                nees.read_trace(trace(FIELDS).replace(VALUE, VALUE + b".0000000001", 1))

        for BAD in (b"1.00000000000000001", b"1e-400", b"9007199254740993"):
            with SELF.subTest(flag=BAD), SELF.assertRaises(ValueError):
                nees.read_trace(b"time fusion hp\n31212000 31000000 " + BAD)

    def test_high_finite_scores_still_report_a_decision(SELF):
        RESULT = nees.compare([1e308] * TRIALS, 3)
        SELF.assertEqual((RESULT["status"], RESULT["direction"]), ("review", "high"))
        SELF.assertEqual(RESULT["mean_per_dimension"], 1e308 / 3)

    def test_joint_covariance_is_invariant_under_consistent_change_of_coordinates(SELF):
        ERROR = np.arange(1, 16, dtype=float)
        TRANSFORM = np.eye(15)
        TRANSFORM[0, 4] = 2.0
        TRANSFORM[4, 4] = 0.5
        P = TRANSFORM @ TRANSFORM.T
        EXPECTED = sum(i * i for i in range(1, 16))
        SELF.assertAlmostEqual(nees.nees(TRANSFORM @ ERROR, P), EXPECTED)
        SELF.assertNotAlmostEqual(nees.nees(ERROR, P), EXPECTED)
        SELF.assertNotAlmostEqual(nees.nees(TRANSFORM @ ERROR, np.diag(P.diagonal())), EXPECTED)

    def test_right_error_and_working_origin(SELF):
        TRUTH, _, _ = motion("turn")
        INDEX = 36 * HZ
        ROW = np.zeros((), dtype=nees.SNAPSHOT)
        ROW["located"] = 1
        ROW["axes"] = AXES
        ROW["origin"] = ORIGIN + 2 * AXES[2]
        ROW["p"] = TRUTH["position"][INDEX]
        ROW["v"] = [0, 12, 0]
        ROW["bias"] = np.arange(6)
        BIAS = np.zeros((INDEX + 1, 6))
        # True yaw is +90 degrees. Compose an extra +30 degree body roll.
        C, S = np.cos(np.pi / 12), np.sin(np.pi / 12)
        for SIGN in (-1, 1):
            ROW["q"] = SIGN * np.array([C, S, S, C]) / np.sqrt(2)
            ERROR = nees.state_error(ROW, TRUTH, BIAS, INDEX)
            np.testing.assert_allclose(ERROR[:3], [0, 0, -2], atol=2e-9)
            np.testing.assert_allclose(ERROR[3:9], [0, 0, 0, -np.pi / 6, 0, 0], atol=2e-14)
            np.testing.assert_array_equal(ERROR[9:], -np.arange(6))

        ROW["axes"] = np.eye(3)
        with SELF.assertRaisesRegex(ValueError, "axes"):
            nees.state_error(ROW, TRUTH, BIAS, INDEX)

    def test_snapshot_identity_and_clock(SELF):
        TRUTH, _, _ = motion("straight")
        BIAS = np.zeros((len(TRUTH["time"]), 6))
        ROWS = np.zeros(4, dtype=nees.SNAPSHOT)
        TIME = START_US + np.array(nees.EPOCHS) * 1000000
        ROWS["fusion"] = ROWS["completed"] = ROWS["covariance"] = TIME
        ROWS["output"] = TIME + 212000
        ROWS["session"] = ROWS["located"] = 1
        ROWS["origin"], ROWS["axes"] = ORIGIN, AXES
        ROWS["P"] = np.eye(15)
        ROWS["q"][:, 0] = 1
        OUTPUT = {"fusion": TIME, "time": TIME + 212000}

        EXPECTED = nees.snapshots(ROWS, OUTPUT, TRUTH, BIAS)
        SELF.assertEqual(list(EXPECTED), [30, 36, 41, 55])
        SELF.assertEqual(EXPECTED[30]["velocity"], 144)
        for FIELD in ("covariance", "completed", "session", "output"):
            BAD = ROWS.copy()
            BAD[FIELD][0] += 1
            RESULT = nees.snapshots(BAD, OUTPUT, TRUTH, BIAS)
            SELF.assertIsInstance(RESULT[30]["joint"], str)
            SELF.assertEqual(RESULT[36], EXPECTED[36])

        for FIELD, VALUE in (("located", 2), ("located", np.nan), ("frame", 2**53), ("frame", .5)):
            BAD = ROWS.copy()
            BAD[FIELD][0] = VALUE
            RESULT = nees.snapshots(BAD, OUTPUT, TRUTH, BIAS)
            SELF.assertTrue(all(isinstance(V, str) for V in RESULT[30].values()))
            SELF.assertEqual(RESULT[36], EXPECTED[36])

        # One matching fusion record does not make a duplicated current epoch unambiguous.
        DUPLICATE = {"time": np.append(OUTPUT["time"], OUTPUT["time"][0]),
                     "fusion": np.append(TIME, TIME[0] + 4000)}
        RESULT = nees.snapshots(ROWS, DUPLICATE, TRUTH, BIAS)
        SELF.assertIsInstance(RESULT[30]["joint"], str)
        SELF.assertEqual(RESULT[36], EXPECTED[36])

        ROWS[1]["origin"] += AXES[2]
        SELF.assertIn("Frame", nees.snapshots(ROWS, OUTPUT, TRUTH, BIAS)[36]["joint"])
        ROWS[1:]["frame"] += 1
        ROWS[1:]["origin"] = ROWS[1]["origin"]
        SELF.assertIsInstance(nees.snapshots(ROWS, OUTPUT, TRUTH, BIAS)[36]["joint"], float)
        ROWS[0]["fusion"] = TIME[1]
        RESULT = nees.snapshots(ROWS, OUTPUT, TRUTH, BIAS)
        for SECOND in (30, 36):
            SELF.assertIn("Missing or duplicate", RESULT[SECOND]["joint"])

    def test_score_overflow_does_not_invalidate_independent_blocks(SELF):
        ERROR = np.zeros(15)
        ERROR[0] = 1e200
        SCORES = nees.group_scores(ERROR, np.eye(15))
        for GROUP in ("position", "joint"):
            SELF.assertIn("Non-finite", SCORES[GROUP])
        SELF.assertEqual(SCORES["velocity"], 0)

    def test_nonzero_error_does_not_score_as_perfect_after_underflow(SELF):
        ERROR = np.zeros(15)
        ERROR[0] = 1e-200
        SCORES = nees.group_scores(ERROR, np.eye(15))
        for GROUP in ("position", "joint"):
            SELF.assertIn("Underflow", str(SCORES[GROUP]))
        SELF.assertEqual(SCORES["velocity"], 0)

    def test_fixed_plan_rejects_duplicate_or_missing_seeds(SELF):
        JOBS = [list(JOB) for JOB in plan(False)]
        SELF.assertEqual(plan(False, "stress"), plan(False, "correlated"))
        SEEDS = [J[-1] for MODEL in ("stress", "log-scaled") for PILOT in (True, False) for J in plan(PILOT, MODEL)]
        SELF.assertEqual(len(set(SEEDS)), 2 * (1536 + 6))
        SELF.assertEqual({J[-1] for J in plan(False, "log-scaled")}, set(range(3072, 4608)))
        with SELF.assertRaisesRegex(ValueError, "identities"):
            nees.check_plan({"model": "log-scaled", "pilot": False, "trials": JOBS})
        for BAD in (JOBS[:-1], JOBS[:-1] + JOBS[:1]):
            with SELF.assertRaisesRegex(ValueError, "identities"):
                nees.check_plan({"model": "stress", "pilot": False, "trials": BAD})
        with SELF.assertRaisesRegex(ValueError, "sensor model"):
            nees.check_plan({"model": "unknown", "pilot": False, "trials": JOBS})

    def test_statistical_intervals_and_missing_runs(SELF):
        # Independently checked with the finite Erlang survival sum for even degrees of freedom.
        for D, VALUES in ((3, [0.827607818083711, 1.192863186230100]),
                          (15, [0.920401719960859, 1.083693995057898])):
            LO, HI = nees.interval(D)
            np.testing.assert_allclose([LO, HI], VALUES, rtol=0, atol=1e-13)
            for BOUND in (LO, HI):
                SELF.assertEqual(nees.compare([BOUND * D] * TRIALS, D)["status"], "inside")
            for OUTSIDE, DIRECTION in ((LO - 1e-8, "low"), (HI + 1e-8, "high")):
                RESULT = nees.compare([OUTSIDE * D] * TRIALS, D)
                SELF.assertEqual(RESULT["status"], "review")
                SELF.assertEqual(RESULT["direction"], DIRECTION)
            SELF.assertEqual(nees.compare([D] * (TRIALS - 1), D)["status"], "incomplete")
            SELF.assertEqual(nees.compare([D] * TRIALS + [D], D)["status"], "incomplete")
            SELF.assertEqual(nees.compare([D] * (TRIALS - 1) + ["missing"], D)["status"], "incomplete")

    def test_no_time_pooling_or_filtering_by_service(SELF):
        SCORES = {T: {G: (15 if G == "joint" else 3) for G in nees.GROUPS} for T in nees.EPOCHS}
        ROW = {"service_error": "Unavailable heading", "scores": SCORES}
        RESULT = nees.summarize([ROW] * 256)
        SELF.assertEqual(len(RESULT) * 6, 144)
        SELF.assertTrue(all(C["status"] == "inside" for C in RESULT.values()))
        RESULT = nees.summarize([ROW] * 64)
        SELF.assertTrue(all(C["status"] == "incomplete" for C in RESULT.values()))
        RESULT = nees.summarize([ROW] * 255 + [{"failure": "No INS output"}])
        SELF.assertEqual(RESULT["30/joint"]["missing"], {"No INS output": 1})


if __name__ == "__main__":
    unittest.main()
