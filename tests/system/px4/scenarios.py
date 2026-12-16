"""SIH flight scenarios and the existing post-landing fault checks."""

import json
import math
import os
import re
import time

from pymavlink import mavutil


# Stable acceptance IDs; discovery does not start PX4.
SCENARIOS = {"square": ("S-01", "Normal startup, square flight and landing"),
             "gnss-recovery": ("S-02", "Airborne GNSS interruption and recovery"),
             "staged-startup": ("S-03", "Partial startup, mode eligibility and source withdrawal"),
             "magnetic-recovery": ("S-04.1", "Aided and unaided magnetic outage/recovery"),
             "magnetic-disturbance": ("S-04.2", "Measured field disturbance and correction inhibition"),
             "height-recovery": ("S-05.1", "Independent height outages and recovery"),
             "height-disturbance": ("S-05.2", "Pressure disturbance with retained GNSS height"),
             "imu-timeout": ("S-06.1", "IMU delivery loss and normal module restart"),
             "imu-history-fault": ("S-06.2", "Real IMU discontinuity, latched fault and restart")}

GNSS_RECOVERY = ("gnss_quality_recovery", "gnss_restart", "gnss_after_mag_restart", "gnss_height_recovery")


def execute(FLIGHT, RESULT, ENV):
    if FLIGHT.args.scenario == "staged-startup":
        staged_startup(FLIGHT, RESULT, ENV)
        return
    if FLIGHT.args.scenario not in ("square", "gnss-recovery"):
        FLIGHT.manual = (0, 0, 0, 0)
        await_startup(FLIGHT, ENV)
        if FLIGHT.args.scenario == "magnetic-recovery":
            magnetic_recovery(FLIGHT, RESULT)
        elif FLIGHT.args.scenario == "magnetic-disturbance":
            magnetic_disturbance(FLIGHT, RESULT)
        elif FLIGHT.args.scenario == "height-recovery":
            height_recovery(FLIGHT, RESULT, ENV)
        elif FLIGHT.args.scenario == "height-disturbance":
            height_disturbance(FLIGHT, RESULT)
        else:
            imu_failure(FLIGHT, RESULT, ENV)
        return
    MODEL_INITIAL, DECL_TYPE, SAVED_DECL, EXPECTED_SOURCE = await_startup(FLIGHT, ENV)
    if FLIGHT.args.scenario == "gnss-recovery":
        gnss_recovery(FLIGHT, RESULT)
    else:
        fly_mission(FLIGHT, RESULT)
    check_final_state(FLIGHT, RESULT, MODEL_INITIAL, DECL_TYPE, SAVED_DECL, EXPECTED_SOURCE)
    if FLIGHT.args.check_faults:
        RESULT["ground_fault_checks"] = ground_fault_checks(FLIGHT)


def await_startup(FLIGHT, ENV):
    # Startup topic preparation publishes a zero-epoch invalid sample.
    FLIGHT.wait_for(lambda: "LOCAL_POSITION_NED" in FLIGHT.messages and
                  FLIGHT.messages["LOCAL_POSITION_NED"][1].time_boot_ms > 0 and "HEARTBEAT" in FLIGHT.messages,
                  FLIGHT.args.startup_timeout, "Estimator telemetry available")
    DEADLINE = time.monotonic() + FLIGHT.args.startup_timeout
    while True:
        FLIGHT.pump(1.)
        STATUS = FLIGHT.cli("formal_eskf", "status")["output"]
        if ("initialized=1 fault=0" in STATUS and "qualified=1" in STATUS
                and "pos_active=1 vel_active=1" in STATUS
                and "mag model: available=1" in STATUS):
            break
        if time.monotonic() >= DEADLINE:
            (FLIGHT.output / "startup-failure.txt").write_text(STATUS)
            raise RuntimeError("Navigation qualification did not complete before startup timeout")
    STARTUP = [FLIGHT.cli("formal_eskf", "status"), FLIGHT.cli("listener", "vehicle_local_position", "-n", "1"),
               FLIGHT.cli("listener", "estimator_status", "-n", "1"),
               FLIGHT.cli("commander", "status"), FLIGHT.cli("uorb", "top", "-1")]
    (FLIGHT.output / "startup.json").write_text(json.dumps(STARTUP, indent=2))
    if "initialized=1 fault=0" not in STARTUP[0]["output"]:
        raise RuntimeError("formal-eskf did not initialize cleanly")
    MODEL_INITIAL = magnetic_model_status(STARTUP[0]["output"])
    DECL_TYPE = int(ENV.get("PX4_PARAM_FESKF_DECL_TYPE", "3"))
    SAVED_DECL = float(ENV.get("PX4_PARAM_FESKF_MAG_DECL", "0"))
    EXPECTED_SOURCE = 2 if DECL_TYPE & 1 else 1 if DECL_TYPE & 2 and SAVED_DECL != 0 else 0
    if MODEL_INITIAL["available"] != 1 or MODEL_INITIAL["source"] != EXPECTED_SOURCE:
        raise RuntimeError("WMM availability or configured heading source mismatch")
    if (FLIGHT.build / "bin/px4-ekf2").exists():
        raise RuntimeError("POC build unexpectedly contains EKF2")
    return MODEL_INITIAL, DECL_TYPE, SAVED_DECL, EXPECTED_SOURCE


def prepare_logging(ROOTFS, *, BIAS=False):
    """Log observations and outputs frequently enough to resolve the outage."""
    DIRECTORY = ROOTFS / "etc/logging"
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    TOPICS = (
        "vehicle_attitude", "vehicle_local_position", "vehicle_global_position",
        "vehicle_odometry", "vehicle_attitude_groundtruth", "vehicle_local_position_groundtruth",
        "vehicle_global_position_groundtruth", "vehicle_status", "vehicle_land_detected",
        "vehicle_control_mode", "offboard_control_mode", "failsafe_flags", "estimator_status", "estimator_status_flags",
        "sensor_gps", "vehicle_gps_position", "vehicle_imu", "vehicle_magnetometer", "vehicle_air_data",
        "trajectory_setpoint", "vehicle_command", "vehicle_command_ack", "health_report",
        "manual_control_setpoint", "vehicle_angular_velocity", "vehicle_rates_setpoint",
        "vehicle_attitude_setpoint", "sensor_mag", "sensor_baro", "sensor_accel", "sensor_gyro",
    )
    # These two publications must retain matching sample epochs for the NaN /
    # availability oracle; independent logger decimation can discard one side.
    LINES = [f"{NAME} {0 if NAME in ('vehicle_local_position', 'vehicle_odometry') else 20} 0\n" for NAME in TOPICS]
    if BIAS:
        LINES.append("estimator_sensor_bias 0 0\n")
    # SensorBaroSim owns a multi-instance publication; a restart can allocate
    # the next slot while VehicleAirData still subscribes to the retired one.
    LINES.extend(f"sensor_baro 20 {I}\n" for I in (1, 2))
    (DIRECTORY / "logger_topics.txt").write_text("".join(LINES))


def takeoff(FLIGHT):
    FLIGHT.setpoint = (0., 0., -5., 0.)
    FLIGHT.pump(2.)
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 6., 0.])
    FLIGHT.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1., 0.])
    FLIGHT.wait_for(FLIGHT.armed, 5, "Normally armed (no force flag)")
    FLIGHT.wait_for(lambda: ((FLIGHT.messages["HEARTBEAT"][1].custom_mode >> 16) & 0xff) == 6,
                    5, "OFFBOARD active")


def land(FLIGHT):
    if FLIGHT.armed():
        FLIGHT.command(mavutil.mavlink.MAV_CMD_NAV_LAND, [0., 0., 0., math.nan, math.nan, math.nan, math.nan])
        FLIGHT.setpoint = None
        FLIGHT.wait_for(lambda: not FLIGHT.armed(), 45, "Auto-land completed and automatically disarmed")
    FLIGHT.pump(2.)


def gnss_recovery(FLIGHT, RESULT):
    """Lose GNSS in hover; allow Commander's configured fallback, then restore it."""
    takeoff(FLIGHT)
    RESULT["phases"].append(FLIGHT.phase("takeoff_hover", (0., 0., -5., 0.), 18.))
    status_stage(FLIGHT, RESULT, "baseline", 5.)

    FLIGHT.mark(RESULT, "stop_requested")
    ACTION = FLIGHT.cli("sensor_gps_sim", "stop")
    RESULT["gnss_stop"] = ACTION
    if ACTION["returncode"] != 0:
        raise RuntimeError(f"Could not stop simulated GNSS: {ACTION}")
    FLIGHT.mark(RESULT, "stop_completed")
    FLIGHT.observe(7.)
    status_stage(FLIGHT, RESULT, "outage")

    FLIGHT.mark(RESULT, "restart_requested")
    ACTION = FLIGHT.cli("sensor_gps_sim", "start")
    RESULT["gnss_start"] = ACTION
    if ACTION["returncode"] != 0:
        raise RuntimeError(f"Could not restart simulated GNSS: {ACTION}")
    FLIGHT.mark(RESULT, "restart_completed")
    FLIGHT.observe(35.)
    status_stage(FLIGHT, RESULT, "recovery", 5.)
    FLIGHT.mark(RESULT, "observation_end")
    # Landing is cleanup. The separate square-flight acceptance retains its
    # ground-contact criterion; this scenario does not qualify contact physics.
    land(FLIGHT)


def listener_integer(OUTPUT, NAME):
    MATCH = re.search(rf"^\s*{NAME}:\s+(\d+)", OUTPUT, re.MULTILINE)
    if MATCH is None:
        raise RuntimeError(f"Missing {NAME} in listener output")
    return int(MATCH[1])


def magnetic_model_status(OUTPUT):
    MATCH = re.search(r"mag model: available=(\d+) checks=(\d+) model_revision=(\d+) "
                      r"heading_revision=(\d+) source=(\d+) unavailable=(\d+)", OUTPUT)
    if MATCH is None:
        raise RuntimeError("Missing magnetic model status")
    return dict(zip(("available", "checks", "model_revision", "heading_revision", "source", "unavailable"),
                    map(int, MATCH.groups())))


def check_gravity(NAME, HEIGHT, FLAGS, GRAVITY_ENABLED):
    PASSED = True
    GRAVITY = re.search(r"gravity: enabled=(\d+) tilt=(\d+) active=(\d+) samples=(\d+) fused=(\d+)",
                        HEIGHT["output"])
    if not GRAVITY:
        raise RuntimeError("Missing gravity diagnostics")
    ENABLED, TILT, ACTIVE, SAMPLES, FUSED = map(int, GRAVITY.groups())
    PASSED = PASSED and ENABLED == int(GRAVITY_ENABLED) and TILT == 1 and SAMPLES > 0
    if not GRAVITY_ENABLED:
        PASSED = PASSED and ACTIVE == 0 and FUSED == 0
    elif NAME in ("invalid_gnss_stop", "gnss_timeout", "mag_unaided"):
        PASSED = PASSED and ACTIVE == 1 and FUSED > 0
    elif NAME in GNSS_RECOVERY:
        PASSED = PASSED and ACTIVE == 0
    PASSED = PASSED and f"cs_gravity_vector: {bool(ACTIVE)}" in FLAGS["output"]
    return PASSED


def source_reset_counts(OUTPUT):
    COUNTS = {}
    for NAME in ("GNSS position", "GNSS velocity", "magnetic"):
        MATCH = re.search(rf"{re.escape(NAME)}: [^\n]*\bresets=(\d+)", OUTPUT)
        if MATCH is None:
            raise RuntimeError(f"Missing source reset diagnostics: {NAME}")
        COUNTS[NAME] = int(MATCH[1])
    return COUNTS


def check_gnss(NAME, LOCAL, STATUS, FLAGS, PREVIOUS_POSITION_RESET, PREVIOUS_VELOCITY_RESET, SOURCE_RESETS):
    PASSED = True
    POSITION_RESET = listener_integer(LOCAL["output"], "xy_reset_counter")
    VELOCITY_RESET = listener_integer(LOCAL["output"], "vxy_reset_counter")
    EXPECTED = int(NAME in GNSS_RECOVERY)
    PASSED = PASSED and SOURCE_RESETS["GNSS position"] == EXPECTED and SOURCE_RESETS["GNSS velocity"] == EXPECTED
    if NAME in GNSS_RECOVERY:
        # Output-frame mapping can add reset notifications to one real source reset.
        PASSED = PASSED and (POSITION_RESET - PREVIOUS_POSITION_RESET) % 256 > 0
        PASSED = PASSED and (VELOCITY_RESET - PREVIOUS_VELOCITY_RESET) % 256 > 0
    else:
        PASSED = PASSED and POSITION_RESET == PREVIOUS_POSITION_RESET
        PASSED = PASSED and VELOCITY_RESET == PREVIOUS_VELOCITY_RESET
    PASSED = PASSED and listener_integer(STATUS["output"], "reset_count_pos_ne") == POSITION_RESET
    PASSED = PASSED and listener_integer(STATUS["output"], "reset_count_vel_ne") == VELOCITY_RESET
    if NAME.startswith("invalid_gnss"):
        # Simulator publishes no fix, zero satellites, bad accuracy and DOP.
        PASSED = PASSED and listener_integer(STATUS["output"], "gps_check_fail_flags") & 0x3f == 0x3f
    if NAME in ("invalid_gnss_grace", "gnss_gap_grace", "invalid_gnss_invalid", "gnss_gap_invalid"):
        PASSED = PASSED and "cs_gnss_pos: True" in FLAGS["output"] and "cs_gnss_vel: True" in FLAGS["output"]
        PASSED = PASSED and "dead_reckoning: True" in LOCAL["output"]
    if NAME in ("invalid_gnss_stop", "gnss_timeout"):
        PASSED = PASSED and "cs_gnss_pos: False" in FLAGS["output"] and "cs_gnss_vel: False" in FLAGS["output"]
    return PASSED


def check_magnetic(NAME, LOCAL, STATUS, FLAGS, ATTITUDE, PREVIOUS_HEADING_RESET, SOURCE_RESETS):
    PASSED = True
    HEADING_RESET = listener_integer(LOCAL["output"], "heading_reset_counter")
    EXPECTED_RESETS = int(NAME == "mag_unaided_restart")
    PASSED = PASSED and SOURCE_RESETS["magnetic"] == EXPECTED_RESETS
    if NAME not in GNSS_RECOVERY:
        PASSED = PASSED and (HEADING_RESET - PREVIOUS_HEADING_RESET) % 256 == EXPECTED_RESETS
    # A GNSS position reset can also change the point-local output attitude.
    # Physical magnetic resets are counted independently above.
    PASSED = PASSED and listener_integer(ATTITUDE["output"], "quat_reset_counter") == HEADING_RESET
    PASSED = PASSED and listener_integer(STATUS["output"], "reset_count_quat") == HEADING_RESET
    PASSED = PASSED and "cs_mag_3d: False" in FLAGS["output"]
    if NAME.startswith("mag_"):
        ACTIVE = NAME not in ("mag_timeout", "mag_unaided_timeout")
        ALIGNED = NAME != "mag_unaided_timeout"
        PASSED = PASSED and f"cs_mag: {ACTIVE}" in FLAGS["output"]
        PASSED = PASSED and f"cs_mag_hdg: {ACTIVE}" in FLAGS["output"]
        PASSED = PASSED and f"cs_yaw_align: {ALIGNED}" in FLAGS["output"]
        if ACTIVE:
            PASSED = PASSED and "cs_mag_heading_consistent: True" in FLAGS["output"]
    return PASSED


def check_height(NAME, LOCAL, STATUS, GLOBAL, HEIGHT, PREVIOUS_HEIGHT_RESET):
    PASSED = True
    HEIGHT_RESET = listener_integer(LOCAL["output"], "z_reset_counter")
    PASSED = PASSED and (HEIGHT_RESET - PREVIOUS_HEIGHT_RESET) % 256 == int(NAME in GNSS_RECOVERY)
    PASSED = PASSED and listener_integer(GLOBAL["output"], "alt_reset_counter") == HEIGHT_RESET
    PASSED = PASSED and listener_integer(STATUS["output"], "reset_count_pod_d") == HEIGHT_RESET
    if NAME in GNSS_RECOVERY:
        LOCAL_DELTA = float(re.search(r"\bdelta_z:\s+([^\s]+)", LOCAL["output"])[1])
        GLOBAL_DELTA = float(re.search(r"\bdelta_alt:\s+([^\s]+)", GLOBAL["output"])[1])
        PASSED = PASSED and abs(LOCAL_DELTA + GLOBAL_DELTA) < 1e-4
    HEIGHT_EXPECTATIONS = {
        "baro_timeout": "height: ref=1 baro=0 gnss=1",
        "baro_restart": "height: ref=1 baro=1 gnss=1",
        "gnss_height_fallback": "height: ref=0 baro=1 gnss=0",
        "all_height_timeout": "height: ref=2 baro=0 gnss=0",
        "baro_height_recovery": "height: ref=0 baro=1 gnss=0",
        "gnss_height_recovery": "height: ref=1 baro=1 gnss=1",
    }
    if NAME in HEIGHT_EXPECTATIONS:
        PASSED = PASSED and HEIGHT_EXPECTATIONS[NAME] in HEIGHT["output"]
    return PASSED


def ground_fault_checks(FLIGHT):
    """Exercise actual simulated sensor publishers, with the vehicle disarmed."""
    if FLIGHT.armed():
        raise RuntimeError("Ground fault checks require a disarmed vehicle")
    CHECKS = []
    STEPS = [
        ("invalid_gnss_grace", ("param", "set", "SIM_GPS_USED", "0"), 2., "xy_valid: True"),
        ("invalid_gnss_invalid", ("formal_eskf", "status"), 3.5, "xy_valid: False"),
        ("invalid_gnss_stop", ("formal_eskf", "status"), 3., "xy_valid: False"),
        ("gnss_quality_recovery", ("param", "set", "SIM_GPS_USED", "10"), 4., "xy_valid: True"),
        ("gnss_gap_grace", ("sensor_gps_sim", "stop"), 2., "xy_valid: True"),
        ("gnss_gap_invalid", ("formal_eskf", "status"), 3.5, "xy_valid: False"),
        ("gnss_timeout", ("formal_eskf", "status"), 3., "xy_valid: False"),
        ("gnss_restart", ("sensor_gps_sim", "start"), 4., "xy_valid: True"),
        ("mag_timeout", ("sensor_mag_sim", "stop"), 3., "heading_good_for_control: False"),
        ("mag_restart", ("sensor_mag_sim", "start"), 4., "heading_good_for_control: True"),
        ("mag_unaided", ("sensor_gps_sim", "stop"), 8.5, "xy_valid: False"),
        ("mag_unaided_timeout", ("sensor_mag_sim", "stop"), 1.5, "heading_good_for_control: False"),
        ("mag_unaided_restart", ("sensor_mag_sim", "start"), 2., "heading_good_for_control: True"),
        ("gnss_after_mag_restart", ("sensor_gps_sim", "start"), 4., "xy_valid: True"),
        ("baro_timeout", ("sensor_baro_sim", "stop"), 0.6, "z_valid: True"),
        ("baro_restart", ("sensor_baro_sim", "start"), 2., "z_valid: True"),
        ("gnss_height_fallback", ("sensor_gps_sim", "stop"), 1.2, "z_valid: True"),
        ("all_height_timeout", ("sensor_baro_sim", "stop"), 5.2, "z_valid: False"),
        ("baro_height_recovery", ("sensor_baro_sim", "start"), 2., "z_valid: True"),
        ("gnss_height_recovery", ("sensor_gps_sim", "start"), 4., "xy_valid: True"),
    ]
    BASELINE = FLIGHT.cli("listener", "vehicle_local_position", "-n", "1")["output"]
    PREVIOUS_POSITION_RESET = listener_integer(BASELINE, "xy_reset_counter")
    PREVIOUS_VELOCITY_RESET = listener_integer(BASELINE, "vxy_reset_counter")
    PREVIOUS_HEADING_RESET = listener_integer(BASELINE, "heading_reset_counter")
    PREVIOUS_HEIGHT_RESET = listener_integer(BASELINE, "z_reset_counter")
    PREVIOUS_SOURCE_RESETS = source_reset_counts(FLIGHT.cli("formal_eskf", "status")["output"])
    GRAVITY_ENABLED = int(os.environ.get("PX4_PARAM_FESKF_GRAV_EN", "1")) != 0
    try:
        for NAME, COMMAND, DURATION, EXPECTED in STEPS:
            ACTION = FLIGHT.cli(*COMMAND)
            if ACTION["returncode"] != 0:
                raise RuntimeError(f"Fault injection failed: {ACTION}")
            ELAPSED = FLIGHT.pump_simulation(DURATION)
            LOCAL = FLIGHT.cli("listener", "vehicle_local_position", "-n", "1")
            RECOVERY = []
            if NAME in GNSS_RECOVERY:
                # A long gap can produce a failing stationary-speed LPF sample.
                # Wait for real health recovery, never bypass its checks/timer.
                for ATTEMPT in range(40):
                    DIAGNOSTICS = FLIGHT.cli("formal_eskf", "status")
                    RECOVERY.append({"local": LOCAL, "diagnostics": DIAGNOSTICS})
                    if EXPECTED in LOCAL["output"]:
                        break
                    if listener_integer(LOCAL["output"], "xy_reset_counter") != PREVIOUS_POSITION_RESET:
                        raise RuntimeError("Position reset occurred before recovery")
                    if listener_integer(LOCAL["output"], "vxy_reset_counter") != PREVIOUS_VELOCITY_RESET:
                        raise RuntimeError("Velocity reset occurred before recovery")
                    FLIGHT.pump_simulation(0.5)
                    LOCAL = FLIGHT.cli("listener", "vehicle_local_position", "-n", "1")
            STATUS = FLIGHT.cli("listener", "estimator_status", "-n", "1")
            FLAGS = FLIGHT.cli("listener", "estimator_status_flags", "-n", "1")
            ATTITUDE = FLIGHT.cli("listener", "vehicle_attitude", "-n", "1")
            GLOBAL = FLIGHT.cli("listener", "vehicle_global_position", "-n", "1")
            HEIGHT = FLIGHT.cli("formal_eskf", "status")
            SOURCE_RESETS = source_reset_counts(HEIGHT["output"])
            RESET_CHANGES = {KEY: COUNT - PREVIOUS_SOURCE_RESETS[KEY] for KEY, COUNT in SOURCE_RESETS.items()}
            RESULTS = {
                "local_validity": EXPECTED in LOCAL["output"],
                "gravity": check_gravity(NAME, HEIGHT, FLAGS, GRAVITY_ENABLED),
                "gnss": check_gnss(NAME, LOCAL, STATUS, FLAGS, PREVIOUS_POSITION_RESET,
                                   PREVIOUS_VELOCITY_RESET, RESET_CHANGES),
                "magnetic": check_magnetic(NAME, LOCAL, STATUS, FLAGS, ATTITUDE, PREVIOUS_HEADING_RESET, RESET_CHANGES),
                "height": check_height(NAME, LOCAL, STATUS, GLOBAL, HEIGHT, PREVIOUS_HEIGHT_RESET),
            }
            PASSED = all(RESULTS.values())
            PREVIOUS_SOURCE_RESETS = SOURCE_RESETS
            PREVIOUS_POSITION_RESET = listener_integer(LOCAL["output"], "xy_reset_counter")
            PREVIOUS_VELOCITY_RESET = listener_integer(LOCAL["output"], "vxy_reset_counter")
            PREVIOUS_HEADING_RESET = listener_integer(LOCAL["output"], "heading_reset_counter")
            PREVIOUS_HEIGHT_RESET = listener_integer(LOCAL["output"], "z_reset_counter")
            CHECKS.append({"name": NAME, "pass": PASSED, "checks": RESULTS, "expected": EXPECTED, "simulation_time": ELAPSED,
                           "action": ACTION, "local": LOCAL, "status": STATUS, "flags": FLAGS, "attitude": ATTITUDE,
                           "recovery": RECOVERY, "global": GLOBAL, "height": HEIGHT,
                           "source_reset_changes": RESET_CHANGES})
            FLIGHT.event(f"ground fault check {NAME}: {'PASS' if PASSED else 'FAIL'}")
            if not PASSED:
                raise RuntimeError(f"Sensor state, diagnostics or reset assertion failed after {NAME}")
    finally:
        (FLIGHT.output / "faults.json").write_text(json.dumps(CHECKS, indent=2))
    return CHECKS


def fly_mission(FLIGHT, RESULT):
    takeoff(FLIGHT)
    POINTS = [("takeoff_hover", (0., 0., -5., 0.), 18.),
              ("north", (8., 0., -5., 0.), 12.),
              ("east_yaw", (8., 8., -5., math.pi / 4), 12.),
              ("south", (0., 8., -5., math.pi / 4), 12.),
              ("return_hover", (0., 0., -5., 0.), 12.)]
    for NAME, POINT, DURATION in POINTS:
        RESULT["phases"].append(FLIGHT.phase(NAME, POINT, DURATION))
    land(FLIGHT)


def check_final_state(FLIGHT, RESULT, MODEL_INITIAL, DECL_TYPE, SAVED_DECL, EXPECTED_SOURCE):
    RESULT["final_status"] = FLIGHT.cli("formal_eskf", "status")
    if "fault=0" not in RESULT["final_status"]["output"] or "estimator_errors=0" not in RESULT["final_status"]["output"]:
        raise RuntimeError("Estimator reported a numerical failure")
    MODEL_FINAL = magnetic_model_status(RESULT["final_status"]["output"])
    RESULT["magnetic_model"] = {"initial": MODEL_INITIAL, "final": MODEL_FINAL,
                                "declination_type": DECL_TYPE, "saved_declination_deg": SAVED_DECL}
    if MODEL_FINAL["checks"] <= MODEL_INITIAL["checks"] or MODEL_FINAL["source"] != EXPECTED_SOURCE:
        raise RuntimeError("Periodic WMM lookup did not advance or rewrote heading-source selection")
    if not DECL_TYPE & 1 and MODEL_FINAL["heading_revision"] != MODEL_INITIAL["heading_revision"]:
        raise RuntimeError("Health-only WMM lookup changed the observation reference")


def await_fields(FLIGHT, TOPIC, FIELDS):
    """Wait for actual published facts; do not supply estimator verdicts."""
    DEADLINE = time.monotonic() + FLIGHT.args.startup_timeout
    while time.monotonic() < DEADLINE:
        FLIGHT.pump(.2)
        MESSAGE = FLIGHT.cli("listener", TOPIC, "-n", "1")
        if MESSAGE["returncode"] == 0 and all(re.search(rf"^\s*{NAME}: {VALUE}\s*$", MESSAGE["output"], re.MULTILINE)
                                               for NAME, VALUE in FIELDS.items()):
            return
    raise RuntimeError(f"Timed out waiting for {TOPIC}: {FIELDS}")


def sensor_action(FLIGHT, RESULT, MODULE, ACTION, NAME=None):
    EVENT = NAME or f"{MODULE}_{ACTION}"
    FLIGHT.mark(RESULT, f"{EVENT}_requested")
    RESPONSE = FLIGHT.cli(MODULE, ACTION)
    RESULT.setdefault("sensor_actions", []).append(RESPONSE)
    if RESPONSE["returncode"] != 0:
        raise RuntimeError(f"Sensor operation failed: {RESPONSE}")
    FLIGHT.mark(RESULT, f"{EVENT}_completed")


def hold_stage(FLIGHT, RESULT, NAME, DURATION=5.):
    FLIGHT.mark(RESULT, f"{NAME}_start")
    FLIGHT.observe(DURATION)
    FLIGHT.mark(RESULT, f"{NAME}_end")


def staged_startup(FLIGHT, RESULT, ENV):
    # Missing required equipment must deny arming, even with usable tilt.
    # Keep SYS_HAS_MAG/BARO at their defaults throughout the scenario.
    FLIGHT.manual = (0, 0, 0, 0)  # MAVLink pitch, roll, throttle, yaw; throttle low.
    FLIGHT.wait_for(lambda: "LOCAL_POSITION_NED" in FLIGHT.messages and
                    FLIGHT.messages["LOCAL_POSITION_NED"][1].time_boot_ms > 0 and "HEARTBEAT" in FLIGHT.messages,
                    FLIGHT.args.startup_timeout, "Partial estimator telemetry available")
    await_fields(FLIGHT, "failsafe_flags", {"attitude_invalid": "False", "angular_velocity_invalid": "False"})
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    FLIGHT.pump(2.)
    FLIGHT.mark(RESULT, "tilt_arm_requested")
    RESULT["tilt_arm_result"] = FLIGHT.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1., 0.],
                                               ACCEPTED=(0, 1, 2, 4))
    hold_stage(FLIGHT, RESULT, "tilt")
    # A nonzero manual stick reaches the real attitude controller while thrust is low.
    FLIGHT.manual = (100, 0, 0, 0)
    hold_stage(FLIGHT, RESULT, "manual_response", 2.)
    FLIGHT.manual = (0, 0, 0, 0)

    sensor_action(FLIGHT, RESULT, "sensor_baro_sim", "start")
    await_fields(FLIGHT, "vehicle_local_position", {"z_valid": "True", "xy_valid": "False"})
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 2., 0.])
    hold_stage(FLIGHT, RESULT, "relative_height")
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])

    sensor_action(FLIGHT, RESULT, "sensor_mag_sim", "start")
    sensor_action(FLIGHT, RESULT, "sensor_gps_sim", "start")
    await_startup(FLIGHT, ENV)
    hold_stage(FLIGHT, RESULT, "navigation_ready")
    takeoff(FLIGHT)
    RESULT["phases"].append(FLIGHT.phase("takeoff_hover", (0., 0., -5., 0.), 18.))
    FLIGHT.manual = (0, 0, 500, 0)
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 3., 0.])
    hold_stage(FLIGHT, RESULT, "position_mode")
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 6., 0.])
    hold_stage(FLIGHT, RESULT, "offboard_mode")
    land(FLIGHT)
    FLIGHT.manual = (0, 0, 0, 0)
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    for MODULE in ("sensor_gps_sim", "sensor_mag_sim", "sensor_baro_sim"):
        sensor_action(FLIGHT, RESULT, MODULE, "stop")
    FLIGHT.observe(12.)
    hold_stage(FLIGHT, RESULT, "withdrawn")
    FLIGHT.observe(1.)  # Retain real logger samples bracketing the final assessment.
    RESULT["final_status"] = FLIGHT.cli("formal_eskf", "status")


def prepare_staged_startup(ROOTFS):
    # Setting these to their compiled default before the airframe is ineffective:
    # its later set-default enables them again. Bind the input exclusion after
    # the pinned airframe's defaults, before any simulated sensor is started.
    NAME = "etc/init.d-posix/airframes/10040_sihsim_quadx"
    PATH = ROOTFS / NAME
    CONTENT = PATH.read_text()
    for SENSOR in ("GPSSIM", "MAGSIM", "BAROSIM"):
        if f"param set-default SENS_EN_{SENSOR} 1" not in CONTENT:
            raise ValueError("Pinned SIH sensor startup changed")
        CONTENT += f"\nparam set SENS_EN_{SENSOR} 0\n"
    PATH.write_text(CONTENT)
    return (NAME,)


def status_stage(FLIGHT, RESULT, NAME, DURATION=3.):
    """Bind real module progress counters to a stable, logged observation phase."""
    FLIGHT.mark(RESULT, f"{NAME}_start")
    BEFORE = FLIGHT.cli("formal_eskf", "status")
    FLIGHT.observe(DURATION)
    AFTER = FLIGHT.cli("formal_eskf", "status")
    FLIGHT.mark(RESULT, f"{NAME}_end")
    RESULT.setdefault("status_stages", {})[NAME] = {"before": BEFORE, "after": AFTER}


def parameter_action(FLIGHT, RESULT, NAME, PARAMETER, VALUE):
    FLIGHT.mark(RESULT, f"{NAME}_requested")
    RESPONSE = FLIGHT.cli("param", "set", PARAMETER, str(VALUE))
    if RESPONSE["returncode"] != 0:
        raise RuntimeError(f"Parameter injection failed: {RESPONSE}")
    RESULT.setdefault("parameter_actions", []).append(RESPONSE)
    FLIGHT.mark(RESULT, f"{NAME}_completed")


def magnetic_recovery(FLIGHT, RESULT):
    takeoff(FLIGHT)
    RESULT["phases"].append(FLIGHT.phase("takeoff_hover", (0., 0., -5., 0.), 18.))
    status_stage(FLIGHT, RESULT, "aided_baseline")
    sensor_action(FLIGHT, RESULT, "sensor_mag_sim", "stop")
    FLIGHT.observe(3.)
    status_stage(FLIGHT, RESULT, "aided_outage")
    sensor_action(FLIGHT, RESULT, "sensor_mag_sim", "start")
    FLIGHT.observe(4.)
    status_stage(FLIGHT, RESULT, "aided_recovery")
    land(FLIGHT)

    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    sensor_action(FLIGHT, RESULT, "sensor_gps_sim", "stop")
    FLIGHT.observe(8.5)
    status_stage(FLIGHT, RESULT, "unaided_baseline")
    sensor_action(FLIGHT, RESULT, "sensor_mag_sim", "stop", "unaided_stop")
    FLIGHT.observe(1.5)
    status_stage(FLIGHT, RESULT, "unaided_outage")
    sensor_action(FLIGHT, RESULT, "sensor_mag_sim", "start", "unaided_restart")
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "unaided_recovery")
    FLIGHT.manual = (100, 0, 0, 0)
    hold_stage(FLIGHT, RESULT, "manual_response", 2.)
    FLIGHT.manual = (0, 0, 0, 0)
    FLIGHT.observe(1.)


def magnetic_disturbance(FLIGHT, RESULT):
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    status_stage(FLIGHT, RESULT, "field_baseline")
    # Pinned SensorMagSim adds this body-X offset in gauss before publication.
    parameter_action(FLIGHT, RESULT, "field_offset", "SIM_MAG_OFFSET_X", 2.)
    try:
        FLIGHT.observe(2.)
        status_stage(FLIGHT, RESULT, "field_disturbed")
    finally:
        parameter_action(FLIGHT, RESULT, "field_restore", "SIM_MAG_OFFSET_X", 0.)
    FLIGHT.observe(3.)
    status_stage(FLIGHT, RESULT, "field_recovery")
    FLIGHT.observe(1.)


def height_recovery(FLIGHT, RESULT, ENV):
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    status_stage(FLIGHT, RESULT, "height_baseline")
    sensor_action(FLIGHT, RESULT, "sensor_baro_sim", "stop")
    FLIGHT.observe(1.)
    status_stage(FLIGHT, RESULT, "gnss_height_only")
    sensor_action(FLIGHT, RESULT, "sensor_baro_sim", "start")
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "height_restored")
    # Keep GPS running through the scorer's 500 ms window after the
    # endpoint so even a low-rate stream can bracket the final sample.
    FLIGHT.observe(.5)
    sensor_action(FLIGHT, RESULT, "sensor_gps_sim", "stop")
    FLIGHT.observe(8.5)
    status_stage(FLIGHT, RESULT, "baro_height_only")
    sensor_action(FLIGHT, RESULT, "sensor_baro_sim", "stop", "all_height_stop")
    FLIGHT.observe(6.)
    status_stage(FLIGHT, RESULT, "no_height")
    sensor_action(FLIGHT, RESULT, "sensor_baro_sim", "start", "baro_return")
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "baro_height_return")
    sensor_action(FLIGHT, RESULT, "sensor_gps_sim", "start")
    await_startup(FLIGHT, ENV)
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "all_height_return")
    FLIGHT.observe(1.)


def height_disturbance(FLIGHT, RESULT):
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    status_stage(FLIGHT, RESULT, "pressure_baseline")
    # Actual pressure offset in Pa, upstream of VehicleAirData's conversion.
    parameter_action(FLIGHT, RESULT, "pressure_offset", "SIM_BARO_OFF_P", 3000.)
    try:
        FLIGHT.observe(.5)
        status_stage(FLIGHT, RESULT, "pressure_disturbed")
    finally:
        parameter_action(FLIGHT, RESULT, "pressure_restore", "SIM_BARO_OFF_P", 0.)
    FLIGHT.observe(3.)
    status_stage(FLIGHT, RESULT, "pressure_recovery")
    FLIGHT.observe(1.)


def imu_failure(FLIGHT, RESULT, ENV):
    FLIGHT.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, [1., 7., 0.])
    # The scenario clock must survive estimator silence. SYSTEM_TIME uses PX4
    # hrt_absolute_time, not a stale LOCAL_POSITION_NED sample or host wall time.
    FLIGHT.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, [2., 100000.])
    FLIGHT.wait_for(lambda: "SYSTEM_TIME" in FLIGHT.messages, 5., "Independent PX4 boot clock available")
    FLIGHT.clock_message = "SYSTEM_TIME"
    status_stage(FLIGHT, RESULT, "imu_baseline")
    FLIGHT.observe(1.)  # Bracket the healthy delayed-status epoch before loss.
    # SIH continues publishing raw IMU/mag/baro/GNSS and advancing lockstep time.
    # Stop the selected-sensor pipeline, not simulator_sih (which owns the clock).
    sensor_action(FLIGHT, RESULT, "sensors", "stop")
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "imu_missing")
    HISTORY_FAULT = FLIGHT.args.scenario == "imu-history-fault"
    if HISTORY_FAULT:
        sensor_action(FLIGHT, RESULT, "sensors", "start")
        FLIGHT.observe(2.)
        status_stage(FLIGHT, RESULT, "imu_latched")
    sensor_action(FLIGHT, RESULT, "formal_eskf", "stop")
    RESULT["stopped_status"] = FLIGHT.cli("formal_eskf", "status")
    if not HISTORY_FAULT:
        sensor_action(FLIGHT, RESULT, "sensors", "start")
    FLIGHT.observe(1.)
    sensor_action(FLIGHT, RESULT, "formal_eskf", "start")
    await_startup(FLIGHT, ENV)
    FLIGHT.observe(2.)
    status_stage(FLIGHT, RESULT, "imu_recovered")
    FLIGHT.observe(1.)


def prepare_imu_failure(ROOTFS):
    # Keep the test's logger/lockstep alive when the selected-IMU pipeline stops.
    # Change only this run's startup copy; raw SIH gyro continues independently.
    NAME = "etc/init.d-posix/rcS"
    PATH = ROOTFS / NAME
    CONTENT = PATH.read_text()
    EXPECTED = 'set LOGGER_ARGS "-p vehicle_imu"'
    if CONTENT.count(EXPECTED) != 1:
        raise ValueError("Pinned formal-eskf logger startup changed")
    PATH.write_text(CONTENT.replace(EXPECTED, 'set LOGGER_ARGS "-p sensor_gyro"'))
    return (NAME,)
