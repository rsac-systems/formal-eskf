#!/usr/bin/env python3
"""Run one PX4 SIH scenario and retain its inputs, flight log and execution record."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import numpy as np
from pymavlink import mavutil

import scenarios


class Flight:
    def __init__(SELF, ARGS):
        SELF.args = ARGS
        SELF.build = ARGS.px4 / "build/px4_sitl_formal_eskf"
        SELF.output = ARGS.output.resolve()
        SELF.output.mkdir(parents=True, exist_ok=False)
        SELF.rootfs = SELF.output / "rootfs"
        SELF.rootfs.mkdir()
        SELF.connection = None
        SELF.target = ARGS.instance + 1
        SELF.messages = {}
        SELF.clock_message = "LOCAL_POSITION_NED"
        SELF.acks = {}
        SELF.last_heartbeat_s = 0.
        SELF.last_setpoint_s = 0.
        SELF.setpoint = None
        SELF.manual = None
        SELF.last_manual_s = 0.
        SELF.events = []
        SELF.samples = []
        SELF.started = time.monotonic()
        SELF.process = None

    def event(SELF, TEXT):
        ENTRY = {"wall_s": round(time.monotonic() - SELF.started, 3), "event": TEXT}
        SELF.events.append(ENTRY)
        print(json.dumps(ENTRY), flush=True)

    def simulation_time_us(SELF):
        ITEM = SELF.messages.get(SELF.clock_message)
        if not ITEM or time.monotonic() - ITEM[0] > 1.:
            raise RuntimeError(f"{SELF.clock_message} clock is missing or stale")
        return int(ITEM[1].time_boot_ms) * 1000

    def mark(SELF, RESULT, NAME):
        SELF.pump(0.1)
        RESULT.setdefault("milestones_us", {})[NAME] = SELF.simulation_time_us()
        SELF.event(NAME)

    def observe(SELF, DURATION):
        """Keep communications alive while allowing the real failsafe to act."""
        END = SELF.simulation_time_us() + round(DURATION * 1e6)
        DEADLINE = time.monotonic() + max(30., 5. * DURATION)
        while SELF.simulation_time_us() < END:
            SELF.pump(0.1)
            if time.monotonic() > DEADLINE:
                raise RuntimeError("Simulation failed to advance")
            ITEM = SELF.messages.get("HEARTBEAT")
            if not ITEM or time.monotonic() - ITEM[0] > 3.:
                raise RuntimeError("Heartbeat missing or stale")

    def cli(SELF, MODULE, *ARGS):
        COMMAND = [str(SELF.build / "bin" / f"px4-{MODULE}"), "--instance", str(SELF.args.instance), *ARGS]
        DEADLINE = time.monotonic() + 10.
        with subprocess.Popen(COMMAND, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as PROCESS:
            try:
                while True:
                    try:
                        STDOUT, STDERR = PROCESS.communicate(timeout=.05)
                        return {"command": [MODULE, *ARGS], "returncode": PROCESS.returncode,
                                "output": STDOUT + STDERR}
                    except subprocess.TimeoutExpired:
                        if time.monotonic() >= DEADLINE:
                            raise subprocess.TimeoutExpired(COMMAND, 10)
                        if SELF.connection is not None and MODULE != "shutdown":
                            SELF.pump(.05)
            finally:
                if PROCESS.poll() is None:
                    PROCESS.kill()
                    PROCESS.communicate()

    def pump(SELF, DURATION):
        END = time.monotonic() + DURATION
        while time.monotonic() < END:
            NOW = time.monotonic()
            if SELF.process and SELF.process.poll() is not None:
                raise RuntimeError(f"PX4 exited early ({SELF.process.returncode})")
            if NOW - SELF.last_heartbeat_s > 0.5:
                SELF.connection.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                SELF.last_heartbeat_s = NOW
            if SELF.setpoint is not None and NOW - SELF.last_setpoint_s >= 0.05:
                X, Y, Z, YAW = SELF.setpoint
                # position + yaw, with velocity/acceleration/yaw-rate ignored
                MASK = 0b100111111000
                SELF.connection.mav.set_position_target_local_ned_send(
                    int((NOW - SELF.started) * 1000), SELF.target, 1,
                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, MASK,
                    X, Y, Z, 0., 0., 0., 0., 0., 0., YAW, 0.)
                SELF.last_setpoint_s = NOW
            if SELF.manual is not None and NOW - SELF.last_manual_s >= 0.05:
                SELF.connection.mav.manual_control_send(SELF.target, *SELF.manual, 0)
                SELF.last_manual_s = NOW
            MSG = SELF.connection.recv_match(blocking=True, timeout=0.02)
            if MSG is None or MSG.get_srcSystem() != SELF.target:
                continue
            KIND = MSG.get_type()
            SELF.messages[KIND] = (NOW, MSG)
            if KIND == "COMMAND_ACK":
                SELF.acks[MSG.command] = MSG.result
            elif KIND == "STATUSTEXT":
                SELF.event(f"PX4: {MSG.text}")
            elif KIND == "LOCAL_POSITION_NED":
                SELF.samples.append({"wall_s": NOW - SELF.started, "time_boot_ms": MSG.time_boot_ms,
                                     "x": MSG.x, "y": MSG.y, "z": MSG.z,
                                     "vx": MSG.vx, "vy": MSG.vy, "vz": MSG.vz,
                                     "setpoint": SELF.setpoint})

    def command(SELF, COMMAND, PARAMS, ACCEPTED=(mavutil.mavlink.MAV_RESULT_ACCEPTED,)):
        SELF.acks.pop(COMMAND, None)
        PARAMS = list(PARAMS) + [0.] * (7 - len(PARAMS))
        for ATTEMPT in range(3):
            SELF.connection.mav.command_long_send(SELF.target, 1, COMMAND, ATTEMPT, *PARAMS)
            END = time.monotonic() + 3
            while time.monotonic() < END:
                SELF.pump(0.05)
                if COMMAND in SELF.acks:
                    RESULT = SELF.acks.pop(COMMAND)
                    if RESULT not in ACCEPTED:
                        raise RuntimeError(f"Command {COMMAND} rejected: MAV_RESULT={RESULT}")
                    SELF.event(f"command {COMMAND} result={RESULT}")
                    return RESULT
        raise RuntimeError(f"No ACK for command {COMMAND}")

    def wait_for(SELF, PREDICATE, TIMEOUT, DESCRIPTION):
        END = time.monotonic() + TIMEOUT
        while time.monotonic() < END:
            SELF.pump(0.1)
            if PREDICATE():
                SELF.event(DESCRIPTION)
                return
        raise RuntimeError(f"Timed out: {DESCRIPTION}")

    def armed(SELF):
        ITEM = SELF.messages.get("HEARTBEAT")
        return bool(ITEM and ITEM[1].base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def pump_simulation(SELF, DURATION):
        """Sensor expiry uses the SIH clock, which can pause on a busy host."""
        START = SELF.messages["LOCAL_POSITION_NED"][1].time_boot_ms
        TARGET = START + round(DURATION * 1000)
        SELF.wait_for(lambda: SELF.messages["LOCAL_POSITION_NED"][1].time_boot_ms >= TARGET,
                      max(30., 5. * DURATION), f"Simulation advanced {DURATION:g} s")
        return {"start_ms": START, "end_ms": SELF.messages["LOCAL_POSITION_NED"][1].time_boot_ms}

    def phase(SELF, NAME, POINT, DURATION):
        SELF.setpoint = POINT
        SELF.event(f"{NAME}: NED/yaw setpoint {POINT}")
        START = SELF.simulation_time_us()
        DEADLINE = time.monotonic() + max(30., 5. * DURATION)
        ERRORS = []
        while SELF.simulation_time_us() - START < DURATION * 1e6:
            SELF.pump(0.1)
            if time.monotonic() > DEADLINE:
                raise RuntimeError(f"Simulation stalled during {NAME}")
            HB_TIME, HB = SELF.messages["HEARTBEAT"]
            if time.monotonic() - HB_TIME > 3 or not SELF.armed():
                raise RuntimeError(f"Heartbeat stale or disarmed during {NAME}")
            if ((HB.custom_mode >> 16) & 0xff) != 6:
                raise RuntimeError(f"Left OFFBOARD during {NAME}: {HB.custom_mode}")
            ITEM = SELF.messages.get("LOCAL_POSITION_NED")
            if not ITEM or time.monotonic() - ITEM[0] > 1:
                raise RuntimeError("Local position telemetry stale")
            P = ITEM[1]
            if not all(math.isfinite(V) for V in (P.x, P.y, P.z, P.vx, P.vy, P.vz)):
                raise RuntimeError("Non-finite local state")
            if abs(P.x) > 30 or abs(P.y) > 30 or P.z < -15 or P.z > 3:
                raise RuntimeError("Flight exceeded test envelope")
            if SELF.simulation_time_us() - START > (DURATION - 3.) * 1e6:
                ERRORS.append(math.sqrt((P.x - POINT[0])**2 + (P.y - POINT[1])**2 + (P.z - POINT[2])**2))
        RMS = float(np.sqrt(np.mean(np.square(ERRORS))))
        SELF.event(f"{NAME}: final 3 s position tracking RMSE = {RMS:.3f} m")
        if RMS > 1.0:
            raise RuntimeError(f"Tracking error too high in {NAME}: {RMS:.3f} m")
        return {"phase": NAME, "setpoint": POINT, "duration_s": DURATION, "final_tracking_rmse_m": RMS,
                "start_us": START, "end_us": SELF.simulation_time_us()}

    def shutdown(SELF, RESULT):
        """Reap only this run's process, even when the PX4 shutdown command fails."""
        if SELF.process is None or SELF.process.poll() is not None:
            return
        try:
            RESULT["shutdown"] = SELF.cli("shutdown")
        except (OSError, subprocess.TimeoutExpired) as ERROR:
            RESULT["shutdown_error"] = str(ERROR)
        try:
            SELF.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(SELF.process.pid, signal.SIGTERM)
            try:
                SELF.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(SELF.process.pid, signal.SIGKILL)
                SELF.process.wait(timeout=5)

    def prepare(SELF):
        REPO_DIR = Path(__file__).resolve().parents[3]
        subprocess.run([sys.executable, str(REPO_DIR / "apps/px4/scripts/install.py"),
                        "--px4", str(SELF.args.px4), "--check"], check=True)
        with (SELF.output / "build.log").open("w") as BUILD_LOG:
            subprocess.run(["cmake", "--build", str(SELF.build), "--target", "px4", "--parallel", "2"],
                           stdout=BUILD_LOG, stderr=subprocess.STDOUT, check=True)
        ENV = os.environ.copy()
        ENV.update(PX4_SIM_MODEL="sihsim_quadx", PX4_SIMULATOR="sihsim",
                   PX4_PARAM_FESKF_EN="1", PX4_PARAM_SENS_IMU_MODE="1",
                   PX4_PARAM_COM_RC_IN_MODE="4", PX4_PARAM_SDLOG_MODE="1",
                   PX4_PARAM_SDLOG_PROFILE="3")
        if SELF.args.scenario not in ("square", "gnss-recovery"):
            ENV.update(PX4_PARAM_COM_RC_IN_MODE="1", PX4_PARAM_SDLOG_MODE="2")
        shutil.copytree(SELF.build / "etc", SELF.rootfs / "etc")
        scenarios.prepare_logging(SELF.rootfs, BIAS=SELF.args.scenario == "gnss-recovery")
        STARTUP_FILES = ()
        if SELF.args.scenario == "staged-startup":
            STARTUP_FILES = scenarios.prepare_staged_startup(SELF.rootfs)
        elif SELF.args.scenario.startswith("imu-"):
            STARTUP_FILES = scenarios.prepare_imu_failure(SELF.rootfs)
        PROVENANCE = {
            "px4_commit": subprocess.check_output(["git", "-C", str(SELF.args.px4), "rev-parse", "HEAD"], text=True).strip(),
            "package": json.loads((SELF.args.px4 / "src/modules/formal_eskf/package-manifest.json").read_text()),
            "binary_sha256": hashlib.sha256((SELF.build / "bin/px4").read_bytes()).hexdigest(),
            "scenario_id": scenarios.SCENARIOS[SELF.args.scenario][0],
            "logger_topics_sha256": hashlib.sha256((SELF.rootfs / "etc/logging/logger_topics.txt").read_bytes()).hexdigest(),
            "scenario_startup_files": {NAME: hashlib.sha256((SELF.rootfs / NAME).read_bytes()).hexdigest()
                                       for NAME in STARTUP_FILES},
            "startup_timeout_s": SELF.args.startup_timeout,
            "board_config": (SELF.build / "px4_boardconfig.h").read_text(),
            "px4_environment": {KEY: VALUE for KEY, VALUE in ENV.items() if KEY.startswith("PX4_")},
            "px4_diff": subprocess.check_output(["git", "-C", str(SELF.args.px4), "diff", "HEAD"], text=True),
            "test_files": {NAME: hashlib.sha256((Path(__file__).parent / NAME).read_bytes()).hexdigest()
                           for NAME in ("run.py", "scenarios.py", "analyze.py")},
        }
        (SELF.output / "provenance.json").write_text(json.dumps(PROVENANCE, indent=2))
        return ENV

    def save_result(SELF, RESULT):
        RESULT["events"] = SELF.events
        RESULT["wall_duration_s"] = time.monotonic() - SELF.started
        RESULT["ulogs"] = [str(P.relative_to(SELF.output)) for P in SELF.rootfs.glob("log/**/*.ulg")]
        RESULT["ulog_sha256"] = {NAME: hashlib.sha256((SELF.output / NAME).read_bytes()).hexdigest()
                                  for NAME in RESULT["ulogs"]}
        PROVENANCE = SELF.output / "provenance.json"
        RESULT["provenance_sha256"] = hashlib.sha256(PROVENANCE.read_bytes()).hexdigest() if PROVENANCE.exists() else None
        (SELF.output / "flight.json").write_text(json.dumps(RESULT, indent=2, allow_nan=False))
        (SELF.output / "telemetry.json").write_text(json.dumps(SELF.samples, allow_nan=False))

    def record_failure(SELF, ERROR, RESULT):
        RESULT["error"] = str(ERROR)
        SELF.event(f"FAIL: {ERROR}")
        if SELF.process is None or SELF.process.poll() is not None:
            return
        RESULT["failure_status"] = []
        for COMMAND in (("formal_eskf", "status"), ("commander", "status"), ("simulator_sih", "status"),
                        ("logger", "status"), ("listener", "failsafe_flags", "-n", "1")):
            try:
                RESULT["failure_status"].append(SELF.cli(*COMMAND))
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as DIAGNOSTIC_ERROR:
                RESULT["failure_status"].append({"command": COMMAND, "error": str(DIAGNOSTIC_ERROR)})
        if SELF.armed():
            try:
                SELF.command(mavutil.mavlink.MAV_CMD_NAV_LAND, [0., 0., 0., math.nan, math.nan, math.nan, math.nan])
                SELF.setpoint = None
                SELF.wait_for(lambda: not SELF.armed(), 35, "Failure cleanup landed")
            except Exception as CLEANUP_ERROR:
                RESULT["cleanup_error"] = str(CLEANUP_ERROR)

    def run(SELF):
        RESULT = {"result": "fail", "scenario": SELF.args.scenario,
                  "scenario_id": scenarios.SCENARIOS[SELF.args.scenario][0],
                  "simulator": "PX4 SIH quadx", "instance": SELF.args.instance,
                  "normal_arming": True, "phases": []}
        FAILURE = None
        with (SELF.output / "px4.log").open("w") as CONSOLE:
            try:
                ENV = SELF.prepare()
                SELF.connection = mavutil.mavlink_connection(
                    f"udpin:127.0.0.1:{14540 + SELF.args.instance}", source_system=250, source_component=190)
                SELF.process = subprocess.Popen(
                    [str(SELF.build / "bin/px4"), "-d", "-i", str(SELF.args.instance),
                     "-w", str(SELF.rootfs), str(SELF.build / "etc")],
                    cwd=SELF.args.px4, env=ENV, stdout=CONSOLE, stderr=subprocess.STDOUT,
                    start_new_session=True)
                scenarios.execute(SELF, RESULT, ENV)
                RESULT["result"] = "flight_pass_pending_ulog_analysis"
            except Exception as ERROR:
                FAILURE = ERROR
                SELF.record_failure(ERROR, RESULT)
            finally:
                try:
                    SELF.shutdown(RESULT)
                except (OSError, subprocess.TimeoutExpired) as ERROR:
                    RESULT["cleanup_error"] = str(ERROR)
                    RESULT["result"] = "fail"
                    if FAILURE is None:
                        FAILURE = ERROR
                finally:
                    if SELF.connection is not None:
                        SELF.connection.close()
                    SELF.save_result(RESULT)
        if FAILURE:
            raise FAILURE
        return RESULT


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--px4", type=Path, help="PX4 checkout containing the installed and built package")
    PARSER.add_argument("--output", type=Path, help="New evidence directory")
    PARSER.add_argument("--scenario", choices=tuple(scenarios.SCENARIOS), default="square")
    PARSER.add_argument("--list", action="store_true", help="List scenario IDs without building or starting PX4")
    PARSER.add_argument("--instance", type=int, default=1, choices=range(1, 10))
    PARSER.add_argument("--startup-timeout", type=float, default=60., help="Seconds allowed for startup on a busy host (default: 60)")
    PARSER.add_argument("--check-faults", action="store_true", help="After landing, test GNSS/magnetometer rejection, timeouts and recovery")
    ARGS = PARSER.parse_args()
    if ARGS.list:
        for NAME, (ID, DESCRIPTION) in scenarios.SCENARIOS.items():
            print(f"{ID} {NAME}: {DESCRIPTION}")
        return
    if ARGS.px4 is None or ARGS.output is None:
        PARSER.error("--px4 and --output are required for execution")
    if ARGS.check_faults and ARGS.scenario != "square":
        PARSER.error("--check-faults belongs to the square scenario")
    if not math.isfinite(ARGS.startup_timeout) or ARGS.startup_timeout <= 0:
        PARSER.error("--startup-timeout must be finite and positive")
    ARGS.px4 = ARGS.px4.resolve()
    Flight(ARGS).run()


if __name__ == "__main__":
    main()
