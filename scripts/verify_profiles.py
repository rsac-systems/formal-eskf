#!/usr/bin/env python3
"""Rebuild the contract-selected cross-profile tests using the native case registry."""

import argparse
import itertools
import json
from pathlib import Path
import sys
import tempfile
import time

import verify_tests as native


def profiles():
    # Keep every four-way interaction for composition. Hold unrelated switches
    # at their defaults for each smaller family, including runtime-only ZUPT.
    STATIONARY = dict(test_zero_velocity="tests/runtime/fusion/test_zero_velocity.cpp",
                      test_ins_zero_velocity="tests/runtime/session/test_zero_velocity.cpp")
    for CODEGEN, QUAT, RESET, TILT in itertools.product((1, 0), (0, 1), (0, 1), (1, 0)):
        TARGETS = {"test_eskf_sequence": "tests/core/test_sequence.cpp"}
        # Dispatch checks cover prediction (codegen x attitude) and magnetic
        # correction (codegen x reset x tilt). Keep the unused switches at default.
        if not QUAT or (not RESET and TILT):
            TARGETS["test_codegen"] = "tests/core/test_codegen.cpp"
        if CODEGEN and not RESET:
            TARGETS["test_attitude_regression"] = "tests/benchmark/test_attitude.cpp"
        if not RESET and TILT:
            TARGETS.update(test_eskf_prediction="tests/unit/core/test_prediction.cpp",
                           test_eskf_covariance="tests/core/test_covariance.cpp",
                           test_aggregate_prediction="tests/core/test_aggregate_prediction.cpp",
                           test_ins_accumulation="tests/runtime/session/test_accumulation.cpp")
        if not QUAT:
            TARGETS.update(test_eskf_magnetometer="tests/core/test_magnetometer.cpp",
                           test_magnetometer_fusion="tests/runtime/magnetic/test_fusion.cpp")
            if TILT:
                TARGETS.update(STATIONARY)
                TARGETS.update(test_eskf_injection="tests/core/test_injection_reset.cpp",
                               test_eskf_correction="tests/core/test_correction.cpp",
                               test_navigation_measurement="tests/runtime/gnss/test_measurement.cpp")
        OPTIONS = dict(ESKF_CODEGEN=CODEGEN, ESKF_QUAT_APPROX=QUAT,
                       ESKF_RESET_APPROX=RESET, ESKF_MAG_TILT=TILT, ESKF_ZUPT=1)
        SESSION_DEFAULTS = not QUAT and not RESET and TILT
        if SESSION_DEFAULTS:
            TARGETS.update(test_ins_precision="tests/runtime/session/test_precision.cpp",
                           test_ins_diagnostics="tests/runtime/session/test_diagnostics.cpp",
                           test_gnss_controls="tests/runtime/session/test_gnss_controls.cpp")
        if CODEGEN and SESSION_DEFAULTS:
            SESSION = dict(test_ins_continuity="tests/runtime/session/test_continuity.cpp",
                           test_sensor_faults="tests/runtime/session/test_sensor_faults.cpp",
                           test_navigation_output="tests/runtime/session/test_navigation_output.cpp",
                           test_navigation_configuration="tests/runtime/session/test_navigation_configuration.cpp")
            yield dict(OPTIONS, ESKF_ZUPT=0), SESSION | STATIONARY
            TARGETS.update(SESSION)
            for RATE in (250, 400, 500):
                TARGETS[f"test_navigation_rate_{RATE}"] = "tests/runtime/session/test_navigation_rate.cpp"
        yield OPTIONS, TARGETS


def configure_backends(ARGS):
    BACKENDS = ["eigen"]
    FLAGS = [f"-DCMAKE_BUILD_TYPE={ARGS.build_type}", "-DCMAKE_CXX_FLAGS=-Werror",
             "-DBUILD_TESTING=ON", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    if ARGS.px4_root:
        if not (ARGS.px4_root / "build/px4_sitl_formal_eskf/CMakeCache.txt").is_file():
            raise ValueError("configure px4_sitl_formal_eskf before selecting PX4 Matrix")
        BACKENDS.append("px4_matrix")
        INCLUDES = ("src/lib/matrix", "platforms/common/include", "platforms/posix/include",
                    "build/px4_sitl_formal_eskf", "src/include")
        FLAGS.append("-DFORMAL_ESKF_PX4_INCLUDE_DIRS=" + ";".join(str(ARGS.px4_root / I) for I in INCLUDES))
    if ARGS.cmsis_prefix:
        BACKENDS.append("cmsis_dsp")
        PACKAGE = ARGS.cmsis_prefix / "lib/cmake/CMSISDSP"
        if not (PACKAGE / "CMSISDSPConfig.cmake").is_file():
            raise ValueError(f"missing CMSIS-DSP package in {PACKAGE}")
        FLAGS.append(f"-DCMSISDSP_DIR={PACKAGE}")
    return BACKENDS, FLAGS


def run_profile(ARGS, PLAN, OPTIONS, TARGETS, LOG):
    START = time.monotonic()
    LOG.mkdir()
    BACKENDS, FLAGS = configure_backends(ARGS)
    REQUIRED = dict(OPTIONS)
    for BACKEND in ("eigen", "px4_matrix", "cmsis_dsp"):
        REQUIRED[f"FORMAL_ESKF_BUILD_{BACKEND.upper()}_BACKEND"] = int(BACKEND in BACKENDS)
    FLAGS.extend(f"-D{K}={V}" for K, V in REQUIRED.items())
    NAMES = [T if B == "eigen" else T + "_" + B for T in TARGETS for B in BACKENDS]

    with tempfile.TemporaryDirectory(dir=LOG) as TEMP:
        BUILD = Path(TEMP)
        for STEP, COMMAND in (
            ("configure", ["cmake", "-G", "Ninja", "-S", str(native.REPO_DIR), "-B", TEMP, *FLAGS]),
            ("build", ["cmake", "--build", TEMP, "--parallel", str(ARGS.jobs), "--target", *NAMES]),
            ("ctest", ["ctest", "--test-dir", TEMP, "--show-only=json-v1"]),
        ):
            CODE, OUTPUT = native.run_command(COMMAND, native.REPO_DIR, 1800)
            (LOG / f"{STEP}.log").write_text(OUTPUT)
            if CODE:
                raise ValueError(f"{STEP} failed ({CODE}), see {LOG}/{STEP}.log")
        CACHE = native.build_options((BUILD / "CMakeCache.txt").read_text())
        if CACHE.get("CMAKE_BUILD_TYPE") != ARGS.build_type:
            raise ValueError("unexpected build type")
        for KEY, VALUE in REQUIRED.items():
            if CACHE.get(KEY) != VALUE:
                raise ValueError(f"{KEY}={VALUE} requested, got {CACHE.get(KEY)}")
        SOURCES = set(TARGETS.values())
        TESTS, ERRORS, _ = native.collect_tests(json.loads(OUTPUT), PLAN, BUILD, 180, LOG, SCOPE=SOURCES)
        if ERRORS or not TESTS:
            raise ValueError(f"{LOG}: invalid registration: {ERRORS}")
        RESULTS = [native.execute_case(TEST, 180, LOG / f"case-{I:04d}.log") for I, TEST in enumerate(TESTS)]
        SELECTED = {T["id"]: PLAN[T["id"]] for T in TESTS}
        native.write_report(LOG, SELECTED, RESULTS, ERRORS, time.monotonic() - START, BUILD, TESTS, True, [])
        FAILED = [R["log"] for R in RESULTS if not R["passed"]]
        if FAILED:
            raise ValueError(f"failed cases: {FAILED}")
        return len(RESULTS)


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--jobs", type=int, default=2)
    PARSER.add_argument("--build-type", choices=("Debug", "Release"), default="Debug")
    PARSER.add_argument("--px4-root", type=Path, help="also exercise a configured PX4 Matrix checkout")
    PARSER.add_argument("--cmsis-prefix", type=Path, help="also exercise an installed CMSIS-DSP package")
    ARGS = PARSER.parse_args()
    if ARGS.jobs < 1:
        PARSER.error("jobs must be positive")
    if ARGS.px4_root:
        ARGS.px4_root = ARGS.px4_root.resolve()
    if ARGS.cmsis_prefix:
        ARGS.cmsis_prefix = ARGS.cmsis_prefix.resolve()
    BASE = native.REPO_DIR / "output/tests"
    BASE.mkdir(parents=True, exist_ok=True)
    LOG = Path(tempfile.mkdtemp(prefix="profiles-", dir=BASE))
    print(f"Logs: {LOG}", flush=True)
    PLAN = native.read_plan(native.PLAN_DIR, native.REPO_DIR)
    START = time.monotonic()
    COUNT = 0
    for OPTIONS, TARGETS in profiles():
        LABEL = "-".join(str(V) for V in OPTIONS.values())
        print(" ".join(f"{K}={V}" for K, V in OPTIONS.items()), flush=True)
        N = run_profile(ARGS, PLAN, OPTIONS, TARGETS, LOG / LABEL)
        print(f"[Pass] {N} cases", flush=True)
        COUNT += N
    print(f"{COUNT} cases passed in {time.monotonic() - START:.1f} s")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError) as ERROR:
        sys.exit(f"[Fail] {ERROR}")
