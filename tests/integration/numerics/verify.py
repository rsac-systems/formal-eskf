#!/usr/bin/env python3
"""Run the binary64 host qualification from docs/spec/verification/numerical-host.md."""

import argparse
import hashlib
import json
import math
import platform
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import mpmath
import numpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "codegen"))

import covariance
import geometry
from ins.verify import require

FLAGS = [
    "-std=c++20",
    "-O2",
    "-Werror",
    "-Wall",
    "-Wextra",
    "-fno-fast-math",
    "-ffp-contract=off",
    "-DESKF_CODEGEN=1",
    "-DESKF_MAG_TILT=1",
    "-DESKF_RESET_APPROX=0",
    "-DESKF_QUAT_APPROX=0",
    "-DESKF_ZUPT=1",
]
LIBM = "d7b0aaa48ff82292924bdd3f69dede1323126485444b7ab3b644ef43f11c6faf"
PX4_REVISION = "54f0455ffcd755534539a7cf33a09a20bf71d29d"


def output(*COMMAND):
    return subprocess.check_output(COMMAND, cwd=ROOT, text=True).strip()


def digest(PATH):
    return hashlib.sha256(Path(PATH).read_bytes()).hexdigest()


def build(DIR, PX4, NAME, SOURCE, *EXTRA):
    BINARY = DIR / NAME
    ARGS = [
        "g++-11",
        *FLAGS,
        "-Iinclude",
        "-Iapps/px4/module",
        "-I" + str(PX4 / "src/lib/matrix"),
        "-I" + str(PX4 / "platforms/common/include"),
        "-I" + str(PX4 / "build/px4_sitl_formal_eskf"),
        str(HERE / SOURCE),
        *EXTRA,
        "-o",
        str(BINARY),
    ]
    subprocess.run(ARGS, check=True, cwd=ROOT)
    MATCH = re.search(r"libm\.so\.6 => (\S+)", output("ldd", BINARY))
    require(MATCH and digest(MATCH[1]) == LIBM, "libm changed, review the profile before reuse")
    return BINARY


def library(BINARY, PAIRED):
    SYMBOLS = set(re.findall(r" U (\w+)@", output("nm", "-D", BINARY)))
    EXPECTED = {"sincos"} if PAIRED else {"sin", "cos"}
    require(SYMBOLS & {"sin", "cos", "sincos"} == EXPECTED, "unexpected trigonometric entry points")
    VERSION, *ROWS = output(BINARY).splitlines()
    require(VERSION == "MPFR 4.1.0", "unexpected MPFR version")
    COUNTS = {
        "sin": 32811,
        "cos": 32811,
        "acos": 32769,
        "sqrt": 34893,
        "hypot": 35161,
        "atan2": 35153,
        "pow": 65538,
    }
    RESULTS = {}
    for ROW in ROWS:
        NAME, COUNT, PEAK = ROW.split()
        require(NAME not in RESULTS and int(COUNT) == COUNTS[NAME] and 0 <= float(PEAK) <= 2, ROW)
        RESULTS[NAME] = float(PEAK)
    require(RESULTS.keys() == COUNTS.keys(), "missing math operation")
    return RESULTS


def trajectory(BINARY):
    INPUT = f"{len(geometry.DEGREES)}\n" + "".join(A.hex() + "\n" for A in geometry.DEGREES)
    INPUT += "".join(" ".join(X.hex() for X in POINT) + "\n" for POINT in geometry.grid())
    TRACE = subprocess.check_output([BINARY], text=True, input=INPUT)
    ROWS = iter(TRACE.splitlines())

    def read(NAME, SIZE, allow_rejection=False):
        ROW = next(ROWS)
        if allow_rejection and ROW == "rejected":
            return None
        KIND, *WORDS = ROW.split()
        require(NAME == KIND and len(WORDS) == SIZE, f"expected {NAME} with {SIZE} entries, got {KIND}")
        VALUES = list(map(float.fromhex, WORDS))
        require(all(map(math.isfinite, VALUES)), f"nonfinite {NAME}")
        return VALUES

    RESULT = {"trace_sha256": hashlib.sha256(TRACE.encode()).hexdigest()}
    print("Checking covariance, pivots and gain", file=sys.stderr)
    RESULT["covariance"] = covariance.verify(read)
    print("Checking attitude", file=sys.stderr)
    RESULT["peak_norm_residual"] = geometry.verify_attitude(read)
    print("Checking WGS84 conversions", file=sys.stderr)
    RESULT["geography"] = geometry.verify_geography(read)
    require(next(ROWS, None) is None, "extra trace data")
    return RESULT


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--px4", required=True, type=Path, help="configured PX4 v1.16.2 checkout")
    PX4 = PARSER.parse_args().px4.resolve()
    require(platform.system() == "Linux" and platform.machine() == "x86_64", "unexpected host")
    require(output("g++-11", "-dumpfullversion") == "11.4.0", "unexpected compiler")
    require(output("git", "-C", PX4, "rev-parse", "HEAD") == PX4_REVISION, "unexpected PX4 revision")
    require(
        not output(
            "git",
            "-C",
            PX4,
            "status",
            "--porcelain",
            "--",
            "src/lib/matrix",
            "platforms/common/include/px4_platform_common/defines.h",
        ),
        "changed PX4 headers",
    )
    PROFILE = {
        "base_commit": output("git", "rev-parse", "HEAD"),
        "changed_inputs": output(
            "git",
            "status",
            "--porcelain",
            "-uall",
            "--",
            "include",
            "codegen",
            "apps/px4/module",
            "tests/integration/numerics",
        ).splitlines(),
        "checker_sha256": {P.name: digest(P) for P in HERE.glob("*.*") if P.suffix in {".py", ".cpp"}},
        "px4": PX4_REVISION,
        "board_sha256": digest(PX4 / "build/px4_sitl_formal_eskf/px4_boardconfig.h"),
        "libm_sha256": LIBM,
        "platform": platform.platform(),
        "cpu": {
            KEY.strip(): VALUE.strip()
            for LINE in Path("/proc/cpuinfo").read_text().split("\n\n", 1)[0].splitlines()
            for KEY, _, VALUE in [LINE.partition(":")]
            if KEY.strip() in {"model name", "microcode", "flags"}
        },
        "compiler": output("g++-11", "--version").splitlines()[0],
        "flags": FLAGS,
        "mpmath": mpmath.__version__,
        "numpy": numpy.__version__,
        "python": sys.version,
    }
    with tempfile.TemporaryDirectory() as TMP:
        DIR = Path(TMP)
        PAIRED = build(DIR, PX4, "paired", "libm.cpp", "-lmpfr", "-lgmp")
        SEPARATE = build(
            DIR, PX4, "separate", "libm.cpp", "-fno-builtin-sin", "-fno-builtin-cos", "-lmpfr", "-lgmp"
        )
        INS = build(DIR, PX4, "ins", "ins.cpp")
        PROFILE["executables"] = {P.name: digest(P) for P in (PAIRED, SEPARATE, INS)}
        RESULTS = {
            "profile": PROFILE,
            "paired_ulp": library(PAIRED, True),
            "separate_ulp": library(SEPARATE, False),
            "ins": trajectory(INS),
        }
        print(json.dumps(RESULTS, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
