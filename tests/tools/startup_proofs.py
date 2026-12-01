#!/usr/bin/env python3
"""Reachable startup proof controls; invoked by test_esbmc.sh --startup."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile


REPO_DIR = Path(__file__).resolve().parents[2]
HEADER = Path("include/formal_eskf/runtime/session/ins_startup.hpp")
WITNESS = REPO_DIR / "tests/esbmc/startup_checks.cpp"

# Each change has one distinct purpose and must violate the corresponding source
# property. A compiler error, timeout or unrelated assertion is not a detection.
MUTATIONS = [
    ("configuration", 0, "p.minimum_force_ratio > value_type{1}", "false",
     "Startup configuration accepts exactly"),
    ("reset", 0, "m_collected = false;\n        m_ready = false;",
     "m_collected = false;\n        m_ready = true;", "Reset clears collection"),
    ("readiness", 1, "    m_ready = false;\n    if (!valid()",
     "    if (!valid()", "Startup readiness uses"),
    ("force-period", 1, "auto const alpha = force_interval / force_denominator;",
     "auto const alpha = angular_interval / force_denominator;", "Force scaling uses"),
    ("force-boundary", 1, "force >= m_parameters.minimum_force_ratio",
     "force > m_parameters.minimum_force_ratio", "Startup readiness uses"),
    ("premature-filter", 1, "    if (!linalg::all_finite(candidate.specific_force_b)",
     "    m_filtered = candidate;\n    if (!linalg::all_finite(candidate.specific_force_b)",
     "Invalid input/arithmetic retains"),
    ("transport", 2, "linalg::transpose(R) * attitude_variance_n * R",
     "R * attitude_variance_n * R", "First covariance transport operand"),
    ("cross-covariance", 2, "    if (!linalg::all_finite(P))",
     "    P(0, 14) = value_type{1};\n    if (!linalg::all_finite(P))",
     "Seed covariance publishes every required coefficient"),
    ("premature-state", 2, "    if (!linalg::all_finite(P))",
     "    state = candidate;\n    if (!linalg::all_finite(P))", "Failed covariance preparation preserves"),
    ("quaternion-sign", 3, "cr * cp, sr * cp, cr * sp, -sr * sp",
     "cr * cp, sr * cp, cr * sp, sr * sp", "Normalization receives scalar-first"),
    ("vertical-gauge", 3, "math_type::atan2(-f(1), -f(2)) : value_type{0}",
     "math_type::atan2(-f(1), -f(2)) : value_type{1}", "Quaternion seed uses half"),
    ("constructor-failure", 3, "    if (!succeeded(status))",
     "    if (false)", "Seed preserves the first producer failure"),
    ("nonzero-seed", 3, "    state_type candidate;\n    auto const status =",
     "    state_type candidate;\n    candidate.v_n(0) = value_type{1};\n    auto const status =",
     "Startup seeds every position, velocity and residual bias coefficient to positive zero"),
    ("zero-prior", 3, "variance_n[axis] <= value_type{0}",
     "variance_n[axis] < value_type{0}", "Seed preserves the first producer failure"),
]


def invoke(COMMAND, LOG, TIMEOUT):
    with LOG.open("w") as STREAM:
        RESULT = subprocess.run(COMMAND, cwd=REPO_DIR, stdout=STREAM,
                                stderr=subprocess.STDOUT, timeout=TIMEOUT, check=False)
    return RESULT.returncode, LOG.read_text(errors="replace")


def native_controls(WORK):
    for COMPILER in ("g++-11", "clang++-18"):
        if not shutil.which(COMPILER):
            raise RuntimeError(f"required native compiler missing: {COMPILER}")
        COMPILER_FLAGS = []
        if COMPILER.startswith("clang"):
            # Use the same libstdc++ headers as the GCC baseline.
            GCC_DIR = Path(subprocess.check_output(
                ["g++-11", "-print-file-name=libstdc++.a"], text=True).strip()).parent
            COMPILER_FLAGS = [f"--gcc-install-dir={GCC_DIR}"]
        for OPTIMIZATION in ("-O0", "-O2"):
            BASE = [COMPILER, *COMPILER_FLAGS, "-std=c++20", OPTIMIZATION,
                    "-Wall", "-Wextra", "-Werror", "-I", str(REPO_DIR / "include"),
                    "-DESKF_CODEGEN=1", "-DFORMAL_ESKF_PROOF_BINARY64=1"]
            # These two arbitrary-input producer files are not included by the
            # reachable owner witnesses. Instantiate their actual native paths too.
            for PRODUCER in ("arithmetic", "normalization"):
                SOURCE = REPO_DIR / f"formal/cpp/esbmc/initialization/{PRODUCER}.cpp"
                NAME = f"{COMPILER}-{OPTIMIZATION[1:]}-{PRODUCER}"
                CODE, TEXT = invoke([*BASE, "-c", str(SOURCE), "-o", str(WORK / f"{NAME}.o")],
                                    WORK / f"{NAME}.log", 60)
                if CODE:
                    raise RuntimeError(f"native producer compile failed: {NAME}\n{TEXT}")
            for MODE in range(4):
                for ALIAS in range(2):
                    NAME = f"{COMPILER}-{OPTIMIZATION[1:]}-{MODE}-{ALIAS}"
                    BINARY = WORK / NAME
                    COMMAND = [*BASE, "-DFORMAL_ESKF_TEST_NATIVE=1",
                               f"-DFORMAL_ESKF_TEST_STARTUP={MODE}", f"-DFORMAL_ESKF_PROOF_ALIAS={ALIAS}",
                               str(WITNESS), "-o", str(BINARY)]
                    CODE, TEXT = invoke(COMMAND, WORK / f"{NAME}.build.log", 60)
                    if CODE:
                        raise RuntimeError(f"native compile failed: {NAME}\n{TEXT}")
                    CODE, TEXT = invoke([str(BINARY)], WORK / f"{NAME}.run.log", 15)
                    if CODE:
                        raise RuntimeError(f"native witness failed: {NAME}\n{TEXT}")
    print("Startup native controls: pass (GCC/Clang, O0/O2, four witnesses, both aliases)", flush=True)


def symbolic_controls(WORK):
    TOOL = os.environ.get("FORMAL_ESKF_ESBMC")
    if not TOOL:
        raise RuntimeError("FORMAL_ESKF_ESBMC must name the qualified verifier")
    BASE = [TOOL, str(WITNESS), "--std", "c++20", "--64", "--quiet", "--z3",
            "--tuple-node-flattener", "--unwind", "230", "--timeout", "60s", "--memlimit", "4g",
            "--function", "verify_startup_witness", "-D", "FORMAL_ESKF_PROOF_BINARY64=1",
            "-D", "ESKF_CODEGEN=1", "-D", "FORMAL_ESKF_TEST_NATIVE=0", "-I", str(REPO_DIR / "formal/cpp/esbmc/include")]
    for MODE in range(4):
        for ALIAS in range(2):
            COMMAND = [*BASE, "-I", str(REPO_DIR / "include"),
                       "-D", f"FORMAL_ESKF_TEST_STARTUP={MODE}", "-D", f"FORMAL_ESKF_PROOF_ALIAS={ALIAS}"]
            CODE, TEXT = invoke(COMMAND, WORK / f"positive-{MODE}-{ALIAS}.log", 75)
            if CODE or "VERIFICATION SUCCESSFUL" not in TEXT:
                raise RuntimeError(f"symbolic witness failed: {MODE}/{ALIAS}\n{TEXT}")
            print(f"Startup positive control: pass {MODE}/{ALIAS}", flush=True)

    ORIGINAL = (REPO_DIR / HEADER).read_text()
    for NAME, MODE, BEFORE, AFTER, PROPERTY in MUTATIONS:
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f"mutation no longer uniquely binds production: {NAME}")
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        COMMAND = [*BASE, "-I", str(OVERLAY / "include"), "-I", str(REPO_DIR / "include"),
                   "-D", f"FORMAL_ESKF_TEST_STARTUP={MODE}", "-D", "FORMAL_ESKF_PROOF_ALIAS=0"]
        CODE, TEXT = invoke(COMMAND, WORK / f"negative-{NAME}.log", 75)
        if CODE != 1 or "Violated property:" not in TEXT or PROPERTY not in TEXT.split("Violated property:")[-1]:
            raise RuntimeError(f"mutation did not violate its intended property: {NAME}\n{TEXT}")
        print(f"Startup semantic control: detected {NAME}", flush=True)
    print(f"Startup symbolic controls: pass (8 positive, {len(MUTATIONS)} semantic negative)", flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix="formal-eskf-startup-") as DIRECTORY:
        WORK = Path(DIRECTORY)
        native_controls(WORK)
        symbolic_controls(WORK)


if __name__ == "__main__":
    main()
