#!/usr/bin/env python3
"""Host compile checks for declared shapes, configuration and layer boundaries."""

import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

REPO_DIR = Path(__file__).resolve().parents[2]
PREAMBLE = """
#include <formal_eskf/linalg/backend/eigen.hpp>
#include <formal_eskf/linalg/linalg.hpp>
#include <formal_eskf/eskf/eskf.hpp>
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#include <formal_eskf/runtime/sensors/imu/accumulator.hpp>
#include <formal_eskf/runtime/sensors/gravity/accelerometer.hpp>
#include <limits>
using Backend = formal_eskf::linalg::EigenBackend<double>;
template <std::size_t R, std::size_t C> using Matrix = formal_eskf::linalg::Matrix<Backend, R, C>;
struct Sample { std::uint64_t time_us{}; int value{}; };
"""


def compile_source(ARGS, DIRECTORY, SOURCE, *, DEFINITIONS=(), OPTIONS=(), DIAGNOSTIC=None):
    SOURCE_FILE = DIRECTORY / "fixture.cpp"
    SOURCE_FILE.write_text(SOURCE)
    COMMAND = [ARGS.compiler, *ARGS.compiler_arg, "-std=c++20", "-fno-exceptions", "-fno-rtti", "-fno-fast-math",
               "-ffp-contract=off", "-I", str(REPO_DIR / "include")]
    for INCLUDE in ARGS.include_dir:
        COMMAND += ["-I", INCLUDE]
    COMMAND += [f"-D{VALUE}" for VALUE in DEFINITIONS]
    COMMAND += list(OPTIONS or ("-fsyntax-only",)) + [str(SOURCE_FILE)]
    RESULT = subprocess.run(COMMAND, capture_output=True, text=True, timeout=120, check=False)
    if (RESULT.returncode == 0) != (DIAGNOSTIC is None):
        raise AssertionError(f"unexpected compile result ({RESULT.returncode}): {shlex.join(COMMAND)}\n{RESULT.stderr}")
    if RESULT.returncode < 0:
        raise AssertionError("compiler termination is not an expected compile-time rejection")
    if DIAGNOSTIC and DIAGNOSTIC not in RESULT.stderr:
        raise AssertionError(f"missing expected diagnostic: {DIAGNOSTIC}\n{RESULT.stderr}")
    return RESULT.stdout


def shapes(ARGS, DIRECTORY):
    SHAPES = [(N, 1) for N in (1, 2, 3, 4, 6, 15, 16)] + [
        (1, 3), (1, 15), (2, 2), (2, 3), (3, 2), (2, 15), (2, 16), (15, 2),
        (3, 3), (3, 15), (3, 16), (15, 3), (4, 3), (4, 4), (4, 15), (4, 16), (15, 4),
        (6, 3), (3, 6), (6, 6), (6, 15), (6, 16), (15, 6), (12, 12), (12, 15), (15, 12), (15, 15), (16, 15)]
    BODY = "\n".join(f"Matrix<{R},{C}> m{I}; (void)m{I};" for I, (R, C) in enumerate(SHAPES))
    MULTIPLICATION = """
template <class A, class B>
concept Multipliable = requires(A a, B b) { a * b; };
static_assert(Multipliable<Matrix<2,3>, Matrix<3,2>>);
static_assert(!Multipliable<Matrix<2,3>, Matrix<2,3>>);
"""
    compile_source(ARGS, DIRECTORY, PREAMBLE + MULTIPLICATION + "int main(){" + BODY + "}")
    # Compile each valid companion immediately before its prohibited operation.
    # A broken include/compiler setup cannot make a negative check pass.
    PAIRS = (
        ("Matrix<1,1> m;", "Matrix<0,1> m;",
         "static_assert(Rows > 0U)"),
        ("Matrix<1,1> m;", "Matrix<1,0> m;",
         "static_assert(Columns > 0U)"),
        ("auto m=Matrix<3,3>::identity();", "auto m=Matrix<2,3>::identity();",
         "static_assert(Rows == Columns)"),
        ("Matrix<3,1> m; (void)m(0);", "Matrix<3,2> m; (void)m(0);",
         "static_assert(Columns == 1U)"),
        ("Matrix<3,3> m; (void)m.block<1,1,2,2>();", "Matrix<3,3> m; (void)m.block<2,1,2,2>();",
         "block rows out of bounds"),
        ("Matrix<3,3> m; (void)m.block<1,1,2,2>();", "Matrix<3,3> m; (void)m.block<1,2,2,2>();",
         "block columns out of bounds"),
        ("Matrix<3,3> m; (void)m.block<0,0,1,1>();", "Matrix<3,3> m; (void)m.block<std::numeric_limits<std::size_t>::max(),0,2,1>();",
         "block rows out of bounds"),
        ("Matrix<3,3> m; m.set_block<1,1>(Matrix<2,2>{});", "Matrix<3,3> m; m.set_block<2,2>(Matrix<2,2>{});",
         "block rows out of bounds"),
        ("Matrix<3,1> m; (void)m.segment<1,2>();", "Matrix<3,1> m; (void)m.segment<2,2>();",
         "block rows out of bounds"),
        ("Matrix<3,1> m; m.set_segment<1>(Matrix<2,1>{});", "Matrix<3,1> m; m.set_segment<2>(Matrix<2,1>{});",
         "block rows out of bounds"),
    )
    for VALID, INVALID, REASON in PAIRS:
        compile_source(ARGS, DIRECTORY, PREAMBLE + "int main(){" + VALID + "}")
        compile_source(ARGS, DIRECTORY, PREAMBLE + "int main(){" + INVALID + "}", DIAGNOSTIC=REASON)


def ring_capacity(ARGS, DIRECTORY):
    # Keep the positive companion identical except for the capacity.
    for CAPACITY in (1, 0):
        SOURCE = f"""
#include <formal_eskf/runtime/history/ring_buffer.hpp>
struct Sample {{ std::uint64_t time_us{{}}; }};
formal_eskf::runtime::RingBuffer<Sample, {CAPACITY}> buffer(1);
"""
        compile_source(ARGS, DIRECTORY, SOURCE, DIAGNOSTIC=None if CAPACITY else "static_assert(Capacity > 0)")


def configuration(ARGS, DIRECTORY):
    SOURCE = PREAMBLE + "#include <formal_eskf/runtime/session/ins_session.hpp>\n"
    DEFAULTS = {"ESKF_CODEGEN": 1, "ESKF_QUAT_APPROX": 0, "ESKF_RESET_APPROX": 0,
                "ESKF_MAG_TILT": 1, "ESKF_ZUPT": 1}
    ASSERTIONS = "\n".join(f"static_assert({NAME}=={VALUE});" for NAME, VALUE in DEFAULTS.items())
    compile_source(ARGS, DIRECTORY, SOURCE + ASSERTIONS)
    compile_source(ARGS, DIRECTORY, SOURCE + ASSERTIONS,
                   DEFINITIONS=[f"{NAME}={VALUE}" for NAME, VALUE in DEFAULTS.items()])
    for NAME in DEFAULTS:
        for VALUE in (0, 1):
            compile_source(ARGS, DIRECTORY, SOURCE + f"static_assert({NAME}=={VALUE});",
                           DEFINITIONS=[f"{NAME}={VALUE}"])
        for VALUE in (-1, 2):
            compile_source(ARGS, DIRECTORY, SOURCE, DEFINITIONS=[f"{NAME}={VALUE}"],
                           DIAGNOSTIC=f"{NAME} must be 0 or 1")

    for CAPACITY in (1, 65535):
        compile_source(ARGS, DIRECTORY, PREAMBLE +
                       f"formal_eskf::runtime::ImuAccumulator<Backend,{CAPACITY}> accumulator{{{{}}}};")
    for CAPACITY in (0, 65536):
        compile_source(ARGS, DIRECTORY, PREAMBLE +
                       f"formal_eskf::runtime::ImuAccumulator<Backend,{CAPACITY}> accumulator{{{{}}}};",
                       DIAGNOSTIC="MaximumSamples > 0 && MaximumSamples <= 65535")


def dependencies(ARGS, DIRECTORY):
    INCLUDE_DIR = REPO_DIR / "include" / "formal_eskf"
    # Platform backend headers require their own external-library build profiles.
    EXTERNAL_BACKENDS = {"linalg/backend/" + NAME + ".hpp" for NAME in ("eigen", "px4_matrix", "cmsis_dsp")}
    HEADERS = sorted(HEADER for HEADER in INCLUDE_DIR.rglob("*.hpp")
                     if HEADER.relative_to(INCLUDE_DIR).as_posix() not in EXTERNAL_BACKENDS)
    if not any("runtime" in HEADER.relative_to(INCLUDE_DIR).parts for HEADER in HEADERS):
        raise AssertionError("empty runtime-header inventory")
    UPPER_LAYERS = {
        "scalar": ("linalg", "so3", "geodesy", "eskf", "runtime"),
        "linalg": ("so3", "geodesy", "eskf", "runtime"),
        "so3": ("geodesy", "eskf", "runtime"),
        "geodesy": ("eskf", "runtime"),
        "eskf": ("runtime",),
    }
    DATA_BOUNDARIES = {
        "runtime/history/imu_input.hpp": ("eskf/prediction.hpp", "eskf/aggregate_prediction.hpp",
                                          "runtime/sensors/imu/accumulator.hpp"),
        "runtime/history/observation_history.hpp": ("runtime/history/imu_history.hpp",),
        "runtime/sensors/imu/accumulator.hpp": ("eskf/prediction.hpp", "eskf/aggregate_prediction.hpp",
                                               "eskf/covariance.hpp"),
        "runtime/session/output_predictor.hpp": ("runtime/sensors/imu/accumulator.hpp",
                                                 "runtime/history/imu_history.hpp"),
    }
    BY_ENTRY = {}
    for HEADER in HEADERS:
        RELATIVE = HEADER.relative_to(INCLUDE_DIR)
        NAME = "formal_eskf/" + RELATIVE.as_posix()
        # Implementation fragments are checked through their owning public header.
        ENTRY = ("formal_eskf/runtime/session/ins_session.hpp"
                 if RELATIVE.parent.as_posix() == "runtime/session" and RELATIVE.stem.startswith("ins_session_")
                 else NAME)
        if ENTRY not in BY_ENTRY:
            SOURCE = f"#include <{ENTRY}>\nint main() {{}}\n"
            DEPFILE = DIRECTORY / f"fixture-{len(BY_ENTRY)}.d"
            # Platform SDKs may use -isystem. Keep their paths in the dependency graph.
            compile_source(ARGS, DIRECTORY, SOURCE,
                           OPTIONS=("-fsyntax-only", "-MD", "-MF", str(DEPFILE), "-MT", "fixture"))
            PATHS = shlex.split(DEPFILE.read_text().replace("\\\n", " "))[1:]
            # Check both the include spelling and the owner reached via .. or a symlink.
            BY_ENTRY[ENTRY] = sorted(set(PATHS) | {str(Path(PATH).resolve()) for PATH in PATHS})
        TOKENS = BY_ENTRY[ENTRY]
        if ENTRY != NAME and str(HEADER) not in TOKENS:
            raise AssertionError(f"{NAME} is not included by its owning header {ENTRY}")
        TOKENS = [TOKEN.removeprefix(str(REPO_DIR) + "/") for TOKEN in TOKENS]
        FORBIDDEN = ("apps/", "integrations/", "examples/", "uORB/", "px4_platform_common/", "nuttx/")
        FORBIDDEN += tuple(f"formal_eskf/{LAYER}/" for LAYER in UPPER_LAYERS.get(RELATIVE.parts[0], ()))
        FORBIDDEN += tuple("formal_eskf/" + PART for PART in DATA_BOUNDARIES.get(RELATIVE.as_posix(), ()))
        BAD = [TOKEN for TOKEN in TOKENS if any(PART in TOKEN for PART in FORBIDDEN)]
        if BAD:
            raise AssertionError(f"{NAME} has forbidden transitive dependencies: {BAD}")


def check_heap(ARGS, DIRECTORY):
    PROBE = DIRECTORY / "heap-probe"
    SOURCE = Path(__file__).with_name("heap_probe.cpp").read_text()
    OPTIONS = ("-O0", "-fno-builtin", "-UNDEBUG", "-DEIGEN_RUNTIME_NO_MALLOC",
               "-I", str(REPO_DIR / "tests/support"), "-I", str(REPO_DIR / "tests/runtime/session"),
               "-Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc", "-o", str(PROBE))
    compile_source(ARGS, DIRECTORY, SOURCE, OPTIONS=OPTIONS)
    for NAME, EXPECTED in (("malloc", 71), ("calloc", 72), ("realloc", 73), ("new", 74), ("new[]", 75)):
        RESULT = subprocess.run([PROBE, NAME], timeout=10, check=False)
        if RESULT.returncode != EXPECTED:
            raise AssertionError(f"{NAME} control returned {RESULT.returncode}, expected {EXPECTED}")
    subprocess.run([PROBE], timeout=120, check=True)
    print("Heap probe: ring operations and stationary INS session passed all five allocation hooks")


def restrictions(ARGS, DIRECTORY):
    # Representative instantiated operations, not a static whole-program proof.
    SOURCE = PREAMBLE + """
using Types = formal_eskf::EskfTypes<Backend,formal_eskf::configuration::Ins>;
formal_eskf::Status step(Types::nominal_state_type & state, Types::imu_sample_type const & imu,
                        Types::parameter_type const & parameters, double dt) {
    return formal_eskf::predict_nominal(state,imu,dt,parameters,state);
}
bool configure(formal_eskf::runtime::RingBuffer<Sample,8> & buffer, std::size_t length) {
    buffer.reset();
    return buffer.allocate(length);
}
bool history(formal_eskf::runtime::RingBuffer<Sample,8> & buffer, Sample const & sample, Sample & output) {
    buffer.push(sample); return buffer.pop_first_older_than(sample.time_us,&output);
}
auto magnitude(formal_eskf::runtime::AccelerometerMagnitude<Backend> & filter, formal_eskf::linalg::Vector<Backend,3> const & sample) {
    return filter.update(sample);
}
"""
    OBJECT = DIRECTORY / "restrictions.o"
    compile_source(ARGS, DIRECTORY, SOURCE, OPTIONS=("-O2", "-fstack-usage", "-c", "-o", str(OBJECT)))
    RESULT = subprocess.run(["nm", "-u", str(OBJECT)], text=True, capture_output=True, check=True, timeout=30)
    SYMBOLS = [LINE.split()[-1] for LINE in RESULT.stdout.splitlines() if LINE.split()]
    FORBIDDEN = ("malloc", "calloc", "realloc", "free", "_Zn", "_Zdl", "__cxa_throw", "pthread_", "mutex", "sleep")
    BAD = [NAME for NAME in SYMBOLS if NAME.startswith(FORBIDDEN)]
    if BAD:
        raise AssertionError(f"representative object has forbidden runtime dependencies: {BAD}")
    REPORTS = list(DIRECTORY.glob("*.su"))
    if not REPORTS or not any(P.read_text().strip() for P in REPORTS):
        raise AssertionError("compiler supplied no stack-usage report")
    print("Scope: representative object dependencies and compiler stack report; no target budget claim")
    for REPORT in REPORTS:
        print(REPORT.read_text(), end="")
    if sys.platform.startswith("linux"):
        check_heap(ARGS, DIRECTORY)
    else:
        print("Linux linker allocation hooks unavailable on this host")


def geodesy_format(ARGS, DIRECTORY):
    PREFIX = """
#include <formal_eskf/geodesy/local_ned.hpp>
#include <formal_eskf/linalg/backend/eigen.hpp>
namespace geo = formal_eskf::geodesy;
"""
    OPERATIONS = (
        "geo::LocalNed<B> frame; (void)frame;",
        "geo::GeodeticPosition g; formal_eskf::linalg::Vector<B,3> e; (void)geo::geodetic_to_ecef<B>(g,e);",
        "geo::GeodeticPosition g; formal_eskf::linalg::Vector<B,3> e; (void)geo::ecef_to_geodetic<B>(e,g);",
    )
    for OPERATION in OPERATIONS:
        for SCALAR in ("double", "float"):
            SOURCE = PREFIX + f"using B = formal_eskf::linalg::EigenBackend<{SCALAR}>;\nint main(){{{OPERATION}}}"
            compile_source(ARGS, DIRECTORY, SOURCE,
                           DIAGNOSTIC=None if SCALAR == "double" else "Geodesy requires IEEE-754 binary64 double")


CASES = {
    "TC-F-LINALG-SHAPES": ("host-eigen", shapes),
    "TC-C-CPP-SUBSET-CONFIGURATION": ("host-eigen", configuration),
    "TC-C-LAYER-BOUNDARY-DEPENDENCIES": ("host-portable", dependencies),
    "TC-C-CPP-SUBSET-RESTRICTIONS": ("host-eigen", restrictions),
    "TC-F-GEO-ECEF-FORMAT": ("host-eigen", geodesy_format),
    "TC-R-RING-BUFFER-01": ("host-portable", ring_capacity),
}


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("--compiler", default=os.environ.get("CXX", "c++"))
    PARSER.add_argument("--include-dir", action="append", default=[])
    PARSER.add_argument("--compiler-arg", action="append", default=[])
    PARSER.add_argument("--list", action="store_true")
    PARSER.add_argument("--case", choices=CASES)
    PARSER.add_argument("--profile", choices=["host-portable", "host-eigen"])
    ARGS = PARSER.parse_args()
    if bool(ARGS.case) != bool(ARGS.profile) or (ARGS.list and ARGS.case):
        PARSER.error("select --case and --profile together, or use --list")
    if ARGS.case and ARGS.profile != CASES[ARGS.case][0]:
        PARSER.error("profile does not match selected case")
    if ARGS.list:
        for CASE, (PROFILE, _) in CASES.items():
            print(CASE, PROFILE)
        return 0
    if not ARGS.include_dir:
        ARGS.include_dir = ["/usr/include/eigen3"]
    OUTPUT_DIR = REPO_DIR / "output" / "test-compile-contracts"
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    FAILED = 0
    for CASE, (PROFILE, CALLBACK) in CASES.items():
        if ARGS.case and CASE != ARGS.case:
            continue
        print(f"RUN {CASE} {PROFILE}", flush=True)
        try:
            with tempfile.TemporaryDirectory(prefix="check-", dir=OUTPUT_DIR) as TEMP:
                OPTIONS = argparse.Namespace(**vars(ARGS))
                if PROFILE == "host-portable":
                    OPTIONS.include_dir = []
                CALLBACK(OPTIONS, Path(TEMP))
        except (AssertionError, OSError, subprocess.SubprocessError) as ERROR:
            FAILED += 1
            print(ERROR)
            print(f"FAIL {CASE} {PROFILE}", flush=True)
        else:
            print(f"PASS {CASE} {PROFILE}", flush=True)
    return int(FAILED != 0)


if __name__ == "__main__":
    raise SystemExit(main())
