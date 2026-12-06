#!/usr/bin/env python3
"""Source-bound replay loop induction and host-boundary proof fragments."""

import importlib.util
import json
from pathlib import Path
import re

MODULE_PATH = Path(__file__).resolve().parents[1] / "module_source.py"
SPEC = importlib.util.spec_from_file_location("module_source", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def exception_effect(TEXT):
    # Only the pinned runtime_error diagnostic construction is abstracted. The
    # original throw/exception transfer remains; allocator/string behavior is not claimed.
    return re.sub(r'throw std::runtime_error\((?:[^;])*\);', 'throw ReplayFailure{};', TEXT)


def structured_aliases(TEXT):
    # Const std::array lvalue destructuring only. Keep aliasing and order; do not
    # transform mutable bindings, tuple-like user types or arbitrary expressions.
    PATTERN = r"auto const & \[([a-z_,\s]+)\] = (row|r);"
    def REPLACE(MATCH):
        NAMES = [NAME.strip() for NAME in MATCH[1].split(",")]
        if any(not re.fullmatch(r"[a-z_]+", NAME) for NAME in NAMES):
            raise ValueError("unsupported replay structured binding")
        return "\n        ".join(f"auto const & {NAME} = {MATCH[2]}[{INDEX}];" for INDEX, NAME in enumerate(NAMES))
    RESULT, COUNT = re.subn(PATTERN, REPLACE, TEXT)
    if COUNT != 1:
        raise ValueError("expected one const array destructuring per replay reader")
    return RESULT


def artifacts(SOURCES):
    SOURCE = SOURCES["examples/replay/session.cpp"]
    FULL = MODULE.definition(SOURCE, "void replay_session(")
    LOOP = MODULE.method(FULL, "for (auto const & sample : imu)")
    BODY = LOOP[LOOP.index("{") + 1:-1]
    OUTPUTS = {}
    MANIFEST = {"owner": "examples/replay/session.cpp", "function_sha256": MODULE.sha256(FULL.encode()),
                "loop_sha256": MODULE.sha256(LOOP.encode()), "cuts": []}
    for NAME, INDEX, STREAM, FIELD in (
        ("land", "land_index", "land", "time_us"),
        ("gnss", "gps_index", "gnss", "stamp.time_us"),
        ("magnetic", "magnetic_index", "magnetic", "stamp.time_us"),
    ):
        SIGNATURE = f"while ({INDEX} < {STREAM}.size() && {STREAM}[{INDEX}].{FIELD} <= now)"
        BLOCK = MODULE.method(LOOP, SIGNATURE)
        OUTPUTS[f"replay_{NAME}_step.inc"] = BLOCK.replace("while", "if", 1) + "\n"
        CALL = f"drain_{NAME}();"
        if BODY.count(BLOCK) != 1:
            raise ValueError("replay drain requires review")
        BODY = BODY.replace(BLOCK, CALL)
        MANIFEST["cuts"].append({"source": BLOCK, "sha256": MODULE.sha256(BLOCK.encode()),
                                 "step": f"replay_{NAME}_step.inc", "summary": CALL,
                                 "rule": "Arbitrary cursor step, invariant/strict progress, then loop-exit contract."})
    OUTPUTS["replay_tick.inc"] = exception_effect(BODY)
    # Complete initialization/configure segment, before host stream creation.
    START = FULL.index("    auto parameters = config.parameters;")
    END = FULL.index("    if (!std::filesystem::create_directories(output))")
    OUTPUTS["replay_initialize.inc"] = exception_effect(FULL[START:END])
    for NAME, SIGNATURE in (("imu", "std::vector<Session::ImuInput> read_imu("), ("gnss", "std::vector<History::GnssSample> read_gnss("),
                            ("magnetic", "std::vector<History::MagneticSample> read_magnetic("), ("land", "std::vector<History::LandState> read_land(")):
        METHOD = MODULE.method(SOURCE, SIGNATURE)
        # Declaration is supplied by the harness; complete original body retained.
        OUTPUTS[f"replay_read_{NAME}.inc"] = structured_aliases(exception_effect(METHOD[METHOD.index("{") + 1:-1]))
        OUTPUTS[f"replay_read_{NAME}_native.inc"] = exception_effect(METHOD[METHOD.index("{") + 1:-1])
    for NAME, SIGNATURE, OWNER in (
        ("metadata", "int metadata_integer(", "examples/replay/io.cpp"),
        ("timestamp", "std::uint64_t timestamp(", "examples/replay/io.cpp"),
        ("source", "std::uint32_t source_id(", "examples/replay/session.cpp"),
        ("configuration", "Configuration configuration(", "examples/replay/session.cpp"),
        ("current", "void write_current(", "examples/replay/session.cpp"),
    ):
        TEXT = MODULE.definition(SOURCES[OWNER], SIGNATURE)
        TEXT = exception_effect(TEXT)
        if NAME == "configuration":
            OUTPUTS["replay_configuration_native.inc"] = TEXT + "\n"
            OLD = "for (auto const & [name, value] :"
            if TEXT.count(OLD) != 1 or TEXT.count("        *value = take(settings, name);") != 1:
                raise ValueError("configuration pair destructuring requires review")
            TEXT = TEXT.replace(OLD, "for (auto const & entry :").replace(
                "        *value = take(settings, name);",
                "        auto const & name = entry.first;\n        auto const & value = entry.second;\n        *value = take(settings, name);")
        ARTIFACT = "configuration_projected" if NAME == "configuration" else NAME
        OUTPUTS[f"replay_{ARTIFACT}.inc"] = TEXT + "\n"
    MANIFEST["host_boundary"] = "CSV/STL/I/O/diagnostic allocation excluded; decoded rows, value storage and pure observers are explicit contracts. Native replay tests cover composition."
    MANIFEST["transformations"] = "Exception diagnostic construction; const array/pair destructuring lowered to same-index/member const lvalue references (original bindings retained for native controls); three inner drain cuts; enclosing range iteration becomes an arbitrary endpoint. All remaining tick statements retained."
    MANIFEST["artifact_sha256"] = {NAME: MODULE.sha256(TEXT.encode()) for NAME, TEXT in OUTPUTS.items()}
    OUTPUTS["replay-projection.json"] = json.dumps(MANIFEST, indent=2) + "\n"
    return OUTPUTS
