#!/usr/bin/env python3
"""Bind pinned session, PX4 and replay source to scoped caller checks.

Default mode retains historical whole-definition review artifacts. Current mode
adds the explicit replay loop/library projections recorded in its manifest.
Source identity and native controls are not a machine-checked refinement proof.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys

REPO_DIR = Path(__file__).resolve().parents[3]
PINS = {
    "examples/common/profile.hpp": "d0e7449d4f7ba67852c830a71610c361d6603419123a8fcf6b1bf8d571787848",
    "examples/replay/io.cpp": "a1da17197415fd3d7674b98bc69edf37286ffe5a2cc1ef331b6ff8a2a01bf886",
    "examples/replay/io.hpp": "da3286b9942f1b4a9436936368ed68ff6172ec5bc345741dc4a1d29990874d8d",
    "examples/replay/main.cpp": "83563576446a7fb6bbf414aa7eed7d34af1c6fdcb27458f2f7029b928114993a",
    "examples/replay/session.cpp": "56cbbc3bfdf73189f1fe882189b42c4e272967852bc6b212f6db715d03be8a4c",
    "examples/replay/session.hpp": "661f2d97183bfacf6954e0261d56a85e5511ee38cc04d535d081285c7bd05c23",
    "examples/replay/session_profile.hpp": "644625006cc9b64fa7954f68e1135ba890370bf639ec0c4a0260bb662328de91",
    "include/formal_eskf/runtime/history/imu_history.hpp": "424c632dec5fce051204a4bef26af0bca966b97a24ced8c9126f0eae5f4b64c9",
    "include/formal_eskf/runtime/session/ins_capabilities.hpp": "a6bc9acf9260b968a1649a09d4bc3e17bd35253757939a72e0b3d1122af75868",
    "include/formal_eskf/runtime/session/ins_continuity.hpp": "37d10bc10b514beb3bd6b7915d0988043a8aa1260d5fcf320caf2893cb2e0ef8",
    "include/formal_eskf/runtime/session/ins_diagnostics.hpp": "a7b7b59f034f504949a1b5dcf9841e290dd60224017866d3120a29371a3d08f7",
    "include/formal_eskf/runtime/session/ins_initialization.hpp": "2635228a20947bd3358fc99fe53e2e799db6936c22fa1187607a6aa544602206",
    "include/formal_eskf/runtime/session/ins_session.hpp": "3d165c76915055155695812619029e5377642fe95fa320b685524876b54ad0a4",
    "include/formal_eskf/runtime/session/ins_session_attitude.hpp": "5506a006c0aaf35dcace296af86acb40d03bfa75ab333d74b9fbb8b8bceec936",
    "include/formal_eskf/runtime/session/ins_session_capabilities.hpp": "528f9f42385917527e960bb15b0e7e3ed5ce9bb3594cd4d53bab54c455dae551",
    "include/formal_eskf/runtime/session/ins_session_configuration.hpp": "89d73ffbadbb813dbc7d0c37a08e59a07b0989142db4ebcb03e961b5100db0e4",
    "include/formal_eskf/runtime/session/ins_session_continuity.hpp": "fe47aafce5fe292784bf958679b03cc35a5de90bda1ca932d507aefde7693bc4",
    "include/formal_eskf/runtime/session/ins_session_diagnostics.hpp": "8bef43a49bc5efd0ec0135e4a936b9eebb166c3a87f31d79749939f3f1167d81",
    "include/formal_eskf/runtime/session/ins_session_frames.hpp": "4ae2f9728e00bb4f2a898e7bcda059fa28d5cccb6d9751c349b345355d4eadb6",
    "include/formal_eskf/runtime/session/ins_session_navigation.hpp": "e504c988ef06d5fc52802fb83fe7acb5bb0f67729e35f9e10d9615717d78c4a9",
    "include/formal_eskf/runtime/session/ins_session_steps.hpp": "e6eda7fb2aee71eb2e96f57277f1ee220347bdc4870627d04fde27a761614556",
    "include/formal_eskf/runtime/session/ins_settings.hpp": "3e9ef7f9af1f8071908db881aeedf451bf72c54730d13a8c7d62483b1a8a83d2",
    "include/formal_eskf/runtime/session/ins_startup.hpp": "26edce5c91a05fa41a8bf1d5a7b9fa3e4d92313c753a7a57b4cf7e7228f30aec",
    "integrations/px4/module/DeploymentConfig.hpp": "4872f9c2b0b72811d16b21f3b48075e3a2e80cb8abfd030986c43fcab1693394",
    "integrations/px4/module/DeploymentProfile.hpp": "61fa67602ec6352f763487905ee7f76b63befc718395a97370f9dba80ca8ed7a",
    "integrations/px4/module/FormalEskf.cpp": "cb8532c63d07fc0332e24c11305e95cdf4ec8335a79e52f0c85d9ca83b6b029e",
    "integrations/px4/module/FormalEskf.hpp": "5b1750c3b86b9ec14033701d065d7ec50b007861b8f571c65a8fa2c0af1fa282",
    "integrations/px4/module/FormalEskfOutput.cpp": "fcc205f12888adbc9f45d0827430f3fdd09944590859ac5a74b6b5ae6a746c7b",
}

# Each group has one owner/file. Keep caller allocation separate from extraction.
GROUPS = {
    "session_checks": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::recent(",
        "InsSession<Linalg, Layout>::check(",
        "InsSession<Linalg, Layout>::check_timing(",
    )),
    "session_settings": ("include/formal_eskf/runtime/session/ins_session_configuration.hpp", (
        "InsSession<Linalg, Layout>::parameter_error(",
        "InsSession<Linalg, Layout>::configure_timing(",
        "InsSession<Linalg, Layout>::configure_gravity(",
        "InsSession<Linalg, Layout>::configure_magnetic(",
        "InsSession<Linalg, Layout>::configure_sensor_positions(",
        "InsSession<Linalg, Layout>::configure_gnss(",
    )),
    "session_initialization": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::seed(",
        "InsSession<Linalg, Layout>::initialize_attitude(",
        "InsSession<Linalg, Layout>::initialize_navigation(",
        "InsSession<Linalg, Layout>::initialize_prior(",
    )),
    "session_process": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::accept_imu(",
        "InsSession<Linalg, Layout>::process_imu(",
        "InsSession<Linalg, Layout>::admit_imu(",
    )),
    "session_prediction": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::update_imu_bias(",
        "InsSession<Linalg, Layout>::update_imu_health(",
        "InsSession<Linalg, Layout>::predict_and_fuse(",
    )),
    "session_feedback": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::begin_fusion(",
        "InsSession<Linalg, Layout>::complete_fusion(",
    )),
    "session_selection": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::select_observations(",
        "InsSession<Linalg, Layout>::receive_gnss(",
        "InsSession<Linalg, Layout>::receive_magnetic(",
        "InsSession<Linalg, Layout>::receive_barometer(",
        "InsSession<Linalg, Layout>::record_admission(",
    )),
    "session_context": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::startup_context(",
    )),
    "session_output": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::prepare_output(",
        "InsSession<Linalg, Layout>::take_innovations(",
    )),
    "session_reset": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::reset_output(",
        "InsSession<Linalg, Layout>::record_output_reset(",
    )),
    "session_gnss": ("include/formal_eskf/runtime/session/ins_session_navigation.hpp", (
        "InsSession<Linalg, Layout>::Gnss::change_source(",
        "InsSession<Linalg, Layout>::update_gps_quality(",
        "InsSession<Linalg, Layout>::gnss_quality_sample(",
        "InsSession<Linalg, Layout>::gnss_motion(",
    )),
    "session_velocity": ("include/formal_eskf/runtime/session/ins_session_navigation.hpp", (
        "InsSession<Linalg, Layout>::fuse_gps_velocity(",
        "InsSession<Linalg, Layout>::gnss_velocity_observation(",
        "InsSession<Linalg, Layout>::check_gnss_velocity_observation(",
    )),
    "session_position": ("include/formal_eskf/runtime/session/ins_session_navigation.hpp", (
        "InsSession<Linalg, Layout>::fuse_gps_position(",
    )),
    "session_height": ("include/formal_eskf/runtime/session/ins_session_navigation.hpp", (
        "InsSession<Linalg, Layout>::update_ground_effect(",
        "InsSession<Linalg, Layout>::fuse_height(",
    )),
    "session_reset_reports": ("include/formal_eskf/runtime/session/ins_session_navigation.hpp", (
        "InsSession<Linalg, Layout>::ResetReport::record_attitude(",
        "InsSession<Linalg, Layout>::ResetReport::record_position(",
        "InsSession<Linalg, Layout>::ResetReport::record_velocity(",
        "InsSession<Linalg, Layout>::ResetReport::record_height(",
        "InsSession<Linalg, Layout>::ResetReport::record_vertical_velocity(",
    )),
    "session_magnetic": ("include/formal_eskf/runtime/session/ins_session_steps.hpp", (
        "InsSession<Linalg, Layout>::begin_magnetic(",
        "InsSession<Linalg, Layout>::complete_magnetic(",
        "InsSession<Linalg, Layout>::prepare_magnetic_model(",
        "InsSession<Linalg, Layout>::apply_magnetic_model(",
    )),
    "session_magnetic_reset": ("include/formal_eskf/runtime/session/ins_session_attitude.hpp", (
        "InsSession<Linalg, Layout>::reset_magnetic_heading(",
    )),
    "session_validity": ("include/formal_eskf/runtime/session/ins_session_frames.hpp", (
        "InsSession<Linalg, Layout>::output_healthy(",
        "InsSession<Linalg, Layout>::output_validity(",
    )),
    "session_origin": ("include/formal_eskf/runtime/session/ins_session_frames.hpp", (
        "InsSession<Linalg, Layout>::frame_admission(",
        "InsSession<Linalg, Layout>::update_origin(",
        "InsSession<Linalg, Layout>::rebase_navigation(",
        "InsSession<Linalg, Layout>::attach_navigation(",
    )),
    "px4_startup": ("integrations/px4/module/FormalEskf.cpp", (
        "bool FormalEskf::load_timing_parameters()",
        "bool FormalEskf::load_startup_parameters()",
        "bool FormalEskf::init()",
    )),
    "px4_callback": ("integrations/px4/module/FormalEskf.cpp", (
        "void FormalEskf::Run()",
    )),
    "px4_process": ("integrations/px4/module/FormalEskf.cpp", (
        "void FormalEskf::process_imu(",
    )),
    "px4_feedback": ("integrations/px4/module/FormalEskf.cpp", (
        "void FormalEskf::advance_fusion()",
    )),
    "px4_publication": ("integrations/px4/module/FormalEskfOutput.cpp", (
        "bool FormalEskf::prepare_publications()",
        "void FormalEskf::record_publication(",
        "void FormalEskf::publish(",
    )),
    "px4_messages": ("integrations/px4/module/FormalEskfOutput.cpp", (
        "void FormalEskf::publish_attitude(",
        "vehicle_local_position_s FormalEskf::publish_local_position(",
        "void FormalEskf::publish_global_position(",
        "void FormalEskf::publish_odometry(",
        "estimator_status_s FormalEskf::publish_estimator_status(",
        "estimator_status_flags_s FormalEskf::status_flags(",
        "void FormalEskf::publish_sensor_bias(",
    )),
    "session_capabilities": ("include/formal_eskf/runtime/session/ins_session_capabilities.hpp", (
        "InsSession<Linalg, Layout>::capabilities(",
    )),
    "session_continuity": ("include/formal_eskf/runtime/session/ins_session_continuity.hpp", (
        "InsSession<Linalg, Layout>::maintain_continuity(",
    )),
    "session_diagnostics": ("include/formal_eskf/runtime/session/ins_session_diagnostics.hpp", (
        "InsSession<Linalg, Layout>::diagnostics(",
    )),
    "replay_entry": ("examples/replay/main.cpp", (
        "int main(",
    )),
    "replay_session": ("examples/replay/session.cpp", (
        "void replay_session(",
    )),
    "replay_configuration": ("examples/replay/session.cpp", (
        "Settings read_settings(",
        "double take(",
        "Configuration configuration(",
    )),
    "replay_imu": ("examples/replay/session.cpp", (
        "std::vector<Session::ImuInput> read_imu(",
        "std::vector<History::LandState> read_land(",
    )),
    "replay_navigation": ("examples/replay/session.cpp", (
        "std::vector<History::GnssSample> read_gnss(",
    )),
    "replay_magnetic": ("examples/replay/session.cpp", (
        "std::vector<History::MagneticSample> read_magnetic(",
        "std::optional<Session::magnetic_model_type::sample_type> request_model(",
    )),
    "replay_output": ("examples/replay/session.cpp", (
        "void write_status(",
        "void write_fusion(",
        "void write_current(",
    )),
}

# Executable current adapters. Historical obligations retain their own mapping
# until their complete current producer/caller allocation has been accepted.
CURRENT_GROUPS = {NAME: GROUPS[NAME] for NAME in (
    "px4_callback", "px4_process", "px4_feedback",
)}
CURRENT_GROUPS.update({
    "px4_vector": ("integrations/px4/module/FormalEskf.hpp", ("static vector3_type vector3(",)),
    "px4_decode": ("integrations/px4/module/FormalEskf.cpp", (
        "FormalEskf::ImuInput FormalEskf::decode_imu(",
        "FormalEskf::observation_history_type::GnssSample FormalEskf::decode_gnss(",
        "FormalEskf::observation_history_type::BarometerSample FormalEskf::decode_barometer(",
        "FormalEskf::observation_history_type::MagneticSample FormalEskf::decode_magnetic(",
        "FormalEskf::observation_history_type::LandState FormalEskf::land_state()",
        "FormalEskf::observation_history_type::VehicleState FormalEskf::vehicle_state()",
    )),
})
CURRENT_GROUPS["px4_startup_current"] = ("integrations/px4/module/FormalEskf.cpp", (
    "bool FormalEskf::load_timing_parameters()", "bool FormalEskf::load_gnss_controls()",
    "bool FormalEskf::load_magnetic_parameters()", "bool FormalEskf::load_sensor_positions()",
    "bool FormalEskf::load_startup_parameters()", "bool FormalEskf::init()", "void FormalEskf::refresh_gnss_controls()",
))
CURRENT_GROUPS["px4_provider"] = ("integrations/px4/module/FormalEskf.cpp", (
    "std::optional<FormalEskf::magnetic_model_type::sample_type>\nFormalEskf::lookup_magnetic_model(",))
CURRENT_GROUPS["px4_receipt"] = ("integrations/px4/module/FormalEskf.cpp", (
    "FormalEskf::InputUpdates FormalEskf::read_inputs()",))
CURRENT_GROUPS.update({NAME: GROUPS[NAME] for NAME in ("px4_publication", "px4_messages")})
CURRENT_GROUPS["px4_output_helpers"] = ("integrations/px4/module/FormalEskfOutput.cpp", (
    "std::uint64_t control_flags(", "std::uint32_t fault_flags(", "std::uint16_t innovation_flags(",
    "float innovation_ratio(", "bool bias_valid(",))
CURRENT_GROUPS["px4_status_publication"] = ("integrations/px4/module/FormalEskfOutput.cpp", (
    "void FormalEskf::update_status_changes(", "void FormalEskf::publish_status(",
    "uint16_t FormalEskf::gps_failure_flags() const",))
CURRENT_PINS = {NAME: PINS[NAME] for NAME in (
    "integrations/px4/module/DeploymentConfig.hpp",
    "integrations/px4/module/DeploymentProfile.hpp",
    "integrations/px4/module/FormalEskf.cpp",
    "integrations/px4/module/FormalEskf.hpp",
    "integrations/px4/module/FormalEskfOutput.cpp",
)}
CURRENT_PINS.update({NAME: VALUE for NAME, VALUE in PINS.items() if NAME.startswith("examples/")})
CURRENT_GROUPS.update({NAME: GROUPS[NAME] for NAME in ("replay_session", "replay_imu", "replay_navigation", "replay_magnetic", "replay_configuration", "replay_output", "replay_entry")})
CURRENT_BINDINGS = {
    "verify_module_protocol": (("px4_callback", "px4_process", "px4_feedback"), ("P06", "P07", "P08", "P11")),
}

CURRENT_BINDINGS.update({
    f"verify_module_decode_{NAME}": (("px4_vector", "px4_decode"), ("P05", "P06", "P07", "P11"))
    for NAME in ("imu", "gnss", "magnetic", "barometer", "context")
})

CURRENT_BINDINGS.update({ENTRY: (("px4_startup_current",), ("P05", "P06", "P11"))
                         for ENTRY in ("verify_module_startup_current", "verify_module_gnss_refresh")})

CURRENT_BINDINGS.update({f"verify_module_{NAME}": ((f"px4_{NAME}",), ("P07", "P11"))
                         for NAME in ("provider", "receipt")})

CURRENT_BINDINGS.update({f"verify_module_{NAME}": (("px4_vector", "px4_publication", "px4_messages", "px4_output_helpers", "px4_status_publication"), ("P08", "P11"))
                         for NAME in ("attitude", "navigation", "local", "global", "odometry", "publication_startup", "flags", "status", "bias", "flag_bits")})

CURRENT_BINDINGS.update({f"verify_replay_{NAME}": (("replay_session", "replay_imu", "replay_navigation", "replay_magnetic", "replay_configuration", "replay_output", "replay_entry"), ("P05", "P06", "P07", "P08", "P11"))
                         for NAME in ("integrality", "tick", "land_step", "gnss_step", "magnetic_step", "metadata", "imu", "gnss", "magnetic", "land", "initialize", "configuration", "current")})

# Historical entries are obligations to migrate, not current passing proofs.
BINDINGS = {
    "verify_module_startup": (('px4_startup', 'session_settings'), ('P05', 'P06', 'P11')),
    "verify_module_callback": (('px4_callback',), ('P11',)),
    "verify_module_initialization": (('session_initialization', 'session_process'), ('P05', 'P06')),
    "verify_module_process": (('px4_process', 'session_process'), ('P06', 'P07', 'P11')),
    "verify_module_prediction": (('session_prediction', 'session_checks'), ('P07',)),
    "verify_module_feedback": (('px4_feedback', 'session_feedback', 'session_origin', 'session_continuity'), ('P08', 'P10', 'P11')),
    "verify_module_selection": (('session_selection',), ('P07',)),
    "verify_module_startup_context": (('session_context',), ('P05', 'P07')),
    "verify_module_gnss": (('session_gnss',), ('P07',)),
    "verify_module_validity": (('session_validity', 'session_capabilities'), ('P08',)),
    "verify_module_publication": (('px4_publication', 'session_output', 'session_diagnostics'), ('P08', 'P11')),
    "verify_module_message_epochs": (('px4_messages',), ('P11',)),
    "verify_module_reset": (('session_reset', 'session_reset_reports'), ('P08',)),
    "verify_module_velocity_reset": (('session_velocity',), ('P08',)),
    "verify_module_vertical_reset": (('session_velocity',), ('P08',)),
    "verify_module_position_reset": (('session_position',), ('P08',)),
    "verify_module_magnetic_reset": (('session_magnetic_reset', 'session_magnetic'), ('P07', 'P08')),
    "verify_module_height": (('session_height',), ('P04', 'P07')),
    "verify_replay_prediction": (('replay_entry', 'replay_session', 'replay_configuration', 'session_prediction', 'session_checks'), ('P07', 'P11')),
    "verify_replay_imu": (('replay_session', 'replay_imu', 'session_process', 'session_initialization'), ('P05', 'P06', 'P11')),
    "verify_replay_navigation": (('replay_session', 'replay_navigation', 'session_selection', 'session_gnss', 'session_velocity', 'session_position', 'session_height', 'replay_output'), ('P07', 'P08', 'P11')),
    "verify_replay_magnetic": (('replay_session', 'replay_magnetic', 'session_magnetic'), ('P07', 'P11')),
}

def sha256(DATA):
    return hashlib.sha256(DATA).hexdigest()


def method(TEXT, SIGNATURE):
    # Mask comments/literals without moving offsets. This deliberately supports
    # only the reviewed source dialect; it is not a general C++ parser.
    TOKENS = re.compile(r'//[^\n]*|/\*[\s\S]*?\*/|R"'
                        r'|"(?:\\[\s\S]|[^"\\])*"|\'(?:\\[\s\S]|[^\'\\])*\'')

    def mask(MATCH):
        if MATCH.group() == 'R"':
            raise ValueError("raw string requires extractor review")
        return re.sub(r'[^\n]', ' ', MATCH.group())

    CODE = TOKENS.sub(mask, TEXT)
    if CODE.count(SIGNATURE) != 1:
        raise ValueError(f"ambiguous method: {SIGNATURE}")
    START = CODE.index(SIGNATURE)
    END = CODE.index("{", START) + 1
    DEPTH = 1
    while DEPTH and END < len(CODE):
        DEPTH += (CODE[END] == "{") - (CODE[END] == "}")
        END += 1
    if DEPTH:
        raise ValueError(f"unterminated method: {SIGNATURE}")
    return TEXT[START:END]


def definition(TEXT, SIGNATURE):
    METHOD = method(TEXT, SIGNATURE)
    if SIGNATURE.startswith("InsSession<"):
        START = TEXT.index(METHOD)
        TEMPLATE = TEXT.rfind("template <typename Linalg, typename Layout>", 0, START)
        if TEMPLATE == -1 or "}" in TEXT[TEMPLATE:START] or ";" in TEXT[TEMPLATE:START]:
            raise ValueError(f"template declaration requires review: {SIGNATURE}")
        METHOD = TEXT[TEMPLATE:START] + METHOD
    return METHOD


def generate(OUTPUT_DIR, FOR_PROOF=False, CURRENT=False, PX4_DIR=None):
    SELECTED_PINS = CURRENT_PINS if CURRENT else PINS
    SELECTED_GROUPS = CURRENT_GROUPS if CURRENT else GROUPS
    SELECTED_BINDINGS = CURRENT_BINDINGS if CURRENT else BINDINGS
    OUTPUT_DIR = OUTPUT_DIR.resolve()
    if OUTPUT_DIR == REPO_DIR.resolve():
        raise ValueError("verification output must not replace source files")
    for DIRECTORY in ("include", "integrations", "formal", "tests", "scripts", "configs",
                      "docs", "codegen", "examples", ".agents", ".github", ".git"):
        if OUTPUT_DIR.is_relative_to((REPO_DIR / DIRECTORY).resolve()):
            raise ValueError("verification output must not replace source files")
    SOURCES = {}
    for NAME, EXPECTED in SELECTED_PINS.items():
        DATA = (REPO_DIR / NAME).read_bytes()
        if sha256(DATA) != EXPECTED:
            raise ValueError(f"source correspondence requires review: {NAME}")
        SOURCES[NAME] = DATA.decode()
    if FOR_PROOF and not CURRENT:
        raise ValueError("module-flow caller bindings are pending migration (V-01 P05-P11); "
                         "source extraction alone cannot authorize legacy Flow proofs")
    ALLOCATED = {GROUP for GROUP_NAMES, _ in SELECTED_BINDINGS.values() for GROUP in GROUP_NAMES}
    if (ALLOCATED != set(SELECTED_GROUPS) or any(not ITEMS for _, ITEMS in SELECTED_BINDINGS.values())
            or any(FILE not in SOURCES or not SIGNATURES for FILE, SIGNATURES in SELECTED_GROUPS.values())):
        raise ValueError("missing or unknown caller source allocation")
    OUTPUTS = {}
    MANIFEST = {"scope": "scoped current adapters" if CURRENT else "review-only; caller proof bindings pending",
                "source_sha256": SELECTED_PINS, "generator_sha256": sha256(Path(__file__).read_bytes()),
                "transformation": "Complete definitions copied verbatim; no source projections or class renaming.",
                "groups": {}, "bindings": {}, "generated_sha256": {}}
    for GROUP, (FILE, SIGNATURES) in SELECTED_GROUPS.items():
        METHODS = [definition(SOURCES[FILE], SIGNATURE) for SIGNATURE in SIGNATURES]
        MANIFEST["groups"][GROUP] = {"file": FILE, "methods": [
            {"signature": SIGNATURE, "sha256": sha256(TEXT.encode()),
             "line": SOURCES[FILE][:SOURCES[FILE].index(TEXT)].count("\n") + 1,
             "end_line": SOURCES[FILE][:SOURCES[FILE].index(TEXT) + len(TEXT)].count("\n") + 1}
            for SIGNATURE, TEXT in zip(SIGNATURES, METHODS)]}
        PREFIX = "Verbatim" if CURRENT else "Review-only"
        OUTPUTS[f"{GROUP}.inc"] = f"// {PREFIX} source extraction; do not edit.\n" + "\n\n".join(METHODS) + "\n"
    if CURRENT:
        import importlib.util
        SPEC = importlib.util.spec_from_file_location("replay_source", REPO_DIR / "formal/cpp/esbmc/callers/replay_source.py")
        REPLAY = importlib.util.module_from_spec(SPEC)
        SPEC.loader.exec_module(REPLAY)
        PROJECTED = REPLAY.artifacts(SOURCES)
        if set(PROJECTED) & set(OUTPUTS):
            raise ValueError("replay projections must not replace complete source definitions")
        OUTPUTS.update(PROJECTED)
        if FOR_PROOF and PX4_DIR is None:
            raise ValueError("current caller execution requires --px4 with generated pinned wire headers")
        if PX4_DIR is not None:
            SPEC = importlib.util.spec_from_file_location("px4_source", REPO_DIR / "formal/cpp/esbmc/callers/px4_source.py")
            PX4 = importlib.util.module_from_spec(SPEC)
            SPEC.loader.exec_module(PX4)
            MANIFEST["external_px4"] = PX4.validate(PX4_DIR)
        MANIFEST["transformation"] = "PX4 complete definitions verbatim; replay whole definitions plus explicit loop/library projections in replay-projection.json."
        MANIFEST["auxiliary_sha256"] = {NAME: sha256((REPO_DIR / "formal/cpp/esbmc/callers" / NAME).read_bytes()) for NAME in ("replay_source.py", "px4_source.py", "px4-source.json")}
    for ENTRY, (GROUP_NAMES, ITEMS) in SELECTED_BINDINGS.items():
        MANIFEST["bindings"][ENTRY] = {"status": "executable" if CURRENT else "pending", "groups": GROUP_NAMES, "work_items": ITEMS}
    # Finish validation/extraction before replacing any existing artifact.
    EXPECTED = {*OUTPUTS, "manifest.json"}
    if OUTPUT_DIR.exists() and any(FILE.name not in EXPECTED for FILE in OUTPUT_DIR.iterdir()):
        raise ValueError("output contains unrelated or obsolete artifacts; select an empty directory")
    for NAME in (*OUTPUTS, "manifest.json"):
        TARGET = OUTPUT_DIR / NAME
        if TARGET.is_symlink() or (TARGET.exists() and (not TARGET.is_file() or TARGET.stat().st_nlink != 1)):
            raise ValueError("verification output must not replace a symlink, hardlink or non-file target")
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for NAME, TEXT in OUTPUTS.items():
        (OUTPUT_DIR / NAME).write_text(TEXT)
        MANIFEST["generated_sha256"][NAME] = sha256(TEXT.encode())
    (OUTPUT_DIR / "manifest.json").write_text(json.dumps(MANIFEST, indent=2) + "\n")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output_dir", type=Path)
    PARSER.add_argument("--for-proof", action="store_true",
                        help="require migrated proof bindings; rejects pending caller obligations")
    PARSER.add_argument("--current", action="store_true", help="extract registered current adapter bindings")
    PARSER.add_argument("--px4", type=Path, help="pinned PX4 checkout with build/px4_sitl_formal_eskf wire headers")
    ARGS = PARSER.parse_args()
    try:
        generate(ARGS.output_dir, ARGS.for_proof, ARGS.current, ARGS.px4)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
