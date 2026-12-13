#!/usr/bin/env python3
"""Native witnesses and semantic mutations for source-bound PX4/replay callers."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
CASES = {
    "optional": "optional", "protocol": "protocol", "startup": "startup", "refresh": "startup",
    "receipt": "receipt", "provider": "provider", "inputs": "inputs", "publication": "publication",
    "replay_protocol": "replay_protocol", "replay_inputs": "replay_inputs", "replay_initialize": "replay_initialize",
    "replay_output": "replay_output", "replay_configuration": "replay_configuration",
}


# Each independent artifact copy must reach the named semantic assertion.
MUTATIONS = (
    (
        'publication', 'px4_status_publication.inc',
        'uint16_t(failed.spoofed) << estimator_status_s::GPS_CHECK_FAIL_SPOOFED',
        'uint16_t(failed.spoofed) << estimator_status_s::GPS_CHECK_FAIL_GPS_FIX',
        'Status publications preserve packed flags and change counters',
    ),
    (
        'publication', 'px4_publication.inc',
        '++m_publication_failures;',
        'm_publication_failures = 1;',
        'Publication failure accounting preserves nonzero counters and defined unsigned wrap',
    ),
    (
        'replay_output', 'replay_current.inc',
        'point.transform_to(plot_frame, transform)',
        'plot_frame.transform_to(plot_frame, transform)',
        'Plot transform uses the newly prepared source frame',
    ),
    (
        'replay_output', 'replay_current.inc',
        'transform.rotation * body.velocity_n',
        'Rotation{} * body.velocity_n',
        'Plot rotation comes from the prepared frame transform',
    ),
    (
        'protocol', 'px4_callback.inc',
        'if (!ScheduleClearAndWait())', 'if (!ScheduleClearAndWait() && false)',
        'Clean up once only after timer quiescence',
    ),
    (
        'protocol', 'px4_callback.inc',
        'exit_and_cleanup();', 'exit_and_cleanup(); exit_and_cleanup();',
        'Clean up once only after timer quiescence',
    ),
    (
        'protocol', 'px4_callback.inc',
        'exit_and_cleanup();', 'return;',
        'Shutdown cleans up on success and retains the owner on failure',
    ),
    (
        'protocol', 'px4_callback.inc',
        'if (was_initialized && !m_session.fault())',
        'if (was_initialized)',
        'Only admitted new sensor arrivals are received; seed tick does not enqueue twice',
    ),
    (
        'startup', 'px4_startup_current.inc',
        '"FESKF_IMU_POS_X"',
        '"FESKF_GPS_POS_X"',
        'Each float parameter is read once with the correct type',
    ),
    (
        'receipt', 'px4_receipt.inc',
        'updates.gps = m_gps_sub.update(&m_gps);',
        'updates.gps = !m_gps_sub.update(&m_gps);',
        'Input flags report exactly the subscriptions updated by this capture',
    ),
    (
        'inputs', 'px4_decode.inc',
        'result.time_us = sample.timestamp_sample;',
        'result.time_us = sample.timestamp;',
        'IMU uses raw sample time and the distinct angle/velocity integration periods',
    ),
    (
        'provider', 'px4_provider.inc',
        'profile::microtesla_per_gauss * double',
        'double',
        'Provider rotates the converted field from its lookup location to the requested working origin',
    ),
    (
        'publication', 'px4_messages.inc',
        'local.v_xy_valid = validity.gps_velocity;',
        'local.v_xy_valid = validity.gps_position;',
        'Local validity retains separate horizontal and shared PX4 vertical capabilities',
    ),
    (
        'replay_protocol', 'replay_gnss_step.inc',
        'gnss[gps_index++]',
        'gnss[gps_index]',
        'GNSS drain advances and submits once iff its original timestamp is available',
    ),
    (
        'replay_protocol', 'replay_tick.inc',
        'drain_gnss();\n        drain_magnetic();',
        'drain_magnetic();\n        drain_gnss();',
        'Magnetic drain follows GNSS and precedes delayed fusion',
    ),
    (
        'replay_inputs', 'replay_read_imu.inc',
        'auto const & fx = row[3];',
        'auto const & fx = row[4];',
        "Replay converts FRD rates to increments using each sensor's own duration",
    ),
    (
        'replay_initialize', 'replay_initialize.inc',
        'session->configure_gravity(true)',
        'session->configure_gravity(false)',
        'Replay enables gravity after timing',
    ),
    (
        'replay_configuration', 'replay_configuration_projected.inc',
        '{"position_noise", &s.gnss.minimum_position_noise_m}',
        '{"position_noise", &s.gnss.minimum_velocity_noise_m_s}',
        'Every named numerical setting reaches its independent destination',
    ),
    (
        'replay_output', 'replay_current.inc',
        "stream << now << ',' << segment;",
        "stream << segment << ',' << now;",
        'Replay output uses current time and original segment identity',
    ),
)


def load_module(NAME, FILE):
    SPEC = importlib.util.spec_from_file_location(NAME, FILE)
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
    return MODULE


def check_extraction():
    RELATIVE = Path('formal/cpp/esbmc/module_source.py')
    SOURCE = load_module('caller_source', ROOT / RELATIVE)
    with tempfile.TemporaryDirectory(prefix='formal-eskf-current-callers-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        for NAME in [*SOURCE.CURRENT_PINS, str(RELATIVE), "scripts/output_paths.py",
                     'formal/cpp/esbmc/callers/replay_source.py', 'formal/cpp/esbmc/callers/px4_source.py',
                     'formal/cpp/esbmc/callers/px4-source.json']:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, TARGET)
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
        OUTPUT = FIXTURE / 'output/esbmc'
        subprocess.run([*COMMAND, str(OUTPUT), '--current'], check=True, stdout=subprocess.DEVNULL)
        MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
        assert MANIFEST['source_sha256'] == SOURCE.CURRENT_PINS
        for NAME, HASH in MANIFEST['generated_sha256'].items():
            assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
        for NAME, GROUP in MANIFEST['groups'].items():
            LINES = (FIXTURE / GROUP['file']).read_text().splitlines()
            SPANS = ['\n'.join(LINES[M['line']-1:M['end_line']]).lstrip() for M in GROUP['methods']]
            assert (OUTPUT / (NAME+'.inc')).read_text() == '// Verbatim source extraction; do not edit.\n' + '\n\n'.join(SPANS) + '\n', NAME
        PROJECTION = json.loads((OUTPUT / 'replay-projection.json').read_text())
        assert len(PROJECTION['cuts']) == 3
        for CUT in PROJECTION['cuts']:
            assert (OUTPUT / CUT['step']).read_text() == CUT['source'].replace('while', 'if', 1)+'\n'
            assert CUT['summary'] in (OUTPUT / 'replay_tick.inc').read_text()
        SNAPSHOT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        # Proof mode cannot accept unidentified external wire declarations.
        RESULT = subprocess.run([*COMMAND, str(OUTPUT), '--current', '--for-proof'], capture_output=True, text=True)
        assert RESULT.returncode and '--px4' in RESULT.stderr
        for NAME in SOURCE.CURRENT_PINS:
            FILE = FIXTURE / NAME
            ORIGINAL = FILE.read_bytes()
            FILE.write_bytes(ORIGINAL + b'\n// changed identity\n')
            RESULT = subprocess.run([*COMMAND, str(OUTPUT), '--current'], capture_output=True, text=True)
            assert RESULT.returncode and NAME in RESULT.stderr
            assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
            FILE.write_bytes(ORIGINAL)
        TEXT = 'auto const & [first, second] = row;'
        REPLAY = load_module('caller_projection', ROOT / 'formal/cpp/esbmc/callers/replay_source.py')
        assert REPLAY.structured_aliases(TEXT) == 'auto const & first = row[0];\n        auto const & second = row[1];'
        for BAD in ('auto & [first, second] = row;', TEXT+TEXT, 'auto const & [first] = other;'):
            try:
                REPLAY.structured_aliases(BAD)
            except ValueError:
                pass
            else:
                raise AssertionError('unsupported structured binding accepted')
    print('Current caller source/extractor negative controls: pass')


def check_external(PX4, OUTPUT):
    MODULE = load_module('external_px4_source', ROOT / 'formal/cpp/esbmc/callers/px4_source.py')
    BASELINE = MODULE.validate(PX4)
    FIXTURE = OUTPUT / 'external-fixture'
    for NAME in BASELINE['files']:
        TARGET = FIXTURE / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(PX4 / NAME, TARGET)
    with patch.object(MODULE.subprocess, 'check_output', return_value=BASELINE['commit']):
        assert MODULE.validate(FIXTURE)['files'] == BASELINE['files']
        NAME = next(iter(BASELINE['files']))
        FILE = FIXTURE / NAME
        FILE.write_bytes(FILE.read_bytes()+b'\n// stale wire declaration\n')
        try:
            MODULE.validate(FIXTURE)
        except ValueError as ERROR:
            assert NAME in str(ERROR)
        else:
            raise AssertionError('changed external dependency accepted')
    with patch.object(MODULE.subprocess, 'check_output', return_value='wrong-revision'):
        try:
            MODULE.validate(FIXTURE)
        except ValueError as ERROR:
            assert 'pinned checkout' in str(ERROR)
        else:
            raise AssertionError('wrong external revision accepted')
    ORIGINAL = b'/* Auto-generated by genmsg_cpp from file /one/two/A.msg */\nstruct A {};'
    assert MODULE.normalized(ORIGINAL) == MODULE.normalized(ORIGINAL.replace(b'/one/two/', b'/elsewhere/'))
    assert MODULE.normalized(ORIGINAL) != MODULE.normalized(ORIGINAL.replace(b'struct A', b'struct B'))
    (OUTPUT / 'external-source.json').write_text(json.dumps(BASELINE, indent=2)+'\n')


def compile_case(CXX, FLAGS, PX4, BINDINGS, OUTPUT, CASE, ORIGINAL=False):
    EXTRA = []
    if ORIGINAL:
        EXTRA = ['-DFORMAL_ESKF_CALLER_NATIVE_OPTIONAL', '-DFORMAL_ESKF_CALLER_NATIVE_BINDINGS']
        if CASE == 'inputs':
            EXTRA += ['-DFORMAL_ESKF_CALLER_NATIVE_PX4']
    COMMAND = [CXX, '-std=c++20', '-Wall', '-Wextra', '-Werror', *FLAGS,
               '-I' + str(ROOT / 'include'), '-I' + str(BINDINGS), '-DESKF_CODEGEN=1',
               '-DFORMAL_ESKF_PROOF_BINARY64=1', '-D__EXPORT=',
               '-I' + str(PX4 / 'build/px4_sitl_formal_eskf'), '-I' + str(PX4 / 'platforms/common'),
               '-I' + str(PX4 / 'platforms/common/include'), '-I' + str(PX4 / 'src/lib/matrix'),
               f'-DCALLER_{CASE.upper()}',
               f'-DFORMAL_ESKF_CALLER_HARNESS="{ROOT / "formal/cpp/esbmc/callers" / (CASES[CASE] + ".cpp")}"',
               *EXTRA, str(ROOT / 'tests/esbmc/caller_checks.cpp'), '-o', str(OUTPUT)]
    subprocess.run(COMMAND, check=True)
    return COMMAND


def witnesses(BINARY, EXPECTED=None):
    PASSED = SKIPPED = 0
    for SEED in range(1024):
        RESULT = subprocess.run([str(BINARY), str(SEED)], capture_output=True, text=True)
        if RESULT.returncode == 77:
            SKIPPED += 1
            continue
        if RESULT.returncode:
            if EXPECTED and EXPECTED in RESULT.stderr:
                return {"negative_seed": SEED, "assertion": EXPECTED}
            raise RuntimeError(f"{BINARY.name} witness {SEED}: {RESULT.stderr}")
        PASSED += 1
    if EXPECTED:
        raise RuntimeError(f"mutation did not reach {EXPECTED}")
    if not PASSED:
        raise RuntimeError(f"no admitted witnesses for {BINARY.name}")
    return {"passed": PASSED, "outside_domain": SKIPPED}


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('--px4', type=Path)
    PARSER.add_argument('--offline', action='store_true')
    PARSER.add_argument('--mutations', action='store_true')
    PARSER.add_argument('--output', type=Path)
    PARSER.add_argument('--case', choices=CASES, action='append')
    PARSER.add_argument('--optimization', choices=['0', '2'], default='0')
    ARGS = PARSER.parse_args()
    if ARGS.offline:
        check_extraction()
        return 0
    if not ARGS.px4 or not ARGS.output:
        PARSER.error('--px4 and --output are required for native controls')
    OUTPUT = ARGS.output.resolve()
    if OUTPUT.exists() and any(OUTPUT.iterdir()):
        PARSER.error('--output must be empty to preserve previous control results')
    OUTPUT.mkdir(parents=True, exist_ok=True)
    check_external(ARGS.px4.resolve(), OUTPUT)
    BINDINGS = OUTPUT / 'bindings'
    subprocess.run([sys.executable, str(ROOT / 'formal/cpp/esbmc/module_source.py'), str(BINDINGS),
                    '--current', '--for-proof', '--px4', str(ARGS.px4.resolve())], check=True)
    CXX = os.environ.get('CXX', 'g++-11')
    FLAGS = [f'-O{ARGS.optimization}', *shlex.split(os.environ.get('CXXFLAGS', ''))]
    RESULTS = []
    for CASE in ([] if ARGS.mutations else (ARGS.case or CASES)):
        for ORIGINAL in (False, True):
            BINARY = OUTPUT / (CASE + ('-native' if ORIGINAL else '-model'))
            COMMAND = compile_case(CXX, FLAGS, ARGS.px4.resolve(), BINDINGS, BINARY, CASE, ORIGINAL)
            RESULT = witnesses(BINARY)
            RECORD = dict(case=CASE, original=ORIGINAL, command=COMMAND, binary_sha256=hashlib.sha256(BINARY.read_bytes()).hexdigest(), **RESULT)
            RESULTS.append(RECORD)
            (OUTPUT / 'results.json').write_text(json.dumps(RESULTS, indent=2)+'\n')
            print(CASE, 'native' if ORIGINAL else 'model', RESULT, flush=True)
    if ARGS.mutations:
        for INDEX, (CASE, FILE, OLD, NEW, EXPECTED) in enumerate(MUTATIONS):
            COPY = OUTPUT / f'mutation-{INDEX}'
            shutil.copytree(BINDINGS, COPY)
            TARGET = COPY / FILE
            TEXT = TARGET.read_text()
            if TEXT.count(OLD) != 1:
                raise RuntimeError(f'mutation source changed: {CASE} {FILE} {OLD}')
            TARGET.write_text(TEXT.replace(OLD, NEW))
            BINARY = OUTPUT / f'mutation-{INDEX}.bin'
            COMMAND = compile_case(CXX, FLAGS, ARGS.px4.resolve(), COPY, BINARY, CASE)
            RESULT = witnesses(BINARY, EXPECTED)
            RESULTS.append(dict(case=CASE, mutation=INDEX, command=COMMAND, **RESULT))
            (OUTPUT / 'results.json').write_text(json.dumps(RESULTS, indent=2)+'\n')
            print(CASE, RESULT, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
