#!/usr/bin/env python3
"""Extract complete prediction phases without replacing the production method.

The overlay adds data-free member functions. Source correspondence and the
phase contracts are reviewed separately; this is not a C++ refinement prover.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys

REPO_DIR = Path(__file__).resolve().parents[4]
HEADER = 'include/formal_eskf/runtime/session/ins_session.hpp'
STEPS = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
NAVIGATION = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
PINS = {
    'include/formal_eskf/runtime/session/ins_session_navigation.hpp': 'e504c988ef06d5fc52802fb83fe7acb5bb0f67729e35f9e10d9615717d78c4a9',
    HEADER: '3d165c76915055155695812619029e5377642fe95fa320b685524876b54ad0a4',
    STEPS: 'e6eda7fb2aee71eb2e96f57277f1ee220347bdc4870627d04fde27a761614556',
}


def digest(DATA):
    return hashlib.sha256(DATA).hexdigest()


def navigation_models(TEXT):
    """Bind only qualified standard min/max calls, leaving limits and bodies intact."""
    ORIGINAL = TEXT
    RENAMES = (('std::max', 'std::formal_eskf_proof_max', 7),
               ('std::min', 'std::formal_eskf_proof_min', 1))
    for BEFORE, AFTER, COUNT in RENAMES:
        if TEXT.count(BEFORE) != COUNT or AFTER in TEXT:
            raise ValueError(f'navigation library binding requires review: {BEFORE}')
        TEXT = TEXT.replace(BEFORE, AFTER)
    REVERSED = TEXT
    for BEFORE, AFTER, _ in RENAMES:
        REVERSED = REVERSED.replace(AFTER, BEFORE)
    if REVERSED != ORIGINAL:
        raise ValueError('navigation library binding changed another source token')
    return TEXT


def publish(OUTPUT, OVERLAYS, MANIFEST_NAME, MANIFEST):
    TARGETS = [OUTPUT / NAME for NAME in (*OVERLAYS, MANIFEST_NAME)]
    for TARGET in TARGETS:
        if TARGET.is_symlink() or (TARGET.exists() and TARGET.stat().st_nlink != 1):
            raise ValueError('verification output must not use symlinks or hardlinks')
        if any(TARGET.resolve().is_relative_to((REPO_DIR / NAME).resolve())
               for NAME in ('include', 'formal', 'tests', 'scripts', 'configs', 'integrations')):
            raise ValueError('verification overlay must not replace source')
    for NAME, TEXT in OVERLAYS.items():
        TARGET = OUTPUT / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(TEXT)
    MANIFEST['generator_sha256'] = digest(Path(__file__).read_bytes())
    MANIFEST['overlay_sha256'] = {NAME: digest(TEXT.encode()) for NAME, TEXT in OVERLAYS.items()}
    (OUTPUT / MANIFEST_NAME).write_text(json.dumps(MANIFEST, indent=2) + '\n')


def generate_navigation(OUTPUT):
    ORIGINAL = (REPO_DIR / NAVIGATION).read_bytes()
    if digest(ORIGINAL) != PINS[NAVIGATION]:
        raise ValueError(f'source correspondence requires review: {NAVIGATION}')
    publish(OUTPUT, {NAVIGATION: navigation_models(ORIGINAL.decode())}, 'navigation-library.json', {
        'source_sha256': {NAVIGATION: PINS[NAVIGATION]},
        'transformation': 'Only qualified std::min/max names bind to the scoped standard-library contracts. No numerical expression, body, type or evaluation order changes.',
        'claim': 'Actual session source under separately qualified library contracts; not a target STL proof.',
    })


def generate_height(OUTPUT):
    """Keep the two diagnostic slots in the same qualified value model as their producer."""
    SOURCES = {NAME: (REPO_DIR / NAME).read_bytes() for NAME in (HEADER, NAVIGATION)}
    for NAME, DATA in SOURCES.items():
        if digest(DATA) != PINS[NAME]:
            raise ValueError(f'source correspondence requires review: {NAME}')
    ORIGINAL = SOURCES[HEADER].decode()
    BEFORE = 'std::array<typename height_type::DiagnosticUpdate, 2> height{};'
    AFTER = 'std::FormalEskfHeightSessions<typename height_type::DiagnosticUpdate, 2> height{};'
    if ORIGINAL.count(BEFORE) != 1 or AFTER in ORIGINAL:
        raise ValueError('height diagnostic storage binding requires review')
    ADAPTED = ORIGINAL.replace(BEFORE, AFTER)
    if ADAPTED.replace(AFTER, BEFORE) != ORIGINAL:
        raise ValueError('height storage binding changed another source token')
    publish(OUTPUT, {HEADER: ADAPTED, NAVIGATION: navigation_models(SOURCES[NAVIGATION].decode())},
            'height-transaction.json', {
                'source_sha256': {NAME: PINS[NAME] for NAME in SOURCES},
                'transformation': 'Use the existing two-element value-storage model for the receiving height diagnostic array as well as HeightAiding; retain both slots, element types, assignment and every caller expression. Bind only qualified std::min/max names.',
                'claim': 'Actual height transaction under reviewed value-storage and library correspondence; not a target layout or STL proof.',
            })


def body(TEXT):
    MARKER = 'void InsSession<Linalg, Layout>::predict_and_fuse('
    if TEXT.count(MARKER) != 1:
        raise ValueError('prediction method no longer uniquely identified')
    START = TEXT.index('{', TEXT.index(MARKER)) + 1
    END, DEPTH = START, 1
    while DEPTH:
        DEPTH += (TEXT[END] == '{') - (TEXT[END] == '}')
        END += 1
    return TEXT[START:END - 1]


def split(BODY):
    MARKERS = ('    if (!sample.accelerometer_clipping_available)',
               '    m_operation = InsOperation::observation_selection;',
               '    fuse_gps(imu);')
    if any(BODY.count(MARKER) != 1 for MARKER in MARKERS):
        raise ValueError('prediction phase boundaries require review')
    CUTS = [0, *(BODY.index(MARKER) for MARKER in MARKERS), len(BODY)]
    if CUTS != sorted(CUTS):
        raise ValueError('prediction phases reordered')
    PARTS = [BODY[A:B] for A, B in zip(CUTS, CUTS[1:])]
    if ''.join(PARTS) != BODY or [P.count('return;') for P in PARTS] != [0, 4, 3, 2]:
        raise ValueError('prediction phase coverage/return structure changed')
    return PARTS


def generate(OUTPUT):
    for NAME, SHA in PINS.items():
        if digest((REPO_DIR / NAME).read_bytes()) != SHA:
            raise ValueError(f'source correspondence requires review: {NAME}')
    ORIGINAL_HEADER = (REPO_DIR / HEADER).read_text()
    ORIGINAL_STEPS = (REPO_DIR / STEPS).read_text()
    PARTS = split(body(ORIGINAL_STEPS))
    DECLARATIONS = '''
    // Verification-only phases; no owner data or original method changes.
    struct ProofPredictionValues
    {
        typename observation_history_type::interval_type observation_interval;
        imu_type imu;
        ImuInput protection_sample;
        bool held, mixed, changed;
    };
'''
    DEFINITIONS = '\n'
    for INDEX, PART in enumerate(PARTS):
        NAME = f'proof_prediction_{INDEX}'
        DECLARATIONS += (f'    bool {NAME}(typename imu_history_type::interval_type const & interval,\n'
                         '                            ProofPredictionValues & values);\n')
        PREFIX = '' if INDEX == 0 else '''
    auto const & sample = interval.sample;
    [[maybe_unused]] auto const & observation_interval = values.observation_interval;
    auto const & imu = values.imu;
    [[maybe_unused]] bool const held = values.held, mixed = values.mixed;
'''
        if INDEX == 3:
            PREFIX += '    auto const & protection_sample = values.protection_sample;\n'
        SUFFIX = ''
        if INDEX == 0:
            SUFFIX = '''
    values.observation_interval = observation_interval;
    values.imu = imu;
    values.held = held;
    values.mixed = mixed;
    values.changed = changed;
'''
        if INDEX == 1:
            SUFFIX = '\n    values.protection_sample = protection_sample;\n'
        DEFINITIONS += ('template <typename Linalg, typename Layout>\n'
                        f'bool InsSession<Linalg, Layout>::{NAME}(\n'
                        '    typename imu_history_type::interval_type const & interval, ProofPredictionValues & values)\n'
                        '{\n    static_assert(!accumulated_imu, "Reviewed direct-input phase scope");\n' + PREFIX +
                        PART.replace('return;', 'return false;') + SUFFIX + '\n    return true;\n}\n\n')
    END = '} // namespace formal_eskf::runtime'
    if ORIGINAL_HEADER.count('private:\n') != 1 or ORIGINAL_STEPS.count(END) != 1:
        raise ValueError('unexpected session declaration or namespace structure')
    OVERLAYS = {
        HEADER: ORIGINAL_HEADER.replace('private:\n', DECLARATIONS + '\nprivate:\n'),
        STEPS: ORIGINAL_STEPS.replace(END, DEFINITIONS + END),
    }
    if (OVERLAYS[HEADER].replace(DECLARATIONS + '\n', '') != ORIGINAL_HEADER or
            OVERLAYS[STEPS].replace(DEFINITIONS, '') != ORIGINAL_STEPS):
        raise ValueError('original session source changed during extraction')
    MANIFEST = {
        'source_sha256': PINS,
        'phase_sha256': [digest(PART.encode()) for PART in PARTS],
        'transformation': 'Complete adjacent source phases, original members/types/branches unchanged; void return maps to stop=false, fallthrough to continue=true; boundary locals are retained in an explicit typed record.',
        'claim': 'Phase contracts plus reviewed composition; not automatic C++ refinement.',
    }
    publish(OUTPUT, OVERLAYS, 'prediction-steps.json', MANIFEST)


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('output_dir', type=Path)
    MODE = PARSER.add_mutually_exclusive_group()
    MODE.add_argument('--navigation-library', action='store_true')
    MODE.add_argument('--height-transaction', action='store_true')
    ARGS = PARSER.parse_args()
    try:
        if ARGS.height_transaction:
            generate_height(ARGS.output_dir)
        elif ARGS.navigation_library:
            generate_navigation(ARGS.output_dir)
        else:
            generate(ARGS.output_dir)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f'error: {ERROR}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
