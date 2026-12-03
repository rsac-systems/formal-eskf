#!/usr/bin/env python3
"""Extract pinned output-predictor steps for source-compositional verification.

The production methods are unchanged. Each generated function binds their
original members and locals explicitly. All source contracts, loop induction,
and reviewed correspondence are required; this is not a C++ refinement prover.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys

REPO_DIR = Path(__file__).resolve().parents[3]
PINS = {
    "include/formal_eskf/runtime/session/output_predictor.hpp": "20e7ea457490a9acb2f9fb4f3dc4c3e331b41459c17fd53097ddc3c705a13f6d",
    "include/formal_eskf/runtime/history/ring_buffer.hpp": "a62489c35672161ec2b118b395fee9b9680bd5833e8b11a5b3804015e0c458cd",
    "include/formal_eskf/linalg/matrix.hpp": "8955f04de0f0103cc4fbc902afc603d2f3e13c1a96630d7c12f983838ab3e59b",
    "formal/cpp/esbmc/support.hpp": "0a7c16f22e651372bc2977aee3e7808c5a2351ba09bbbe4827a727c1f05ea42f",
    "formal/cpp/esbmc/contracts.hpp": "d3a4807d13f424035fc7ad659605da63d75019959c92c9d6ae5da586080c45c9",
    "formal/cpp/esbmc/imu_owner_support.hpp": "a82f63e09b3bf7b65cfb2b642e437db9a24cbbc2fdaa5a079d75539e83dc8718",
    "integrations/px4/module/DeploymentProfile.hpp": "61fa67602ec6352f763487905ee7f76b63befc718395a97370f9dba80ca8ed7a",
    "integrations/px4/module/DeploymentConfig.hpp": "4872f9c2b0b72811d16b21f3b48075e3a2e80cb8abfd030986c43fcab1693394",
    "formal/cpp/esbmc/output/support.hpp": "b102b0879e69aeea1a067afb727aaeef7c9c4c4e45d35912da83149f1dd5c925",
    "formal/cpp/esbmc/output/frames.hpp": "832a23bd094798986c3e1e074c42138b8fd7e6154f47fceab0a70e91e512989b",
    "formal/cpp/esbmc/output/boundary.hpp": "0b1925744e85c7507347feba5249b1f34790925e40a45a4c6db63e44eef168d1",
    "formal/cpp/esbmc/output/selected_frame.hpp": "99b73c2477b841c91b0282bc18b36c3330c2b0f145557eef077b7e2626f1987b"
}
HEADER = '''// Verification-only extracted source; production methods are unchanged.
#pragma once
#include "output/support.hpp"
namespace output_steps
{
using namespace output_proof;
namespace linalg = formal_eskf::linalg;
using formal_eskf::succeeded;
static_assert(std::is_same_v<Output, formal_eskf::runtime::OutputPredictor<Backend, 64, false>>);
'''
FOOTER = '} // namespace output_steps\n'
ALIASES = {'value_type': 'Scalar', 'vector3_type': 'Vector', 'quaternion_type': 'Quaternion',
           'TrackingError': 'Output::TrackingError', 'Fault': 'Output::Fault'}
MEMBERS = ('m_parameters', 'm_rebase', 'm_history', 'm_staged', 'm_current', 'm_fault', 'm_fusion_time_us', 'm_filter_interval_s',
           'm_accel_bias', 'm_gyro_bias', 'm_angular_rate_correction', 'm_velocity_error_sum',
           'm_position_error_sum', 'm_error', 'm_tracking')


def sha256(DATA):
    return hashlib.sha256(DATA).hexdigest()


def check_sources():
    for NAME, EXPECTED in PINS.items():
        if sha256((REPO_DIR / NAME).read_bytes()) != EXPECTED:
            raise ValueError(f'source correspondence requires review: {NAME}')


def body_range(TEXT, MARKER):
    # Deliberately limited to the pinned source, not a general C++ parser.
    if TEXT.count(MARKER) != 1:
        raise ValueError(f'ambiguous source marker: {MARKER}')
    START = TEXT.index('{', TEXT.index(MARKER)) + 1
    END, DEPTH = START, 1
    while DEPTH:
        DEPTH += (TEXT[END] == '{') - (TEXT[END] == '}')
        END += 1
    return START, END - 1


def body(TEXT, MARKER):
    START, END = body_range(TEXT, MARKER)
    return TEXT[START:END]


def replace_once(TEXT, BEFORE, AFTER):
    if TEXT.count(BEFORE) != 1:
        raise ValueError(f'unexpected source statement: {BEFORE}')
    return TEXT.replace(BEFORE, AFTER)


def member_bindings(TEXT):
    return ''.join(f'    auto & {NAME} = owner.{NAME};\n' for NAME in MEMBERS
                   if re.search(r'\b' + NAME + r'\b', TEXT))


def function(SIGNATURE, BODY, LOCAL_BINDINGS=''):
    TYPES = ''.join(f'    using {NAME} = {TYPE};\n' for NAME, TYPE in ALIASES.items()
                    if re.search(r'\b' + NAME + r'\b', BODY))
    MODE = '    constexpr bool Integrated = false;\n' if re.search(r'\bIntegrated\b', BODY) else ''
    return SIGNATURE + '\n{\n' + TYPES + MODE + member_bindings(BODY) + LOCAL_BINDINGS + BODY + '\n}\n\n'


def generate_history(TEXT):
    TRANSLATION = body(TEXT, 'bool OutputPredictor<Linalg, Capacity, Integrated>::stage_translation(')
    COMMIT = body(TEXT, 'void OutputPredictor<Linalg, Capacity, Integrated>::commit_history()')
    RESET = body(TEXT, 'bool OutputPredictor<Linalg, Capacity, Integrated>::apply_reset(')
    LOOP = 'for (std::size_t record = 0; record < count; ++record)'
    STAGE = body(TRANSLATION, 'for (std::size_t count = 0; count < m_history.entries(); ++count)')
    COPY_START, COPY_END = body_range(COMMIT, 'for (std::size_t count = 0; count < m_history.entries(); ++count)')
    COPY = COMMIT[COPY_START:COPY_END]
    COMMIT_FINISH = COMMIT[COPY_END + 1:]
    START, END = body_range(RESET, LOOP)
    TRANSFORM = RESET[START:END]
    PREFIX = RESET[:RESET.index(LOOP)]
    SUFFIX = RESET[END + 1:]
    if STAGE.count('return false;') != 1 or 'return' in COPY:
        raise ValueError('unexpected staging/commit control flow')
    OUTPUT = function('inline bool translation(Output & owner, std::size_t & index,\n'
                      '                        Vector const & velocity_delta, Vector const & position_delta)',
                      STAGE + '\n    return true;')
    OUTPUT += function('inline void commit(Output & owner, std::size_t & index)', COPY)
    OUTPUT += function('inline void finish(Output & owner)', COMMIT_FINISH)
    OUTPUT += function('inline bool transform(Output & owner, std::size_t & index, bool seed_only, bool identity,\n'
                       '                      Quaternion const & q_delta, Vector const & velocity_delta_n,\n'
                       '                      Vector const & position_delta_n)',
                       replace_once(replace_once(TRANSFORM, 'reset_sample(', 'owner.reset_sample('),
                                    'return fail(Fault::numerical_failure);',
                                    'return owner.fail(Fault::numerical_failure);') + '\n    return true;')
    OUTPUT += '''struct ResetPlan
{
    bool seed_only;
    bool identity;
    std::size_t count;
    std::size_t index;
};

'''
    PLAN = replace_once(PREFIX, 'valid_quaternion(q_delta)', 'owner.valid_quaternion(q_delta)')
    PLAN = replace_once(PLAN, 'return fail(Fault::invalid_state);', 'return owner.fail(Fault::invalid_state);')
    PLAN = replace_once(PLAN, 'reset_sample(', 'owner.reset_sample(')
    PLAN = replace_once(PLAN, 'return fail(Fault::numerical_failure);', 'return owner.fail(Fault::numerical_failure);')
    OUTPUT += function('inline bool reset_plan(Output & owner, Quaternion const & q_delta,\n'
                       '                       Vector const & velocity_delta_n, Vector const & position_delta_n,\n'
                       '                       ResetPlan & plan)',
                       PLAN + '\n    plan = {seed_only, identity, count, index};\n    return true;')
    OUTPUT += function('inline bool reset_finish(Output & owner, bool seed_only)',
                       replace_once(SUFFIX, 'commit_history();', 'owner.commit_history();'))
    SEGMENTS = dict(translation=TRANSLATION, commit=COMMIT, reset=RESET, translation_step=STAGE,
                    commit_step=COPY, commit_finish=COMMIT_FINISH, reset_prefix=PREFIX, reset_loop=RESET[RESET.index(LOOP):END + 1],
                    reset_suffix=SUFFIX)
    if PREFIX + SEGMENTS['reset_loop'] + SUFFIX != RESET:
        raise ValueError('reset decomposition does not cover the original body')
    return HEADER + OUTPUT + FOOTER, SEGMENTS


def generate_feedback(TEXT):
    BODY = body(TEXT, 'bool OutputPredictor<Linalg, Capacity, Integrated>::correct(')
    NORMALIZE = BODY.index('    quaternion_type q_error;')
    NUMERICS = BODY.index('    value_type const sign_scale')
    FINISH = BODY.index('    if (!linalg::all_finite(angular_rate_correction)')
    PARTS = dict(plan=BODY[:NORMALIZE], normalize=BODY[NORMALIZE:NUMERICS],
                 numerics=BODY[NUMERICS:FINISH], finish=BODY[FINISH:])
    if ''.join(PARTS.values()) != BODY:
        raise ValueError('feedback decomposition does not cover the original body')
    OUTPUT = '''struct FeedbackValues
{
    Output::TrackingError error;
    Scalar interval_s;
    Vector angular_rate_correction;
    Vector velocity_sum;
    Vector position_sum;
    Vector velocity_delta;
    Vector position_delta;
};

'''
    PLAN = replace_once(PARTS['plan'], 'auto const * sample = delayed();', 'sample = owner.delayed();')
    PLAN = replace_once(PLAN, 'valid_state(state)', 'owner.valid_state(state)')
    PLAN = PLAN.replace('return fail(', 'return owner.fail(')
    OUTPUT += function('inline bool correction_plan(Output & owner, std::uint64_t time_us,\n'
                       '                            State const & state, Sample const * & sample)',
                       PLAN + '    return true;')
    NORMALIZATION = replace_once(PARTS['normalize'], '    quaternion_type q_error;\n', '')
    NORMALIZATION = replace_once(NORMALIZATION, 'return fail(', 'return owner.fail(')
    OUTPUT += function('inline bool correction_normalize(Output & owner, State const & state,\n'
                       '                                 Sample const * sample, Quaternion & q_error)',
                       NORMALIZATION + '    return true;')
    OUTPUT += function('inline void correction_numerics(Output & owner, State const & state, Sample const * sample,\n'
                       '                                Quaternion const & q_error, std::uint64_t time_us,\n'
                       '                                FeedbackValues & result)',
                       PARTS['numerics'] + '    result = {error, interval_s, angular_rate_correction, velocity_sum,\n'
                       '              position_sum, velocity_delta, position_delta};')
    FINISH = replace_once(PARTS['finish'], 'stage_translation(', 'owner.stage_translation(')
    FINISH = replace_once(FINISH, 'commit_history();', 'owner.commit_history();')
    FINISH = replace_once(FINISH, 'return fail(', 'return owner.fail(')
    VALUES = ('error', 'interval_s', 'angular_rate_correction', 'velocity_sum', 'position_sum',
              'velocity_delta', 'position_delta')
    BINDINGS = ''.join(f'    auto const & {NAME} = values.{NAME};\n' for NAME in VALUES)
    OUTPUT += function('inline bool correction_finish(Output & owner, State const & state,\n'
                       '                              std::uint64_t time_us, FeedbackValues const & values)',
                       FINISH, BINDINGS)
    INTERVAL_START = PARTS['numerics'].index('    auto const interval_s =')
    INTERVAL_END = PARTS['numerics'].index(';', INTERVAL_START) + 1
    INTERVAL = PARTS['numerics'][INTERVAL_START:INTERVAL_END]
    INTERVAL_OUTPUT = '''inline Scalar interval_average(formal_eskf::runtime::OutputParameters const & m_parameters,
                               Scalar m_filter_interval_s, Sample const * sample)
{
    using value_type = Scalar;
''' + INTERVAL + '\n    return interval_s;\n}\n'
    PARTS.update(correct=BODY, interval=INTERVAL)
    return HEADER + OUTPUT + FOOTER, HEADER + INTERVAL_OUTPUT + FOOTER, PARTS


def generate(OUTPUT_DIR):
    check_sources()
    for DIRECTORY in ('include', 'integrations', 'formal', 'tests', 'scripts', 'configs'):
        if OUTPUT_DIR.resolve().is_relative_to((REPO_DIR / DIRECTORY).resolve()):
            raise ValueError('verification output must not replace production or proof sources')
    TEXT = (REPO_DIR / 'include/formal_eskf/runtime/session/output_predictor.hpp').read_text()
    HISTORY, HISTORY_PARTS = generate_history(TEXT)
    FEEDBACK, INTERVAL, FEEDBACK_PARTS = generate_feedback(TEXT)
    OUTPUTS = dict(source_steps=HISTORY, feedback_steps=FEEDBACK, interval_step=INTERVAL)
    # Check the complete destination set before the first write. Resolving the
    # directory alone misses a pre-existing linked header or manifest.
    TARGETS = [OUTPUT_DIR / (NAME + '.hpp') for NAME in OUTPUTS]
    TARGETS.append(OUTPUT_DIR / 'output-steps.json')
    for TARGET in TARGETS:
        if TARGET.is_symlink() or (TARGET.exists() and TARGET.stat().st_nlink != 1):
            raise ValueError('verification output must not use symlinks or hardlinks')
        if any(TARGET.resolve().is_relative_to((REPO_DIR / NAME).resolve())
               for NAME in ('include', 'integrations', 'formal', 'tests', 'scripts', 'configs')):
            raise ValueError('verification output must not replace production or proof sources')
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    for NAME, CONTENT in OUTPUTS.items():
        (OUTPUT_DIR / (NAME + '.hpp')).write_text(CONTENT)
    MANIFEST = {
        'claim': 'Source contracts plus separate loop/temporal induction and reviewed correspondence; not automatic C++ refinement.',
        'source_sha256': PINS,
        'generator_sha256': sha256(Path(__file__).read_bytes()),
        'history_fragments': {NAME: sha256(BODY.encode()) for NAME, BODY in HISTORY_PARTS.items()},
        'feedback_fragments': {NAME: sha256(BODY.encode()) for NAME, BODY in FEEDBACK_PARTS.items()},
        'generated_sha256': {NAME + '.hpp': sha256(CONTENT.encode()) for NAME, CONTENT in OUTPUTS.items()},
        'transformation': 'Bind original members by reference and member calls by explicit receiver; pass boundary locals as proof-only parameters; step fallthrough returns true. Original loops, guards and publication order require correspondence review. No numerical or branch expressions are replaced.',
    }
    (OUTPUT_DIR / 'output-steps.json').write_text(json.dumps(MANIFEST, indent=2) + '\n')


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('output_dir', type=Path, help='Verification-only include directory.')
    ARGS = PARSER.parse_args()
    try:
        generate(ARGS.output_dir)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f'error: {ERROR}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
